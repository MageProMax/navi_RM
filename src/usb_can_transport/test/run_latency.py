#!/usr/bin/env python3
"""Linux mock-USB + real vcan + production clients. Never opens a physical card."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import signal
import subprocess
import threading
import time
import uuid


def read_csv(path):
    with path.open() as stream:
        return [{k: int(v) for k, v in row.items()} for row in csv.DictReader(stream)]


def stats(values):
    ordered = sorted(values)
    if not ordered:
        return {"count": 0}
    def percentile(p):
        return ordered[max(0, math.ceil(p * len(ordered)) - 1)] / 1000
    return {"count": len(ordered), "p50_us": percentile(.5), "p99_us": percentile(.99),
            "p99_9_us": percentile(.999), "max_us": ordered[-1] / 1000,
            "over_1ms": sum(v > 1000000 for v in values),
            "over_5ms": sum(v > 5000000 for v in values),
            "negative_samples": sum(v < 0 for v in values)}


def summarize(prefix, trace_path):
    sent = read_csv(Path(str(prefix) + "-sent.csv"))
    clients = read_csv(Path(str(prefix) + "-clients.csv"))
    tokens = {r["token"] for r in sent if r["result"] == 0}
    trace = read_csv(trace_path) if trace_path.exists() else []
    by_token = {r["token"]: r for r in trace if r["ok"]}
    result = {"attempted": len(sent), "local_submit_failed": sum(r["result"] != 0 for r in sent),
              "send_lateness": stats([r["token"] - r["planned_ns"] for r in sent]),
              "trace_rows": len(trace), "clients": []}
    for k in range(2):
        rows = [r for r in clients if r["client"] == k]
        valid = [r for r in rows if r["token"] in tokens and r["id"] == 0x153 and r["len"] == 8]
        received = {r["token"] for r in valid}
        matched = [r for r in valid if r["token"] in by_token]
        entry = {"client": k, "received": len(rows), "missing": len(tokens - received),
                 "duplicate": len(valid) - len(received), "invalid": len(rows) - len(valid),
                 "out_of_order": sum(a["token"] >= b["token"] for a, b in zip(valid, valid[1:])),
                 "round_trip": stats([r["callback_begin_ns"] - r["token"] for r in valid]),
                 "kernel_to_receive": stats([r["receive_ns"] - r["kernel_ns"] for r in valid]),
                 "receive_to_callback": stats([r["callback_begin_ns"] - r["receive_ns"] for r in valid]),
                 "callback_work": stats([r["callback_end_ns"] - r["callback_begin_ns"] for r in valid]),
                 "usb_to_callback": stats([r["callback_begin_ns"] - by_token[r["token"]]["usb_return_ns"]
                                           for r in matched])}
        result["clients"].append(entry)
    result["usb_parse_dispatch"] = stats([r["bridge_callback_ns"] - r["usb_return_ns"] for r in trace])
    result["bridge_pack"] = stats([r["write_begin_ns"] - r["bridge_callback_ns"] for r in trace])
    result["vcan_write"] = stats([r["write_end_ns"] - r["write_begin_ns"] for r in trace])
    return result


def stop(process):
    if process.poll() is None:
        # Also handles a simulator paused by an external debugger.
        try:
            process.send_signal(signal.SIGCONT)
            process.send_signal(signal.SIGTERM)
        except ProcessLookupError:
            process.wait()
            return
        try:
            process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def sample_cpu(stop_event, processes, samples, errors):
    try:
        collect_cpu(stop_event, processes, samples)
    except Exception as error:
        errors.append(type(error).__name__ + ": " + str(error))


def collect_cpu(stop_event, processes, samples):
    """Per-core/per-thread counters, outside the CAN receive path."""
    ticks = os.sysconf("SC_CLK_TCK")
    while not stop_event.is_set():
        row = {"at_ns": time.monotonic_ns(), "clock_ticks": ticks, "threads": {}, "cores": {}}
        with open("/proc/stat") as stream:
            for line in stream:
                fields = line.split()
                if fields and fields[0].startswith("cpu"):
                    row["cores"][fields[0]] = [int(v) for v in fields[1:9]]
        for label, process in processes.items():
            for task in Path(f"/proc/{process.pid}/task").glob("*"):
                try:
                    raw = (task / "stat").read_text().rsplit(")", 1)[1].split()
                    row["threads"][label + ":" + task.name] = int(raw[11]) + int(raw[12])
                except (FileNotFoundError, ProcessLookupError):
                    pass
        samples.append(row)
        stop_event.wait(.1)


def cpu_summary(samples):
    threads, cores = {}, {}
    for a, b in zip(samples, samples[1:]):
        seconds = (b["at_ns"] - a["at_ns"]) / 1e9
        for name in a["threads"].keys() & b["threads"].keys():
            percent = (b["threads"][name] - a["threads"][name]) / b["clock_ticks"] / seconds * 100
            threads.setdefault(name, []).append(percent)
        for name in a["cores"].keys() & b["cores"].keys():
            delta = [y - x for x, y in zip(a["cores"][name], b["cores"][name])]
            total = sum(delta)
            if total > 0:
                cores.setdefault(name, []).append((total - delta[3] - delta[4]) / total * 100)
    def rollup(values):
        return {key: {"mean_percent": sum(v) / len(v), "peak_sample_percent": max(v)}
                for key, v in values.items() if v}
    return {"threads": rollup(threads), "cores": rollup(cores), "sample_period_ms": 100}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", type=Path, required=True, help="candidate build containing bridge_mock and latency_probe")
    parser.add_argument("--baseline-build", type=Path, help="optional old build containing bridge_mock; same probe used for both")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--frames", type=int, default=4000)
    parser.add_argument("--hz", type=int, default=200)
    parser.add_argument("--cpu-workers", type=int, default=0)
    parser.add_argument("--callback-us", type=int, default=0)
    parser.add_argument("--cpus", help="optional affinity shared by mock bridge/probe/workers, e.g. 0,1")
    args = parser.parse_args()
    if not (1 <= args.frames <= 100000 and 1 <= args.hz <= 10000 and
            0 <= args.cpu_workers <= 128 and 0 <= args.callback_us <= 100000):
        parser.error("workload exceeds probe bounds")
    cpus = {int(s) for s in args.cpus.split(",")} if args.cpus else os.sched_getaffinity(0)
    if not cpus or not cpus <= os.sched_getaffinity(0):
        parser.error("requested CPUs are not available")
    args.output.mkdir(parents=True, exist_ok=True)
    # New unique interface only; never replace or delete a user's interface.
    interface = "bt" + uuid.uuid4().hex[:10]
    privileged = [] if os.geteuid() == 0 else ["sudo", "-n"]
    subprocess.run(privileged + ["ip", "link", "add", interface, "type", "vcan"], check=True)
    report = {"kernel": platform.release(), "cpus": sorted(cpus), "frames": args.frames,
              "hz": args.hz, "cpu_workers": args.cpu_workers, "callback_us": args.callback_us,
              "note": "Mock USB, real Linux vcan, production Clients; not physical CAN latency. Trace is opt-in and bounded to 100000 rows.",
              "runs": []}
    # Set affinity before exec/thread creation. Setting just a live process's
    # main-thread affinity can leave already-created RX/worker threads unpinned.
    affinity = ["taskset", "-c", ",".join(map(str, sorted(cpus)))]
    try:
        subprocess.run(privileged + ["ip", "link", "set", interface, "up"], check=True)
        builds = [("baseline", args.baseline_build)] if args.baseline_build else []
        builds.append(("candidate", args.build))
        for label, build in builds:
            for card in ("usb_can_v2", "usb_fdcan"):
                name = label + "-" + card
                prefix = args.output / name
                trace = args.output / (name + "-bridge.csv")
                # Avoid stale CSV being accidentally compared after a failed run.
                if trace.exists():
                    raise RuntimeError("use a fresh output directory: " + str(trace))
                env = dict(os.environ, BNGU_MOCK_CARD=card, BNGU_CAN_TRACE=str(trace.resolve()))
                with (args.output / (name + "-bridge.log")).open("w") as log:
                    process = subprocess.Popen(affinity + [str((build / "bridge_mock").resolve()), "--card", "auto",
                                                interface, "0x120:fifo:100"], env=env, stdout=log, stderr=log)
                    try:
                        time.sleep(.2)
                        probe = subprocess.Popen(affinity + [str((args.build / "latency_probe").resolve()), interface,
                                                  str(args.frames), str(args.hz), str(args.cpu_workers),
                                                  str(args.callback_us), str(prefix.resolve()), name],
                                                 stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                        samples = []
                        sample_errors = []
                        sample_stop = threading.Event()
                        sampler = threading.Thread(target=sample_cpu, args=(sample_stop,
                            {"bridge": process, "probe": probe}, samples, sample_errors))
                        sampler.start()
                        try:
                            output, _ = probe.communicate(timeout=args.frames / args.hz + 30)
                        finally:
                            stop(probe)
                            sample_stop.set()
                            sampler.join()
                        (args.output / (name + "-cpu.json")).write_text(json.dumps(samples) + "\n")
                        (args.output / (name + "-probe.log")).write_text(output)
                        if probe.returncode:
                            raise RuntimeError("probe failed: " + output)
                    finally:
                        stop(process)
                    if process.returncode:
                        raise RuntimeError("bridge failed; see " + str(log.name))
                entry = summarize(prefix, trace)
                entry.update(label=label, card=card, build=str(build.resolve()))
                entry["cpu"] = cpu_summary(samples)
                entry["cpu"]["errors"] = sample_errors
                entry["cpu"]["complete"] = not sample_errors and len(samples) >= 2
                entry["bridge_sha256"] = hashlib.sha256((build / "bridge_mock").read_bytes()).hexdigest()
                entry["probe_sha256"] = hashlib.sha256((args.build / "latency_probe").read_bytes()).hexdigest()
                report["runs"].append(entry)
                print(name, json.dumps(entry), flush=True)
    finally:
        subprocess.run(privileged + ["ip", "link", "delete", interface], check=True)
        (args.output / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
    # Preserve data and return failure rather than hiding drops under high load.
    return int(any(not r["cpu"]["complete"] or r["local_submit_failed"] or any(c["missing"] or c["invalid"] or c["duplicate"] or
                   c["out_of_order"] for c in r["clients"]) for r in report["runs"]))


if __name__ == "__main__":
    raise SystemExit(main())
