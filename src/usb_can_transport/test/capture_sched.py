#!/usr/bin/env python3
"""Capture scheduler events in a private tracefs instance; never changes global tracing."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time
import uuid


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--buffer-kb", type=int, default=8192, help="per-CPU ring buffer, 256..65536 KiB")
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    command = args.command[1:] if args.command[:1] == ["--"] else args.command
    if not command:
        parser.error("missing command after --")
    if not 256 <= args.buffer_kb <= 65536:
        parser.error("buffer must be 256..65536 KiB per CPU")
    if os.geteuid() != 0:
        parser.error("tracefs requires root; run sudo -n python3 capture_sched.py ...")
    instances = Path("/sys/kernel/tracing/instances")
    if not instances.is_dir():
        parser.error("tracefs instances unavailable; mount tracefs first (not done automatically)")
    args.output.mkdir(parents=True, exist_ok=True)
    if any(args.output.iterdir()):
        parser.error("use an empty trace output directory")
    instance = instances / ("bngu_diag_" + uuid.uuid4().hex[:12])
    process = None
    result = 1
    instance.mkdir()
    previous_term = signal.getsignal(signal.SIGTERM)
    previous_int = signal.getsignal(signal.SIGINT)
    def terminate(_signum, _frame):
        raise KeyboardInterrupt("scheduler capture terminated")
    signal.signal(signal.SIGTERM, terminate)
    def write(relative, value):
        (instance / relative).write_text(str(value))
    try:
        write("tracing_on", "0")
        write("trace_clock", "mono")
        write("buffer_size_kb", args.buffer_kb)
        for event in ("sched_switch", "sched_wakeup", "sched_wakeup_new"):
            write("events/sched/" + event + "/enable", "1")
        write("tracing_on", "1")
        environment = dict(os.environ, BNGU_TRACE_MARKER=str(instance / "trace_marker"))
        process = subprocess.Popen(command, start_new_session=True, env=environment)
        result = process.wait()
    except KeyboardInterrupt:
        result = 130
    finally:
        # Ignore further termination while cleaning up our own instance/process group.
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        try:
            try:
                if process is not None:
                    try:
                        os.killpg(process.pid, signal.SIGTERM)
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                        process.wait()
                    except ProcessLookupError:
                        process.wait()
                    # A leader may exit before its descendants. The group belongs
                    # to this start_new_session child; do not leave tracing workloads.
                    deadline = time.monotonic() + 2
                    while time.monotonic() < deadline:
                        try:
                            os.killpg(process.pid, 0)
                        except ProcessLookupError:
                            break
                        time.sleep(.02)
                    else:
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
            finally:
                write("tracing_on", "0")
                with (instance / "trace").open("rb") as src, (args.output / "sched.txt").open("wb") as dst:
                    shutil.copyfileobj(src, dst)
                stats = {p.parent.name: p.read_text() for p in (instance / "per_cpu").glob("cpu*/stats")}
                (args.output / "trace_stats.json").write_text(json.dumps(stats, indent=2) + "\n")
        finally:
            # Only our unique private instance is removed. Global settings untouched.
            try:
                write("tracing_on", "0")
            finally:
                instance.rmdir()
                signal.signal(signal.SIGTERM, previous_term)
                signal.signal(signal.SIGINT, previous_int)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
