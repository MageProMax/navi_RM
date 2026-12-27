#!/usr/bin/env python3
"""Join monotonic application intervals with Linux scheduler trace (not host/VM scheduling)."""
import argparse
from bisect import bisect_right
import json
from pathlib import Path
import re

from run_latency import read_csv


def parse_events(lines):
    events = []
    for line in lines:
        match = re.search(r"\s(\d+)\.(\d+): (sched_switch|sched_wakeup_new|sched_wakeup): (.*)", line)
        if not match:
            continue
        seconds, fraction, kind, body = match.groups()
        stamp = int(seconds) * 1000000000 + int((fraction + "000000000")[:9])
        if kind == "sched_switch":
            fields = re.search(r"prev_pid=(\d+).*prev_state=(\S+).*next_pid=(\d+)", body)
            if fields:
                prev, state, nxt = fields.groups()
                events.append((stamp, "switch", int(prev), int(nxt), state))
        else:
            fields = re.search(r"\bpid=(\d+)", body)
            if fields:
                events.append((stamp, "wake", int(fields[1]), 0, ""))
    events.sort(key=lambda event: event[0])
    return events


def parse_tid_map(lines):
    mapping = {}
    for line in lines:
        match = re.search(r"-(\d+)\s+\[\d+\].*tracing_mark_write: bngu_tid local_tid=(\d+)", line)
        if match:
            kernel, local = map(int, match.groups())
            if local in mapping and mapping[local] != kernel:
                raise ValueError("local TID reused across namespaces; use separate capture runs")
            mapping[local] = kernel
    return mapping


class Timeline:
    def __init__(self, events, tids):
        self.segments = {tid: [] for tid in tids}
        active = {}
        def transition(tid, stamp, state):
            if tid not in self.segments:
                return
            previous = active.get(tid)
            if previous and previous[0] < stamp:
                self.segments[tid].append((previous[0], stamp, previous[1]))
            active[tid] = (stamp, state)
        for stamp, kind, pid, nxt, state in events:
            if kind == "switch":
                transition(pid, stamp, "runnable" if state.startswith("R") else "blocked")
                transition(nxt, stamp, "scheduled")
            elif pid in self.segments and (pid not in active or active[pid][1] == "blocked"):
                transition(pid, stamp, "runnable")
        if events:
            for tid in list(active):
                transition(tid, events[-1][0], "unknown")
        self.starts = {tid: [part[0] for part in parts] for tid, parts in self.segments.items()}

    def interval(self, tid, begin, end):
        result = {"scheduled_ns": 0, "runnable_ns": 0, "blocked_ns": 0, "unknown_ns": 0}
        if end <= begin:
            result["unknown_ns"] = max(0, end - begin)
            return result
        parts = self.segments.get(tid, [])
        start = max(0, bisect_right(self.starts.get(tid, []), begin) - 1)
        for index in range(start, len(parts)):
            left, right, state = parts[index]
            if left >= end:
                break
            overlap = max(0, min(right, end) - max(left, begin))
            result[state + "_ns"] += overlap
        result["unknown_ns"] += max(0, end - begin - sum(result.values()))
        return result


def analyze(directory, trace, stats_path):
    intervals = []
    for path in directory.glob("*-bridge.csv"):
        for row in read_csv(path):
            if "tid" in row:
                intervals.append(dict(run=path.stem, stage="vcan_write", tid=row["tid"], token=row["token"],
                                      begin_ns=row["write_begin_ns"], end_ns=row["write_end_ns"],
                                      thread_cpu_ns=row.get("write_cpu_ns")))
    for path in directory.glob("*-sent.csv"):
        for row in read_csv(path):
            if "tid" in row:
                intervals.append(dict(run=path.stem, stage="submit", tid=row["tid"], token=row["token"],
                                      begin_ns=row["token"], end_ns=row["submit_end_ns"],
                                      thread_cpu_ns=row.get("write_cpu_ns")))
    for path in directory.glob("*-clients.csv"):
        for row in read_csv(path):
            if "tid" in row:
                intervals.append(dict(run=path.stem, stage="client_receive_" + str(row["client"]),
                                      tid=row["tid"], token=row["token"], begin_ns=row["kernel_ns"],
                                      end_ns=row["receive_ns"]))
    with trace.open() as stream:
        mapping = parse_tid_map(stream)
    missing_tids = sorted({row["tid"] for row in intervals} - mapping.keys())
    for row in intervals:
        row["local_tid"] = row["tid"]
        row["tid"] = mapping.get(row["tid"], -1)
    with trace.open() as stream:
        events = parse_events(stream)
    timeline = Timeline(events, {row["tid"] for row in intervals})
    groups = {}
    for row in intervals:
        row["wall_ns"] = row["end_ns"] - row["begin_ns"]
        row.update(timeline.interval(row["tid"], row["begin_ns"], row["end_ns"]))
        row["interval_coverage_complete"] = row["wall_ns"] > 0 and row["unknown_ns"] <= 2000
        groups.setdefault(row["run"] + ":" + row["stage"], []).append(row)
    trace_stats = json.loads(stats_path.read_text())
    loss = {}
    for cpu, text in trace_stats.items():
        loss[cpu] = {key: int(value) for key, value in
                     re.findall(r"^(overrun|commit overrun|dropped events):\s*(\d+)", text, re.MULTILINE)}
    valid = bool(intervals) and not missing_tids and bool(events) and bool(loss) and all(len(v) == 3 for v in loss.values()) and not any(
        any(v.values()) for v in loss.values())
    if not valid:
        for rows in groups.values():
            for row in rows:
                for key in ("scheduled_ns", "runnable_ns", "blocked_ns", "unknown_ns"):
                    row[key] = None
                row["interval_coverage_complete"] = False
    return {"scheduler_events": len(events), "trace_loss": loss, "trace_integrity_valid": valid,
            "attribution_valid": valid,
            "tid_map": mapping, "unmapped_local_tids": missing_tids,
            "warning": "scheduled is guest-Linux scheduled time, not proof of CPU execution; host descheduling, IRQs and trace overhead remain. Kernel-to-receive clock conversion can have error.",
            "groups": {name: {"samples": len(rows), "over_1ms": sum(r["wall_ns"] > 1000000 for r in rows),
                              "coverage_incomplete": sum(not r["interval_coverage_complete"] for r in rows),
                              "worst": sorted(rows, key=lambda r: r["wall_ns"], reverse=True)[:10]}
                       for name, rows in groups.items()}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--results", type=Path, required=True)
    parser.add_argument("--trace", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = analyze(args.results, args.trace / "sched.txt", args.trace / "trace_stats.json")
    args.output.write_text(json.dumps(report, indent=2) + "\n")
    if not report["attribution_valid"]:
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
