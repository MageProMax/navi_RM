import unittest
import json
from pathlib import Path
import tempfile
from analyze_sched import analyze, parse_events, parse_tid_map, Timeline


class SchedulerAnalysisTest(unittest.TestCase):
    def test_trace_loss_or_missing_mapping_invalidates_attribution(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "run-sent.csv").write_text(
                "token,planned_ns,submit_end_ns,result,write_cpu_ns,tid\n1001000000,1001000000,1002000000,0,100,42\n")
            marker = "x-12 [000] .... 1.000000: tracing_mark_write: bngu_tid local_tid=42\n"
            events = ("x-0 [000] .... 1.000000: sched_switch: prev_pid=0 prev_state=R ==> next_pid=12\n"
                      "x-12 [000] .... 1.003000: sched_switch: prev_pid=12 prev_state=R ==> next_pid=0\n")
            trace, stats = root / "trace.txt", root / "stats.json"
            trace.write_text(marker + events)
            stats.write_text(json.dumps({"cpu0": "overrun: 0\ncommit overrun: 0\ndropped events: 0\n"}))
            report = analyze(root, trace, stats)
            self.assertTrue(report["trace_integrity_valid"])
            self.assertEqual(report["groups"]["run-sent:submit"]["worst"][0]["scheduled_ns"], 1000000)
            stats.write_text(json.dumps({"cpu0": "overrun: 1\ncommit overrun: 0\ndropped events: 0\n"}))
            report = analyze(root, trace, stats)
            self.assertFalse(report["attribution_valid"])
            self.assertIsNone(report["groups"]["run-sent:submit"]["worst"][0]["scheduled_ns"])
            trace.write_text(events)
            report = analyze(root, trace, stats)
            self.assertEqual(report["unmapped_local_tids"], [42])

    def test_namespace_tid_mapping(self):
        self.assertEqual(parse_tid_map([
            "x-12345 [001] .... 1.000000: tracing_mark_write: bngu_tid local_tid=42"]), {42: 12345})
        with self.assertRaises(ValueError):
            parse_tid_map(["x-12 [001] .... tracing_mark_write: bngu_tid local_tid=42",
                           "x-13 [001] .... tracing_mark_write: bngu_tid local_tid=42"])

    def test_runnable_blocked_and_unknown(self):
        lines = [
            "x-1 [000] d..2. 1.000000: sched_switch: prev_pid=1 prev_state=R+ ==> next_pid=2",
            "x-2 [000] d..2. 1.003000: sched_switch: prev_pid=2 prev_state=S ==> next_pid=1",
            "x-1 [000] d..2. 1.004000: sched_switch: prev_pid=1 prev_state=S ==> next_pid=2",
            "x-2 [000] d..2. 1.006000: sched_wakeup: comm=x pid=1 prio=120 target_cpu=000",
            "x-2 [000] d..2. 1.007000: sched_switch: prev_pid=2 prev_state=R ==> next_pid=1",
            "x-1 [000] d..2. 1.009000: sched_switch: prev_pid=1 prev_state=S ==> next_pid=2",
        ]
        timeline = Timeline(parse_events(lines), {1})
        self.assertEqual(timeline.interval(1, 1000000000, 1009000000),
                         dict(scheduled_ns=3000000, runnable_ns=4000000, blocked_ns=2000000, unknown_ns=0))
        self.assertEqual(timeline.interval(1, 999000000, 1000000000)["unknown_ns"], 1000000)
        self.assertEqual(timeline.interval(77, 1, 100)["unknown_ns"], 99)


if __name__ == "__main__":
    unittest.main()
