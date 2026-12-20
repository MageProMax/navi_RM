import csv
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import threading

from run_latency import sample_cpu, stats, summarize


class LatencyReportTest(unittest.TestCase):
    def test_cpu_sampling_error_is_reported(self):
        errors = []
        with patch("builtins.open", side_effect=OSError("injected proc failure")):
            sample_cpu(threading.Event(), {}, [], errors)
        self.assertEqual(errors, ["OSError: injected proc failure"])

    def test_percentile_and_tail(self):
        result = stats(list(range(1, 1001)))
        self.assertEqual(result["p99_us"], .99)
        self.assertEqual(result["p99_9_us"], .999)
        self.assertEqual(result["max_us"], 1)
        self.assertEqual(stats([]), {"count": 0})
        self.assertEqual(stats([-1])["negative_samples"], 1)

    def test_missing_duplicate_corrupt_and_order_are_not_hidden(self):
        with tempfile.TemporaryDirectory() as directory:
            prefix = Path(directory) / "fixture"
            def write(suffix, columns, rows):
                with Path(str(prefix) + suffix).open("w", newline="") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(columns.split(","))
                    writer.writerows(rows)
            write("-sent.csv", "token,planned_ns,submit_end_ns,result",
                  [[100, 100, 101, 0], [200, 200, 201, 0], [300, 300, 301, -1]])
            write("-clients.csv", "client,token,id,len,kernel_ns,receive_ns,callback_begin_ns,callback_end_ns",
                  [[0, 200, 0x153, 8, 210, 220, 230, 240],
                   [0, 100, 0x153, 8, 210, 220, 230, 240],
                   [0, 100, 0x153, 8, 210, 220, 230, 240],
                   [0, 999, 0x153, 8, 210, 220, 230, 240]])
            report = summarize(prefix, Path(directory) / "absent.csv")
            self.assertEqual(report["local_submit_failed"], 1)
            first, second = report["clients"]
            self.assertEqual((first["missing"], first["duplicate"], first["invalid"], first["out_of_order"]),
                             (0, 1, 1, 2))
            self.assertEqual(second["missing"], 2)
            self.assertEqual(first["usb_to_callback"], {"count": 0})


if __name__ == "__main__":
    unittest.main()
