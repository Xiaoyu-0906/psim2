"""Exercise the native throughput checker and its refusal to average mismatched runs."""
from pathlib import Path
import json
import runpy
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "tools/threadbench.py"
SCENE = ROOT / "examples/grid3x3/scene.psim2"


class ThreadMeasurements(unittest.TestCase):
    def test_thread_and_output_checks(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp) / "report.json"
            args = [sys.executable, TOOL, SCENE, "--end", "65", "--workers", "2,1", "--seeds", "1,2",
                    "--mode", "reference", "--force-workers", "--fcd", "--json", output]
            subprocess.run(args, timeout=60, check=True, cwd=tmp, capture_output=True)
            report = json.loads(output.read_text())
            self.assertEqual([(r["seed"], r["workers"]) for r in report["runs"]], [(1, 2), (1, 1), (2, 1), (2, 2)])
            for r in report["runs"]:
                self.assertIn("fcd.csv", r["sha256"])
                self.assertGreater(int(r["counters"]["vehSteps"]), 0)
            single = report["totals"]["current"][1]
            self.assertEqual((single["efficiency"], single["speedup"], single["runs"]), (1, 1, 2))
            for extra in ([], ["--workers", "2,4"], ["--repeat", "0"], ["--seeds", "1,1"]):
                p = subprocess.run(args + extra, timeout=10, cwd=tmp, capture_output=True)
                self.assertEqual(p.returncode, 2)
            self.assertEqual(json.loads(output.read_text()), report)

    def test_conflicting_work_or_results(self):
        compare = runpy.run_path(str(TOOL))["compare"]
        row = dict(seed=9, workers=4, counters={"vehSteps": "42"}, sha256={"tripinfo.csv": "abc"})
        with self.assertRaisesRegex(ValueError, "vehSteps"):
            compare(row, dict(row, counters={"vehSteps": "41"}))
        with self.assertRaisesRegex(ValueError, "tripinfo.csv"):
            compare(row, dict(row, sha256={}))
        with self.assertRaisesRegex(ValueError, "collisions.csv"):
            compare(row, dict(row, sha256={"tripinfo.csv": "abc", "collisions.csv": "abc"}))


if __name__ == "__main__":
    unittest.main()
