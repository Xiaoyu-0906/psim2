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
                self.assertIn("plan", r["pool"])
            # The small grid has no multi-lane edges. With the standard
            # threshold the owner is the only contributor to planning.
            self.assertNotIn("lc", report["totals"]["current"][0]["pool"])
            solo = Path(tmp) / "automatic.json"
            automatic = [str(solo) if v == output else v for v in args if v != "--force-workers"]
            subprocess.run(automatic, timeout=60, check=True, cwd=tmp, capture_output=True)
            planning = json.loads(solo.read_text())["totals"]["current"][0]["pool"]["plan"]
            self.assertEqual((planning["calls"], planning["occupiedFraction"], planning["serialFraction"]), (0, 0.5, 1))
            single = report["totals"]["current"][1]
            self.assertEqual((single["efficiency"], single["speedup"], single["runs"]), (1, 1, 2))
            for extra in ([], ["--workers", "2,4"], ["--repeat", "0"], ["--seeds", "1,1"]):
                p = subprocess.run(args + extra, timeout=10, cwd=tmp, capture_output=True)
                self.assertEqual(p.returncode, 2)
            self.assertEqual(json.loads(output.read_text()), report)

    def test_capacity_is_distinct_from_cpu_time_and_speedup(self):
        helpers = runpy.run_path(str(TOOL))
        parse, totals = helpers["region_times"], helpers["pool_totals"]
        self.assertIsNone(parse([], 4))
        old = "pool.plan calls=0 serial=1 wall=1.000 busy=4.000 wait=0.000"
        self.assertIsNone(parse([old], 4))
        first = parse(["pool.plan calls=0 serial=1 wall=1 busy=1 wait=3 serialWall=1"], 4)
        second = parse(["pool.plan calls=2 serial=0 wall=3 busy=9 wait=3 serialWall=0"], 4)
        phase = totals([{"pool": first}, {"pool": second}])["plan"]
        self.assertEqual(phase["occupiedFraction"], 10/16)
        self.assertEqual(phase["serialFraction"], 1/4)
        self.assertIsNone(totals([{"pool": first}, {"pool": None}]))
        with self.assertRaisesRegex(ValueError, "unbalanced worker time"):
            parse(["pool.lc calls=1 serial=1 wall=1 busy=1 wait=0 serialWall=1"], 4)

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
