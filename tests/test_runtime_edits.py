"""Native edit parser and between-step semantics, without a SUMO installation."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
GRID = ROOT / "examples/grid3x3/scene.psim2"
ENGINE = Path(os.environ.get("PSIM2_BIN", ROOT / "psim2/psim2")).resolve()


class RuntimeEdits(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)

    def simulate(self, text, *args):
        (self.path / "edits").write_text(text)
        return subprocess.run([ENGINE, GRID, "--edits", "edits", "--fcd", "--out", "./", "--end", "80", *args],
                              cwd=self.path, text=True, capture_output=True, timeout=30)

    def test_bad_edit_aborts_before_output(self):
        for line in ("0 LANE_SPEED A1B1_0 -1", "0 LANE_SPEED A1B1_0 nan",
                     "0 LANE_SPEED A1B1_0 +inf", "0 LANE_SPEED A1B1_0 4km/h",
                     "1e30 LANE_SPEED A1B1_0 5", "0 LANE_SPEED missing 5",
                     "0 LANE_SPEED A1B1_0 4 extra", "0 LANE_PERMISSIONS A1B1_0",
                     "0 LANE_PERMISSIONS A1B1_0 bus,", "0 LANE_PERMISSIONS A1B1_0 carrot"):
            with self.subTest(line=line):
                result = self.simulate("0 LANE_SPEED A1B1_0 4\n" + line + "\n")
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("edits:2:", result.stderr)
                self.assertFalse((self.path / "fcd.csv").exists())

    def test_restart_keeps_same_time_repeated_writes(self):
        def rows(edits, *options):
            p = self.simulate(edits, *options)
            self.assertEqual(p.returncode, 0, p.stderr)
            return (self.path / "fcd.csv").read_bytes().splitlines()[1:]
        batch = "".join(f"20 LANE_SPEED A1B1_0 {v}\n" for v in (2, 8, 2))
        rows("", "--save-state.times", "10", "--save-state.files", "before.xml")
        base = rows(batch)
        cut = rows(batch, "--load-state", "before.xml", "--save-state.times", "15", "--save-state.files", "next.xml")
        self.assertEqual(cut, [r for r in base if float(r.split(b",")[0]) >= 10])
        self.assertNotEqual(cut, rows("20 LANE_SPEED A1B1_0 8\n", "--load-state", "before.xml"))
        self.assertEqual(rows(batch, "--load-state", "next.xml"), [r for r in base if float(r.split(b",")[0]) >= 15])
        # A branch can deliberately restore a value that appeared earlier at that time.
        rows("20 LANE_SPEED A1B1_0 2\n20 LANE_SPEED A1B1_0 8\n",
             "--save-state.times", "10", "--save-state.files", "two.xml")
        self.assertEqual(rows("20 LANE_SPEED A1B1_0 2\n", "--load-state", "two.xml"), cut)

    def test_forced_parallel_batches_match_native_edits(self):
        # Even this small grid uses worker regions. A stale request, a
        # preview and a bad second lane must have no observable effect.
        plan = self.path / "plan"
        plan.write_text("5 0 dryLimits A1B1_0 3 B1C1_0 5\n"
                        "5 0 limits A1B1_0 3 B1C1_0 5\n"
                        "21 1 limits A1B1_0 12\n"
                        "25 2 limits A1B1_0 2 unknown 9\n"
                        "50 3 limits A1B1_0 13.89 B1C1_0 13.89\n")
        permissions = "20 LANE_PERMISSIONS A1B1_0 bus\n40 LANE_PERMISSIONS A1B1_0 all\n"
        commands = ("5 LANE_SPEED A1B1_0 3\n5 LANE_SPEED B1C1_0 5\n" + permissions +
                    "50 LANE_SPEED A1B1_0 13.89\n50 LANE_SPEED B1C1_0 13.89\n")
        for flags in ([], ["--collision.action", "none"], ["--collision.check-junctions"]):
            def sample(edits, *extra):
                p = self.simulate(edits, "--parallel-min-vehicles", "0", "--ignore-route-errors", *flags, *extra)
                self.assertEqual(p.returncode, 0, p.stderr)
                return [(self.path / (f + ".csv")).read_bytes()
                        for f in ("fcd", "tripinfo", "lanechange", "collisions", "summary")]
            with self.subTest(flags=flags):
                expected = sample(commands, "--threads", "1")
                self.assertEqual(sample(permissions, "--threads", "4", "--psim2.net-updates", "plan"), expected)
                rows = [json.loads(line) for line in (self.path / "plan.jsonl").read_text().splitlines()]
                self.assertEqual([(r["status"], r["revision"]) for r in rows],
                                 [("preview", 0), ("published", 1), ("rejected", 2),
                                  ("rejected", 2), ("published", 4)])
                self.assertIn("stale", rows[2]["reason"])
                self.assertIn("unknown", rows[3]["reason"])

    def test_equal_times_keep_order_and_zero_is_valid(self):
        def frames(edits):
            result = self.simulate(edits)
            self.assertEqual(result.returncode, 0, result.stderr)
            return (self.path / "fcd.csv").read_bytes()
        prefix = "# Hold and then reopen\n2 LANE_SPEED A1B1_0 0 # closure\n"
        final = "10 LANE_SPEED A1B1_0 5\n"
        self.assertEqual(frames(prefix + "10 LANE_SPEED A1B1_0 2\n" + final),
                         frames(final + prefix))
        self.assertNotEqual(frames(final + prefix), frames(""))


if __name__ == "__main__":
    unittest.main()
