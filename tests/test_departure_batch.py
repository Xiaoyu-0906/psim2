"""A lookahead job cannot reserve a lane, skip a refusal, or report an error early."""
from pathlib import Path
import re
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
SCENE = ROOT / "examples/grid3x3/scene.psim2"


class DepartureBatch(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name)
        self.source = SCENE.read_text().split("VEH ", 1)[0]

    def demand(self, count, *, invalid=(), random_pos=False, independent=False):
        rows = ["ROUTE broken A1B1 C0C1\n"]
        for i in range(count):
            route = "broken" if i in invalid else f"!{i % 113 if independent else i % 3}"
            lane = "best" if i % 2 else "best_prob"
            pos = "random_free" if random_pos else "base"
            rows.append(f"VEH car{i} DEFAULT_VEHTYPE {route} 0 {lane} max {pos} max - current current\n")
        self.path.joinpath("demand").write_text(self.source + "".join(rows))

    def simulate(self, n, *opts, failure=False, parallel=True):
        args = [ROOT / "psim2/psim2", "demand", "--threads", str(n), "--seed", "42", "--end", "55",
                "--parallel-min-vehicles", "0", "--fcd", "--out", "./", *opts]
        p = subprocess.run(args, cwd=self.path, timeout=40, capture_output=True, text=True)
        if failure:
            self.assertEqual(p.returncode, 1, p.stderr[-600:])
            return p.stderr
        self.assertEqual(p.returncode, 0, p.stderr[-600:])
        summary = self.path.joinpath("summary.txt").read_text()
        self.assertEqual(bool(re.search(r"^pool.depart calls=[1-9]", summary, re.M)), n > 1 and parallel, summary)
        return {f.name: f.read_bytes() for f in self.path.glob("*.csv")}

    def test_lane_refusals_and_limit(self):
        for opts in ((), ("--max-num-vehicles", "35"), ("--eager-insert", "--max-depart-delay", "8")):
            with self.subTest(opts=opts):
                self.demand(96)
                expected = self.simulate(1, *opts)
                self.assertGreater(len(expected["fcd.csv"].splitlines()), 40)
                self.assertEqual(self.simulate(6, *opts), expected)

    def test_overflow_and_random_positions(self):
        self.demand(1117, random_pos=True, independent=True)
        expected = self.simulate(1, "--max-depart-delay", "7")
        self.assertEqual(self.simulate(4, "--max-depart-delay", "7"), expected)

    def test_first_bad_route_in_input_order(self):
        self.demand(96, invalid=(7, 8, 34, 35, 62))
        expected = self.simulate(1, failure=True)
        self.assertIn("Vehicle 'car7' has no valid route", expected)
        self.assertEqual(self.simulate(4, failure=True), expected)
        self.assertEqual(self.simulate(6, "--ignore-route-errors"), self.simulate(1, "--ignore-route-errors"))

    def test_step_boundary_changes_and_restart(self):
        self.demand(99, random_pos=True, independent=True)
        self.path.joinpath("plan").write_text("0 0 access A1B1_0 bus\n3 1 access A1B1_0 all\n")
        options = ("--psim2.net-updates", "plan", "--ignore-route-errors")
        expected = self.simulate(1, *options, "--save-state.times", "1", "--save-state.files", "queued.xml")
        state = self.path.joinpath("queued.xml").read_bytes()
        self.assertEqual(self.simulate(4, *options, "--save-state.times", "1", "--save-state.files", "queued.xml"),
                         expected)
        self.assertEqual(state, self.path.joinpath("queued.xml").read_bytes())
        tail = self.simulate(1, *options, "--load-state", "queued.xml")
        self.assertEqual(tail, self.simulate(6, *options, "--load-state", "queued.xml", parallel=False))
        self.assertTrue(expected["fcd.csv"].endswith(tail["fcd.csv"].split(b"\n", 1)[1]))


if __name__ == "__main__":
    unittest.main()
