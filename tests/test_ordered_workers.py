"""Use independent workers while preserving the order-sensitive vehicle sweep."""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import ROOT, LAUNCH, add_side_road


class OrderedWorkers(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        self.binary = ROOT / "psim2/psim2"
        self.grid = ROOT / "examples/grid3x3/scene.psim2"

    def run_process(self, *cli, error=False):
        result = subprocess.run(list(map(str, cli)), cwd=self.d, env=self.env, text=True,
                                capture_output=True, timeout=55)
        if error:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("conflicting lane change schedules", result.stderr + result.stdout)
        else:
            self.assertEqual(result.returncode, 0, result.stderr[-800:])

    def test_same_bytes_and_real_workers(self):
        def run(option, threads, expected):
            self.run_process(self.binary, self.grid, "--threads", threads, option, "--end", 150,
                             "--parallel-min-vehicles", 0, "--fcd", "--fcd-events", "--summary-period", 2,
                             "--out", "./")
            self.assertIn(f"threads {expected}\n", (self.d / "summary.txt").read_text())
            result = {p.name: p.read_bytes() for p in self.d.iterdir() if p.suffix in (".csv", ".jsonl")}
            self.assertGreater(len(result["fcd.csv"]), 1500)
            return result
        reference = run("--sumo-order", 4, 1)
        for n in (1, 2, 4, 6):
            self.assertEqual(run("--ordered-parallel", n, n), reference)

    def test_reindex_and_load(self):
        example = ROOT / "examples/signal"
        net = (example / "road.net.xml").read_text()
        (self.d / "net.xml").write_text(net)
        (self.d / "extra.xml").write_text(add_side_road(net))
        (self.d / "plan").write_text("3 0 publish extra.xml\n21 1 publish net.xml\n")
        def launch(option, *args):
            self.run_process(LAUNCH, "-n", "net.xml", "-r", example / "demand.rou.xml", "--end", 80,
                             "--psim2.net-updates", "plan", "--threads", 4, "--fcd-output", "out.xml",
                             "--tripinfo-output", "trips.xml", "--no-step-log", option, *args)
            frames = [(float(t.get("time")), ET.tostring(t)) for t in ET.parse(self.d / "out.xml").findall("timestep")]
            return frames, (self.d / "trips.xml").read_bytes()
        frames, trips = launch("--psim2.sumo-order", "--save-state.times", 10, "--save-state.files", "state.xml")
        self.assertEqual(launch("--psim2.ordered-parallel"), (frames, trips))
        tail, again = launch("--psim2.ordered-parallel", "--load-state", "state.xml")
        self.assertEqual(tail, [r for r in frames if r[0] >= 10])
        self.assertEqual(again, trips)

    def test_conflicting_schedules(self):
        for other in ("--sumo-order", "--lc-color", "--lc-single", "--lc-levels", "--lc-dyncolor"):
            self.run_process(self.binary, self.grid, "--ordered-parallel", other, error=True)
        for other in ("--psim2.sumo-order", "--psim2.lc-color"):
            for check in ([], ["--psim2.check-json"]):
                self.run_process(LAUNCH, "-c", ROOT / "examples/signal/scene.sumocfg",
                                 "--psim2.ordered-parallel", other, *check, error=True)


if __name__ == "__main__":
    unittest.main()
