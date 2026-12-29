"""FCD sampling has its own clock. Vehicle motion and other outputs keep every step."""
import csv
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SIGNAL = ROOT / "examples/signal/scene.sumocfg"


class FcdClock(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_native_sample_is_a_subset(self):
        def run(*args):
            subprocess.run([ROOT / "psim2/psim2", ROOT / "examples/grid3x3/scene.psim2",
                            "--out", "./", "--fcd", "--end", "100", *args],
                           cwd=self.root, timeout=30, check=True)
            with (self.root / "fcd.csv").open() as f:
                rows = list(csv.reader(f))
            return rows, (self.root / "tripinfo.csv").read_bytes()

        full, trips = run()
        filtered, other = run("--device.fcd.begin", "00:00:11", "--device.fcd.period", "4")
        expected = [r for r in full[1:] if float(r[0]) >= 11 and (float(r[0]) - 11) % 4 == 0]
        self.assertTrue(expected)
        self.assertEqual(filtered, [full[0], *expected])
        self.assertEqual(trips, other)
        self.assertEqual(run("--device.fcd.begin", "101")[0], [full[0]])

    @unittest.skipUnless(os.environ.get("SUMO_HOME"), "requires SUMO 1.28")
    def test_match_sumo_clock(self):
        def samples(binary, options):
            output = self.root / "fcd.xml"
            subprocess.run([binary, "-c", SIGNAL, "--end", "9", "--fcd-output", output,
                            "--no-step-log", *options], check=True, cwd=self.root, timeout=30)
            return [(s.get("time"), sorted(v.get("id") for v in s)) for s in ET.parse(output).iter("timestep")]
        for options in (["--device.fcd.period", "2"],
                        ["--begin", "1.5", "--step-length", ".5", "--device.fcd.period", "2"],
                        ["--device.fcd.begin", "-1", "--device.fcd.period", "2"],
                        ["--device.fcd.begin", "0", "--begin", "1", "--device.fcd.period", "2"],
                        ["--device.fcd.begin", "1.25", "--device.fcd.period", "0.75", "--step-length", "0.25"],
                        ["--device.fcd.begin", "00:00:02", "--device.fcd.period", "0"],
                        ["--device.fcd.begin", "1.5", "--device.fcd.period", "1"]):
            with self.subTest(args=options):
                reference = samples(Path(os.environ["SUMO_HOME"]) / "bin/sumo", options)
                self.assertEqual(samples(ROOT / "tools/psim2-sumo", options), reference)


if __name__ == "__main__":
    unittest.main()
