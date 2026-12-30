"""Type distributions on deterministic demand. Compare assignments as well as movement."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_measurements import LAUNCHER, ROOT, SUMO, rows, same_state

TYPES = """<additional>
    <vType id="A" speedDev="0" sigma="0" length="4"/>
    <vType id="B" speedDev="0" sigma="0" length="5"/>
    <vType id="C" speedDev="0" sigma="0" length="6"/>
    <vTypeDistribution id="mix" vTypes="A B C" probabilities="0.17 0.54 0.29"/>
    <vTypeDistribution id="group" vTypes="mix B" probabilities="0.8 0.2"/>
    <route id="east" edges="A1B1 B1C1"/>
    <route id="north" edges="B0B1 B1B2"/>
</additional>"""


class DrawOrder(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        self.net = ROOT / "examples/signal/road.net.xml"
        self.types = self.d / "types.xml"
        self.types.write_text(TYPES)
        (self.d / "one.xml").write_text(
            '<routes><flow id="early" type="mix" route="east" begin="0" number="7" period="0.25"/>'
            '<flow id="a" type="mix" route="east" begin="18" number="18" period="4"/>'
            '<vehicle id="single" type="group" route="north" depart="25"/>'
            '<flow id="later" type="group" route="north" begin="63" number="8" period="4"/></routes>')
        (self.d / "two.xml").write_text(
            '<routes><flow id="b" type="group" route="north" begin="6" number="18" period="5"/>'
            '<vehicle id="last" type="mix" route="east" depart="77"/></routes>')

    def simulate(self, binary, *opts):
        subprocess.run(list(map(str, [binary, "-n", self.net, "-a", "types.xml", "-r", "one.xml,two.xml",
                                       "--no-step-log", "--no-warnings", "--end", 185, "--fcd-output", "out.xml",
                                       *opts])), cwd=self.d, env=self.env, capture_output=True, check=True, timeout=45)
        result = rows(self.d / "out.xml")
        types = {v["id"]: v["type"] for tag, v in result if tag == "vehicle"}
        self.assertGreater(len(types), 35)
        return types, result

    @unittest.skipUnless(SUMO, "requires SUMO 1.28")
    def test_ordered_types_with_multiple_sources_and_start_times(self):
        samples = []
        for seed, begin, horizon, step in [(1, 0, 200, 1), (73, 0, 0, 0.5), (131, 18, 17, 1)]:
            opts = ("--begin", begin, "--seed", seed, "--route-steps", horizon, "--step-length", step)
            expected, reference = self.simulate(SUMO, *opts)
            seen, actual = self.simulate(LAUNCHER, *opts, "--psim2.sumo-order")
            self.assertEqual(expected, seen)
            samples.append(seen)
            self.assertEqual(len(reference), len(actual))
            for a, b in zip(actual, reference):
                if not same_state(a, b):
                    self.assertEqual(a, b)
        self.assertNotEqual(samples[0], samples[1])

    def test_weights_and_parallel_replay(self):
        types, baseline = self.simulate(LAUNCHER, "--threads", 1)
        self.assertEqual(self.simulate(LAUNCHER, "--threads", 4), (types, baseline))
        self.types.write_text(TYPES.replace("probabilities=", "probs="))
        self.assertEqual(self.simulate(LAUNCHER, "--threads", 4), (types, baseline))
        self.types.write_text(TYPES.replace("0.17 0.54 0.29", "1 0 0").replace("0.8 0.2", "1 0"))
        self.assertEqual(set(self.simulate(LAUNCHER, "--threads", 4)[0].values()), {"A"})

    def test_invalid_weights_and_draw_slots(self):
        for bad in ("0 0 0", "-1 1 1", "NaN 0 1"):
            self.types.write_text(TYPES.replace("0.17 0.54 0.29", bad))
            r = subprocess.run([LAUNCHER, "-n", self.net, "-r", "one.xml", "-a", "types.xml", "-e", "50"],
                               cwd=self.d, env=self.env, capture_output=True, timeout=20, text=True)
            self.assertNotEqual(r.returncode, 0)
            self.assertIn("distribution 'mix'", r.stderr)
        original = (ROOT / "examples/grid3x3/scene.psim2").read_text()
        for bad in ("0 0", "-2", "999999999"):
            (self.d / "bad.psim2").write_text(f"TYPEORDER {bad}\n" + original)
            r = subprocess.run([ROOT / "psim2/psim2", "bad.psim2", "--sumo-order", "--end", "10"],
                               cwd=self.d, capture_output=True, timeout=20, text=True)
            self.assertNotEqual(r.returncode, 0)
            self.assertIn("TYPEORDER", r.stderr)

    def test_no_order_metadata_for_random_speed_factors(self):
        self.types.write_text(TYPES.replace('speedDev="0"', 'speedDev="0.2"'))
        subprocess.run([sys.executable, ROOT / "tools/psim2scen.py", self.net, "one.xml,two.xml", "out.psim2",
                        "--full-net", "--additional", "types.xml"], cwd=self.d, env=self.env,
                       timeout=20, capture_output=True, check=True)
        self.assertNotIn("TYPEORDER ", (self.d / "out.psim2").read_text())


if __name__ == "__main__":
    unittest.main()
