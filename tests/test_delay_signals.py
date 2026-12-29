"""Compare the actual phase log and vehicle trajectories, including a live road change."""
import json
import os
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from test_measurements import LAUNCHER, ROOT, SUMO, rows, same_state
from test_net_updates import add_side_road


@unittest.skipUnless(SUMO, "requires SUMO 1.28")
class DelayControl(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        (self.d / "demand.xml").write_text(
            '<routes><vType id="car" sigma="0" speedFactor="1" speedDev="0"/>'
            '<route id="east" edges="A1B1 B1C1"/><route id="north" edges="B0B1 B1B2"/>'
            '<flow id="side" type="car" route="east" begin="0" period="3" end="70"/>'
            '<flow id="main" type="car" route="north" begin="1" period="2" end="45"/></routes>')
        (self.d / "save.add.xml").write_text(
            '<additional><timedEvent type="SaveTLSProgram" source="B1" dest="phases.xml"/></additional>')
        self.network()

    def network(self, **parameters):
        xml = ET.parse(ROOT / "examples/signal/road.net.xml")
        program = xml.find("tlLogic")
        program.set("type", "delay_based")
        for p in program.findall("phase"):
            if p.get("duration") == "42":
                p.attrib.update(minDur="4", maxDur="19")
        for name, value in parameters.items():
            ET.SubElement(program, "param", key=name, value=str(value))
        xml.write(self.d / "net.xml")
        return (self.d / "net.xml").read_text()

    def simulate(self, executable, *options, fail=False):
        cmd = [executable, "-n", "net.xml", "-r", "demand.xml", "--end", 105, "--no-step-log",
               "--fcd-output", "frames.xml", "--tripinfo-output", "trips.xml", *options]
        p = subprocess.run(list(map(str, cmd)), cwd=self.d, env=self.env, capture_output=True, text=True, timeout=60)
        if fail:
            self.assertNotEqual(p.returncode, 0)
            return p.stderr
        self.assertEqual(p.returncode, 0, p.stderr[-1000:])
        return rows(self.d / "frames.xml")

    def test_timing(self):
        traces = []
        for params, step, distance in [({}, 1, 100), ({"extendMaxDur": "true"}, 0.5, 55),
                                       ({"minTimeloss": 0.4, "vTypes": "car"}, 1, 35)]:
            with self.subTest(params=params, step=step, distance=distance):
                self.network(**params)
                args = ("--step-length", step, "--tls.delay_based.detector-range", distance, "-a", "save.add.xml")
                expected = self.simulate(SUMO, *args)
                phases = [v for k, v in rows(self.d / "phases.xml") if k == "phase"]
                self.assertGreater(len(phases), 5)
                self.assertGreater(len(expected), 500)
                traces.append(phases)
                actual = self.simulate(LAUNCHER, *args, "--psim2.sumo-order")
                self.assertEqual([v for k, v in rows(self.d / "phases.xml") if k == "phase"], phases)
                self.assertEqual(len(actual), len(expected))
                for a, b in zip(expected, actual):
                    if not same_state(a, b):
                        self.assertEqual(a, b)
        self.assertNotEqual(traces[0], traces[-1])

    def test_replacement_and_rewind(self):
        baseline = self.simulate(LAUNCHER)
        (self.d / "extra.xml").write_text(add_side_road(self.network()))
        (self.d / "plan").write_text("9 0 dryRun extra.xml\n9 0 publish extra.xml\n24 1 publish net.xml\n")
        args = ("--psim2.net-updates", "plan")
        actual = self.simulate(LAUNCHER, *args, "--save-state.times", 14, "--save-state.files", "state.xml")
        self.assertIn("revision=6", (self.d / "state.xml").read_text())
        receipts = list(map(json.loads, (self.d / "plan.jsonl").read_text().splitlines()))
        self.assertEqual([x["status"] for x in receipts], ["preview", "published", "published"], receipts)
        self.assertEqual(actual, baseline)
        trips = rows(self.d / "trips.xml")
        tail = self.simulate(LAUNCHER, *args, "--threads", 4, "--load-state", "state.xml")
        start = next(i for i, (k, v) in enumerate(actual) if k == "timestep" and float(v["time"]) == 14)
        self.assertEqual(tail, actual[start:])
        self.assertEqual(rows(self.d / "trips.xml"), trips)
        self.assertEqual(json.loads((self.d / "plan.jsonl").read_text()), receipts[-1])
        self.assertIn("detector-range", self.simulate(LAUNCHER, *args, "--load-state", "state.xml",
                                                     "--tls.delay_based.detector-range", 30, fail=True))

    def test_reject_invalid_input(self):
        self.assertIn("range", self.simulate(LAUNCHER, "--tls.delay_based.detector-range", 0, fail=True))
        self.network(A1B1_0="missing")
        self.assertIn("detector", self.simulate(LAUNCHER, fail=True))


if __name__ == "__main__":
    unittest.main()
