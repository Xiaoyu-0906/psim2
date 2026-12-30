"""Signal-only E2 intervals, arrival delay, detector history and lane renumbering."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import LAUNCHER, ROOT, SUMO, rows, same_state
from test_net_updates import add_side_road

AREA = '<laneAreaDetector id="watch" lane="A1B1_0" endPos="-0.1" length="46" vTypes="bus" file="NUL"/>'
POINT = '<inductionLoop id="watch" lane="A1B1_0" pos="45" vTypes="bus" file="NUL"/>'


@unittest.skipUnless(SUMO, "requires SUMO 1.28")
class SignalAreas(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        (self.d / "cars.xml").write_text(
            '<routes><vType id="bus" sigma="0" speedFactor="1" speedDev="0"/>'
            '<vType id="car" sigma="0" speedFactor="1" speedDev="0"/>'
            '<route id="east" edges="A1B1 B1C1"/><route id="north" edges="B0B1 B1B2"/>'
            '<vehicle id="priority" type="bus" route="east" depart="0" departSpeed="max">'
            '<stop lane="B1C1_0" endPos="50" arrival="1" duration="2"/></vehicle>'
            '<flow id="main" type="car" route="north" begin="1" period="3" end="40"/>'
            '<flow id="other" type="car" route="east" begin="4" period="4" end="36"/></routes>')

    def network(self, sensor, expr=None):
        xml = ET.parse(ROOT / "examples/signal/road.net.xml")
        program = xml.find("tlLogic")
        program.set("type", "actuated" if expr else "delay_based")
        phases = program.findall("phase")
        for phase in phases[::2]:
            phase.attrib.update(minDur="3", maxDur="22")
        if expr:
            phases[1].set("earlyTarget", "requested")
            ET.SubElement(program, "condition", id="requested", value=expr)
        else:
            ET.SubElement(program, "param", key="A1B1_0", value="watch")
        root = ET.tostring(xml.getroot(), encoding="unicode")
        (self.d / "net.xml").write_text(root)
        (self.d / "extra.xml").write_text(add_side_road(root))
        (self.d / "devices.xml").write_text('<additional>' + sensor +
            '<timedEvent type="SaveTLSProgram" source="B1" dest="phases.xml"/></additional>')

    def simulate(self, exe, *extra, error=None):
        command = [exe, "-n", "net.xml", "-r", "cars.xml", "-a", "devices.xml", "--end", "90",
                   "--fcd-output", "positions.xml", "--no-step-log", "--no-warnings", *extra]
        res = subprocess.run(command, env=self.env, cwd=self.d, capture_output=True, text=True, timeout=60)
        if error:
            self.assertNotEqual(res.returncode, 0)
            self.assertIn(error, res.stderr)
            return
        self.assertEqual(res.returncode, 0, res.stderr[-700:])
        program = [v for k, v in rows(self.d / "phases.xml") if k == "phase"]
        return program, rows(self.d / "positions.xml")

    def test_switches_and_trajectories(self):
        first = []
        for sensor, expr in ((AREA, None), (AREA, "a:watch > 0"), (AREA, "w:watch >= 3"),
                             (AREA, "d:watch > 0"), (POINT, "d:watch > 0")):
            with self.subTest(sensor=sensor, condition=expr):
                self.network(sensor, expr)
                phases, positions = self.simulate(SUMO)
                self.assertGreater(len(phases), 4)
                first.append(phases[0]["duration"])
                actual, cells = self.simulate(LAUNCHER, "--psim2.sumo-order")
                self.assertEqual(actual, phases)
                self.assertEqual(len(cells), len(positions))
                for ref, value in zip(positions, cells):
                    if not same_state(ref, value):
                        self.assertEqual(ref, value)
        self.assertGreater(len(set(first)), 1)

    def test_checkpoint_with_observation_and_replacement(self):
        for detector, expr in ((AREA, None), (AREA, "w:watch >= 3"), (POINT, "d:watch > 0")):
            with self.subTest(sensor=detector, condition=expr):
                self.network(detector, expr)
                clock = ("--collision.stoptime", "4") if expr is None else ()
                control = self.simulate(LAUNCHER, *clock)
                (self.d / "plan").write_text("3 0 dryRun extra.xml\n3 0 publish extra.xml\n18 1 publish net.xml\n")
                opts = ("--psim2.net-updates", "plan", *clock)
                changed = self.simulate(LAUNCHER, *opts, "--save-state.times", "4", "--save-state.files", "saved.xml")
                self.assertEqual(changed, control)
                receipts = list(map(json.loads, (self.d / "plan.jsonl").read_text().splitlines()))
                self.assertEqual([x["status"] for x in receipts], ["preview", "published", "published"], receipts)
                self.assertIn("revision=8", (self.d / "saved.xml").read_text())
                phases, tail = self.simulate(LAUNCHER, *opts, "--threads", "4", "--load-state", "saved.xml")
                self.assertEqual(phases, control[0])
                start = next(i for i, (k, v) in enumerate(control[1]) if k == "timestep" and float(v["time"]) == 4)
                self.assertEqual(tail, control[1][start:])
                self.assertEqual(json.loads((self.d / "plan.jsonl").read_text()), receipts[-1])

    def test_same_topology_cannot_relocate_a_detector(self):
        self.network(AREA)
        subprocess.run([sys.executable, ROOT / "tools/psim2scen.py", "net.xml", "cars.xml", "scene.psim2",
                        "--additional", "devices.xml", "--full-net"], cwd=self.d, check=True, timeout=30)
        records = (self.d / "scene.psim2").read_text().splitlines()
        network_tags = {"NETVERSION", "EDGE", "LANE", "JUNC", "REQ", "TLS", "PHASE", "TLPARAM",
                        "CONN", "TLAREA", "ETYPE", "ROUNDABOUT", "LIMIT", "LANEZ"}
        graph = [line for line in records if line and line.split()[0] in network_tags]
        index = next(i for i, line in enumerate(graph) if line.startswith("TLAREA watch "))
        original = graph[index].split()
        self.assertEqual(original[2], "A1B1_0")
        original[3] = str(float(original[3]) + 0.5)
        graph[index] = " ".join(original)
        (self.d / "other.network").write_text("\n".join(graph) + "\n")
        (self.d / "plan").write_text("1 0 dryRun other.network\n1 0 publish other.network\n")
        subprocess.run([ROOT / "psim2/psim2", "scene.psim2", "--end", "5", "--psim2.net-updates", "plan",
                        "--out", "./"], cwd=self.d, check=True, timeout=30)
        receipts = [json.loads(r) for r in (self.d / "plan.jsonl").read_text().splitlines()]
        self.assertEqual([(r["status"], r["revision"]) for r in receipts], [("rejected", 0)] * 2)
        self.assertTrue(all("watch" in r["reason"] for r in receipts), receipts)

    def test_invalid_areas_and_unimplemented_reports(self):
        for detector, expr, message in [
                (AREA.replace('length="46"', 'length="1000"'), None, "invalid extent"),
                (AREA.replace('lane="', 'lanes="'), None, "single lane"),
                (AREA.replace('length="46"', 'length="inf" friendlyPos="true"'), None, "non-finite extent"),
                (AREA.replace('A1B1_0', 'B0B1_0'), None, "must be on lane"),
                (AREA.replace('file="NUL"', 'file="intervals.xml"'), None, "additional outputs"),
                (AREA, "z:watch > 2", "requires an induction loop")]:
            with self.subTest(detector=detector, expr=expr):
                self.network(detector, expr)
                self.simulate(LAUNCHER, error=message)


if __name__ == "__main__":
    unittest.main()
