"""Reference checks for controls on a two-lane signalized grid."""
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import LAUNCHER, SUMO


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestJunction(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.net = self.folder / "grid.xml"
        subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "4",
                        "--grid.length", "250", "--default.lanenumber", "2", "--tls.guess",
                        "--no-turnarounds", "-o", self.net], timeout=30, check=True, capture_output=True)

    def observe(self, demand, check):
        import traci
        routes = self.folder / "routes.xml"
        routes.write_text('<routes><vType id="fixed" sigma="0" speedFactor="1" speedDev="0"/>'
                          + demand + '</routes>')

        def run(binary, threads):
            args = [str(binary), "-n", str(self.net), "-r", str(routes), "--no-step-log"]
            if threads:
                args.extend(["--threads", str(threads)])
            traci.start(args, numRetries=5)
            try:
                return check(traci)
            finally:
                traci.close()

        expected = run(SUMO, None)
        for threads in (1, 4):
            self.assertEqual(expected, run(LAUNCHER, threads))
        return expected

    def test_minor_link_priority(self):
        # Enter the two-part left turn just before the visibility threshold.
        # Clearing bit 3 changes only the minor-link priority check.
        def turn(client):
            v = client.vehicle
            trace = []
            for name, mode in (("override", 23), ("default", 31)):
                while name not in v.getIDList() and client.simulation.getTime() < 20:
                    client.simulationStep()
                v.setSpeedMode(name, mode)
                for _ in range(2):
                    client.simulationStep()
                    trace.append((v.getLaneID(name), round(v.getLanePosition(name), 6), round(v.getSpeed(name), 6)))
            return trace
        demand = ''.join(f'<vehicle id="{name}" type="fixed" depart="{time}" departLane="1" '
                         'departPos="226.608" departSpeed="0"><route edges="C0C1 C1B1"/></vehicle>'
                         for name, time in (("override", 0), ("default", 12)))
        turns = self.observe(demand, turn)
        self.assertNotEqual(turns[1][0], turns[3][0])

    def test_routing_weight_activation(self):
        # A slow vehicle makes the western branch more expensive only when
        # routing weights have actually been initialized by an aggregate query.
        def routes(client):
            client.simulationStep(8)
            v = client.vehicle
            choices = []
            for mode in (0, 4, 8, 1, 4):
                v.setRoutingMode("ego", mode)
                self.assertEqual(v.getRoutingMode("ego"), mode)
                v.rerouteTraveltime("ego", currentTravelTimes=False)
                choices.append(v.getRoute("ego"))
            return choices
        choices = self.observe(
            '<vType id="slow" sigma="0" speedDev="0" maxSpeed="9"/>'
            '<vehicle id="ego" type="fixed" depart="2" departLane="best" departSpeed="max">'
            '<route edges="D3C3 C3B3 B3B2 B2A2 A2A1 A1A0 A0B0"/></vehicle>'
            '<vehicle id="slow" type="slow" depart="4" departSpeed="max"><route edges="C3B3 B3B2"/></vehicle>',
            routes)
        self.assertEqual(choices[0], choices[1])
        self.assertNotEqual(choices[1], choices[3])
        self.assertEqual(choices[3], choices[4])


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestActionSteps(unittest.TestCase):
    def test_change_between_actions(self):
        import traci
        from test_traci_vehicle import road

        def run(binary, threads):
            output = folder / "changes.xml"
            args = [str(binary), "-n", str(folder / "net.xml"), "-r", str(folder / "input.xml"),
                    "--no-step-log", "--step-length", "0.1", "--default.action-step-length", "1",
                    "--lanechange-output", str(output)]
            if threads:
                args.extend(["--threads", str(threads)])
            traci.start(args, numRetries=5)
            lanes = []
            try:
                v = traci.vehicle
                traci.simulationStep()
                v.setLaneChangeMode("car", 256)
                for tick in range(15):
                    if tick == 0:
                        v.changeLane("car", 1, 0)
                    if tick == 5:
                        v.changeLane("car", 0, 0)
                    traci.simulationStep()
                    lanes.append(v.getLaneIndex("car"))
            finally:
                traci.close()
            return lanes, [change.attrib for change in ET.parse(output).iter("change")]

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            road(folder)
            ref = run(SUMO, None)
            self.assertEqual(ref[0], [1] * 5 + [0] * 10)
            self.assertEqual(len(ref[1]), 2)
            for threads in (1, 4):
                self.assertEqual(ref, run(LAUNCHER, threads))
