"""Checks requiring local SUMO 1.28, the official client and the built psim2 engine."""
import copy
import gzip
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path
import socket
import struct
import subprocess
import sys
import time
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from tracicheck import HOME, session, traci, tc
import test_sumo_cases as scenes

EXAMPLE = ROOT / "examples/signal"
LAUNCHER = ROOT / "tools/psim2-sumo"


class ControlTest(unittest.TestCase):
    def trace(self, binary):
        records = []
        with session(binary, ["-c", EXAMPLE / "scene.sumocfg", "--end", "3", "--waiting-time-memory", "5",
                              "--no-warnings", "--no-step-log"]) as c:
            self.assertEqual(c.getVersion()[0], 22)
            if binary == LAUNCHER:
                self.assertTrue(c.getVersion()[1].startswith("psim2"))
            for domain, getter in [(c.lane,"getLength"), (c.vehicle,"getSpeed"), (c.edge,"getLastStepVehicleNumber"),
                                   (c.trafficlight,"getPhase")]:
                with self.assertRaises(traci.TraCIException) as err:
                    getattr(domain, getter)("missing")
                records.append(str(err.exception))
            light = c.trafficlight.getIDList()[0]
            state = "r" * len(c.trafficlight.getRedYellowGreenState(light))
            c.trafficlight.setRedYellowGreenState(light, state)
            self.assertEqual(c.trafficlight.getRedYellowGreenState(light), state)
            lane = "A1B1_0"
            c.lane.subscribe(lane, [tc.VAR_MAXSPEED], begin=4, end=8)
            c.lane.subscribe(lane, [tc.VAR_LENGTH], begin=5, end=9)
            for t in [1, 4, 5, 6]:
                c.simulationStep(t)
                records.append(c.lane.getSubscriptionResults(lane))
            c.lane.unsubscribe(lane)
            with self.assertRaisesRegex(traci.TraCIException, "Subscription has ended"):
                c.lane.subscribe(lane, [tc.VAR_LENGTH], begin=0, end=2)
            with self.assertRaises(traci.TraCIException) as err:
                c.lane.unsubscribe(lane)
            records.append(str(err.exception))
            for t in [13, 17, 25, 28]:
                c.simulationStep(t)
                records.append([c.vehicle.getAccumulatedWaitingTime("east.0"), c.vehicle.getWaitingTime("east.0")])
            self.assertEqual(records[-1][0], 5)
            self.assertGreater(records[-1][1], 5)
            if binary == LAUNCHER:
                with self.assertRaisesRegex(traci.TraCIException, "not implemented"):
                    c.vehicle.getCO2Emission("east.0")
            c.simulationStep(27)
            self.assertEqual(c.simulation.getTime(), 28)
            self.assertEqual(c.simulation.getDepartedNumber(), 0)
            c.trafficlight.setProgram(light, "0")
            c.simulationStep(130)
            self.assertEqual(c.simulation.getMinExpectedNumber(), 0)
            c.simulationStep()
            self.assertEqual(c.simulation.getTime(), 131)
            self.assertIn("east", c.route.getIDList())
            self.assertEqual(c.route.getEdges("east"), ("A1B1", "B1C1"))
            if binary == LAUNCHER:
                with self.assertRaisesRegex(traci.TraCIException, "not implemented"):
                    c.route.getParameter("east", "unsupported")
                self.assertEqual(c.simulation.getTime(), 131)
        return records

    def test_reference(self):
        self.assertEqual(self.trace(HOME / "bin/sumo"), self.trace(LAUNCHER))

    def test_lane_and_edge_permissions(self):
        def run(binary):
            trace = []
            with session(binary, ["-c", EXAMPLE / "scene.sumocfg", "--no-warnings", "--no-step-log"]) as c:
                edge = "A1B1"
                lanes = sorted(k for k in c.lane.getIDList() if k.startswith(edge + "_"))
                self.assertTrue(lanes)
                for domain, target in [(c.lane, lanes[0]), (c.edge, edge)]:
                    for setter, classes in [(domain.setAllowed, ["bus", "passenger"]),
                                            (domain.setAllowed, []), (domain.setDisallowed, ["passenger"]),
                                            (domain.setDisallowed, ["all"]), (domain.setAllowed, ["public_transport"]),
                                            (domain.setDisallowed, []), (domain.setAllowed, ["all"])]:
                        setter(target, classes)
                        trace.append([(c.lane.getAllowed(k), c.lane.getDisallowed(k)) for k in lanes])
                    domain.setMaxSpeed(target, 3.5)
                    trace.append([c.lane.getMaxSpeed(k) for k in lanes])
                if binary == LAUNCHER:
                    before = c.lane.getAllowed(lanes[0])
                    with self.assertRaisesRegex(traci.TraCIException, "unknown vehicle class"):
                        c.edge.setAllowed(edge, ["bus", "no-such-class"])
                    self.assertEqual(c.lane.getAllowed(lanes[0]), before)
                for _ in range(15):
                    c.simulationStep()
                    trace.append([(k, c.vehicle.getLaneID(k), round(c.vehicle.getSpeed(k), 6))
                                  for k in sorted(c.vehicle.getIDList())])
            return trace
        self.assertEqual(run(HOME / "bin/sumo"), run(LAUNCHER))

    def test_reference_edit_plan_restores_original_access(self):
        import editcheck
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            scenes.road(folder, '<lane index="1" allow="passenger custom2 emergency"/>', lanes=2)
            route = folder / "route.xml"
            # The most-used single-lane edge must be skipped, not guessed to have lane 1.
            route.write_text('<routes><route id="a" edges="beg up middle end"/>'
                             '<route id="b" edges="middle up end beg"/></routes>')
            self.assertEqual(editcheck.edit_lanes(folder / "net.xml", route), ("middle_0", "end_1"))
            with session(HOME / "bin/sumo", ["-n", folder / "net.xml", "--no-step-log"]) as c:
                actions = editcheck.edit_plan(c.lane, "beg_0", "middle_1")
                self.assertEqual(actions[2][-1], "20.0")
                self.assertEqual(actions[3][-1], "emergency,passenger,custom2")
                for _, kind, lane, value in actions:
                    editcheck.apply(c.lane, kind, lane, value)
                self.assertEqual(c.lane.getAllowed("middle_1"), ("emergency", "passenger", "custom2"))
                self.assertEqual(c.lane.getMaxSpeed("beg_0"), 20.0)

    def test_imported_programs(self):
        with tempfile.TemporaryDirectory() as tmp:
            tree = ET.parse(EXAMPLE / "road.net.xml")
            base = tree.find("tlLogic")
            second = copy.deepcopy(base)
            second.set("programID", "alternate")
            second.set("offset", "3")
            second.find("phase").set("name", "Green phase \u7eff")
            index = list(tree.getroot()).index(base)
            tree.getroot().insert(index + 1, second)
            net = Path(tmp)/"road.net.xml"
            tree.write(net, encoding="utf-8")
            results = []
            for binary in (HOME/"bin/sumo", LAUNCHER):
                with session(binary, ["-n", net, "--no-warnings", "--no-step-log"]) as c:
                    light = base.get("id")
                    names = [(p.programID, p.phases[0].name) for p in c.trafficlight.getAllProgramLogics(light)]
                    trace = [names, c.trafficlight.getProgram(light)]
                    for program in ("0", "alternate", "0"):
                        c.simulationStep(c.simulation.getTime() + 17)
                        c.trafficlight.setProgram(light, program)
                        trace.append([c.trafficlight.getPhase(light), c.trafficlight.getNextSwitch(light)])
                    results.append(trace)
            self.assertEqual(results[0], results[1])

    def test_client_takes_over_a_program(self):
        """phases, durations and states set by a client; the replaced program goes on in the background"""
        def drive(folder, binary, options):
            seen = []
            with session(binary, ["-n", folder / "net.xml", "-r", folder / "cars.xml", "-a", folder / "add.xml", "--no-step-log", "--no-warnings", *options]) as c:
                light = c.trafficlight
                links = len(light.getRedYellowGreenState("c"))
                calls = {17: (light.setPhase, 2), 25: (light.setPhaseDuration, 9), 52: (light.setPhaseDuration, 0), 60: (light.setPhase, 0),
                         75: (light.setRedYellowGreenState, "rG" * (links // 2)), 83: (light.setRedYellowGreenState, "Gr" * (links // 2)),
                         110: (light.setProgram, "rules"), 131: (light.setRedYellowGreenState, "r" * links), 139: (light.setProgram, "rules"),
                         171: (light.setPhase, 3), 172: (light.setPhaseDuration, 6), 200: (light.setRedYellowGreenState, "G" * links),
                         260: (light.setProgram, "rules")}
                for second in range(1, 330):
                    c.simulationStep()
                    if second in calls:
                        call, value = calls[second]
                        call("c", value)
                    seen.append([getter("c") for getter in (light.getProgram, light.getPhase, light.getNextSwitch, light.getSpentDuration, light.getPhaseName,
                                                            light.getPhaseDuration, light.getRedYellowGreenState)]
                                + [(v, round(c.vehicle.getLanePosition(v), 2), round(c.vehicle.getSpeed(v), 2)) for v in sorted(c.vehicle.getIDList())])
            return seen

        programs = {"actuated": scenes.program(""), "with detectors": scenes.LOOPS + scenes.program("", params='<param key="Wc_0" value="far"/><param key="max-gap" value="2.5"/>'),
                    "fixed times": scenes.program("").replace('type="actuated"', 'type="static"')}
        for name, additional in programs.items():
            with self.subTest(name), tempfile.TemporaryDirectory() as tmp:
                folder = Path(tmp)
                scenes.cross(folder, "--tls.set", "c")
                (folder / "cars.xml").write_text(scenes.TRAFFIC)
                (folder / "add.xml").write_text(f"<additional>{scenes.TestSumoCases.fill(folder, additional).replace('<phase duration="30"', '<phase name="main street" duration="30"')}</additional>")
                expected = drive(folder, HOME / "bin/sumo", [])
                self.assertEqual(drive(folder, LAUNCHER, ["--psim2.sumo-order"]), expected)

    def test_broken_client_keeps_outputs_readable(self):
        # sumo closes its XML outputs when a client breaks off inside a message. A crashed
        # controller must leave the trips written so far readable here as well.
        step = struct.pack("!iBBd", 14, 10, tc.CMD_SIMSTEP, 0.)
        with tempfile.TemporaryDirectory() as tmp:
            with socket.socket() as probe:
                probe.bind(("127.0.0.1", 0))
                port = probe.getsockname()[1]
            trips = Path(tmp) / "trips.xml.gz"
            summary = Path(tmp) / "summary.xml"
            server = subprocess.Popen([LAUNCHER, "-c", EXAMPLE / "scene.sumocfg", "--remote-port", str(port),
                                       "--no-step-log", "--tripinfo-output", trips, "--summary-output", summary],
                                      stderr=subprocess.PIPE, text=True)
            try:
                for _ in range(200):
                    try:
                        client = socket.create_connection(("127.0.0.1", port), timeout=5)
                        break
                    except OSError:
                        time.sleep(0.05)
                else:
                    self.fail("no TraCI listener")
                with client:
                    for _ in range(60):
                        client.sendall(step)
                        left = struct.unpack("!i", client.recv(4, socket.MSG_WAITALL))[0] - 4
                        client.recv(left, socket.MSG_WAITALL)
                    client.sendall(struct.pack("!iBB", 50, 10, tc.CMD_SIMSTEP))
                _, err = server.communicate(timeout=10)
            finally:
                server.kill()
            self.assertEqual(server.returncode, 1)
            self.assertIn("Error: Incomplete TraCI message", err)
            self.assertEqual(len(ET.parse(summary).getroot()), 60)
            with gzip.open(trips) as f:
                self.assertEqual([v.tag for v in ET.parse(f).getroot()], ["tripinfo"] * 3)

    def test_port_in_use(self):
        native = [ROOT / "psim2/psim2", ROOT / "examples/grid3x3/scene.psim2", "--sumo-mode"]
        launcher = [LAUNCHER, "-n", EXAMPLE / "road.net.xml"]
        for addr, listening in (("127.0.0.1", True), ("", False)):
            with socket.socket() as owner:
                owner.bind((addr, 0))
                if listening:
                    owner.listen()
                port = str(owner.getsockname()[1])
                for cmd in (launcher, native):
                    with self.subTest(address=addr, binary=cmd[0]):
                        r = subprocess.run([*cmd, "--remote-port", port], capture_output=True,
                                           text=True, timeout=3)
                        self.assertNotEqual(r.returncode, 0)
                        self.assertIn("Error:", r.stderr)
                        self.assertIn(port, r.stderr)


if __name__ == "__main__":
    unittest.main()
