"""Compare stop edits, diagnostics, output and shared schedules with SUMO."""
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import LAUNCHER, SUMO
from test_traci_vehicle import road


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestStops(unittest.TestCase):
    def trace(self, folder, binary, threads):
        import traci
        from traci.constants import STOP_BUS_STOP
        output = folder / "routes.xml"
        args = [str(binary), "-n", str(folder / "net.xml"), "-r", str(folder / "input.xml"),
                "-a", str(folder / "stops.xml"), "--no-step-log", "--vehroute-output", str(output)]
        if threads:
            args.extend(["--threads", str(threads)])
        traci.start(args, numRetries=5)
        obs = []
        v = traci.vehicle
        try:
            traci.simulationStep()
            def edit(method, i, name):
                method("car", i, name, flags=STOP_BUS_STOP, duration=4)

            for method in (v.insertStop, v.replaceStop):
                for name in ("bay", "unknown"):
                    with self.assertRaises(traci.TraCIException) as err:
                        edit(method, 3, name)
                    obs.append(str(err.exception))
                    self.assertFalse(v.getStops("car"))
            edit(v.insertStop, 0, "bay")
            v.insertStop("car", 1, "road", 320, duration=7)
            edit(v.replaceStop, 0, "bay")
            obs.append(v.getStopParameter("car", 0, "busStop"))
            reached = False
            for _ in range(100):
                if "car" not in v.getIDList():
                    break
                obs.append((v.getRoadID("car"), round(v.getLanePosition("car"), 6),
                            v.getStopState("car"), repr(v.getStops("car"))))
                if v.isStopped("car") and not reached:
                    reached = True
                    for method in (v.insertStop, v.replaceStop):
                        with self.assertRaises(traci.TraCIException) as err:
                            edit(method, 0, "bay")
                        obs.append(str(err.exception))
                    before = repr(v.getStops("car", 1))
                    v.replaceStop("car", 1, "")
                    v.insertStop("car", 1, "road", 330, duration=4)
                    self.assertEqual(repr(v.getStops("car", 1)), before)
                    self.assertTrue(v.isStopped("car"))
                traci.simulationStep()
            self.assertTrue(reached)
            self.assertNotIn("car", v.getIDList())
        finally:
            traci.close()
        return obs, [s.attrib for s in ET.parse(output).iter("stop")]

    def test_timed_stops(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            road(folder)
            (folder / "stops.xml").write_text('<additional><busStop id="bay" lane="road_0" '
                                              'startPos="100" endPos="120"/></additional>')
            expected = self.trace(folder, SUMO, None)
            self.assertEqual(len(expected[1]), 2)
            for n in (1, 4):
                self.assertEqual(expected, self.trace(folder, LAUNCHER, n))

    def test_repeat_stop_index(self):
        import subprocess
        import traci
        from traci.constants import STOP_BUS_STOP

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "3",
                            "-o", "net.xml"], cwd=folder, capture_output=True, check=True, timeout=30)
            (folder / "routes.xml").write_text(
                '<routes><vType id="fixed" sigma="0" speedDev="0"/>'
                '<route id="r" edges="A0A1 A1B1 B1C1 C1C2"/></routes>')
            (folder / "stops.xml").write_text(
                '<additional><busStop id="bay" lane="A1B1_0" startPos="40" endPos="60"/></additional>')

            def run(binary, threads, running):
                output = folder / "output.xml"
                args = [str(binary), "-n", str(folder / "net.xml"), "-r", str(folder / "routes.xml"),
                        "-a", str(folder / "stops.xml"), "--no-step-log", "--vehroute-output", str(output)]
                if threads:
                    args.extend(["--threads", str(threads)])
                traci.start(args, numRetries=5)
                try:
                    v = traci.vehicle
                    v.add("car", "r", typeID="fixed")
                    if running:
                        traci.simulationStep()
                    for i in range(3):
                        v.insertStop("car", i, "bay", flags=STOP_BUS_STOP, duration=3)
                    for _ in range(300):
                        traci.simulationStep()
                        if "car" in traci.simulation.getArrivedIDList():
                            break
                    else:
                        self.fail("Vehicle did not finish the repeated visits")
                finally:
                    traci.close()
                return [s.attrib for s in ET.parse(output).iter("stop")]

            for running in (False, True):
                expected = run(SUMO, None, running)
                self.assertEqual([s.get("index") for s in expected],
                                 [None, "2", "3"] if running else [None] * 3)
                for n in (1, 4):
                    self.assertEqual(expected, run(LAUNCHER, n, running))

    def test_stop_detour(self):
        import subprocess
        import traci
        from traci.constants import STOP_BUS_STOP

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "nodes.xml").write_text('<nodes>' + ''.join(
                f'<node id="{name}" x="{x}" y="{y}"/>' for name, x, y in
                [("a", 0, 0), ("b", 150, 0), ("c", 300, 0), ("d", 450, 0),
                 ("e", 220, 140), ("f", 220, 300), ("g", 400, 300)]) + '</nodes>')
            (folder / "edges.xml").write_text('<edges>' + ''.join(
                f'<edge id="{edge}" from="{edge[0]}" to="{edge[1]}"/>'
                for edge in ("ab", "bc", "cd", "be", "ec", "fg")) + '</edges>')
            subprocess.run([Path(SUMO).with_name("netconvert"), "-n", "nodes.xml", "-e", "edges.xml",
                            "-o", "net.xml"], cwd=folder, capture_output=True, check=True, timeout=30)
            (folder / "routes.xml").write_text(
                '<routes><vType id="fixed" sigma="0" speedDev="0"/><route id="r" edges="ab bc cd"/>'
                '<vehicle id="car" type="fixed" route="r" depart="0"><stop busStop="last" duration="2"/>'
                '</vehicle></routes>')
            (folder / "stops.xml").write_text('<additional>' + ''.join(
                f'<busStop id="{name}" lane="{lane}_0" startPos="60" endPos="80"/>'
                for name, lane in [("first", "be"), ("via", "ec"), ("last", "cd"), ("island", "fg")])
                + '</additional>')

            def run(binary, threads):
                args = [str(binary), "-n", str(folder / "net.xml"), "-r", str(folder / "routes.xml"),
                        "-a", str(folder / "stops.xml"), "--no-step-log"]
                if threads:
                    args.extend(["--threads", str(threads)])
                traci.start(args, numRetries=5)
                v = traci.vehicle
                result = []
                try:
                    traci.simulationStep()
                    for method in (v.insertStop, v.replaceStop):
                        before = (v.getRoute("car"), v.getRouteID("car"), repr(v.getStops("car")))
                        with self.assertRaises(traci.TraCIException) as err:
                            method("car", 0, "island", duration=5, flags=STOP_BUS_STOP)
                        result.append(str(err.exception))
                        self.assertEqual(before, (v.getRoute("car"), v.getRouteID("car"), repr(v.getStops("car"))))
                    v.insertStop("car", 0, "first", duration=4, flags=STOP_BUS_STOP)
                    result.append((v.getRoute("car"), repr(v.getStops("car"))))
                    v.replaceStop("car", 0, "via", duration=6, flags=STOP_BUS_STOP)
                    self.assertEqual(traci.route.getEdges("r"), ("ab", "bc", "cd"))
                    result.append((v.getRoute("car"), repr(v.getStops("car"))))
                    for _ in range(120):
                        if "car" not in v.getIDList():
                            break
                        result.append((v.getLaneID("car"), round(v.getLanePosition("car"), 6), v.getStopState("car")))
                        traci.simulationStep()
                    self.assertNotIn("car", v.getIDList())
                finally:
                    traci.close()
                return result

            ref = run(SUMO, None)
            for n in (1, 4):
                self.assertEqual(ref, run(LAUNCHER, n))

    def test_disconnected_stop_edits(self):
        import subprocess
        import traci

        def observe(binary, threads, operation, train=False):
            output = folder / "output.xml"
            args = [str(binary), "-n", str(folder / "grid.xml"), "-r", str(folder / "routes.xml"),
                    "--time-to-teleport.disconnected", "1", "--no-step-log", "--vehroute-output", str(output)]
            if train:
                args.extend(["-a", str(folder / "station.xml")])
            if threads:
                args.extend(["--threads", str(threads)])
            traci.start(args, numRetries=5)
            v = traci.vehicle
            history = []
            try:
                traci.simulationStep()
                if train:
                    getattr(v, operation)("car", 0, "platform", flags=traci.constants.STOP_BUS_STOP,
                                          duration=3, teleport=1)
                else:
                    getattr(v, operation)("car", 0, "A2B2", 70, duration=3, teleport=1)
                history.append((v.getRoute("car"), repr(v.getStops("car"))))
                for _ in range(140):
                    if "car" not in v.getIDList():
                        break
                    history.append((v.getLaneID("car"), round(v.getLanePosition("car"), 6),
                                    traci.simulation.getStartingTeleportNumber(),
                                    traci.simulation.getEndingTeleportNumber()))
                    traci.simulationStep()
                self.assertNotIn("car", v.getIDList())
            finally:
                traci.close()
            return history, [s.attrib for s in ET.parse(output).iter("stop")]

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "3",
                            "-o", "grid.xml"], cwd=folder, check=True, capture_output=True, timeout=30)
            (folder / "routes.xml").write_text(
                '<routes><vType id="fixed" sigma="0" speedDev="0"/>'
                '<vehicle id="car" type="fixed" depart="0"><route edges="A0A1 A1B1 B1C1 C1C2"/>'
                '<stop lane="B1C1_0" endPos="70" duration="3"/></vehicle></routes>')
            for command in ("insertStop", "replaceStop"):
                ref = observe(SUMO, None, command)
                self.assertEqual(len(ref[1]), 2)
                for n in (1, 4):
                    self.assertEqual(ref, observe(LAUNCHER, n, command))

            (folder / "station.xml").write_text(
                '<additional><trainStop id="platform" lane="A2B2_0" startPos="60" endPos="70"/></additional>')
            (folder / "routes.xml").write_text(
                '<routes><vType id="train" vClass="rail" length="5" sigma="0" speedDev="0"/>'
                '<vehicle id="car" type="train" depart="0"><route edges="A0A1 A1B1 B1C1 C1C2"/>'
                '<stop lane="B1C1_0" endPos="70" duration="3"/></vehicle></routes>')
            for command in ("insertStop", "replaceStop"):
                ref = observe(SUMO, None, command, train=True)
                self.assertEqual(len(ref[1]), 2)
                for n in (1, 4):
                    self.assertEqual(ref, observe(LAUNCHER, n, command, train=True))

    def test_cancel_and_brake(self):
        import traci

        def observe(binary, threads):
            args = [str(binary), "-n", str(folder / "net.xml"), "-r", str(folder / "input.xml"),
                    "--no-step-log", "--no-warnings"]
            if threads:
                args.extend(["--threads", str(threads)])
            traci.start(args, numRetries=5)
            v = traci.vehicle
            frames = []
            try:
                traci.simulationStep()
                v.setStop("car", "road", 350)
                frames.append(repr(v.getStops("car")))
                v.setStop("car", "road", 350, duration=12)
                frames.append(repr(v.getStops("car")))
                v.setStop("car", "road", 350, duration=0)
                self.assertFalse(v.getStops("car"))
                traci.simulationStep(10)
                pos = v.getLanePosition("car")
                with self.assertRaises(traci.TraCIException) as error:
                    v.setStop("car", "road", pos + 1, duration=3)
                frames.append(str(error.exception))
                self.assertFalse(v.getStops("car"))
                v.setSpeedMode("car", 27)
                v.setStop("car", "road", pos + 1, duration=3)
                for _ in range(10):
                    traci.simulationStep()
                    frames.append((round(v.getLanePosition("car"), 6), round(v.getSpeed("car"), 6),
                                   v.getStopState("car")))
            finally:
                traci.close()
            self.assertIn(1, [f[-1] for f in frames[3:]])
            return frames

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            road(folder)
            ref = observe(SUMO, None)
            for threads in (1, 4):
                self.assertEqual(ref, observe(LAUNCHER, threads))

    def test_remove_while_stopped(self):
        import traci

        def run(binary, threads):
            args = [str(binary), "-n", str(folder / "net.xml"), "-r", str(folder / "input.xml"),
                    "-a", str(folder / "station.xml"), "--no-step-log",
                    "--stop-output", str(folder / "stops.xml"),
                    "--tripinfo-output", str(folder / "trips.xml")]
            if threads:
                args.extend(["--threads", str(threads)])
            traci.start(args, numRetries=5)
            positions = []
            removed = False
            v = traci.vehicle
            try:
                for _ in range(100):
                    traci.simulationStep()
                    if "car" in v.getIDList() and v.isStopped("car"):
                        v.remove("car")
                        removed = True
                        self.assertNotIn("car", v.getIDList())
                    if "next" in v.getIDList() and v.isStopped("next"):
                        positions.append(round(v.getLanePosition("next"), 6))
                    if not traci.simulation.getMinExpectedNumber():
                        break
            finally:
                traci.close()
            self.assertTrue(removed)
            self.assertTrue(positions)
            return (positions, [e.attrib for e in ET.parse(folder / "stops.xml").iter("stopinfo")],
                    [e.attrib for e in ET.parse(folder / "trips.xml").iter("tripinfo")])

        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            road(folder)
            (folder / "station.xml").write_text('<additional><busStop id="bay" lane="road_0" '
                                               'startPos="100" endPos="120"/></additional>')
            (folder / "input.xml").write_text(
                '<routes><vType id="fixed" sigma="0" speedDev="0"/><route id="r" edges="road"/>'
                '<vehicle id="car" type="fixed" route="r" depart="0"><stop busStop="bay" duration="60"/></vehicle>'
                '<vehicle id="next" type="fixed" route="r" depart="20"><stop busStop="bay" duration="2"/></vehicle>'
                '</routes>')
            ref = run(SUMO, None)
            self.assertEqual(len(ref[1]), 2)
            self.assertEqual(ref[2][0]["vaporized"], "traci")
            for threads in (1, 4):
                self.assertEqual(ref, run(LAUNCHER, threads))
