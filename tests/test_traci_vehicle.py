"""Check the official Python client's observations after each controlled step."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_inprocess import LIB
from test_measurements import EXAMPLE, LAUNCHER, ROOT, SUMO


def sample(client, car):
    v = client.vehicle
    observers = (v.getSpeed, v.getAcceleration, v.getLaneID, v.getLanePosition,
                 v.getDistance, v.getTypeID, v.getRouteID, v.getRouteIndex, v.getRoute,
                 v.getLeader, v.getNextTLS, v.getSpeedMode, v.getLaneChangeMode,
                 v.getMaxSpeed, v.getSpeedFactor, v.getColor, v.getStopState,
                 v.getAccel, v.getDecel, v.getEmergencyDecel, v.getTau)
    return [f(car) for f in observers]


def commands(client, step):
    v = client.vehicle
    car = "east.0"
    if step == 0:
        client.route.add("via", ["A1B1", "B1C1"])
        v.add("test", "via", "car", departLane="0")
        v.add("future", "via", "car", depart="45")
        v.remove("future")
        v.setColor(car, (1, 2, 3, 4))
        v.setParameter(car, "trial", "left")
    elif step == 2:
        v.setSpeed(car, 4)
    elif step == 3:
        # Without the safe speed bit SUMO also lifts the speed limit.
        v.setSpeedMode("north.0", 6)
    elif step == 4:
        v.setSpeed(car, -1)
    elif step == 6:
        v.slowDown(car, 2, 3)
        v.remove("test")
    elif step == 11:
        v.setSpeedMode(car, 0)
        v.setSpeed(car, 10)
    elif step == 14:
        v.setSpeed(car, -1)
        v.setSpeedMode(car, 31)
    elif step == 16:
        v.setMaxSpeed("east.1", 7)
    elif step == 18:
        v.setSpeedFactor("east.1", .95)
    elif step == 20:
        v.setAcceleration("east.1", -1, 2)


def turn(client, step):
    v = client.vehicle
    if step == 1:
        v.changeTarget("east.0", "B1B2")
    elif step == 4:
        v.setRouteID("east.1", "east")
    elif step == 3:
        v.setRoute("north.0", ["B0B1", "B1B2"])
    elif step == 5:
        v.rerouteTraveltime("east.1", currentTravelTimes=False)
    elif step == 6:
        v.rerouteTraveltime("east.1")


def stop(client, step):
    v = client.vehicle
    if step == 1:
        v.setStop("east.0", "A1B1", 42, duration=30)
    if step == 13:
        v.resume("east.0")


def stop_list(client, step):
    v = client.vehicle
    if step == 1:
        v.setStop("car", "road", 245, duration=4)
        v.insertStop("car", 0, "road", 65, duration=5)
    elif step == 2:
        v.replaceStop("car", 1, "road", 205, duration=6)
        v.setStopParameter("car", 0, "duration", "3")
        v.setStopParameter("car", 1, "until", "37")
    elif step == 3:
        v.insertStop("car", 1, "road", 140, duration=2)
        v.replaceStop("car", 1, "")


def named_stops(client, step):
    if step == 1:
        client.vehicle.setRouteID("car", "scheduled")
        client.vehicle.add("later", "scheduled", "first", depart="5", departLane="0")


def speed_factor(client, step):
    if step in (5, 20):
        client.vehicle.setSpeedFactor("car", 0 if step == 5 else 2)


def lanes(client, step):
    v = client.vehicle
    if step == 1:
        v.setType("car", "second")
        v.setLaneChangeMode("car", 512)
        v.changeLane("car", 2, 4)
    elif step == 6:
        v.changeLaneRelative("car", -1, 2)
    elif step == 10:
        v.setLaneChangeMode("car", 1621)
    elif step == 15:
        v.moveTo("car", v.getLaneID("car"), 190)
        v.setTau("car", 1.4)
        v.setAccel("car", 3)
        v.setDecel("car", 5)
        v.setEmergencyDecel("car", 10)


def parallel(client, step):
    v = client.vehicle
    if step == 1:
        for edge in range(9):
            car = f"v{edge}.0"
            v.setLaneChangeMode(car, 512)
            v.changeLane(car, 1, 4)
            v.setSpeed(car, 7)
    elif step == 5:
        for edge in range(9):
            v.setSpeed(f"v{edge}.0", -1)


SCENARIOS = {f.__name__: f for f in (commands, turn, stop, lanes, stop_list, parallel, named_stops, speed_factor)}


def record(folder, kind, binary, threads):
    import traci
    path = folder / kind
    inputs = ["-c", str(EXAMPLE)]
    if kind in ("lanes", "stop_list", "named_stops", "speed_factor"):
        demand = "idm.xml" if kind == "speed_factor" else "input.xml"
        inputs = ["-n", str(folder / "net.xml"), "-r", str(folder / demand)]
    if kind == "parallel":
        inputs = ["-n", str(folder / "large.net.xml"), "-r", str(folder / "large.rou.xml")]
    args = [binary, *inputs, "--no-step-log", "--duration-log.disable", "--no-warnings",
            "--fcd-output", str(path.with_suffix(".xml")), "--tripinfo-output", str(path.with_suffix(".trips"))]
    if threads:
        args += ["--threads", threads]
    traci.start(args, numRetries=5)
    frames = []
    try:
        for step in range(9 if kind == "parallel" else 39):
            SCENARIOS[kind](traci, step)
            traci.simulationStep()
            v, sim = traci.vehicle, traci.simulation
            ids = v.getIDList()
            if kind == "parallel":
                if len(ids) != 324:
                    raise AssertionError("The parallel example must exceed the serial threshold")
                ids = ("v0.0", "v0.1", "v8.0", "v8.1")
            cars = {car: sample(traci, car) for car in ids}
            row = [sim.getTime(), sim.getDepartedIDList(), sim.getArrivedIDList(), sim.getMinExpectedNumber(), cars]
            if kind == "commands":
                row.append(traci.route.getEdges("via"))
                if "east.0" in cars:
                    row.extend([v.getParameterWithKey("east.0", "trial"), v.getDrivingDistance("east.0", "B1C1", 30)])
            if kind in ("stop", "stop_list"):
                car = "car" if kind == "stop_list" else "east.0"
                if car in cars:
                    row.extend([[vars(st) for st in v.getStops(car)], v.getNextStops(car)])
                    if kind == "stop_list" and step == 2:
                        row.extend([v.getStopParameter(car, 0, "duration"), v.getStopParameter(car, 1, "until")])
            if kind == "named_stops":
                row.append({car: [vars(st) for st in v.getStops(car)] for car in ids})
            frames.append(row)
    finally:
        traci.close()
    path.with_suffix(".json").write_text(json.dumps(frames, sort_keys=True))


def road(folder):
    (folder / "nodes.xml").write_text('<nodes><node id="a" x="0" y="0"/><node id="b" x="700" y="0"/></nodes>')
    (folder / "edges.xml").write_text('<edges><edge id="road" from="a" to="b" numLanes="3"/></edges>')
    (folder / "input.xml").write_text("""<routes>
        <vType id="first" sigma="0" speedFactor="1" speedDev="0"/>
        <vType id="second" sigma="0" speedFactor="1" speedDev="0" maxSpeed="12"/>
        <route id="route" edges="road"/>
        <route id="scheduled" edges="road"><stop lane="road_0" endPos="110" duration="4" until="17"/></route>
        <vehicle id="car" type="first" route="route" depart="0" departLane="0"/>
    </routes>""")
    (folder / "idm.xml").write_text("""<routes>
        <vType id="idm" carFollowModel="IDM" sigma="0" speedFactor="1" speedDev="0"/>
        <route id="route" edges="road"/>
        <vehicle id="car" type="idm" route="route" depart="0" departLane="0" departSpeed="max"/>
    </routes>""")
    subprocess.run([Path(SUMO).with_name("netconvert"), "-n", "nodes.xml", "-e", "edges.xml", "-o", "net.xml"],
                   cwd=folder, capture_output=True, check=True, timeout=30)


def parallel_roads(folder):
    # Independent lane changers with enough simultaneous traffic to use the worker pool.
    nodes, edges, routes = ET.Element("nodes"), ET.Element("edges"), ET.Element("routes")
    ET.SubElement(routes, "vType", id="fixed", sigma="0", speedFactor="1", speedDev="0")
    for i in range(9):
        for name, x in (("a", "0"), ("b", "1800")):
            ET.SubElement(nodes, "node", id=f"{name}{i}", x=x, y=str(i * 100))
        ET.SubElement(edges, "edge", {"id": f"e{i}", "from": f"a{i}", "to": f"b{i}", "numLanes": "2"})
        ET.SubElement(routes, "route", id=f"r{i}", edges=f"e{i}")
        for j in range(36):
            ET.SubElement(routes, "vehicle", id=f"v{i}.{j}", type="fixed", route=f"r{i}", depart="0",
                          departLane="0", departSpeed="5", departPos=str(1500 - j * 40))
    for tree, name in ((nodes, "large.nod"), (edges, "large.edg"), (routes, "large.rou")):
        ET.ElementTree(tree).write(folder / (name + ".xml"))
    subprocess.run([Path(SUMO).with_name("netconvert"), "-n", "large.nod.xml", "-e", "large.edg.xml",
                    "-o", "large.net.xml"], cwd=folder, capture_output=True, check=True, timeout=30)


def rounded(item):
    if isinstance(item, float):
        return round(item, 7)
    if isinstance(item, list):
        return list(map(rounded, item))
    if isinstance(item, dict):
        return {k: rounded(v) for k, v in item.items()}
    return item


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestVehicles(unittest.TestCase):
    def test_controls(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            road(folder)
            parallel_roads(folder)
            for scenario in SCENARIOS:
                with self.subTest(scenario=scenario):
                    record(folder, scenario, str(SUMO), "")
                    path = folder / scenario
                    expected = json.loads(path.with_suffix(".json").read_text())
                    first = None
                    for threads, embedded in [("1", False), ("4", False), ("1", True), ("4", True)]:
                        if embedded:
                            if not LIB.is_file():
                                continue
                            env = dict(os.environ, PYTHONPATH=str(ROOT / "experimental/inprocess"), LIBSUMO_AS_TRACI="quiet")
                            subprocess.run([sys.executable, __file__, "embedded", tmp, scenario, threads],
                                           env=env, check=True, timeout=45)
                        else:
                            record(folder, scenario, str(LAUNCHER), threads)
                        outputs = [path.with_suffix(ext).read_bytes() for ext in (".json", ".xml", ".trips")]
                        if first is None:
                            first = outputs
                        self.assertEqual(first, outputs)
                        for i, (ref, local) in enumerate(zip(expected, json.loads(outputs[0]), strict=True)):
                            self.assertEqual(rounded(ref), rounded(local), f"{scenario}, step {i+1}")

    def test_unused_definitions(self):
        # SUMO's TraCI test inputs define a named route through zone connectors that no vehicle uses.
        # Unused types with models psim2 lacks must not stop the session either.
        import traci
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            (folder / "zones.add.xml").write_text('<additional><taz id="z" edges="A1B1 B1C1"/></additional>')
            (folder / "zone.rou.xml").write_text('<routes><route id="zone" edges="z-source z-sink"/>'
                                                 '<vType id="spare" laneChangeModel="DK2008"/>'
                                                 '<vType id="cc" carFollowModel="CC" lanesCount="2"/>'
                                                 '<vType id="class" vClass="unknown_class"/>'
                                                 '<route id="park" edges="A1B1 B1C1">'
                                                 '<stop lane="A1B1_0" endPos="50" parking="true" duration="3"/>'
                                                 '</route>'
                                                 '<vType id="kept" sigma="0" maxSpeed="12"/></routes>')
            demand = f"{ROOT / 'examples/signal/demand.rou.xml'},{folder / 'zone.rou.xml'}"
            traci.start([str(LAUNCHER), "-n", str(ROOT / "examples/signal/road.net.xml"), "-r", demand,
                         "-a", str(folder / "zones.add.xml"), "--no-step-log"], numRetries=5)
            try:
                traci.simulationStep()
                self.assertEqual(sorted(traci.route.getIDList()), ["east", "north", "park"])
                initial = sample(traci, "east.0")
                with self.assertRaises(traci.TraCIException):
                    traci.vehicle.setRouteID("east.0", "park")
                self.assertEqual(sample(traci, "east.0"), initial)
                with self.assertRaises(traci.TraCIException):
                    traci.vehicle.add("extra", "park", typeID="kept")
                traci.vehicle.add("extra", "east", typeID="kept")
                for type_id in ("spare", "cc", "class"):
                    with self.assertRaises(traci.TraCIException):
                        traci.vehicle.add("other", "east", typeID=type_id)
            finally:
                traci.close()

    def test_interactive_declaration_errors(self):
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            demand = folder / "input.xml"
            for record, message in (
                ('<vType id="t" tau="invalid"/>', "invalid"),
                ('<vType id="t" maxAccelProfile="1,2,3" speedTable="1,2"/>', "1,2,3"),
                ('<route id="r" edges="A1B1"><stop busStop="ghost" duration="2"/></route>', "ghost"),
                ('<vType id="t" laneChangeModel="DK2008"/><vehicle id="a" depart="0" type="t">'
                 '<route edges="A1B1"/></vehicle>', "DK2008"),
            ):
                with self.subTest(record=record):
                    demand.write_text(f"<routes>{record}</routes>")
                    result = subprocess.run([sys.executable, ROOT / "tools/psim2scen.py",
                                             ROOT / "examples/signal/road.net.xml", demand, folder / "scene.psim2",
                                             "--full-net", "--interactive-demand"],
                                            capture_output=True, text=True, timeout=10)
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn(message, result.stderr)

    def test_reroute_stop_time_budget(self):
        # Both downstream waits fit in milliseconds individually, their sum does not.
        import traci
        traci.start([str(LAUNCHER), "-c", str(EXAMPLE), "--no-step-log"], numRetries=5)
        try:
            traci.simulationStep()
            v, car = traci.vehicle, "east.0"
            v.setRoute(car, ["A1B1", "B1C1", "C1C2"])
            v.setStop(car, "B1C1", 30, duration=5e15)
            v.insertStop(car, 1, "C1C2", 30, duration=5e15)
            before = sample(traci, car)
            with self.assertRaisesRegex(traci.TraCIException, "time range"):
                v.changeTarget(car, "C1C2")
            self.assertEqual(sample(traci, car), before)
            self.assertEqual([st.duration for st in v.getStops(car)], [5e15, 5e15])
            v.setStopParameter(car, 1, "duration", "5")
            v.changeTarget(car, "C1C2")
        finally:
            traci.close()

    def test_state_preserved_on_rejection(self):
        import traci
        traci.start([str(LAUNCHER), "-c", str(EXAMPLE), "--no-step-log"], numRetries=5)
        try:
            traci.simulationStep()
            v = traci.vehicle
            initial = sample(traci, "east.0")
            for method, args in [(v.changeLane, (3, 1)), (v.setSpeedMode, (128,)), (v.setSpeed, (-2,)),
                                 (v.setRoute, (["B1B2"],)), (v.setType, ("missing",)),
                                 (v.setParameter, ("device.unsupported", "value")),
                                 (v.insertStop, (1, "A1B1", 70, 0, 2)), (v.getStops, (-1,)),
                                 # Values that would overflow the time and step arithmetic.
                                 (v.setAccel, (5e-312,)), (v.setDecel, (1e-300,)), (v.setTau, (1e300,)),
                                 (v.setMaxSpeed, (1e300,)), (v.setMaxSpeed, (1e-200,)), (v.setSpeedFactor, (1e300,)),
                                 (v.setSpeedFactor, (1e-300,)), (v.setSpeed, (1e300,))]:
                with self.assertRaises(traci.TraCIException):
                    method("east.0", *args)
                self.assertEqual(sample(traci, "east.0"), initial)
            self.assertEqual(v.getRoute("east.0"), ("A1B1", "B1C1"))
        finally:
            traci.close()


if __name__ == "__main__":
    if sys.argv[1:2] == ["embedded"]:
        record(Path(sys.argv[2]), sys.argv[3], str(LAUNCHER), sys.argv[4])
    else:
        unittest.main()
