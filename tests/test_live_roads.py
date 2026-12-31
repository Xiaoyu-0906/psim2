"""Occupied roads: legal detours, offline relocation, cut/reconnect and replay."""
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import LAUNCH, LIB, ROOT, add_side_road
from test_network_routing import network, reference_scene
from test_measurements import SUMO


def roads(variant):
    """A -> (B or C) -> D. An optional E F A circuit rejoins at A."""
    graph = ET.fromstring(network())
    if variant == "open":
        return network()
    if variant == "extra":
        return add_side_road(network())
    if variant == "merged":
        return """<net version="1.20">
        <edge id="through" from="w" to="b"><lane id="through_0" index="0" speed="10" length="250"
          shape="0,0 250,0"/></edge>
        <edge id="D" from="b" to="e"><lane id="D_0" index="0" speed="10" length="100"
          shape="250,0 350,0"/></edge>
        <junction id="w" type="dead_end" incLanes="" intLanes=""/>
        <junction id="b" type="priority" incLanes="through_0" intLanes="">
          <request index="0" response="0" foes="0" cont="0"/>
        </junction>
        <junction id="e" type="dead_end" incLanes="D_0" intLanes=""/>
        <connection from="through" to="D" fromLane="0" toLane="0" dir="s" state="M"/>
        </net>"""
    if variant == "split":
        middle = graph.find("edge[@id='B']")
        graph.remove(middle)
        for i, (name, a, b, start) in enumerate((("west", "a", "added", 150), ("east", "added", "b", 200))):
            edge = ET.Element("edge", id=name, attrib={"from": a, "to": b})
            ET.SubElement(edge, "lane", id=name + "_0", index="0", speed="10", length="50",
                          shape=f"{start},0 {start + 50},0")
            graph.insert(i + 1, edge)
        graph.find("junction[@id='b']").set("incLanes", "east_0 C_0")
        graph.insert(5, ET.fromstring('<junction id="added" type="priority" incLanes="west_0" intLanes="">'
                                      '<request index="0" response="0" foes="0" cont="0"/></junction>'))
        graph.find("connection[@to='B']").set("to", "west")
        graph.find("connection[@from='B']").set("from", "east")
        ET.SubElement(graph, "connection", {"from": "west", "to": "east", "fromLane": "0",
                                            "toLane": "0", "dir": "s", "state": "M"})
        return ET.tostring(graph, encoding="unicode")
    removed = {"gone": "B", "cut": "BC", "loop": "BC", "joined": "B", "noGoal": "D",
               "noOrigin": "A", "turn": "", "closed": ""}[variant]
    for edge in list(graph.findall("edge")):
        if edge.get("id") in removed:
            graph.remove(edge)
    for link in list(graph.findall("connection")):
        a, b = link.get("from"), link.get("to")
        if (a in removed or b in removed or (a == "A" and (variant == "closed" or
                                                            (variant == "turn" and b == "B")))):
            graph.remove(link)
    if variant in ("loop", "joined"):
        for name, a, b, shape in (("E", "a", "k", "150,0 75,80"), ("F", "k", "w", "75,80 0,0")):
            e = ET.Element("edge", id=name, attrib={"from": a, "to": b})
            ET.SubElement(e, "lane", id=name + "_0", index="0", speed="10", length="110", shape=shape)
            graph.insert(len(graph.findall("edge")), e)
        graph.insert(len(graph.findall("edge")), ET.Element("junction", id="k", type="priority",
                                                             incLanes="E_0", intLanes=""))
        for a, b in (("A", "E"), ("E", "F"), ("F", "A")):
            ET.SubElement(graph, "connection", {"from": a, "to": b, "fromLane": "0", "toLane": "0",
                                                 "state": "M", "dir": "s"})
    for node in graph.findall("junction"):
        incoming = [e.get("id") for e in graph.findall("edge") if e.get("to") == node.get("id")]
        turns = [link for link in graph.findall("connection") if link.get("from") in incoming]
        # An upstream turn ban must not grant both approaches priority
        # at the independent downstream merge. Keep its original rules.
        if node.get("id") == "b" and {(t.get("from"), t.get("to")) for t in turns} == {("B", "D"), ("C", "D")}:
            continue
        node.set("incLanes", " ".join(e + "_0" for e in incoming))
        node.set("type", "priority" if turns else "dead_end")
        for element in list(node):
            node.remove(element)
        for i, link in enumerate(turns):
            link.set("state", "M")
            ET.SubElement(node, "request", index=str(i), response="0" * len(turns),
                          foes="0" * len(turns), cont="0")
    return ET.tostring(graph, encoding="unicode")


def fixture(folder):
    for name in ("open", "turn", "closed", "gone", "cut", "noGoal", "noOrigin", "extra", "loop", "joined",
                 "merged", "split"):
        (folder / (name + ".xml")).write_text(roads(name))
    (folder / "types.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/></routes>')
    for name, period in (("signal", 8), ("retimed", 15)):
        graph = ET.fromstring(network())
        logic = ET.Element("tlLogic", id="a", type="static", programID="0", offset="0")
        for duration, state in ((period, "Gr"), (2, "yr"), (8, "rG"), (2, "ry")):
            ET.SubElement(logic, "phase", duration=str(duration), state=state)
        graph.insert(4, logic)
        graph.find("junction[@id='a']").set("type", "traffic_light")
        for index, link in enumerate(graph.findall("connection[@from='A']")):
            link.attrib.update(tl="a", linkIndex=str(index), state="O")
        ET.ElementTree(graph).write(folder / (name + ".xml"))
        (folder / (name + "-extra.xml")).write_text(add_side_road((folder / (name + ".xml")).read_text()))


def owner(kind):
    import libsumo as api
    from traci.exceptions import TraCIException

    case = unittest.TestCase()
    v, clock = api.vehicle, api.simulation
    # A two-second timeout intentionally triggers ordinary teleports at
    # a long red (see the separate SUMO comparison below).
    timeout = "30" if kind == "signals" else "2"
    api.start(["sumo", "-n", "open.xml", "-r", "types.xml", "--threads", "4",
               "--step-length", "0.2", "--time-to-teleport", timeout, "--no-step-log"])

    def submit(name, *, dry=False, roam=False, base=None):
        rev = api.getNetworkRevision() if base is None else base
        return api.publishNetwork(name + ".xml", expectedRevision=rev, dryRun=dry, live=True, roam=roam)

    def keys():
        return api.getRoadWorkState(includeRoads=True)["roadKeys"]

    def edit(name, roam=False):
        rev = api.getNetworkRevision()
        before = api.getVehicleFrame()
        old = api.getRoadWorkState(includeRoads=True)
        preview = submit(name, dry=True, roam=roam)
        case.assertEqual(preview["status"], "preview", preview)
        case.assertEqual(before, api.getVehicleFrame())
        case.assertEqual(old, api.getRoadWorkState(includeRoads=True))
        row = submit(name, roam=roam)
        case.assertEqual(row["status"], "published", row)
        case.assertEqual(row["demandMigration"], preview["demandMigration"])
        case.assertEqual(api.getNetworkRevision(), rev + 1)
        return row["demandMigration"]

    def watch(stop, arrived, departed, visited):
        while clock.getTime() + 1e-6 < stop:
            api.simulationStep()
            arrived.extend(clock.getArrivedIDList())
            departed.extend(clock.getDepartedIDList())
            for vehicle in api.getVehicleFrame().vehicles:
                visited.setdefault(vehicle.id, set()).add(vehicle.laneID)
            case.assertEqual(clock.getStartingTeleportNumber(), 0)

    def complete(end, names, departures):
        arrived, departed, visited = [], [], {}
        watch(end, arrived, departed, visited)
        case.assertCountEqual(arrived, names)
        case.assertCountEqual(departed, departures)
        case.assertEqual(clock.getMinExpectedNumber(), 0)
        case.assertEqual(api.getRoadWorkState()["holds"], [])
        return visited

    try:
        api.route.add("od", ["A", "D"])
        v.add("first", "od", typeID="car")
        v.add("future", "od", typeID="car", depart="25")
        first_keys = keys()
        api.simulationStep(1)
        case.assertEqual(v.getRoute("first"), ("A", "B", "D"))
        if kind == "turn":
            with case.assertRaises(ValueError):
                api.publishNetwork("gone.xml", expectedRevision=0, construction=True, live=True)
            with case.assertRaises(ValueError):
                api.publishNetwork("gone.xml", expectedRevision=0, roam=True)
            row = edit("turn")
            case.assertEqual(row["displaced"], 0)
            case.assertEqual(v.getRoute("first"), ("A", "C", "D"))
            case.assertEqual(v.getRoute("future"), ("A", "D"))
            case.assertEqual(api.route.getEdges("od"), ("A", "D"))
            case.assertIn("stale", submit("open", base=0)["reason"])
            clock.saveState("turn.xml.gz")
            traffic = complete(80, ["first", "future"], ["future"])
            for paths in traffic.values():
                case.assertIn("C_0", paths)
                case.assertNotIn("B_0", paths)
            clock.loadState("turn.xml.gz")
            v.changeTarget("first", "C")
            case.assertEqual(v.getRoute("first"), ("A", "C"))
            case.assertEqual(api.route.getEdges("od"), ("A", "D"))
        elif kind in ("occupied", "cancel", "restore"):
            api.simulationStep(21)
            old = api.getVehicleFrame().vehicles[0]
            case.assertEqual(old.laneID, "B_0")
            distance = v.getDistance("first")
            row = edit("gone" if kind == "occupied" else "cut")
            case.assertEqual(row["displaced"], 1)
            case.assertNotIn("B", keys())
            case.assertEqual(keys()["D"], first_keys["D"])
            case.assertEqual(v.getLaneID("first"), "")
            case.assertEqual(api.getVehicleFrame().vehicles, ())
            case.assertEqual(api.getRoadWorkState()["displaced"], 1)
            case.assertEqual(v.getDistance("first"), distance)
            if kind == "cancel":
                v.remove("first")
                case.assertEqual(api.getRoadWorkState()["cancelled"], 1)
                edit("open")
                complete(90, ["future"], ["future"])
                return
            if kind == "restore":
                api.simulationStep(30)
                status = api.getRoadWorkState()
                case.assertEqual({a["id"] for a in status["holds"]}, {"first", "future"})
                case.assertEqual(clock.getMinExpectedNumber(), 2)
                clock.saveState("cut-state.xml")
                edit("open")
                case.assertEqual(keys(), first_keys)
                history = complete(100, ["first", "future"], ["future"])
                clock.loadState("cut-state.xml")
                restored = api.getRoadWorkState()
                case.assertNotEqual(status.pop("epoch"), restored.pop("epoch"))
                case.assertEqual(status, restored)
                edit("open")
                case.assertEqual(complete(100, ["first", "future"], ["future"]), history)
                return
            api.simulationStep()
            now = api.getVehicleFrame().vehicles[0]
            case.assertEqual((now.id, now.slot, now.laneID), (old.id, old.slot, "C_0"))
            case.assertGreater(now.segment, old.segment)
            case.assertAlmostEqual(v.getDistance("first"), distance)
            case.assertEqual(api.getRoadWorkState()["reinserted"], 1)
            case.assertEqual(v.getRoute("first"), ("A", "B", "C", "D"))
            case.assertEqual(v.getRouteIndex("first"), 2)
            complete(90, ["first", "future"], ["future"])
        elif kind in ("merged", "split", "late-split"):
            late = kind == "late-split"
            api.simulationStep(24 if late else 21)
            case.assertEqual(v.getRoadID("first"), "B")
            original = v.getDistance("first")
            old_position = v.getPosition("first")
            row = edit("split" if late else kind)
            case.assertEqual(row["displaced"], 1)
            api.simulationStep()
            case.assertEqual(v.getRoadID("first"), "through" if kind == "merged" else "east" if late else "west")
            case.assertAlmostEqual(v.getDistance("first"), original)
            if late:
                case.assertGreater(old_position[0], 205)
                case.assertAlmostEqual(v.getPosition("first")[0], old_position[0])
                case.assertAlmostEqual(api.getRoadWorkState()["relocationMeters"], 0)
            if kind == "merged":
                case.assertEqual(api.getRoadWorkState()["holds"][0]["reason"], "missing-origin")
                v.remove("future")
                complete(95, ["first"], [])
            else:
                trips = complete(95, ["first", "future"], ["future"])
                case.assertTrue({"west_0", "east_0", "D_0"} <= trips["future"])
                case.assertTrue({"east_0", "D_0"} <= trips["first"])
                case.assertEqual("west_0" in trips["first"], not late)
        elif kind == "past":
            api.simulationStep(31)
            before = api.getVehicleFrame().vehicles
            case.assertEqual(before[0].laneID, "D_0")
            edit("gone")
            case.assertEqual(api.getVehicleFrame().vehicles, before)
            case.assertEqual(v.getRoute("first"), ("A", "B", "D"))
            case.assertEqual(v.getRouteIndex("first"), 2)
            edit("open")
            case.assertEqual(keys(), first_keys)
            complete(90, ["first", "future"], [])
        elif kind == "signals":
            lights = api.trafficlight
            case.assertEqual(lights.getIDList(), ())
            clock.saveState("initial.xml")
            edit("signal")
            case.assertEqual(lights.getIDList(), ("a",))
            api.simulationStep(3)
            switch = lights.getNextSwitch("a")
            edit("signal-extra")
            case.assertEqual(lights.getNextSwitch("a"), switch)
            edit("retimed")
            case.assertNotEqual(lights.getNextSwitch("a"), switch)
            snapshot = (lights.getRedYellowGreenState("a"), lights.getNextSwitch("a"))
            clock.saveState("tls.xml")
            edit("open")
            case.assertEqual(lights.getIDList(), ())
            clock.loadState("tls.xml")
            case.assertEqual((lights.getRedYellowGreenState("a"), lights.getNextSwitch("a")), snapshot)
            edit("retimed-extra")
            case.assertEqual((lights.getRedYellowGreenState("a"), lights.getNextSwitch("a")), snapshot)
            clock.loadState("initial.xml")
            case.assertEqual(lights.getIDList(), ())
            edit("signal")
            complete(105, ["first", "future"], ["future"])
        elif kind == "roam":
            row = edit("loop", True)
            case.assertEqual(row["circulating"], 1)
            case.assertEqual(v.getRoute("first"), ("A", "E", "F", "A", "D"))
            api.simulationStep(24)
            case.assertEqual(v.getRoadID("first"), "E")
            clock.saveState("loop.xml")
            edit("joined", True)
            case.assertEqual(v.getRoute("first"), ("A", "E", "F", "A", "C", "D"))
            path = complete(120, ["first", "future"], ["future"])
            case.assertTrue({"F_0", "A_0", "C_0", "D_0"} <= path["first"])
            clock.loadState("loop.xml")
            api.simulationStep(75)
            case.assertEqual(v.getRoadID("first"), "A")
            case.assertEqual(v.getSpeed("first"), 0)
            edit("joined")
            complete(160, ["first", "future"], ["future"])
        elif kind == "blocked":
            row = edit("cut")
            case.assertEqual(row["waiting"], 1)
            v.add("new", "od", typeID="car", depart="5")
            visited, dep, arr = {}, [], []
            watch(35, arr, dep, visited)
            case.assertEqual((dep, arr), ([], []))
            case.assertEqual(visited, {"first": {"A_0"}})
            case.assertEqual(v.getSpeed("first"), 0)
            case.assertEqual(len(api.getRoadWorkState()["holds"]), 3)
            v.remove("new")
            case.assertEqual(len(api.getRoadWorkState()["holds"]), 2)
            edit("gone")
            complete(100, ["first", "future"], ["future"])
        elif kind == "access":
            edit("extra")
            masked = {"B_0": ["bus"], "C_0": ["bus"]}
            preview = api.setLanePermissions(masked, expectedRevision=1, dryRun=True)
            case.assertEqual(preview["status"], "preview", preview)
            case.assertFalse(api.getRoadWorkState()["accessPending"])
            result = api.setLanePermissions(masked, expectedRevision=1)
            case.assertEqual(result["status"], "published", result)
            case.assertTrue(api.getRoadWorkState()["accessPending"])
            clock.saveState("rules.xml")
            api.simulationStep(31)
            case.assertEqual(len(api.getRoadWorkState()["holds"]), 2)
            case.assertEqual(v.getSpeed("first"), 0)
            reopened = api.restoreLaneOverrides(["C_0"], expectedRevision=2)
            case.assertEqual(reopened["status"], "published", reopened)
            api.simulationStep()
            case.assertEqual(api.getRoadWorkState()["holds"], [])
            case.assertEqual(v.getRoute("first"), ("A", "C", "D"))
            changed = edit("gone")
            case.assertEqual(changed["retiredOverrides"], ["B_0"])
            edit("open")
            case.assertIn("passenger", api.lane.getAllowed("B_0"))
            clock.loadState("rules.xml")
            api.restoreLaneOverrides(["B_0", "C_0"], expectedRevision=2)
            api.simulationStep()
            case.assertEqual(v.getRoute("first"), ("A", "B", "D"))
            case.assertEqual(api.getRoadWorkState()["holds"], [])
            api.lane.setAllowed("B_0", ["bus"])
            api.simulationStep()
            case.assertEqual(v.getRoute("first"), ("A", "C", "D"))
            complete(90, ["first", "future"], ["future"])
        elif kind in ("noGoal", "noOrigin"):
            edit(kind)
            case.assertNotIn("od", api.route.getIDList())
            with case.assertRaises(TraCIException):
                api.route.add("od", ["B", "D" if kind == "noOrigin" else "B"])
            api.simulationStep(28)
            case.assertEqual(clock.getMinExpectedNumber(), 2)
            case.assertEqual(len(api.getRoadWorkState()["holds"]), 2)
            clock.saveState("missing.xml")
            clock.loadState("missing.xml")
            edit("open")
            case.assertEqual(api.route.getEdges("od"), ("A", "D"))
            complete(100, ["first", "future"], ["future"])
        else:
            raise AssertionError(kind)
    finally:
        api.close()


def static_queries():
    import libsumo as api

    case = unittest.TestCase()
    ids = [f"t{i:03d}" for i in range(50)]
    Path("clients.xml").write_text(
        '<routes><vType id="car" speedDev="0" sigma="0"/><route id="via" edges="A B D"/>' +
        ''.join(f'<vehicle id="{name}" type="car" route="via" depart="{10 if i else 0}"/>'
                for i, name in enumerate(ids)) + '</routes>')
    api.start(["sumo", "-n", "extra.xml", "-r", "clients.xml", "--step-length", "0.2",
               "--route-steps", "0", "--weights.random-factor", "4"])
    try:
        def choose():
            for i in ids:
                api.vehicle.rerouteTraveltime(i, currentTravelTimes=False)
            return [api.vehicle.getRoute(i) for i in ids]

        api.simulationStep()
        before = choose()
        case.assertEqual(len(set(before)), 2)
        keys = api.getRoadWorkState(includeRoads=True)["roadKeys"]
        case.assertEqual(keys["side"], 0)
        for rev, name in enumerate(("open", "extra", "open")):
            row = api.publishNetwork(name + ".xml", expectedRevision=rev, live=True)
            case.assertEqual(row["status"], "published", row)
            current = api.getRoadWorkState(includeRoads=True)["roadKeys"]
            case.assertEqual(current, {k: i for k, i in keys.items() if name == "extra" or k != "side"})
            case.assertEqual(choose(), before)
    finally:
        api.close()


def junction_owner():
    import libsumo as api
    from concurrent.futures import ThreadPoolExecutor

    case = unittest.TestCase()
    api.start(["sumo", "-n", "main.xml", "-r", "one.xml", "--step-length", "0.1",
               "--time-to-teleport", "2", "--threads", "4", "--no-step-log"])
    try:
        car = api.vehicle
        with ThreadPoolExecutor(max_workers=1) as executor:
            draft = api.precompileNetwork("bypass.xml", executor=executor, native=True)
            for _ in range(260):
                api.simulationStep()
                if car.getLaneID("now").startswith(":a_"):
                    break
            case.assertTrue(car.getLaneID("now").startswith(":a_"))
            before = api.getVehicleFrame().vehicles[0]
            distance = car.getDistance("now")
            draft.result(timeout=15)
            trial = api.publishNetwork("bypass.xml", expectedRevision=0, live=True, dryRun=True)
            case.assertEqual(trial["status"], "preview", trial)
            case.assertTrue(trial.get("preloaded"))
            case.assertEqual(api.getVehicleFrame().vehicles, (before,))
            row = api.publishNetwork("bypass.xml", expectedRevision=0, live=True)
            case.assertEqual(row["status"], "published", row)
            case.assertEqual(row["demandMigration"]["displaced"], 1)
        case.assertEqual(api.getVehicleFrame().vehicles, ())
        api.simulation.saveState("mid-turn.xml")

        def finish():
            seen = []
            for _ in range(600):
                api.simulationStep()
                case.assertEqual(api.simulation.getStartingTeleportNumber(), 0)
                if api.simulation.getArrivedIDList():
                    case.assertEqual(api.simulation.getArrivedIDList(), ("now",))
                    break
                sample = api.getVehicleFrame().vehicles[0]
                case.assertEqual(sample.slot, before.slot)
                seen.append((sample.laneID, sample.lanePosition, sample.speed, car.getDistance("now")))
            case.assertEqual(api.simulation.getMinExpectedNumber(), 0)
            case.assertEqual(seen[0][0], "C_0")
            case.assertAlmostEqual(seen[0][3], distance)
            case.assertTrue(any(lane == "D_0" for lane, *_ in seen))
            return seen

        actual = finish()
        api.simulation.loadState("mid-turn.xml")
        case.assertEqual(finish(), actual)
    finally:
        api.close()


class Fixtures(unittest.TestCase):
    def test_turn_edit_preserves_independent_merge_rules(self):
        for variant in ("open", "turn", "closed", "noOrigin"):
            graph = ET.fromstring(roads(variant))
            self.assertEqual([c.get("state") for c in graph.findall("connection[@to='D']")], ["M", "m"])
            rows = graph.findall("junction[@id='b']/request")
            self.assertEqual([(r.get("foes"), r.get("response")) for r in rows], [("10", "00"), ("01", "01")])


class LiveRoads(unittest.TestCase):
    def setUp(self):
        root = tempfile.TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.d = Path(root.name)
        fixture(self.d)
        self.env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                        PSIM2_CACHE_DIR=str(self.d / "cache"))

    def launch(self, body, plan, threads=1, *flags, teleport="2"):
        (self.d / "plan").write_text(plan)
        (self.d / "vehicles.xml").write_text(
            '<routes><vType id="car" speedDev="0" sigma="0"/>' + body + '</routes>')
        args = [LAUNCH, "-n", "open.xml", "-r", "vehicles.xml", "--step-length", "0.2", "--end", "125",
                "--threads", str(threads), "--no-step-log", "--device.rerouting.period", "2",
                "--time-to-teleport", teleport, "--psim2.net-updates", "plan", "--tripinfo-output", "info.xml",
                "--vehroute-output", "routes.xml", "--fcd-output", "fcd.xml", *flags]
        result = subprocess.run(args, env=self.env, cwd=self.d, timeout=50, capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr[-1300:])
        rows = [json.loads(line) for line in (self.d / "plan.jsonl").read_text().splitlines()]
        info = [v.attrib for v in ET.parse(self.d / "info.xml").iter("tripinfo")]
        frames = [(float(t.get("time")), v.get("id"), v.get("lane"), v.get("pos"), v.get("speed"))
                  for t in ET.parse(self.d / "fcd.xml").iter("timestep") for v in t]
        return rows, info, frames, (self.d / "routes.xml").read_bytes()

    @unittest.skipUnless(SUMO, "requires SUMO")
    def test_signal_wait_is_an_ordinary_timeout(self):
        signal = ET.parse(self.d / "signal.xml")
        for node, x in zip(signal.iter("junction"), (0, 150, 250, 350)):
            node.attrib.update(x=str(x), y="0", shape=f"{x},0")
        signal.write(self.d / "light.xml")
        (self.d / "cars.xml").write_text(
            '<routes><vType id="car" speedDev="0" sigma="0"/>'
            '<trip id="first" type="car" depart="0" from="A" to="D"/>'
            '<trip id="future" type="car" depart="25" from="A" to="D"/></routes>')

        def sample(app, timeout):
            cmd = [app, "-n", "light.xml", "-r", "cars.xml", "--step-length", "0.2",
                   "--time-to-teleport", timeout, "--no-step-log", "--end", "105", "--tripinfo-output", "trips.xml"]
            r = subprocess.run(cmd, cwd=self.d, env=self.env, text=True, capture_output=True, timeout=35)
            self.assertEqual(r.returncode, 0, r.stderr)
            return ("Teleporting vehicle" in r.stderr,
                    [(v.get("id"), v.get("arrival"), v.get("waitingTime"))
                     for v in ET.parse(self.d / "trips.xml").iter("tripinfo")])

        for limit in ("2", "30"):
            expected = sample(SUMO, limit)
            self.assertEqual(expected[0], limit == "2")
            self.assertEqual(sample(LAUNCH, limit), expected)

    def test_occupied_cut_and_cross_thread_restore(self):
        body = ('<trip id="first" type="car" depart="0" from="A" to="D"/>'
                '<trip id="later" type="car" depart="26" from="A" to="D"/>')
        plan = ("21 0 dryLive cut.xml\n21 0 live cut.xml\n"
                "28 0 live open.xml\n36 1 live gone.xml\n")
        run = self.launch(body, plan, 1, "--save-state.times", "20,30",
                          "--save-state.files", "before.xml.gz,cut.xml.gz")
        rows, info, frames, history = run
        self.assertEqual([r["status"] for r in rows], ["preview", "published", "rejected", "published"], rows)
        self.assertEqual(rows[0]["demandMigration"], rows[1]["demandMigration"])
        self.assertEqual(rows[1]["demandMigration"]["displaced"], 1)
        self.assertFalse(any(21 <= f[0] < 36 for f in frames))
        self.assertEqual({v["id"] for v in info}, {"first", "later"})
        self.assertEqual(len(info), 2)
        first = next(v for v in info if v["id"] == "first")
        self.assertEqual(first["depart"], "0.00")
        self.assertGreaterEqual(float(first["waitingTime"]), 15)
        self.assertGreaterEqual(float(next(v for v in info if v["id"] == "later")["depart"]), 36)
        self.assertIn(b'A B C D', history)
        self.assertTrue(all("C_0" in {r[2] for r in frames if r[1] == v["id"]} for v in info))
        self.assertEqual(self.launch(body, plan, 6), run)
        for cut, checkpoint in [(20, "before.xml.gz"), (30, "cut.xml.gz")]:
            tail = self.launch(body, plan, 4, "--load-state", checkpoint)
            self.assertEqual(tail, ([r for r in rows if r["timeMs"] >= cut * 1000], info,
                                    [f for f in frames if f[0] >= cut], history))

    def test_shared_route_and_occupied_bypass(self):
        body = ('<route id="shared" edges="A B D"/>'
                '<vehicle id="v" type="car" depart="0" route="shared"/>'
                '<vehicle id="other" type="car" depart="0" departPos="44.9">'
                '<route edges="C D"/><stop lane="C_0" endPos="45" until="32"/></vehicle>'
                '<vehicle id="next" type="car" depart="24" route="shared"/>')
        rows, info, frames, _ = self.launch(body, "21 0 live gone.xml\n", 4)
        self.assertEqual(rows[0]["status"], "published", rows)
        self.assertCountEqual([v["id"] for v in info], ["v", "other", "next"])
        by_time = {}
        for t, v, lane, pos, speed in frames:
            if lane == "C_0":
                by_time.setdefault(t, []).append(float(pos))
        self.assertTrue(any(len(q) > 1 for q in by_time.values()))
        for t, q in by_time.items():
            q.sort()
            self.assertTrue(all(y - x >= 7.49 for x, y in zip(q, q[1:])), (t, q))

    @unittest.skipUnless(LIB.is_file() and SUMO, "requires netconvert and the in-process library")
    def test_dismantle_occupied_internal_turn(self):
        reference_scene(self.d)
        (self.d / "one.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>'
                                        '<trip id="now" type="car" depart="0" from="A" to="D"/></routes>')
        for path, attr in (("edges.xml", "id"), ("turns.xml", "from")):
            tree = ET.parse(self.d / path)
            root = tree.getroot()
            for elem in list(root):
                if elem.get(attr) == "B" or elem.get("to") == "B":
                    root.remove(elem)
            tree.write(self.d / path)
        subprocess.run([Path(SUMO).with_name("netconvert"), "-n", "nodes.xml", "-e", "edges.xml", "-x", "turns.xml",
                        "-o", "bypass.xml", "--offset.disable-normalization", "--no-turnarounds"],
                       cwd=self.d, check=True, timeout=30, stdout=subprocess.DEVNULL)
        p = subprocess.run([sys.executable, Path(__file__).resolve(), "junction"], env=self.env, cwd=self.d,
                           capture_output=True, text=True, timeout=55)
        self.assertEqual(p.returncode, 0, p.stderr[-1600:])

    def test_reentry_waits_for_real_space(self):
        # Fill the bypass with stopped cars spaced just above minGap.
        # No incoming car fits until the front of this queue moves.
        body = '<vehicle id="work" type="car" depart="0"><route edges="A B D"/></vehicle>'
        for i in reversed(range(16)):
            pos = 5.1 + i * 7.6
            body += (f'<vehicle id="q{i}" type="car" depart="0" departPos="{pos:.1f}" departSpeed="0">'
                     f'<route edges="C D"/><stop lane="C_0" endPos="{pos+.1:.1f}" until="32"/></vehicle>')
        rows, info, frames, _ = self.launch(body, "21 0 live gone.xml\n", 4, teleport="120")
        self.assertEqual(rows[0]["status"], "published", rows)
        self.assertEqual(rows[0]["demandMigration"]["displaced"], 1)
        self.assertEqual(len(info), 17)
        self.assertEqual(len({v["id"] for v in info}), 17)
        self.assertEqual(sum(t == 20 and lane == "C_0" for t, _, lane, *_ in frames), 16)
        self.assertFalse(any(21 <= t < 32 and v == "work" for t, v, *_ in frames))
        self.assertTrue(any(t >= 32 and v == "work" and lane == "C_0" for t, v, lane, *_ in frames))
        self.assertGreaterEqual(float(next(r for r in info if r["id"] == "work")["waitingTime"]), 11)

    def test_stable_random_route_keys(self):
        body = ''.join(f'<trip type="car" id="v{i}" from="A" to="D" depart="{4*i}"/>' for i in range(16))
        flags = ("--weights.random-factor", "3", "--seed", "71")
        reference = self.launch(body, "", 1, *flags)
        plan = "1 0 live extra.xml\n6 1 live open.xml\n12 2 live extra.xml\n40 3 live open.xml\n"
        edited = self.launch(body, plan, 6, *flags)
        self.assertEqual([r["status"] for r in edited[0]], ["published"] * 4, edited[0])
        self.assertEqual(edited[1:], reference[1:])

    @unittest.skipUnless(LIB.is_file(), "requires the in-process library")
    def test_static_queries_preserve_costs_after_removing_road_zero(self):
        p = subprocess.run([sys.executable, Path(__file__).resolve(), "static"], env=self.env,
                           cwd=self.d, capture_output=True, text=True, timeout=40)
        self.assertEqual(p.returncode, 0, p.stderr[-1600:])

    @unittest.skipUnless(LIB.is_file(), "requires the in-process library")
    def test_client_edits(self):
        for kind in ("turn", "occupied", "cancel", "restore", "past", "blocked", "roam", "noGoal", "noOrigin",
                     "signals", "access", "split", "late-split", "merged"):
            with self.subTest(kind=kind):
                r = subprocess.run([sys.executable, Path(__file__).resolve(), "client", kind], env=self.env,
                                   cwd=self.d, capture_output=True, text=True, timeout=60)
                self.assertEqual(r.returncode, 0, r.stderr[-1800:])


if __name__ == "__main__":
    if sys.argv[1:2] == ["client"]:
        owner(sys.argv[2])
    elif sys.argv[1:] == ["junction"]:
        junction_owner()
    elif sys.argv[1:] == ["static"]:
        static_queries()
    else:
        unittest.main()
