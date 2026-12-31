"""Signals, crossings, neighbours and transfer events in an actual embedded session."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_live_roads import fixture
from test_measurements import SUMO
from test_net_updates import LIB, ROOT, add_side_road


def intersection():
    from city import RoadPlan
    plan = RoadPlan()
    plan.junction("mid", 0, 0, kind="traffic_light")
    for name, x, y in (("w", -140, 0), ("e", 140, 0), ("n", 0, 140), ("s", 0, -140)):
        plan.junction(name, x, y)
        profile = [{"allow": ["pedestrian"], "width": 2},
                   {"allow": ["passenger", "bus", "truck"], "width": 3.2},
                   {"allow": ["passenger"], "width": 3.25, "changeRight": ["passenger"]}]
        plan.road(name + "i", name, "mid", speed=13, lanes=profile)
        plan.road(name + "o", "mid", name, speed=13, lanes=profile)
    plan.crossing("north", "mid", ["ni", "no"], width=4)
    return plan


def frame(api):
    return api.getMobilityFrame(includeRoutes=True, includeContext=True, includeInfrastructure=True)


def crossings(api, check):
    plan = intersection()
    xml = plan.compile()
    destination = ET.fromstring(xml).find("edge[@id='ni']/lane")
    start = float(destination.get("length")) - 6
    Path("town.xml").write_text(xml)
    Path("types.xml").write_text('<routes><vType id="walker" vClass="pedestrian" speedDev="0"/></routes>')
    api.start(["sumo", "-n", "town.xml", "-r", "types.xml", "--step-length", "0.2",
               "--pedestrian.striping.dawdling", "0", "--no-step-log"])
    result = api.publishNetwork(xml, expectedRevision=0, live=True)
    check.assertEqual(result["status"], "published", result)
    task = {"id": "visitor", "kind": "walk", "type": "walker", "from": "ni", "to": "no",
            "departPos": start, "arrivalPos": 10}
    receipt = api.submitTrips([task], expectedRevision=1)
    check.assertEqual(receipt["rows"][0]["status"], "accepted", receipt)
    seen = set()
    extended = False
    for _ in range(900):
        api.simulationStep()
        now = frame(api)
        if not now["people"]:
            break
        person = now["people"][0]
        seen.add(person["pose"]["edge"])
        signal, = now["signals"]
        check.assertTrue(any(c["crossing"] for c in signal["movements"]))
        for move in signal["movements"]:
            check.assertEqual(signal["state"][move["group"]], move["state"])
        if not extended and person["pose"]["edge"].startswith(":mid_c"):
            plan.remove_crossing("north")
            rejected = api.publishNetwork(plan.compile(), expectedRevision=1, live=True)
            check.assertEqual(rejected["status"], "rejected", rejected)
            check.assertEqual(frame(api), now)
            reply = api.publishNetwork(add_side_road(xml), expectedRevision=1, live=True)
            check.assertEqual(reply["status"], "published", reply)
            check.assertEqual(frame(api)["people"], now["people"])
            api.simulation.saveState("cross.xml")
            extended = True
    check.assertTrue(extended, seen)
    check.assertIn("no", seen)
    check.assertEqual(api.simulation.getMinExpectedNumber(), 0)
    arrival = api.simulation.getTime()
    api.simulation.loadState("cross.xml")
    api.simulationStep(arrival - .2)
    check.assertEqual(len(frame(api)["people"]), 1)
    api.simulationStep()
    check.assertEqual(api.simulation.getMinExpectedNumber(), 0)


def traffic(api, check):
    from traci.exceptions import FatalTraCIError
    fixture(Path.cwd())
    api.start(["sumo", "-n", "signal.xml", "-r", "types.xml", "--step-length", "0.2",
               "--time-to-teleport", "2", "--no-step-log"])
    # An explicit route fixes the turn. Independently check world position
    # and speed with the original vehicle domain and with adjacent vehicles.
    api.route.add("curve", ["A", "C", "D"])
    for name, start in (("lead", "98"), ("rear", "73")):
        api.vehicle.add(name, "curve", typeID="car", departPos=start, departSpeed="5")
    api.simulationStep()
    compact = api.getMobilityFrame()
    check.assertNotIn("signals", compact)
    check.assertNotIn("driving", compact["vehicles"][0])
    previous = {}
    for _ in range(3):
        current = frame(api)
        check.assertEqual(api.getMobilityFrame(), compact)
        signal, = current["signals"]
        check.assertEqual((signal["id"], signal["phase"], signal["state"]), ("a", 0, "Gr"))
        cars = {c["id"]: c for c in current["vehicles"]}
        visible = api.getVehicleFrame(bounds=(90, -1, 120, 1))
        lead, = visible.vehicles
        check.assertEqual(lead.id, "lead")
        focused = api.getMobilityDetails(visible, vehicleSlots=[lead.slot], includeRoutes=True)
        # The off-camera rear car still affects the gap to this car.
        check.assertEqual(focused["vehicles"], [cars["lead"]])
        check.assertEqual(focused["people"], [])
        clock = api.getMobilityClock()
        view = api.getMobilityDetails(clock, vehicleSlots=[cars["rear"]["slot"], lead.slot], includeRoutes=True)
        check.assertEqual(view["vehicles"], [cars["rear"], cars["lead"]])
        signals_only = api.getMobilityDetails(clock, includeInfrastructure=True)
        check.assertEqual(signals_only["signals"], current["signals"])
        check.assertEqual(signals_only["vehicles"], [])
        with check.assertRaises(ValueError):
            api.getMobilityDetails(visible, vehicleSlots=[lead.slot, lead.slot])
        with check.assertRaises(ValueError):
            api.getMobilityDetails(visible, vehicleSlots=[2**31])
        with check.assertRaises(FatalTraCIError):
            api.getMobilityDetails(visible, vehicleSlots=[99])
        for name, other, key in (("lead", "rear", "follower"), ("rear", "lead", "leader")):
            driving = cars[name]["driving"]
            neighbour = driving[key]
            check.assertEqual(neighbour["id"], other)
            check.assertAlmostEqual(neighbour["speed"], api.vehicle.getSpeed(other))
            check.assertAlmostEqual(neighbour["gap"], api.vehicle.getLanePosition("lead") -
                                    api.vehicle.getLanePosition("rear") - api.vehicle.getLength("lead"))
            check.assertAlmostEqual(neighbour["gapAfterMin"], neighbour["gap"] - 2.5)
            check.assertEqual(driving["jamTimeoutMs"], 2000)
            if name in previous:
                check.assertAlmostEqual(driving["previousSpeed"], previous[name])
                check.assertAlmostEqual(driving["acceleration"], (api.vehicle.getSpeed(name) - previous[name]) / .2)
            previous[name] = api.vehicle.getSpeed(name)
            j = driving["junction"]
            check.assertEqual((j["id"], j["turn"], j["signal"], j["group"], j["state"]), ("a", "r", "a", 1, "r"))
            check.assertAlmostEqual(j["distance"], 150 - api.vehicle.getLanePosition(name))
        lights = cars["lead"]["driving"]["lampHints"]
        check.assertEqual(lights["right"], current["timeMs"] > 200)
        check.assertFalse(lights["left"])
        api.simulationStep()
        with check.assertRaisesRegex(FatalTraCIError, "stale"):
            api.getMobilityDetails(visible, vehicleSlots=[lead.slot])
        compact = api.getMobilityFrame()


def transfers(api, check):
    from traci.exceptions import FatalTraCIError
    fixture(Path.cwd())
    api.start(["sumo", "-n", "signal.xml", "-r", "types.xml", "--step-length", "0.2",
               "--time-to-teleport", "2", "--no-step-log"])
    api.route.add("direct", ["A", "B", "D"])
    api.vehicle.add("car", "direct", typeID="car", departSpeed="avg")
    api.simulationStep(6)
    api.simulation.saveState("before.xml")
    old = api.getMobilityClock()
    first = api.getTransferEvents()
    check.assertEqual((first["latest"], first["events"], first["missed"]), (0, [], 0))
    brakes = False
    while api.simulation.getTime() < 24:
        api.simulationStep()
        for v in frame(api)["vehicles"]:
            if v.get("driving"):
                brakes |= v["driving"]["lampHints"]["brake"]
    check.assertTrue(brakes)
    changes = api.getTransferEvents(epoch=first["epoch"])
    check.assertEqual([e["event"] for e in changes["events"]], ["start", "reinserted"], changes)
    check.assertEqual([e["sequence"] for e in changes["events"]], [1, 2])
    check.assertEqual(changes["events"][0]["id"], "car")
    check.assertGreaterEqual(changes["events"][0]["waitingMs"], 2000)
    check.assertNotEqual(changes["events"][0]["reason"], "road-work")
    check.assertEqual(api.getTransferEvents(after=2, epoch=first["epoch"])["events"], [])
    with check.assertRaises(FatalTraCIError):
        api.getTransferEvents(after=2)
    api.simulation.loadState("before.xml")
    with check.assertRaisesRegex(FatalTraCIError, "stale"):
        api.getMobilityDetails(old, vehicleSlots=[0])
    with check.assertRaises(FatalTraCIError):
        api.getTransferEvents(epoch=first["epoch"])
    check.assertEqual(api.getTransferEvents()["latest"], 0)
    api.simulationStep(24)
    check.assertEqual(api.getTransferEvents()["events"], changes["events"])


def works(api, check):
    from traci.exceptions import FatalTraCIError
    fixture(Path.cwd())
    api.start(["sumo", "-n", "open.xml", "-r", "types.xml", "--step-length", "0.2", "--no-step-log"])
    result = api.publishNetwork("open.xml", expectedRevision=0, live=True)
    check.assertEqual(result["status"], "published", result)
    car = {"id": "travel", "type": "car", "from": "A", "to": "D", "departLane": 0, "departSpeed": 5.}
    response = api.submitTrips([dict(car, id="invalid", departLane=9),
                                dict(car, id="bad", departSpeed="-2"), car], expectedRevision=1)
    check.assertEqual([r["status"] for r in response["rows"]], ["rejected", "rejected", "accepted"])
    api.simulationStep()
    check.assertEqual(frame(api)["vehicles"][0]["pose"]["speed"], 5.)
    api.simulationStep(21)
    old, = frame(api)["vehicles"]
    anchor = api.getMobilityClock()
    check.assertEqual(old["lane"], "B_0")
    with check.assertRaises(ValueError):
        api.publishNetwork("cut.xml", expectedRevision=1, includeJourneyDetails=False)
    counts = None
    # Exercise both directions of preview reuse. A compact plan cannot
    # stand in for a detailed request, even at the same step and version.
    for dry, detailed in ((True, False), (True, True), (False, False)):
        result = api.publishNetwork("cut.xml", expectedRevision=1, live=True, dryRun=dry,
                                    includePhysicalDetails=False, includeJourneyDetails=detailed)
        check.assertEqual(result["status"], "preview" if dry else "published", result)
        check.assertEqual(api.getTransferEvents()["latest"], int(not dry))
        migration = result["demandMigration"]
        check.assertEqual(migration["journeyCount"], 1)
        check.assertEqual(migration["journeyDetails"], detailed)
        check.assertEqual(len(migration["vehicles"]), int(detailed))
        if detailed:
            check.assertEqual(migration["vehicles"][0]["id"], "travel")
        shared = {k: v for k, v in migration.items() if k not in ("journeyDetails", "vehicles")}
        if counts is not None:
            check.assertEqual(counts, shared)
        counts = shared
        if dry:
            check.assertEqual(api.getMobilityDetails(anchor, vehicleSlots=[old["slot"]],
                                                     includeRoutes=True)["vehicles"], [old])
    with check.assertRaisesRegex(FatalTraCIError, "stale"):
        api.getMobilityDetails(anchor, vehicleSlots=[old["slot"]])
    waiting, = frame(api)["vehicles"]
    check.assertEqual(waiting["state"], "relocating")
    check.assertIsNone(waiting["pose"])
    check.assertEqual(api.getMobilityDetails(api.getMobilityClock(), vehicleSlots=[old["slot"]],
                                             includeRoutes=True)["vehicles"], [waiting])
    check.assertNotIn("driving", waiting)
    api.simulationStep(35)
    result = api.publishNetwork("gone.xml", expectedRevision=2, live=True)
    check.assertEqual(result["status"], "published", result)
    api.simulationStep()
    back, = frame(api)["vehicles"]
    check.assertEqual((back["slot"], back["lane"]), (old["slot"], "C_0"))
    check.assertGreater(back["segment"], old["segment"])
    events = api.getTransferEvents()["events"]
    check.assertEqual([(e["reason"], e["event"], e["revision"]) for e in events],
                      [("road-work", "start", 2), ("road-work", "reinserted", 3)])
    check.assertEqual(back["driving"]["teleports"], 0)


def one_way(api, check):
    fixture(Path.cwd())
    api.start(["sumo", "-n", "open.xml", "-r", "types.xml", "--step-length", "0.2", "--no-step-log"])
    check.assertEqual(api.publishNetwork("open.xml", expectedRevision=0, live=True)["status"], "published")
    tasks = [{"id": "explicit", "type": "car", "from": "A", "to": "A", "departPos": 80, "arrivalPos": 30},
             {"id": "base", "type": "car", "from": "A", "to": "A", "arrivalPos": 2}]
    check.assertTrue(all(r["status"] == "unreachable" for r in api.planRoutes(tasks, expectedRevision=1)["rows"]))
    check.assertTrue(all(r["status"] == "accepted" for r in api.submitTrips(tasks, expectedRevision=1)["rows"]))
    api.simulationStep(5)
    check.assertEqual(api.simulation.getMinExpectedNumber(), 2)
    check.assertEqual(len(api.getRoadWorkState()["holds"]), 2)
    check.assertEqual(api.getVehicleFrame().vehicles, ())
    api.simulation.saveState("one-way.xml")
    for replay in (False, True):
        if replay:
            api.simulation.loadState("one-way.xml")
        result = api.publishNetwork("joined.xml", expectedRevision=1, live=True)
        check.assertEqual(result["status"], "published", result)
        expected = ["A", "E", "F", "A"]
        check.assertTrue(all(r["edges"] == expected for r in api.planRoutes(tasks, expectedRevision=2)["rows"]))
        api.simulationStep(8)
        check.assertEqual([v["route"] for v in frame(api)["vehicles"]], [expected, expected])
        api.simulationStep(95)
        finished = api.getMobilityFrame(includeFinished=True)["vehicles"]
        check.assertEqual(len(finished), 2)
        check.assertTrue(all(v["state"] == "arrived" and v["arrivedMs"] > 30000 for v in finished))


def scheduled_speed(api, check):
    fixture(Path.cwd())
    api.start(["sumo", "-n", "open.xml", "-r", "types.xml", "--step-length", "0.2", "--no-step-log"])
    check.assertEqual(api.publishNetwork("open.xml", expectedRevision=0, live=True)["status"], "published")
    trip = {"id": "scheduled", "type": "car", "from": "A", "to": "D", "departSpeed": 9, "departMs": 2000}
    rows = api.submitTrips([dict(trip, id="too-fast", departSpeed=25), trip], expectedRevision=1)["rows"]
    check.assertEqual(rows[0]["reason"], "departure-above-limit")
    check.assertEqual(rows[1]["slot"], 0)
    api.lane.setMaxSpeed("A_0", 4)
    api.simulationStep(2.2)
    car, = frame(api)["vehicles"]
    check.assertEqual((car["id"], car["departedMs"], car["pose"]["speed"]), ("scheduled", 2000, 4.))
    api.simulationStep(95)
    check.assertEqual(api.simulation.getMinExpectedNumber(), 0)


def regulate(api, check, *, detour=False, left=False):
    plan = intersection()
    plan.left_hand = left
    if detour:
        plan.road("back", "e", "s", speed=12, lanes=[{"allow": ["passenger"]}])
    xml = plan.compile()
    check.assertEqual(ET.fromstring(xml).get("lefthand", "false"), "true" if left else "false")
    Path("town.xml").write_text(xml)
    Path("driver.xml").write_text(
        '<routes><vType id="car" speedDev="0" sigma="0"/>'
        '<trip id="driver" type="car" depart="0" from="wi" to="no"/></routes>')
    api.start(["sumo", "-n", "town.xml", "-r", "driver.xml", "--threads", "4", "--step-length", "0.2",
               "--time-to-teleport", "240" if detour else "2", "--no-step-log"])
    api.simulationStep(1)
    original, = frame(api)["vehicles"]
    check.assertEqual(original["route"], ["wi", "no"])
    reply = api.publishNetwork(plan.prohibit("wi", "no").compile(), expectedRevision=0, live=True)
    check.assertEqual(reply["status"], "published", reply)
    changed = frame(api)
    controller, = changed["signals"]
    check.assertFalse(any(m["from"].startswith("wi_") and m["to"].startswith("no_")
                          for m in controller["movements"]))
    check.assertTrue(any(m["crossing"] for m in controller["movements"]))
    driver, = changed["vehicles"]
    check.assertEqual(driver["slot"], original["slot"])
    if detour:
        check.assertEqual(driver["route"], ["wi", "eo", "back", "si", "no"])
        seen = set()
        while api.simulation.getTime() < 240 and api.simulation.getMinExpectedNumber():
            api.simulationStep()
            for row in frame(api)["vehicles"]:
                seen.add(row["pose"]["edge"])
        check.assertTrue(set(driver["route"]) <= seen)
        check.assertEqual(api.getTransferEvents()["events"], [])
        check.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        return
    check.assertEqual(driver["state"], "waiting-road")
    api.simulationStep(14)
    check.assertEqual(api.getTransferEvents()["events"], [])
    paused = frame(api)["vehicles"][0]["driving"]
    check.assertGreater(paused["waitingMs"], 2000)
    check.assertEqual(paused["jamWaitingMs"], 0)
    reply = api.publishNetwork(xml, expectedRevision=1, live=True)
    check.assertEqual(reply["status"], "published", reply)
    check.assertEqual(api.getRoadWorkState()["holds"], [])
    api.simulation.saveState("reconnected.xml")
    for again in (False, True):
        if again:
            api.simulation.loadState("reconnected.xml")
        resumed = frame(api)["vehicles"][0]["driving"]
        check.assertEqual(resumed["waitingMs"], paused["waitingMs"])
        check.assertEqual(resumed["jamWaitingMs"], 0)
        api.simulationStep(16)
        check.assertEqual(api.getTransferEvents()["events"], [])
        api.simulationStep(150)
        check.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        check.assertTrue(all(e["timeMs"] >= 16000 for e in api.getTransferEvents()["events"]))


def left_hand_detour(api, check):
    regulate(api, check, detour=True, left=True)


def train(api, check):
    from city import RoadPlan
    p = RoadPlan()
    p.junction("west", 0, 0).junction("block", 250, 0, kind="rail_signal").junction("east", 520, 0)
    p.road("section.1", "west", "block", speed=20, lanes=[{"allow": ["rail"]}])
    p.road("section.2", "block", "east", speed=20, lanes=[{"allow": ["rail"]}])
    xml = p.compile()
    Path("rail.xml").write_text(xml)
    Path("train.xml").write_text(
        '<routes><vType id="unit" vClass="rail" length="45" speedDev="0" sigma="0"/>'
        '<vehicle type="unit" line="R" id="train" depart="0" departSpeed="10">'
        '<route edges="section.1 section.2"/></vehicle></routes>')
    api.start(["sumo", "-n", "rail.xml", "-r", "train.xml", "--step-length", "0.5", "--no-step-log"])
    seen, held = set(), False
    for _ in range(180):
        api.simulationStep()
        obs = frame(api)
        if not obs["vehicles"]:
            break
        vehicle, = obs["vehicles"]
        check.assertEqual((vehicle["id"], vehicle["line"]), ("train", "R"))
        check.assertEqual(vehicle["route"], ["section.1", "section.2"])
        check.assertEqual(vehicle["lane"], api.vehicle.getLaneID("train"))
        seen.add(vehicle["pose"]["edge"])
        check.assertIn("block", {s["id"] for s in obs["railSignals"]})
        if not held and any("train" in r["trains"] for r in obs["occupiedRailRoutes"]):
            reply = api.publishNetwork(add_side_road(xml), expectedRevision=0, live=True)
            check.assertEqual(reply["status"], "rejected", reply)
            check.assertEqual(frame(api), obs)
            held = True
    check.assertTrue(held)
    check.assertTrue({"section.1", "section.2"} <= seen)
    check.assertEqual(api.simulation.getMinExpectedNumber(), 0)


def dispatch(api, check):
    import live_rail
    live_rail.setup(Path.cwd())
    api.start(["sumo", "-n", "rail.xml", "-a", "stops.xml", "-r", "types.xml", "--step-length", "0.5",
               "--threads", "4", "--no-step-log"])
    api.simulationStep(1)
    service, passenger = live_rail.requests()
    requests = [dict(service, id="reverse", edges=["up.b", "up.a"]),
                dict(service, id="missing", stops=["central", "absent"]), service, passenger]
    rows = api.submitTrips(requests, expectedRevision=0)["rows"]
    check.assertEqual([r["status"] for r in rows], ["rejected", "rejected", "accepted", "accepted"], rows)
    check.assertEqual([r.get("reason") for r in rows[:2]], ["disconnected-service", "unknown-stop"])
    check.assertEqual([r["slot"] for r in rows[2:]], [0, 0])
    api.simulationStep(2.5)
    first = frame(api)
    check.assertEqual(first["people"][0]["state"], "waiting-transit")
    check.assertEqual({b["id"]: b["waiting"] for b in first["stops"]}, {"central": 1, "terminal": 0})
    api.simulationStep(30)
    onboard = frame(api)
    check.assertEqual(onboard["people"][0]["vehicle"], "service.1")
    detail = api.getMobilityDetails(api.getMobilityClock(), personSlots=[0], vehicleSlots=[0], includeRoutes=True)
    check.assertEqual(detail["people"], onboard["people"])
    check.assertEqual(detail["vehicles"], onboard["vehicles"])
    check.assertEqual(onboard["vehicles"][0]["passengers"], 1)
    check.assertEqual(onboard["vehicles"][0]["nextStop"], "terminal")
    api.simulation.saveState("onboard.xml")

    def remainder():
        rows = []
        while api.simulation.getTime() < 120 and api.simulation.getMinExpectedNumber():
            api.simulationStep()
            row = api.getMobilityFrame(includeRoutes=True, includeContext=True,
                                       includeInfrastructure=True, includeFinished=True)
            row.pop("epoch")
            rows.append(row)
        return rows

    expected = remainder()
    check.assertTrue(any(f["occupiedRailRoutes"] for f in expected))
    check.assertEqual(expected[-1]["people"][0]["state"], "arrived")
    check.assertEqual(expected[-1]["vehicles"][0]["state"], "arrived")
    check.assertEqual(expected[-1]["people"][0]["arrivedMs"], 61000)
    check.assertEqual(expected[-1]["vehicles"][0]["arrivedMs"], 81500)
    api.simulation.loadState("onboard.xml")
    check.assertEqual(frame(api)["people"], onboard["people"])
    check.assertEqual(remainder(), expected)


def platform_access(api, check):
    import live_rail
    live_rail.setup(Path.cwd(), access=True)
    api.start(["sumo", "-n", "rail.xml", "-a", "stops.xml", "-r", "types.xml", "--step-length", "0.5",
               "--pedestrian.striping.dawdling", "0", "--threads", "4", "--no-step-log"])
    service, rider = live_rail.requests()
    rider.update({"from": "entry", "departPos": 117, "to": "exit", "arrivalPos": 155})
    rows = api.submitTrips([service, rider], expectedRevision=0)["rows"]
    check.assertEqual([r["status"] for r in rows], ["accepted", "accepted"], rows)
    activities = []
    while api.simulation.getTime() < 130 and api.simulation.getMinExpectedNumber():
        api.simulationStep()
        person, = api.getMobilityFrame(includePending=True, includeFinished=True)["people"]
        check.assertEqual(person["finalDestination"], "exit")
        if not activities or person["state"] != activities[-1]:
            activities.append(person["state"])
        if person["state"] == "riding":
            check.assertEqual(person["vehicle"], "service.1")
        if person["state"] == "walking":
            check.assertIn(person["pose"]["edge"], ("entry", "exit"))
    check.assertEqual(activities, ["scheduled", "walking", "transferring", "waiting-transit",
                                   "riding", "transferring", "walking", "arrived"])
    check.assertEqual(api.simulation.getMinExpectedNumber(), 0)


CASES = (traffic, transfers, works, crossings, regulate, left_hand_detour, train, dispatch, platform_access,
         one_way, scheduled_speed)


@unittest.skipUnless(SUMO, "requires SUMO and netconvert")
class Context(unittest.TestCase):
    def test_signal_bindings_and_prohibited_movements(self):
        sys.path.insert(0, str(ROOT / "experimental/inprocess"))
        try:
            p = intersection()
        finally:
            sys.path.pop(0)
        original = ET.fromstring(p.compile())
        groups = p.signal_groups(original, "mid")
        stages = [(float(v.get("duration")) + 2, v.get("state")) for v in original.find("tlLogic").iter("phase")]
        with self.assertRaises(ValueError):
            p.signal_cycle("mid", groups, [(10, "r")])
        with self.assertRaises(ValueError):
            p.crossing("overlap", "mid", ["no", "ni"])
        p.signal_cycle("mid", groups, stages, offset=4)
        retimed = ET.fromstring(p.compile()).find("tlLogic")
        self.assertEqual((float(retimed.get("offset")), float(retimed.find("phase").get("duration"))),
                         (4., stages[0][0]))
        p.prohibit("wi", "no")
        with self.assertRaisesRegex(ValueError, "movements changed"):
            p.compile()
        restricted = ET.fromstring(p.reset_cycle("mid").compile())
        connections = restricted.findall("connection[@from='wi']")
        self.assertEqual({c.get("to") for c in connections if c.get("fromLane") != "0"}, {"eo", "so"})
        self.assertTrue(any(c.get("to").startswith(":mid_w") for c in connections if c.get("fromLane") == "0"))
        self.assertIsNotNone(restricted.find("edge[@function='crossing']"))
        self.assertLess(len(p.signal_groups(restricted, "mid")), len(groups))
        p.prohibit("wi", "no", enabled=False)
        self.assertEqual(p.signal_groups(p.compile(), "mid"), groups)
        p.signal_cycle("mid", groups, [(20, "G" * len(groups))])
        with self.assertRaisesRegex(ValueError, "protected greens"):
            p.compile()

    def test_named_lanes_and_movement_attributes(self):
        sys.path.insert(0, str(ROOT / "experimental/inprocess"))
        try:
            p = intersection()
        finally:
            sys.path.pop(0)
        walk = {"allow": ["pedestrian"], "key": "foot"}
        through = {"allow": ["passenger", "bus"], "key": "through"}
        left = {"allow": ["passenger"], "key": "left"}
        p.section("wi", [walk, through, left])
        p.lane("wi", "through", speed=10, width=3.5, changeLeft=["passenger"])
        p.connections("wi", [("left", "no", 2), ("through", "eo", 1, {"visibility": 8, "keepClear": False})])
        root = ET.fromstring(p.compile())
        self.assertEqual(p.lane_ids()["wi"]["through"], "wi_1")
        self.assertEqual(float(root.find("edge[@id='wi']/lane[@id='wi_1']").get("speed")), 10)
        arrow = root.find("connection[@from='wi'][@to='eo']")
        self.assertIn(arrow.get("keepClear"), ("false", "0"))
        self.assertEqual(float(arrow.get("visibility")), 8)
        self.assertIsNotNone(root.find("connection[@from='wi'][@fromLane='0']"))
        p.section("wi", [walk, {"key": "bus", "allow": ["bus"]}, through, left])
        root = ET.fromstring(p.compile())
        self.assertEqual(p.lane_ids()["wi"]["through"], "wi_2")
        self.assertEqual(root.find("connection[@from='wi'][@to='eo']").get("fromLane"), "2")
        self.assertEqual(root.find("connection[@from='wi'][@to='no']").get("fromLane"), "3")
        p.section("wi", [walk, through])
        with self.assertRaisesRegex(ValueError, "unknown lane left"):
            p.compile()
        with self.assertRaises(ValueError):
            p.section("wi", [walk, through, through])

    @unittest.skipUnless(LIB.is_file(), "requires the psim2 in-process library")
    def test_live_context(self):
        path = os.pathsep.join(str(ROOT / name) for name in ("experimental/inprocess", "examples"))
        for case in (test.__name__ for test in CASES):
            with self.subTest(case=case), tempfile.TemporaryDirectory() as folder:
                env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=path,
                           PSIM2_CACHE_DIR=str(Path(folder) / "cache"))
                run = subprocess.run([sys.executable, str(Path(__file__).resolve()), "owner", case],
                                     cwd=folder, env=env, text=True, capture_output=True, timeout=65)
                self.assertEqual(run.returncode, 0, run.stderr[-2100:])


if __name__ == "__main__":
    if sys.argv[1:2] == ["owner"]:
        import libsumo
        try:
            {case.__name__: case for case in CASES}[sys.argv[2]](libsumo, unittest.TestCase())
        finally:
            if libsumo.isLoaded():
                libsumo.close()
    else:
        unittest.main()
