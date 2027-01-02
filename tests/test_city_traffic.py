"""A city host supplies journeys without rendering or generating an economy."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import SUMO
from test_net_updates import LIB, ROOT
from test_live_roads import roads


def owner(test):
    import libsumo as api
    from city import CityTraffic
    import live_city
    from traci.exceptions import FatalTraCIError, TraCIException

    check = unittest.TestCase()
    root = Path.cwd()
    plan = live_city.setup(root, sidewalk=test == "door")
    if test in ("service", "service-cut", "service-occupied"):
        (root / "roads.xml").write_text(roads("open"))
        (root / "stops.xml").write_text(
            '<additional><busStop id="origin" lane="A_0" startPos="15" endPos="35"/>'
            '<busStop id="destination" lane="D_0" startPos="40" endPos="65"/></additional>')
    live_city.start(root)
    sim = api.simulation

    def capture():
        return api.getMobilityFrame(includeRoutes=True, includePending=True, includeFinished=True)

    def index(f, group):
        return {row["id"]: row for row in f[group]}

    def replay(end):
        seen = []
        while sim.getTime() < end:
            api.simulationStep()
            frame = capture()
            binary = api.getVehicleFrame()
            check.assertEqual((frame["timeMs"], frame["revision"], frame["epoch"]),
                              (binary.timeMs, binary.revision, binary.epoch))
            cars = index(frame, "vehicles")
            for row in binary.vehicles:
                car = cars[row.id]
                check.assertEqual((car["slot"], car["segment"], car["lane"]), (row.slot, row.segment, row.laneID))
                check.assertEqual((car["pose"]["x"], car["pose"]["y"], car["pose"]["speed"]), (row.x, row.y, row.speed))
            seen.append(frame)
        return seen

    try:
        with CityTraffic(api, capacity=12) as city:
            if test == "batch":
                rev = api.getNetworkRevision()
                rows = [
                    {"id": "car.a", "type": "car", "from": "approach", "to": "exit"},
                    {"id": "bad", "type": "car", "from": "missing", "to": "exit"},
                    {"id": "car.a", "type": "car", "from": "approach", "to": "exit"},
                    {"id": "foot", "kind": "walk", "type": "walker", "from": "path", "to": "path",
                     "departPos": 3, "arrivalPos": 16},
                    {"id": "badStop", "kind": "ride", "type": "walker", "line": "line-1",
                     "stops": ["residential", "not-a-stop"]},
                    {"id": "lorry", "type": "freight", "from": "approach", "to": "exit", "departMs": 9000},
                ]
                with check.assertRaises(FatalTraCIError):
                    api.submitTrips(rows, expectedRevision=rev + 1)
                check.assertEqual(capture()["vehicles"], [])
                with check.assertRaises(ValueError):
                    api.submitTrips(rows + [dict(rows[0], departMs=True)], expectedRevision=rev)
                check.assertEqual(capture()["vehicles"], [])
                result = api.submitTrips(rows, expectedRevision=rev)
                check.assertEqual([r.get("reason") for r in result["rows"]],
                                  [None, "unknown-road", "duplicate-id", None, "unknown-stop", None])
                check.assertEqual([r["id"] for r in result["rows"]], [r["id"] for r in rows])
                check.assertEqual(len(capture()["vehicles"]), 2)
                check.assertEqual(len(capture()["people"]), 1)
                check.assertEqual(api.getMobilityFrame()["vehicles"], [])
                api.simulationStep(110)
                out = capture()
                check.assertEqual([v["state"] for v in out["vehicles"] + out["people"]], ["arrived"] * 3)
                check.assertEqual(api.submitTrips(rows[:1], expectedRevision=rev)["rows"][0]["reason"], "duplicate-id")
                check.assertEqual(sim.getMinExpectedNumber(), 0)
                check.assertEqual(api.submitTrips([dict(rows[0], id="restart")], expectedRevision=rev)["rows"][0]["status"],
                                  "accepted")
                api.simulationStep()
                check.assertEqual(api.vehicle.getIDList(), ("restart",))
            elif test == "routes":
                city.entrance("home", "approach", 10).entrance("work", "exit", 160)
                task = {"id": "work", "type": "car", "fromAccess": "home", "toAccess": "work"}
                city.enqueue([task])
                old = capture()
                query = city.routes([
                    task, dict(task, id="repeat"), dict(task, id="blocked", toAccess="closed"),
                    {"id": "err", "type": "car", "from": "approach", "to": "invalid"},
                    {"id": "wrong-way", "type": "car", "from": "exit", "to": "approach"},
                    {"id": "local", "type": "car", "from": "exit", "to": "exit",
                     "departPos": 10, "arrivalPos": 24},
                    {"id": "behind", "type": "car", "from": "exit", "to": "exit",
                     "departPos": 24, "arrivalPos": 10},
                    {"id": "bus", "type": "shuttle", "kind": "bus", "stops": ["residential", "factory"]},
                ])
                rows = query["rows"]
                check.assertEqual([r["status"] for r in rows],
                                  ["routed", "routed", "rejected", "rejected", "unreachable", "routed",
                                   "unreachable", "routed"], rows)
                check.assertEqual(query["queries"], 5)
                check.assertEqual(rows[0]["edges"], ["approach", "main", "exit"])
                check.assertEqual(rows[1]["costSeconds"], rows[0]["costSeconds"])
                check.assertEqual(rows[2]["reason"], "unknown-entrance")
                check.assertAlmostEqual(rows[5]["costSeconds"], 1)
                check.assertEqual(rows[-1]["edges"], ["local"])
                check.assertEqual(capture(), old)
                check.assertEqual(len(city.pending), 1)
                many = [{"id": str(i), "type": "car", "from": "approach", "to": "exit",
                         "departPos": i / 10} for i in range(1200)]
                wave = city.routes(many)
                check.assertEqual(wave["queries"], 1200)
                check.assertEqual(wave["sharedLegs"], 1199)
                check.assertTrue(city.routes_current(wave))
                for i in (0, 1, 527, 1199):
                    check.assertEqual(wave["rows"][i], city.routes([many[i]])["rows"][0])
                check.assertEqual([r["id"] for r in wave["rows"]], [r["id"] for r in many])
                check.assertTrue(all(r["edges"] == rows[0]["edges"] for r in wave["rows"]))
                check.assertEqual(capture(), old)
                plan.remove_road("main")
                plan.section("approach", [{"key": "exit"}, {"key": "inside"}])
                city.prepare(plan)
                plan.section("approach", [{"key": "next-draft"}])
                reply = city.publish(block=True)
                check.assertEqual(reply["status"], "published")
                check.assertEqual(reply["laneIDs"]["approach"], {"exit": "approach_0", "inside": "approach_1"})
                check.assertNotEqual(reply["laneIDs"], plan.lane_ids())
                check.assertFalse(city.routes_current(wave))
                with check.assertRaises(FatalTraCIError):
                    api.planRoutes(many, expectedRevision=wave["revision"])
                detour = city.routes([task])["rows"][0]
                check.assertEqual(detour["edges"], ["approach", "bypass", "exit"])
                check.assertGreater(detour["costSeconds"], rows[0]["costSeconds"])
                check.assertEqual(city.flush()[0]["slot"], 0)
                api.simulationStep()
                check.assertEqual(capture()["vehicles"][0]["route"], detour["edges"])
            elif test == "query-limits":
                city.entrance("home", "approach", 10).entrance("work", "exit", 160)
                task = {"id": "q", "type": "car", "fromAccess": "home", "toAccess": "work"}
                service = {"id": "bus", "kind": "bus", "type": "shuttle", "stops": ["residential", "factory"]}
                before = capture()
                city.enqueue([task])
                tokens = city.queue_routes([task, service, dict(task, id="a"), dict(task, id="b")])
                service["stops"].clear()
                with check.assertRaises(ValueError):
                    city.queue_routes([dict(task, id="c"), task])
                with check.assertRaises(ValueError):
                    city.queue_routes([dict(task, id="c"), dict(task, id="broken", departPos=True)])
                with check.assertRaises(OverflowError):
                    city.queue_routes([dict(task, id=str(i)) for i in range(9)])
                latest = city.queue_routes([dict(task, id="a", fromAccess="work")], replace=True)
                check.assertFalse(city.cancel_route("a", tokens["a"]))
                check.assertTrue(city.cancel_route("b", tokens["b"]))
                check.assertFalse(city.cancel_route("b", tokens["b"]))
                with check.assertRaises(ValueError):
                    city.flush_routes(leg_budget=True)
                first = city.flush_routes(limit=2, leg_budget=3)
                check.assertEqual((first["pending"], first["reservedLegs"], first["nextLegs"]), (2, 1, 3))
                check.assertTrue(city.routes_current(first))
                check.assertEqual(first["rows"][0]["ticket"], tokens["q"])
                check.assertEqual(first["rows"][0]["edges"], ["approach", "main", "exit"])
                # Two host queues may share an engine clock. An earlier
                # adapter must not cancel or validate the other's work.
                with CityTraffic(api) as other_city:
                    other_city.entrance("home", "approach", 10).entrance("work", "exit", 160)
                    other_city.queue_routes([task])
                    check.assertFalse(other_city.cancel_route("q", tokens["q"]))
                    check.assertFalse(other_city.routes_current(first))
                from concurrent.futures import ThreadPoolExecutor
                with ThreadPoolExecutor(1) as renderer:
                    with check.assertRaisesRegex(RuntimeError, "owner thread"):
                        renderer.submit(city.entrance, "work", "exit", 50).result(timeout=5)
                check.assertTrue(city.routes_current(first))
                blocked = city.flush_routes(leg_budget=2)
                check.assertEqual((blocked["rows"], blocked["nextLegs"], blocked["legs"]), ([], 3, 0))
                city.entrance("work", "exit", 50)
                check.assertFalse(city.routes_current(first))
                bus = city.flush_routes(limit=1, leg_budget=3)
                check.assertEqual((bus["rows"][0]["id"], bus["rows"][0]["status"], bus["pending"]),
                                  ("bus", "routed", 1))
                check.assertEqual(bus["legs"], 3)
                city.entrance("work", "exit", 50)
                check.assertTrue(city.routes_current(bus))
                other = city.flush_routes()
                check.assertEqual((other["rows"][0]["ticket"], other["rows"][0]["edges"]),
                                  (latest["a"], ["exit"]))
                check.assertEqual((other["pending"], other["nextLegs"]), (0, 0))
                check.assertEqual(capture(), before)
                check.assertEqual(len(city.pending), 1)
                city.queue_routes([task, dict(task, id="unknown", toAccess="absent")])
                plan.remove_road("main")
                city.prepare(plan)
                check.assertEqual(city.publish(block=True)["status"], "published")
                check.assertFalse(city.routes_current(other))
                after = city.flush_routes()
                check.assertEqual(after["rows"][0]["edges"], ["approach", "bypass", "exit"])
                check.assertEqual(after["rows"][1]["reason"], "unknown-entrance")
                check.assertEqual(after["queries"], 1)
                check.assertTrue(city.routes_current(after))
                check.assertEqual(api.simulation.getMinExpectedNumber(), 0)
                check.assertEqual(city.flush()[0]["status"], "accepted")
                api.simulationStep()
                check.assertFalse(city.routes_current(after))
                sim.saveState("query.xml")
                city.queue_routes([task])
                sim.loadState("query.xml")
                with check.assertRaises(RuntimeError):
                    city.flush_routes()
            elif test == "queue":
                city.entrance("factory", "exit", 150)
                city.enqueue([{"id": "bad", "type": "car", "fromAccess": "old", "toAccess": "factory"},
                              {"id": "move", "type": "car", "fromAccess": "home", "toAccess": "factory"},
                              {"id": "cancel", "type": "car", "from": "approach", "to": "exit"}])
                with check.assertRaises(ValueError):
                    city.enqueue([{"id": "move"}])
                with check.assertRaises(OverflowError):
                    city.enqueue([{"id": "over"}] * 12)
                city.entrance("home", "bypass", 9)
                check.assertTrue(city.cancel_pending("cancel"))
                check.assertFalse(city.cancel_pending("cancel"))
                check.assertEqual(city.flush(1)[0]["reason"], "unknown-entrance")
                sim.saveState("before.xml")
                check.assertEqual(city.flush(1)[0]["status"], "accepted")
                api.simulationStep()
                check.assertEqual(api.vehicle.getRoadID("move"), "bypass")
                check.assertAlmostEqual(api.vehicle.getLanePosition("move"), 9.)
                city.prepare(plan)
                api.lane.setMaxSpeed("exit_0", 9)
                check.assertEqual(city.publish(block=True)["status"], "rejected")
                city.enqueue([{"id": "stale", "type": "car", "from": "approach", "to": "exit"}])
                sim.loadState("before.xml")
                with check.assertRaises(RuntimeError):
                    city.flush()
                check.assertEqual(sim.getMinExpectedNumber(), 0)
                # The restored session has no old actor or request-ID cache.
                rows = api.submitTrips([{"id": "move", "type": "car", "from": "approach", "to": "exit"}],
                                       expectedRevision=api.getNetworkRevision())["rows"]
                check.assertEqual(rows[0]["status"], "accepted")
            elif test in ("service", "service-cut", "service-occupied"):
                service = {"id": "bus", "kind": "bus", "type": "shuttle", "stops": ["origin", "destination"]}
                itinerary = city.routes([service])["rows"][0]
                check.assertEqual(itinerary["edges"], ["A", "B", "D"])
                city.enqueue([
                    dict(service, line="L", edges=itinerary["edges"], dwellMs=4000),
                    {"id": "person", "kind": "ride", "type": "walker", "line": "L",
                     "stops": ["origin", "destination"]},
                ])
                result = city.flush()
                check.assertEqual([r["status"] for r in result], ["accepted", "accepted"], result)
                for _ in range(28):
                    api.simulationStep()
                    frame = capture()
                    bus, rider = frame["vehicles"][0], frame["people"][0]
                    if rider["state"] == "riding" and bus["state"] == "driving":
                        break
                check.assertEqual((rider["state"], bus["lane"]), ("riding", "A_0"))
                if test != "service":
                    while sim.getTime() < 50:
                        api.simulationStep()
                        frame = capture()
                        bus, rider = frame["vehicles"][0], frame["people"][0]
                        if bus.get("lane") == "B_0" and bus["pose"]["position"] > 30:
                            break
                    check.assertEqual((bus["lane"], rider["vehicle"]), ("B_0", "bus"))
                    # Deleting the mandatory platform must veto the
                    # entire transaction, with no evacuation event.
                    invalid = api.publishNetwork(roads("noGoal"), expectedRevision=frame["revision"], live=True)
                    check.assertEqual(invalid["status"], "rejected", invalid)
                    check.assertEqual(capture(), frame)
                    check.assertEqual(api.getTransferEvents()["events"], [])
                if test == "service-cut":
                    closed = api.publishNetwork(roads("cut"), expectedRevision=frame["revision"], live=True, roam=True)
                    check.assertEqual(closed["status"], "published", closed)
                    api.simulationStep(sim.getTime() + 12)
                    frame = capture()
                    bus, rider = frame["vehicles"][0], frame["people"][0]
                    check.assertEqual((bus["state"], bus["nextStop"], bus["passengers"]),
                                      ("relocating", "destination", 1))
                    check.assertEqual((rider["state"], rider["vehicle"], rider["routeIndex"]), ("riding", "bus", -1))
                    check.assertIsNone(rider["pose"])
                    check.assertIsNone(bus["pose"])
                    check.assertEqual(sim.getMinExpectedNumber(), 2)
                    with check.assertRaises(TraCIException):
                        api.vehicle.remove("bus")
                    check.assertEqual(capture(), frame)
                    sim.saveState("cut.xml.gz")
                    sim.loadState("cut.xml.gz")
                    check.assertEqual(capture()["people"], frame["people"])
                changed = api.publishNetwork(roads("gone"), expectedRevision=frame["revision"], live=True)
                check.assertEqual(changed["status"], "published", changed)
                if test != "service":
                    api.simulationStep()
                after = capture()
                path = ["A", "C", "D"] if test == "service" else ["C", "D"]
                check.assertEqual(after["vehicles"][0]["route"], path)
                if test != "service":
                    check.assertEqual(after["vehicles"][0]["history"], ["A", "B"])
                    check.assertEqual(api.getRoadWorkState()["reinserted"], 1)
                check.assertEqual(after["vehicles"][0]["nextStop"], "destination")
                check.assertEqual(after["people"][0]["vehicle"], "bus")
                check.assertEqual(after["people"][0]["route"], path)
                sim.saveState("ride.xml")
                observed = replay(120)
                check.assertTrue(any(f["vehicles"][0].get("lane") == "C_0" for f in observed))
                check.assertTrue(any(f["vehicles"][0]["state"] == "stopped" and
                                     f["vehicles"][0].get("lane") == "D_0" for f in observed))
                check.assertEqual(observed[-1]["people"][0]["state"], "arrived")
                check.assertEqual(observed[-1]["vehicles"][0]["state"], "arrived")
                segment = after["vehicles"][0]["segment"]
                check.assertEqual(segment, {"service": 0, "service-cut": 1, "service-occupied": 2}[test])
                sim.loadState("ride.xml")
                for left, right in zip(observed, replay(120), strict=True):
                    # A load starts a new visual epoch, even with a
                    # passenger on board. Require the precise transition
                    # and compare every remaining field at every step.
                    check.assertNotEqual(left.pop("epoch"), right.pop("epoch"))
                    check.assertEqual(left["vehicles"][0].pop("segment"), segment)
                    check.assertEqual(right["vehicles"][0].pop("segment"), 0)
                    check.assertEqual(left, right)
            elif test == "door":
                # A missing last mile cannot leave half an itinerary alive.
                wrong = {"id": "worker", "kind": "ride", "type": "walker", "line": "line-1",
                         "stops": ["residential", "factory"], "from": "local", "to": "path",
                         "departPos": 8, "arrivalPos": 80}
                failed, = api.submitTrips([wrong], expectedRevision=api.getNetworkRevision())["rows"]
                check.assertEqual(failed.get("reason"), "no-walking-route", failed)
                check.assertEqual(sim.getMinExpectedNumber(), 0)
                live_city.commute(city)
                check.assertEqual([r["status"] for r in city.flush()], ["accepted", "accepted"])
                api.simulationStep(6)
                first, = capture()["people"]
                check.assertEqual((first["state"], first["lane"], first["toStop"]), ("walking", "local_0", "residential"))
                plan.remove_road("main")
                city.prepare(plan)
                check.assertEqual(city.publish(block=True)["status"], "published")
                check.assertEqual(capture()["people"], [first])
                sim.saveState("on-foot.xml")
                observed = replay(125)
                states = []
                for f in observed:
                    rider, = f["people"]
                    check.assertEqual((rider["id"], rider["slot"], rider["finalDestination"]), ("worker", 0, "local"))
                    if not states or states[-1] != rider["state"]:
                        states.append(rider["state"])
                    if rider["state"] == "walking":
                        check.assertEqual(rider["lane"], "local_0")
                    if rider["state"] == "riding":
                        bus, = f["vehicles"]
                        check.assertEqual(rider["lane"], bus["lane"])
                        check.assertEqual(rider["vehicle"], bus["id"])
                check.assertEqual(states, ["walking", "waiting-transit", "riding", "walking", "arrived"])
                check.assertEqual(sim.getMinExpectedNumber(), 0)
                sim.loadState("on-foot.xml")
                for a, b in zip(observed, replay(125), strict=True):
                    a.pop("epoch")
                    b.pop("epoch")
                    check.assertEqual(a, b)
            elif test == "mixed":
                live_city.demand(city)
                check.assertEqual(len(city.flush(3)), 3)
                api.simulationStep()
                check.assertEqual([r["status"] for r in city.flush()], ["accepted"] * 2)
                api.simulationStep(2)
                before = capture()
                check.assertEqual(index(before, "vehicles")["commute"]["route"], ["approach", "main", "exit"])
                check.assertEqual(index(before, "people")["worker"]["state"], "waiting-transit")
                check.assertEqual(index(before, "people")["visitor"]["state"], "walking")
                check.assertIsNotNone(index(before, "people")["visitor"]["pose"])
                check.assertAlmostEqual(index(before, "vehicles")["commute"]["pose"]["speed"], 14.)
                infra = api.getMobilityFrame(includeInfrastructure=True)
                check.assertEqual(index(infra, "stops")["residential"]["waiting"], 1)
                check.assertEqual(index(before, "people")["worker"]["fromStop"], "residential")
                # Removing an occupied walking corridor must fail atomically.
                unsafe = live_city.streets().remove_road("path")
                rejected = api.publishNetwork(unsafe.compile(), expectedRevision=before["revision"], live=True)
                check.assertEqual(rejected["status"], "rejected")
                check.assertEqual(capture(), before)
                plan.remove_road("main")
                city.prepare(plan)
                reply = city.publish(block=True)
                check.assertEqual(reply["status"], "published", reply)
                after = capture()
                check.assertEqual(index(after, "vehicles")["commute"]["route"], ["approach", "bypass", "exit"])
                check.assertEqual(after["people"], before["people"])
                api.simulationStep(6)
                sim.saveState("city-cut.xml.gz")
                observed = replay(110)
                history = [index(row, "people")["worker"] for row in observed]
                check.assertTrue(any(row["state"] == "riding" and row["vehicle"] == "line-1.0" for row in history))
                for frame, passenger in zip(observed, history):
                    if passenger["state"] == "riding":
                        bus = index(frame, "vehicles")["line-1.0"]
                        check.assertEqual(bus["line"], "line-1")
                        check.assertEqual(bus["passengers"], 1)
                        check.assertAlmostEqual(bus["pose"]["x"], passenger["pose"]["x"])
                        check.assertAlmostEqual(bus["pose"]["y"], passenger["pose"]["y"])
                final = observed[-1]
                check.assertEqual([r["state"] for r in final["vehicles"] + final["people"]], ["arrived"] * 5)
                check.assertTrue(all(b["waiting"] == 0 for b in api.getMobilityFrame(includeInfrastructure=True)["stops"]))
                check.assertEqual(sim.getMinExpectedNumber(), 0)
                sim.loadState("city-cut.xml.gz")
                again = replay(110)
                check.assertNotEqual(observed[0]["epoch"], again[0]["epoch"])
                for a, b in zip(observed, again):
                    a.pop("epoch")
                    b.pop("epoch")
                    check.assertEqual(a, b)
            else:
                raise AssertionError(test)
    finally:
        api.close()


@unittest.skipUnless(SUMO and LIB.is_file(), "requires SUMO and the psim2 in-process library")
class City(unittest.TestCase):
    def test_activity_and_commands(self):
        path = os.pathsep.join(str(ROOT / name) for name in ("experimental/inprocess", "examples"))
        for kind in ("batch", "queue", "query-limits", "mixed", "service", "service-cut", "service-occupied",
                     "routes", "door"):
            with self.subTest(kind=kind), tempfile.TemporaryDirectory() as folder:
                env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=path, PSIM2_CACHE_DIR=str(Path(folder)/"cache"))
                run = subprocess.run([sys.executable, str(Path(__file__).resolve()), "owner", kind],
                                     cwd=folder, env=env, text=True, capture_output=True, timeout=70)
                self.assertEqual(run.returncode, 0, run.stderr[-2200:])

    def test_elevated_road_and_lane_connections(self):
        sys.path.insert(0, str(ROOT / "experimental/inprocess"))
        try:
            from city import RoadPlan
        finally:
            sys.path.pop(0)
        p = RoadPlan()
        p.junction("a", 0, 0, 8).junction("b", 180, 0, 8).junction("c", 400, 0, 8)
        p.junction("d", 320, -70).junction("e", 90, -50).junction("f", 90, 50)
        p.road("h1", "a", "b", speed=28, lanes=2, priority=4)
        p.road("h2", "b", "c", speed=28, lanes=2, priority=4)
        p.road("ramp", "b", "d", speed=12, shape=[(180, 0, 8), (230, -25, 4), (320, -70, 0)])
        p.road("street", "e", "f", speed=10, lanes=[{"allow": ["bus"]}, {"width": 3.2}])
        p.connections("h1", [(0, "ramp", 0), (1, "h2", 1)])
        xml = ET.fromstring(p.compile())
        self.assertNotIn("street", {c.get("to") for c in xml.findall("connection[@from='h1']")})
        self.assertIn(",8", xml.find("edge[@id='h1']/lane").get("shape"))
        self.assertEqual(xml.find("edge[@id='street']/lane").get("allow"), "bus")
        p.connections("h1", [(3, "h2", 1)])
        with self.assertRaises(ValueError):
            p.compile()
        with self.assertRaises(ValueError):
            p.remove_junction("b")


if __name__ == "__main__":
    if sys.argv[1:2] == ["owner"]:
        owner(sys.argv[2])
    else:
        unittest.main()
