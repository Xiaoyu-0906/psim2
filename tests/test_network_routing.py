"""Routing devices, client-owned routes and structural road publications."""
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import SUMO
from test_net_updates import LAUNCH, LIB, ROOT, add_side_road


def network():
    return """<net version="1.20">
    <edge id="A" from="w" to="a"><lane id="A_0" index="0" speed="10" length="150" shape="0,0 150,0"/></edge>
    <edge id="B" from="a" to="b"><lane id="B_0" index="0" speed="10" length="100" shape="150,0 250,0"/></edge>
    <edge id="C" from="a" to="b"><lane id="C_0" index="0" speed="8" length="120" shape="150,0 200,-33 250,0"/></edge>
    <edge id="D" from="b" to="e"><lane id="D_0" index="0" speed="10" length="100" shape="250,0 350,0"/></edge>
    <junction id="w" type="dead_end" incLanes="" intLanes=""/>
    <junction id="a" type="priority" incLanes="A_0" intLanes="">
        <request index="0" response="00" foes="00" cont="0"/>
        <request index="1" response="00" foes="00" cont="0"/>
    </junction>
    <junction id="b" type="priority" incLanes="B_0 C_0" intLanes="">
        <request index="0" response="00" foes="10" cont="0"/>
        <request index="1" response="01" foes="01" cont="0"/>
    </junction>
    <junction id="e" type="dead_end" incLanes="D_0" intLanes=""/>
    <connection from="A" to="B" fromLane="0" toLane="0" dir="s" state="M"/>
    <connection from="A" to="C" fromLane="0" toLane="0" dir="r" state="M"/>
    <connection from="B" to="D" fromLane="0" toLane="0" dir="s" state="M"/>
    <connection from="C" to="D" fromLane="0" toLane="0" dir="r" state="m"/>
    </net>"""


def reference_scene(folder, slow=True):
    """A faster branch, a curved bypass and real junction internals."""
    def put(name, data):
        (folder / name).write_text(data)

    put("nodes.xml", '<nodes><node id="w" x="0" y="0"/><node id="a" x="150" y="0"/>'
                     '<node id="b" x="250" y="0"/><node id="e" x="350" y="0"/></nodes>')
    put("edges.xml", '<edges><edge id="A" from="w" to="a" speed="10"/>'
                     '<edge id="B" from="a" to="b" speed="10" priority="3"/>'
                     '<edge id="C" from="a" to="b" speed="8" priority="1" shape="150,0 200,-33 250,0"/>'
                     '<edge id="D" from="b" to="e" speed="10"/></edges>')
    turns = ("AB", "AC", "BD", "CD")
    put("turns.xml", '<connections>' + ''.join(f'<connection from="{a}" to="{b}"/>' for a, b in turns)
        + '</connections>')
    subprocess.run([Path(SUMO).with_name("netconvert"), "-n", "nodes.xml", "-e", "edges.xml", "-x", "turns.xml",
                    "-o", "main.xml", "--offset.disable-normalization", "--no-turnarounds"],
                   check=True, timeout=30, cwd=folder, stdout=subprocess.DEVNULL)
    put("extra.xml", add_side_road((folder / "main.xml").read_text()))
    pace = ('<vType id="slow" maxSpeed="3" speedDev="0" sigma="0"/>'
            '<vehicle type="slow" id="pace" depart="0" departSpeed="3"><route edges="B D"/></vehicle>')
    put("trips.xml", '<routes><vType id="car" speedDev="0.05" sigma="0.25"/>' + (pace if slow else '') +
        ''.join(f'<trip id="t{i:03d}" type="car" from="A" to="D" depart="{i * 1.6:.1f}"/>'
                for i in range(32)) + '</routes>')
    put("plan", "2 0 dryRun extra.xml\n2 0 publish extra.xml\n8 1 publish main.xml\n"
        "20 2 publish extra.xml\n62 3 publish main.xml\n")


def client():
    import libsumo as api

    case = unittest.TestCase()
    cars = api.vehicle
    sim = api.simulation
    api.start(["sumo", "-n", "main.xml", "-r", "types.xml", "--step-length", "0.2", "--threads", "4"])
    try:
        api.route.add("od", ["A", "D"])
        cars.add("now", "od", typeID="car")
        cars.add("later", "od", typeID="car", depart="4")
        # Its old heap entry must never resurrect a cancelled departure.
        cars.add("cancelled", "od", typeID="car", depart="4")
        cars.remove("cancelled")
        api.simulationStep(1)
        case.assertEqual(cars.getIDList(), ("now",))
        case.assertEqual(cars.getRoadID("now"), "A")
        case.assertEqual(cars.getRoute("now"), ("A", "B", "D"))
        case.assertEqual(cars.getRoute("later"), ("A", "D"))
        sim.saveState("before.xml")

        def submit(path="extra.xml", dry=False, base=0):
            return api.publishNetwork(path, expectedRevision=base, dryRun=dry,
                                      migrateOccupied=True, construction=False)

        def continuation():
            cars.add("again", "od", typeID="car", depart="8")
            frames, arrived, departed = [], [], []
            for _ in range(300):
                api.simulationStep()
                arrived.extend(sim.getArrivedIDList())
                departed.extend(sim.getDepartedIDList())
                frames.append([(i, cars.getRoute(i), cars.getRouteID(i), cars.getRouteIndex(i),
                                cars.getLaneID(i), cars.getLanePosition(i), cars.getSpeed(i))
                               for i in cars.getIDList()])
                if len(arrived) == 3:
                    break
            case.assertCountEqual(arrived, ("now", "later", "again"))
            case.assertEqual(departed, ["later", "again"])
            case.assertEqual(api.route.getEdges("od"), ("A", "D"))
            return frames

        reference = continuation()
        sim.loadState("before.xml")
        for name in ("main.xml", "speed.xml", "extra.xml", "extra.xml"):
            result = submit(name, dry=True)
            case.assertEqual(result["status"], "preview", result)
            case.assertEqual(api.getNetworkRevision(), 0)
            case.assertNotIn("side_0", api.lane.getIDList())
        api.discardNetworkPreparation()
        case.assertEqual(continuation(), reference)

        sim.loadState("before.xml")
        for command in (lambda: cars.setSpeed("now", 3), lambda: cars.changeLane("now", 0, 5),
                        lambda: cars.setSpeedMode("now", 0), lambda: cars.setLaneChangeMode("now", 0)):
            command()
            row = submit()
            case.assertEqual((row["status"], row["revision"]), ("rejected", 0), row)
            case.assertIn("now", row["reason"])
            sim.loadState("before.xml")

        trial = submit(dry=True)
        result = submit()
        case.assertEqual(result["status"], "published", result)
        case.assertEqual(result["demandMigration"], trial["demandMigration"])
        case.assertEqual(result["demandMigration"]["vehicles"], [])
        case.assertEqual(api.getNetworkRevision(), 1)
        case.assertIn("side_0", api.lane.getIDList())
        case.assertIn("stale", submit()["reason"])
        case.assertEqual(cars.getRoute("later"), ("A", "D"))
        sim.saveState("after.xml")
        case.assertEqual(continuation(), reference)
        sim.loadState("after.xml")
        case.assertEqual(api.getNetworkRevision(), 1)
        case.assertEqual(continuation(), reference)
        case.assertEqual(submit("main.xml", base=1)["status"], "published")

        sim.loadState("before.xml")
        case.assertEqual(submit(dry=True)["status"], "preview")
        cars.changeTarget("now", "C")
        case.assertEqual(submit()["status"], "published")
        case.assertEqual(cars.getRoute("now"), ("A", "C"))
        case.assertEqual(cars.getRoute("later"), ("A", "D"))

        # A rewind can change the target without changing time or version.
        sim.loadState("before.xml")
        cars.changeTarget("now", "C")
        case.assertEqual(submit(dry=True)["status"], "preview")
        sim.loadState("before.xml")
        case.assertEqual(submit()["status"], "published")
        case.assertEqual(cars.getRoute("now"), ("A", "B", "D"))

        # No time passes between closing and reopening B. Adding an
        # unrelated road must not manufacture a rerouting event in between.
        sim.loadState("before.xml")
        api.lane.setAllowed("B_0", ["bus"])
        identity = cars.getRouteID("now")
        for dry in (True, False):
            row = submit(base=1, dry=dry)
            case.assertEqual(row["status"], "preview" if dry else "published", row)
            case.assertEqual(row["demandMigration"]["vehicles"], [])
        api.lane.setAllowed("B_0", ["passenger"])
        case.assertEqual(cars.getRouteID("now"), identity)
        case.assertEqual(cars.getRoute("now"), ("A", "B", "D"))
        case.assertEqual(continuation(), reference)

        # Restrict the faster road with a real lane command. Preserve the
        # restriction through publication, then reopen it for the next trip.
        sim.loadState("before.xml")
        api.lane.setAllowed("B_0", ["bus"])
        cars.rerouteTraveltime("now", currentTravelTimes=False)
        case.assertEqual(cars.getRoute("now"), ("A", "C", "D"))
        row = submit(base=1)
        case.assertEqual(row["status"], "published", row)
        api.simulationStep(6)
        case.assertEqual(cars.getRoute("later"), ("A", "C", "D"))
        row = submit("main.xml", base=2)
        case.assertEqual(row["status"], "published", row)
        case.assertEqual(api.lane.getAllowed("B_0"), ("bus",))
        for _ in range(100):
            if cars.getRoadID("now") == "C":
                break
            api.simulationStep()
        case.assertEqual(cars.getRoadID("now"), "C")
        api.lane.setAllowed("B_0", ["passenger"])
        cars.add("reopened", "od", typeID="car")
        api.simulationStep()
        case.assertEqual(cars.getRoute("reopened"), ("A", "B", "D"))
    finally:
        api.close()


def weighted_queries():
    import libsumo as api

    # Mode 0 creates a static router and private routes, with neither a
    # routing device nor periodic weight updates. Reindexing the roads
    # must not change a second query made at exactly the same time.
    case = unittest.TestCase()
    ids = [f"t{i:03d}" for i in range(50)]
    Path("queries.xml").write_text(
        '<routes><vType id="car" speedDev="0" sigma="0"/><route id="via" edges="A B D"/>' +
        ''.join(f'<vehicle id="{name}" type="car" route="via" depart="{10 if i else 0}"/>'
                for i, name in enumerate(ids)) + '</routes>')

    def query():
        for name in ids:
            api.vehicle.rerouteTraveltime(name, currentTravelTimes=False)
        return [api.vehicle.getRoute(name) for name in ids]

    for option in ((), ("--weights.random-factor", "4"), ("--weights.priority-factor", "0.25")):
        api.start(["sumo", "-n", "extra.xml", "-r", "queries.xml", "--step-length", "0.2",
                   "--route-steps", "0", *option])
        try:
            api.simulationStep()
            before = query()
            for dry in (True, False):
                row = api.publishNetwork("main.xml", expectedRevision=0, dryRun=dry, migrateOccupied=True)
                if option:
                    case.assertEqual((row["status"], row["revision"]), ("rejected", 0), row)
                    case.assertIn("weight", row["reason"])
                else:
                    case.assertEqual(row["status"], "preview" if dry else "published", row)
            case.assertEqual(query(), before, option)
        finally:
            api.close()


def permissions():
    import libsumo as api

    case = unittest.TestCase()
    v = api.vehicle
    # The first query builds a router while B is closed. Reopening B has
    # to update even a query-only router, without an unrelated graph swap.
    for mode, batch in ((0, False), (1, False), (0, True)):
        api.start(["sumo", "-n", "main.xml", "-r", "types.xml", "--step-length", "0.2"])
        try:
            api.route.add("fixed", ["A", "C", "D"])
            v.add("manual", "fixed", typeID="car")
            api.simulationStep(1)
            v.setRoutingMode("manual", mode)

            def query():
                v.rerouteTraveltime("manual", currentTravelTimes=False)
                return v.getRoute("manual")

            if batch:
                row = api.setLanePermissions({"B_0": ["bus"]}, expectedRevision=0)
                case.assertEqual(row["status"], "published", row)
            else:
                api.lane.setAllowed("B_0", ["bus"])
            case.assertEqual(query(), ("A", "C", "D"))
            if batch:
                for dry in (True, False):
                    row = api.setLanePermissions({"B_0": ["passenger"]}, expectedRevision=1, dryRun=dry)
                    case.assertEqual(row["status"], "preview" if dry else "published", row)
                    if dry:
                        case.assertEqual(query(), ("A", "C", "D"))
            else:
                api.lane.setAllowed("B_0", ["passenger"])
            case.assertEqual(query(), ("A", "B", "D"), (mode, batch))
            row = api.publishNetwork("extra.xml", expectedRevision=2, migrateOccupied=True)
            case.assertEqual(row["status"], "published", row)
            case.assertEqual(query(), ("A", "B", "D"))
            case.assertEqual(api.route.getEdges("fixed"), ("A", "C", "D"))
        finally:
            api.close()


class RoutedUpdates(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.root / "cache"))
        road = network()
        (self.root / "main.xml").write_text(road)
        (self.root / "extra.xml").write_text(add_side_road(road))
        (self.root / "speed.xml").write_text(road.replace('speed="8"', 'speed="7"'))
        prefix = '<routes><vType id="car" sigma="0.15" speedDev="0"/>'
        (self.root / "types.xml").write_text(prefix + '</routes>')
        (self.root / "trips.xml").write_text(
            prefix + '<trip type="car" id="now" from="A" to="D" depart="0"/>'
            '<trip type="car" id="later" from="A" to="D" depart="4"/></routes>')

    def run_owner(self, name):
        self.env.update(PYTHONPATH=str(ROOT / "experimental/inprocess"), LIBSUMO_AS_TRACI="quiet")
        subprocess.run([sys.executable, Path(__file__).resolve(), name], cwd=self.root,
                       env=self.env, check=True, timeout=45)

    @unittest.skipUnless(LIB.is_file(), "requires the in-process library")
    def test_dynamic_endpoints_preview_restore_and_reuse(self):
        self.run_owner("client")

    @unittest.skipUnless(LIB.is_file(), "requires the in-process library")
    def test_reopen_before_and_after_publication(self):
        self.run_owner("permissions")

    @unittest.skipUnless(LIB.is_file(), "requires the in-process library")
    def test_static_queries_do_not_redraw_weights(self):
        self.run_owner("weighted_queries")

    def run_batch(self, plan="", threads=1, *options):
        (self.root / "plan").write_text(plan)
        cmd = [LAUNCH, "-n", "extra.xml", "-r", "trips.xml", "--end", "55", "--step-length", "0.2",
               "--device.rerouting.period", "2", "--device.rerouting.adaptation-steps", "3",
               "--threads", str(threads), "--no-step-log", "--psim2.net-updates", "plan",
               "--fcd-output", "fcd.xml", "--tripinfo-output", "info.xml", *options]
        subprocess.run(cmd, cwd=self.root, env=self.env, check=True, timeout=30)
        rows = [json.loads(r) for r in (self.root / "plan.jsonl").read_text().splitlines()]
        info = [v.attrib for v in ET.parse(self.root / "info.xml").iter("tripinfo")]
        frames = [(float(f.get("time")), v.attrib) for f in ET.parse(self.root / "fcd.xml").iter("timestep") for v in f]
        return rows, info, frames

    def test_trips_and_periodic_routes(self):
        _, info, frames = self.run_batch()
        self.assertEqual([v["id"] for v in info], ["now", "later"])
        for v in info:
            self.assertIn("routing_" + v["id"], v["devices"])
            self.assertEqual({f["lane"] for _, f in frames if f["id"] == v["id"]}, {"A_0", "B_0", "D_0"})
        plan = ("2 0 dryRun main.xml\n2 0 publish main.xml\n4 1 publish extra.xml\n"
                "6 2 publish main.xml\n")
        rows, updated, moved = self.run_batch(plan, 1, "--save-state.times", "3", "--save-state.files", "cut.xml")
        self.assertEqual([r["status"] for r in rows], ["preview", "published", "published", "published"], rows)
        self.assertTrue(all(not r["demandMigration"]["vehicles"] for r in rows))
        self.assertEqual((updated, moved), (info, frames))
        self.assertEqual(self.run_batch(plan, 6), (rows, info, frames))
        self.assertEqual(self.run_batch(plan, 4, "--load-state", "cut.xml"),
                         (rows[2:], info, [(t, f) for t, f in frames if t >= 3]))

    def test_simultaneous_departures_on_a_periodic_routing_tick(self):
        # Cross both the migration grain (32) and the route batch grain
        # (4). Car 0 reroutes at t=4 as the other trips become due.
        ids = [f"t{i:03d}" for i in range(65)]
        (self.root / "bulk.xml").write_text(
            '<routes><vType id="car" speedDev="0" sigma="0.2"/>' +
            ''.join(f'<trip id="{v}" type="car" from="A" to="D" depart="{4 if i else 0}"/>'
                    for i, v in enumerate(ids)) + '</routes>')

        def run(*args):
            result = subprocess.run(list(map(str, args)), cwd=self.root, env=self.env, timeout=35,
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr[-1200:])

        run(sys.executable, ROOT / "tools/psim2scen.py", "extra.xml", "bulk.xml", "bulk.psim2",
            "--step", "0.2", "--full-net")
        for name in ("main", "extra"):
            run(sys.executable, ROOT / "tools/psim2net.py", name + ".xml", name + ".network")

        def sample(threads, plan, *flags):
            (self.root / "updates").write_text(plan)
            run(ROOT / "psim2/psim2", "bulk.psim2", "--threads", threads, "--parallel-min-vehicles", 0,
                "--end", 260, "--out", "./", "--fcd", "--device.rerouting.period", 2,
                "--psim2.net-updates", "updates", *flags)
            return tuple((self.root / path).read_bytes()
                         for path in ("updates.jsonl", "tripinfo.csv", "fcd.csv", "collisions.csv"))

        reference = sample(1, "")
        plan = "1 0 publish main.network\n4 1 publish extra.network\n12 2 publish main.network\n"
        edited = sample(6, plan, "--save-state.times", 3, "--save-state.files", "cut.xml")
        events = list(map(json.loads, edited[0].splitlines()))
        self.assertEqual([(r["status"], r["revision"]) for r in events],
                         [("published", i) for i in (1, 2, 3)])
        self.assertTrue(all(not r["demandMigration"]["vehicles"] for r in events))
        trips = list(csv.DictReader(edited[1].decode().splitlines()))
        self.assertCountEqual([v["id"] for v in trips], ids)
        self.assertTrue(all(int(v["teleports"]) == 0 for v in trips))
        self.assertTrue(edited[1:] == reference[1:], "an unrelated edit changed traffic")
        self.assertTrue(sample(1, plan) == edited, "parallel publication or traffic differs")
        tail = sample(4, plan, "--load-state", "cut.xml")
        self.assertEqual(list(map(json.loads, tail[0].splitlines())), events[1:])
        self.assertEqual((tail[1], tail[3]), (edited[1], edited[3]))
        expected = [line for line in edited[2].splitlines()[1:] if float(line.split(b",", 1)[0]) >= 3]
        self.assertTrue(tail[2].splitlines()[1:] == expected, "restart changed the trajectory")

    def test_reindex_route_output_after_a_new_choice(self):
        (self.root / "trips.xml").write_text(
            '<routes><vType id="car" speedDev="0" sigma="0"/>'
            '<vehicle id="car1" type="car" depart="0"><route edges="A C D"/></vehicle></routes>')
        flags = ("--device.rerouting.probability", "1", "--vehroute-output", "history.xml")
        _, info, frames = self.run_batch("", 1, *flags)
        history = self.root / "history.xml"
        expected = history.read_bytes()
        self.assertEqual([r.get("edges") for r in ET.fromstring(expected).iter("route")],
                         ["A C D", "A B D"])
        rows, updated, moved = self.run_batch("1 0 publish main.xml\n", 4, *flags)
        self.assertEqual(rows[0]["status"], "published", rows)
        self.assertEqual(history.read_bytes(), expected)
        self.assertEqual((updated, moved), (info, frames))

    def test_external_and_special_weights_still_reject(self):
        (self.root / "weights.xml").write_text(
            '<meandata><interval begin="0" end="60"><edge id="B" traveltime="100"/></interval></meandata>')
        for options in [("--device.rerouting.init-with-loaded-weights", "--weight-files", "weights.xml"),
                        ("--weights.random-factor", "1.1"), ("--weights.priority-factor", "0.1"),
                        ("--weights.separate-turns", "0.5"), ("--device.rerouting.bike-speeds",)]:
            with self.subTest(options=options):
                _, info, frames = self.run_batch("", 1, *options)
                if "--weight-files" in options:
                    self.assertIn("C_0", {f["lane"] for _, f in frames})
                rows, updated, moved = self.run_batch("1 0 dryRun main.xml\n1 0 publish main.xml\n", 4, *options)
                self.assertEqual([(r["status"], r["revision"]) for r in rows], [("rejected", 0)] * 2, rows)
                self.assertTrue(all("weight" in r["reason"] for r in rows), rows)
                self.assertEqual((updated, moved), (info, frames))

    def test_affected_junction_is_not_a_detached_edit(self):
        # Removing a turn is not yet a supported migration with active
        # routing devices, even in the overlap-permitting construction mode.
        graph = ET.fromstring(network())
        graph.remove(graph.find("connection[@to='B']"))
        junction = graph.find("junction[@id='a']")
        junction.remove(junction.find("request[@index='1']"))
        junction.find("request").attrib.update(response="0", foes="0")
        ET.ElementTree(graph).write(self.root / "lost.xml")
        reference = self.run_batch()[1:]
        rows, *traffic = self.run_batch("1 0 dryRun lost.xml\n1 0 build lost.xml\n", 4)
        self.assertEqual([(r["status"], r["revision"]) for r in rows], [("rejected", 0)] * 2)
        self.assertTrue(all("junction" in r["reason"] for r in rows), rows)
        self.assertEqual(tuple(traffic), reference)

    @unittest.skipUnless(SUMO, "requires SUMO and netconvert")
    def test_busy_bypass_matches_reference(self):
        # SUMO runs a fixed network. The extra road is disconnected, so
        # publishing it must preserve both the split and individual trips.
        reference_scene(self.root)

        def sample(app, *flags):
            cmd = [app, "-n", "main.xml", "-r", "trips.xml", "--step-length", "0.2", "--seed", "3",
                   "--end", "165", "--no-step-log", "--device.rerouting.period", "2",
                   "--device.rerouting.adaptation-steps", "5", "--time-to-teleport", "-1",
                   "--tripinfo-output", "info.xml", "--fcd-output", "frames.xml", "--vehroute-output",
                   "routes.xml", *flags]
            subprocess.run(cmd, cwd=self.root, env=self.env, check=True, timeout=35)
            keys = ("id", "depart", "arrival", "departDelay", "duration", "timeLoss", "waitingTime", "rerouteNo")
            trips = [tuple(v.get(k) for k in keys) for v in ET.parse(self.root / "info.xml").iter("tripinfo")]
            traces = [(t.get("time"), v.get("id"), v.get("lane"), v.get("pos"), v.get("speed"))
                      for t in ET.parse(self.root / "frames.xml").iter("timestep") for v in t]
            return sorted(trips), traces

        baseline = sample(SUMO)
        self.assertCountEqual([v[0] for v in baseline[0]], ["pace"] + [f"t{i:03d}" for i in range(32)])
        chosen = {v: lane for _, v, lane, *_ in baseline[1] if v != "pace" and lane in ("B_0", "C_0")}
        self.assertEqual((len(chosen), set(chosen.values())), (32, {"B_0", "C_0"}))
        flags = ("--psim2.reference-random", "--psim2.ordered-parallel", "--threads", "4")
        control = sample(LAUNCH, *flags)
        self.assertEqual(control[0], baseline[0])
        self.assertTrue(control[1] == baseline[1], "unchanged network differs from SUMO")
        routes = self.root / "routes.xml"
        history = routes.read_bytes()
        self.assertIn(b"replacedAtTime", history)
        edited = sample(LAUNCH, *flags, "--psim2.net-updates", "plan")
        rows = [json.loads(line) for line in (self.root / "plan.jsonl").read_text().splitlines()]
        self.assertEqual([r["status"] for r in rows], ["preview"] + ["published"] * 4, rows)
        self.assertTrue(edited == control, "detached publication changed a trip or trajectory")
        self.assertEqual(routes.read_bytes(), history)


if __name__ == "__main__":
    if sys.argv[1:] == ["client"]:
        client()
    elif sys.argv[1:] == ["permissions"]:
        permissions()
    elif sys.argv[1:] == ["weighted_queries"]:
        weighted_queries()
    else:
        unittest.main()
