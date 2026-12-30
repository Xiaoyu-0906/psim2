"""Opt-in construction with traffic in place. Strict road publication stays strict."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import ROOT, LAUNCH, LIB, road, car, add_side_road, split_road


class Construction(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.d = Path(tmp.name)
        self.addCleanup(tmp.cleanup)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))

    def scene(self, before, after, *cars):
        (self.d / "old.xml").write_text(before)
        (self.d / "new.xml").write_text(after)
        (self.d / "cars.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>' +
                                         ''.join(cars) + '</routes>')

    def simulate(self, plan, *extra, fail=False):
        (self.d / "plan").write_text(plan)
        cmd = [LAUNCH, "-n", "old.xml", "-r", "cars.xml", "--step-length", "0.2", "--end", 35,
               "--psim2.net-updates", "plan", "--fcd-output", "f.xml", "--tripinfo-output", "t.xml",
               "--no-step-log", "--time-to-teleport", -1, *extra]
        r = subprocess.run(list(map(str, cmd)), cwd=self.d, env=self.env, timeout=55, text=True, capture_output=True)
        if fail:
            self.assertNotEqual(r.returncode, 0)
            return r.stderr + r.stdout
        self.assertEqual(r.returncode, 0, r.stderr[-790:])
        events = list(map(json.loads, (self.d / "plan.jsonl").read_text().splitlines()))
        frames = [(float(t.get("time")), ET.tostring(t)) for t in ET.parse(self.d / "f.xml").findall("timestep")]
        trips = {v.get("id"): v.attrib for v in ET.parse(self.d / "t.xml").findall("tripinfo")}
        return events, frames, trips

    def test_lane_offsets_steps_and_cuts(self):
        self.scene(road(), add_side_road(road()), car("one", "a b", 10, 3), car("two", "b", 8, 3))
        flags = ("--psim2.ordered-parallel", "--psim2.reference-random")
        original = self.simulate("", *flags)
        plan = ("0.2 0 dryOffsets 5 a_0 1 2 b_0 0 3\n0.2 0 offsets 5 a_0 1 2 b_0 0 3\n"
                "0.4 1 offsets 5 a_0 1 2 b_0 0 3\n0.4 2 offsets 2 a_0 1 1 b_0 0 8\n"
                "0.6 2 build new.xml\n1 3 offsets 4 a_0 0 0 b_0 0 0\n")
        events, frames, trips = self.simulate(plan, *flags, "--save-state.times", "0,0.4,0.8,1.2",
                                              "--save-state.files", "before.xml,shift.xml.gz,road.xml,reset.xml")
        self.assertEqual([r["status"] for r in events],
                         ["preview", "published", "published", "rejected", "published", "published"], events)
        self.assertEqual([r["revision"] for r in events], [0, 1, 2, 2, 3, 4])
        self.assertTrue(events[2]["unchanged"])
        self.assertEqual(events[1]["physicalMigration"], events[0]["physicalMigration"])
        self.assertEqual(events[1]["physicalMigration"]["changedHeadCount"], 2)
        self.assertIsNone(events[1]["physicalMigration"]["bodyOverlapCount"])
        self.assertEqual(trips, original[2])
        for (t, xml), (at, ref) in zip(frames, original[1], strict=True):
            self.assertEqual(t, at)
            for v, old in zip(ET.fromstring(xml), ET.fromstring(ref), strict=True):
                for key in ("id", "lane", "pos", "speed", "angle"):
                    self.assertEqual(v.get(key), old.get(key))
                dx, dy = ((1, 2) if v.get("id") == "one" else (0, 3)) if 0.2 <= t < 1 else (0, 0)
                self.assertAlmostEqual(float(v.get("x")) - float(old.get("x")), dx)
                self.assertAlmostEqual(float(v.get("y")) - float(old.get("y")), dy)
        self.assertIn("revision=13 ", (self.d / "before.xml").read_text())
        self.assertIn("revision=13 ", (self.d / "road.xml").read_text())
        self.assertIn("revision=11 ", (self.d / "reset.xml").read_text())
        for t, name in ((0, "before.xml"), (.4, "shift.xml.gz"), (.8, "road.xml"), (1.2, "reset.xml")):
            log, tail, resumed = self.simulate(plan, *flags, "--load-state", name, "--threads", 6)
            self.assertEqual(log, [r for r in events if r["timeMs"] >= t * 1000])
            self.assertEqual(tail, [r for r in frames if r[0] >= t])
            self.assertEqual(resumed, trips)

    def test_offset_rejections_and_tail_only(self):
        self.scene(road(), road(), car("passing", "a b", 98, 5))
        attempts = ("0.4 0 offsets 3 a_0 1 0 missing 0 0\n0.4 0 offsets 3 a_0 1 0 a_0 1 0\n"
                    "0.4 1 offsets 3 a_0 1 0\n0.4 0 offsets 3 b_0 0 2 a_0 4 0\n")
        blocked, frames, trips = self.simulate(attempts)
        self.assertEqual([x["status"] for x in blocked], ["rejected"] * 4)
        self.assertEqual((frames, trips), self.simulate("")[1:])
        rows, _, _ = self.simulate("0.6 0 offsets 4 a_0 0 3\n")
        summary = rows[0]["physicalMigration"]
        self.assertEqual((summary["changedHeadCount"], summary["changedTailOnlyCount"]), (0, 1))
        (self.d / "loop.xml").write_text('<additional><inductionLoop id="obs" lane="a_0" pos="50" '
                                         'period="5" file="sensor.xml"/></additional>')
        rows, _, _ = self.simulate("0.2 0 offsets 4 a_0 0 3\n", "-a", "loop.xml")
        self.assertEqual(rows[0]["status"], "rejected")
        self.assertIn("monitored", rows[0]["reason"])
        for invalid in ("0 a_0 0 0", "6 a_0 1", "6 a_0 inf 1", "6 a_0 0 nan"):
            self.simulate(f"1 0 offsets {invalid}\n", fail=True)

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_offset_api_and_frames(self):
        old = add_side_road(road()).replace("0,40 20,40", "0,4 20,4")
        self.scene(old, old.replace("0,4 20,4", "0,7 20,9"), car("stay", "a b", 10), car("move", "side", 10))
        env = dict(self.env, PYTHONPATH=str(ROOT / "experimental/inprocess"), LIBSUMO_AS_TRACI="quiet")
        subprocess.run([sys.executable, "-c", """
import libsumo as sim
from concurrent.futures import ThreadPoolExecutor
import unittest
from traci.exceptions import FatalTraCIError
sim.start(["sumo", "-n", "old.xml", "-r", "cars.xml", "--step-length", 0.2, "--threads", 4])
try:
    sim.simulationStep(0.2)
    before = sim.getVehicleFrame()
    shape = sim.lane.getShape("side_0")
    move = sim.setLaneOffsets
    offsets = {"side_0": (0, -4)}
    with ThreadPoolExecutor(1) as worker, unittest.TestCase().assertRaises(FatalTraCIError):
        worker.submit(move, offsets, expectedRevision=0).result(timeout=10)
    for bad in ({}, {"": (0, 0)}, {"a_0": (0,)}, {"b_0": (None, 0)}, {"b_0": (1, float("inf"))}):
        with unittest.TestCase().assertRaises(ValueError):
            move(bad, expectedRevision=0)
    from fractions import Fraction
    for invalid in (None, False, True, "5", float("nan"), 10**500, 100.001):
        with unittest.TestCase().assertRaises(ValueError):
            move(offsets, expectedRevision=0, maxDisplacement=invalid)
    trial = move(offsets, expectedRevision=0, dryRun=True, maxDisplacement=Fraction(9, 2))
    assert trial["status"] == "preview" and sim.getVehicleFrame() == before
    result = move(offsets, expectedRevision=0, maxDisplacement=4.5)
    assert result["physicalMigration"]["maxDisplacement"] == 4.5
    assert result["revision"] == 1 and result["physicalMigration"] == trial["physicalMigration"]
    after = sim.getVehicleFrame()
    assert after.revision == 1 and len({(r.x, r.y) for r in after.vehicles}) == 1
    assert sim.lane.getShape("side_0") == ((0., 0.), (20., 0.))
    assert move(offsets, expectedRevision=1)["unchanged"]
    assert sim.getVehicleFrame().vehicles == after.vehicles
    assert sim.publishNetwork("new.xml", expectedRevision=2, construction=True)["status"] == "rejected"
    assert move({"side_0": (0, 0)}, expectedRevision=2, maxDisplacement=3.9)["status"] == "rejected"
    assert sim.getVehicleFrame().vehicles == after.vehicles
    assert move({"side_0": (0, 0)}, expectedRevision=2)["revision"] == 3
    assert sim.lane.getShape("side_0") == shape
    reset = sim.getVehicleFrame()
    for old, new in zip(before.vehicles, reset.vehicles, strict=True):
        assert old[:-1] == new[:-1] and new.segment == old.segment + 2 * (old.id == "move")
finally:
    sim.close()
"""], cwd=self.d, env=env, timeout=40, check=True)

    def test_offset_retires_prior_contact_only_on_commit(self):
        old = add_side_road(road()).replace("0,40 20,40", "0,4 20,4")
        self.scene(old, old.replace("0,4 20,4", "0,0 20,0"), car("stay", "a b", 10), car("move", "side", 10))
        plan = ("0.2 0 build new.xml\n0.2 1 dryOffsets 4 side_0 0 4\n0.2 1 dryBuild new.xml\n"
                "0.2 1 offsets 4 side_0 0 4\n0.2 2 dryBuild new.xml\n")
        events, frames, trips = self.simulate(plan)
        self.assertEqual([e["status"] for e in events], ["published", "preview", "preview", "published", "preview"])
        self.assertEqual([e["physicalMigration"]["constructionContactCount"] for e in events[::2]], [1, 1, 0])
        self.assertEqual(set(trips), {"move", "stay"})
        self.assertEqual((events, frames, trips), self.simulate(plan, "--threads", 6))

    def test_same_boundary_separation_retires_contact(self):
        old = add_side_road(road()).replace("0,40 20,40", "0,4 20,4")
        self.scene(old, old.replace("0,4 20,4", "0,0 20,0"), car("stay", "a b", 10), car("move", "side", 10))
        plan = ("0.2 0 build new.xml\n0.2 1 dryBuild old.xml\n0.2 1 build old.xml\n"
                "0.2 2 dryBuild old.xml\n0.2 2 build new.xml\n")
        events, frames, trips = self.simulate(plan)
        self.assertEqual([e["status"] for e in events], ["published", "preview", "published", "preview", "published"])
        self.assertEqual([e["physicalMigration"]["constructionContactCount"] for e in events], [1, 0, 0, 0, 1])
        self.assertEqual(set(trips), {"move", "stay"})
        self.assertEqual((events, frames, trips), self.simulate(plan, "--threads", 6))

    def test_move_onto_another_road_and_avoid_cross_mode_preview_reuse(self):
        before = add_side_road(road()).replace("0,40 20,40", "0,4 20,4")
        self.scene(before, before.replace("0,4 20,4", "0,0 20,0"),
                   car("stay", "a b", 10), car("move", "side", 10))
        script = ("0.2 0 dryBuild new.xml\n0.2 0 publish new.xml\n0.2 0 dryRun new.xml\n"
                  "0.2 0 dryBuild new.xml\n0.2 0 build new.xml\n0.2 0 build old.xml\n1 1 publish old.xml\n")
        events, frames, trips = self.simulate(script)
        self.assertEqual([e["status"] for e in events],
                         ["preview", "rejected", "rejected", "preview", "published", "rejected", "published"])
        self.assertEqual([e["revision"] for e in events], [0, 0, 0, 0, 1, 1, 2])
        self.assertIn("body overlap", events[1]["reason"])
        self.assertIn("stale", events[5]["reason"])
        actual = events[4]["physicalMigration"]
        self.assertEqual(actual, events[3]["physicalMigration"])
        self.assertEqual(actual["bodyOverlapCount"], 1)
        self.assertEqual(actual["policy"], "construction-relative-length")
        self.assertEqual(set(trips), {"move", "stay"})
        self.assertEqual((events, frames, trips), self.simulate(script, "--threads", 6))

    def test_shrink_an_occupied_queue_and_restore(self):
        self.scene(road(), road(length=12), car("lead", "b", 26), car("rear", "b", 17))
        plan = ("0.2 0 publish new.xml\n0.2 0 dryBuild new.xml\n0.2 0 build new.xml\n"
                "0.4 1 dryBuild new.xml\n")
        events, frames, trips = self.simulate(plan, "--save-state.times", "0,0.4,7",
                                              "--save-state.files", "early.xml,touch.xml,after.xml")
        self.assertEqual([e["status"] for e in events], ["rejected", "preview", "published", "preview"], events)
        receipt = events[2]["physicalMigration"]
        self.assertEqual(receipt, events[1]["physicalMigration"])
        self.assertGreaterEqual(receipt["followingDeficitCount"], 1)
        self.assertEqual(receipt["constructionContactCount"], 1)
        self.assertEqual({r["id"] for r in receipt["vehicles"]}, {"lead", "rear"})
        self.assertEqual(set(trips), {"lead", "rear"})
        self.assertTrue(all(not t.get("vaporized") for t in trips.values()), trips)
        for when, name in [(0, "early.xml"), (0.4, "touch.xml")]:
            self.assertIn("revision=12 ", (self.d / name).read_text())
            tail, resumed, arrived = self.simulate(plan, "--threads", 4, "--load-state", name)
            self.assertEqual(tail, [r for r in events if r["timeMs"] >= 1000 * when])
            self.assertEqual(resumed, [row for row in frames if row[0] >= when])
            self.assertEqual(arrived, trips)
        self.assertIn("revision=4 ", (self.d / "after.xml").read_text())

    def test_occupied_merge(self):
        def placed(key, lane):
            return car(key, "b", 18, 2).replace('type="car"', f'type="car" departLane="{lane}"')
        self.scene(split_road(), road(), placed("one", 0), placed("two", 1))
        (self.d / "lanes").write_text("b_0 b_0\nb_1 b_0\n")
        plan = "0.2 0 dryBuild new.xml lanes\n0.2 0 build new.xml lanes\n"
        log, frames, trips = self.simulate(plan, "--threads", 6)
        self.assertEqual([x["status"] for x in log], ["preview", "published"], log)
        self.assertEqual(log[1]["physicalMigration"]["constructionContactCount"], 1)
        self.assertEqual(set(trips), {"one", "two"})
        self.assertEqual(trips["two"]["departLane"], "b_1")
        self.assertEqual({v.get("lane") for v in ET.fromstring(frames[1][1])}, {"b_0"})
        self.assertEqual((log, frames, trips), self.simulate(plan))

    def test_only_tail_moves_into_a_body(self):
        before = add_side_road(road()).replace("0,40 20,40", "90,3.4 110,3.4")
        self.scene(before, before.replace("0,0 100,0", "0,4 100,4"),
                   car("passing", "a b", 98, 5), car("other", "side", 10))
        plan = "0.6 0 publish new.xml\n0.6 0 dryBuild new.xml\n0.6 0 build new.xml\n"
        events, frames, trips = self.simulate(plan)
        self.assertEqual([r["status"] for r in events], ["rejected", "preview", "published"])
        self.assertIn("tail", events[0]["reason"])
        actual = events[2]["physicalMigration"]
        self.assertEqual(actual, events[1]["physicalMigration"])
        self.assertEqual(actual["bodyOverlapCount"], 1)
        self.assertEqual((actual["changedHeadCount"], actual["changedTailOnlyCount"]), (0, 1))
        vehicle = next(r for r in actual["vehicles"] if r["id"] == "passing")
        self.assertEqual(vehicle["fromLane"], "b_0")
        self.assertEqual(vehicle["furtherLanes"], ["a_0"])
        self.assertEqual(vehicle["xyzAfter"], vehicle["xyzBefore"])
        self.assertEqual(set(trips), {"passing", "other"})
        self.assertEqual((events, frames, trips), self.simulate(plan, "--threads", 4))

    def test_narrowing_and_bounds(self):
        narrow = road().replace('id="a_0"', 'id="a_0" width="1.0"').replace("0,0 100,0", "0,4 100,4")
        self.scene(road(), narrow, car("stay", "a b", 12, 2))
        events, _, trips = self.simulate("1 0 publish new.xml\n1 0 dryBuild new.xml - 2\n1 0 build new.xml - 5\n")
        self.assertEqual([r["status"] for r in events], ["rejected", "rejected", "published"], events)
        self.assertIn("displacement", events[1]["reason"])
        self.assertEqual(events[2]["physicalMigration"]["newWidthExcessCount"], 1)
        self.assertEqual(set(trips), {"stay"})
        for limit in ("0", "nan", "101", "-1"):
            self.assertIn("displacement", self.simulate(f"1 0 build new.xml - {limit}\n", fail=True))

    def test_replace_occupied_road_under_new_id(self):
        old = road()
        new = old.replace('"b"', '"replacement"').replace("b_0", "replacement_0")
        future = car("future", "b", 8, 2, 4).replace('type="car"', 'type="car" departLane="0" arrivalLane="0"')
        self.scene(old, new, car("active", "b", 15, 3), future)
        (self.d / "mapping").write_text("b_0 replacement_0\n")
        (self.d / "back").write_text("replacement_0 b_0\n")
        (self.d / "wrong").write_text("b_0 a_0\n")
        plan = ("0.2 0 publish new.xml mapping\n0.2 0 build new.xml\n0.2 0 build new.xml wrong\n"
                "0.2 0 dryBuild new.xml mapping\n0.2 0 build new.xml mapping\n5 1 build old.xml back\n")
        rows, frames, trips = self.simulate(plan, "--save-state.times", 1, "--save-state.files", "cut.xml.gz")
        self.assertEqual([r["status"] for r in rows], ["rejected"] * 3 + ["preview", "published", "published"])
        self.assertEqual(rows[3]["demandMigration"], rows[4]["demandMigration"])
        self.assertEqual(rows[4]["demandMigration"]["replacedEdges"], [{"from": "b", "to": "replacement"}])
        self.assertEqual(rows[4]["physicalMigration"]["changedHeadCount"], 1)
        self.assertEqual(set(trips), {"active", "future"})
        self.assertEqual(trips["active"]["departLane"], "b_0")
        self.assertEqual(trips["future"]["departLane"], "replacement_0")
        self.assertEqual(trips["future"]["arrivalLane"], "b_0")
        self.assertTrue(any(b'replacement_0' in xml for t, xml in frames))
        later = self.simulate(plan, "--threads", 4, "--load-state", "cut.xml.gz")
        self.assertEqual(later, (rows[-1:], [item for item in frames if item[0] >= 1], trips))

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_replacement_cannot_redirect_subscriptions(self):
        old = road()
        new = old.replace('"b"', '"replacement"').replace("b_0", "replacement_0")
        self.scene(old, new, car("one", "a b", 15, 3))
        env = dict(self.env, PYTHONPATH=str(ROOT / "experimental/inprocess"), LIBSUMO_AS_TRACI="quiet")
        subprocess.run([sys.executable, "-c", """
import libsumo as sim
from traci.constants import LAST_STEP_VEHICLE_NUMBER
sim.start(["sumo", "-n", "old.xml", "-r", "cars.xml", "--step-length", 0.2])
try:
    sim.simulationStep(0.2)
    sim.edge.subscribe("b", [LAST_STEP_VEHICLE_NUMBER])
    trial = dict(expectedRevision=0, construction=True, laneReplacements={"b_0":"replacement_0"})
    blocked = sim.publishNetwork("new.xml", **trial)
    assert 'subscribed edge' in blocked['reason'] and sim.getNetworkRevision()==0, blocked
    sim.simulationStep(0.4)
    assert sim.edge.getSubscriptionResults("b")[LAST_STEP_VEHICLE_NUMBER] == 0
    sim.edge.unsubscribe("b")
    applied = sim.publishNetwork("new.xml", **trial)
    assert applied["status"] == "published", applied
    assert applied["physicalMigration"]["replannedApproachCount"] > 0, applied
    assert tuple(sim.vehicle.getRoute("one")) == ("a","replacement")
finally:
    sim.close()
"""], env=env, cwd=self.d, check=True, timeout=40)

    def test_committed_approach_stays_protected(self):
        old = road()
        new = old.replace('"b"', '"replacement"').replace("b_0", "replacement_0")
        self.scene(old, new, car("one", "a b", 95, 9))
        (self.d / "mapping").write_text("b_0 replacement_0\n")
        checks, *traffic = self.simulate("0.4 0 dryBuild new.xml mapping\n0.4 0 build new.xml mapping\n")
        for result in checks:
            self.assertEqual((result["status"], result["revision"]), ("rejected", 0))
            self.assertIn("committed junction", result["reason"])
        self.assertEqual(tuple(traffic), self.simulate("")[1:])

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_embedded(self):
        before = add_side_road(road()).replace("0,40 20,40", "0,4 20,4")
        self.scene(before, before.replace("0,4 20,4", "0,0 20,0"),
                   car("stay", "a b", 10), car("move", "side", 10))
        env = dict(self.env, PYTHONPATH=str(ROOT / "experimental/inprocess"), LIBSUMO_AS_TRACI="quiet")
        subprocess.run([sys.executable, "-c", """
import libsumo as sim
sim.start(["sumo", "-n", "old.xml", "-r", "cars.xml", "--step-length", 0.2, "--threads", 4])
try:
    sim.simulationStep(0.2)
    before = sim.getVehicleFrame()
    def update(build, trial):
        return sim.publishNetwork("new.xml", expectedRevision=0, dryRun=trial, migrateOccupied=True,
                                  construction=build, includePhysicalDetails=False)
    proposal = update(True, True)
    assert proposal["physicalMigration"]["bodyOverlapCount"] == 1
    assert before == sim.getVehicleFrame()
    assert update(False, False)["status"] == "rejected"
    assert before == sim.getVehicleFrame()
    actual = update(True, False)
    assert actual["revision"] == 1 and actual["physicalMigration"] == proposal["physicalMigration"]
    after = sim.getVehicleFrame()
    assert after.timeMs == before.timeMs and after.revision == 1
    assert [r.id for r in after.vehicles] == [r.id for r in before.vehicles]
    for x, y in zip(before.vehicles, after.vehicles):
        assert y.segment == x.segment + int(x.id == "move")
    sim.simulationStep(1)
    assert sim.simulation.getTime() == 1
finally:
    sim.close()
"""], cwd=self.d, env=env, check=True, timeout=50)


if __name__ == "__main__":
    unittest.main()
