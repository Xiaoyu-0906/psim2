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
