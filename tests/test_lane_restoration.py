"""Explicit release of permanent lane changes across graph and checkpoint boundaries."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import LIB, ROOT, LAUNCH, add_side_road, car, split_road


def owner():
    from concurrent.futures import ThreadPoolExecutor
    import libsumo as sim
    from traci.exceptions import FatalTraCIError

    sim.start(["sumo", "-n", "road.xml", "-r", "demand.xml", "--threads", 4, "--step-length", 0.2])
    test = unittest.TestCase()
    try:
        sim.simulationStep(1)
        def values(name):
            return sim.lane.getMaxSpeed(name), sorted(sim.lane.getAllowed(name)), sorted(sim.lane.getDisallowed(name))
        def graph(file, base):
            return sim.publishNetwork(file, expectedRevision=base, migrateOccupied=True)
        def restore(lanes, rev, dry=False):
            return sim.restoreLaneOverrides(lanes, expectedRevision=rev, dryRun=dry)
        sim.simulation.saveState("start.xml")
        names = ["b_0", "b_1"]
        original = list(map(values, names))
        limits = {"b_0": 3, "b_1": 7.5}
        access = {"b_1": ["passenger", "bus"], "b_0": []}
        change = sim.setLaneRules
        for bad_limits, bad_access in (({}, {}), (limits, {"b_0": []}), (limits, {"a_0": [], "b_1": []}),
                                       ({"b_0": 10**400}, {"b_0": []}),
                                       (dict(limits, b_0=float("inf")), access),
                                       (dict(limits, b_1=-1), access), (limits, dict(access, b_0="bus"))):
            with test.assertRaises(ValueError):
                change(bad_limits, bad_access, expectedRevision=0)
        with ThreadPoolExecutor(1) as worker:
            with test.assertRaises(FatalTraCIError):
                worker.submit(change, limits, access, expectedRevision=0).result(timeout=10)
        for revision, rules in [(0, dict(access, b_1=["unknown"])), (1, access)]:
            row = change(limits, rules, expectedRevision=revision)
            test.assertEqual((row["status"], row["revision"]), ("rejected", 0))
            test.assertEqual(list(map(values, names)), original)
        trial = change(limits, access, expectedRevision=0, dryRun=True)
        test.assertEqual((trial["status"], trial["revision"]), ("preview", 0))
        test.assertEqual(list(map(values, names)), original)
        row = change(limits, access, expectedRevision=0)
        test.assertEqual((row["status"], row["revision"], row["laneLimitCount"], row["lanePermissionCount"]),
                         ("published", 1, 2, 2))
        both = list(map(values, names))
        test.assertEqual(both[0][:2], (3, []))
        test.assertGreater(len(both[0][2]), 30)
        test.assertEqual(both[1][:2], (7.5, ["bus", "passenger"]))
        test.assertEqual(sim.publishNetwork("extra.xml", expectedRevision=1, construction=True)["revision"], 2)
        test.assertEqual(list(map(values, names)), both)
        sim.simulation.saveState("both.xml.gz")
        test.assertEqual(restore(names, 2)["revision"], 3)
        test.assertEqual(list(map(values, names)), original)
        sim.simulation.loadState("both.xml.gz")
        test.assertEqual(list(map(values, names)), both)
        test.assertEqual(restore(names[:1], 2)["revision"], 3)
        test.assertEqual(list(map(values, names)), [original[0], both[1]])
        sim.simulation.loadState("start.xml")
        test.assertEqual(list(map(values, names)), original)
        test.assertEqual(graph("extra.xml", 0)["status"], "published")
        names = ["side_0", "b_0", "b_1"]
        before = list(map(values, names))
        test.assertEqual(sim.setLaneSpeeds({"side_0": 2, "b_0": 3}, expectedRevision=1)["revision"], 2)
        test.assertEqual(sim.setLanePermissions({"side_0": [], "b_1": ["bus"]},
                                                expectedRevision=2)["revision"], 3)
        test.assertEqual(sim.setLaneSpeeds({"side_0": 4}, expectedRevision=3)["revision"], 4)
        changed = list(map(values, names))
        test.assertTrue(all(x != y for x, y in zip(before, changed)))
        sim.simulation.saveState("edited.xml.gz")
        for bad in ("side_0", [], [""], [None], ["side_0\0bad"]):
            with test.assertRaises(ValueError):
                restore(bad, 4)
        with ThreadPoolExecutor(1) as worker:
            with test.assertRaises(FatalTraCIError):
                worker.submit(restore, names, 4).result(timeout=10)
        for ids, revision in [(names, 3), (names + ["unknown"], 4), (names + ["a_0"], 4), (names * 2, 4)]:
            test.assertEqual(restore(ids, revision)["status"], "rejected")
            test.assertEqual(sim.getNetworkRevision(), 4)
            test.assertEqual(list(map(values, names)), changed)
        test.assertIn("missing edited lane", graph("road.xml", 4)["reason"])
        test.assertEqual(restore(names, 4, True)["status"], "preview")
        test.assertEqual(list(map(values, names)), changed)
        test.assertEqual(restore(["b_0"], 4)["revision"], 5)  # speed only
        test.assertEqual(values("b_0"), before[1])
        test.assertEqual(restore(["b_0"], 5)["status"], "rejected")
        test.assertEqual(restore(["b_1"], 5)["revision"], 6)  # permissions only
        test.assertEqual(values("side_0"), changed[0])
        test.assertEqual(restore(["side_0"], 6)["revision"], 7)
        test.assertEqual(list(map(values, names)), before)
        test.assertEqual(graph("road.xml", 7)["status"], "published")
        sim.simulation.loadState("edited.xml.gz")
        test.assertEqual(list(map(values, names)), changed)
        answer = restore(tuple(names), 4)
        test.assertEqual((answer["status"], answer["revision"], answer["laneRestoreCount"]), ("published", 5, 3))
        test.assertEqual(list(map(values, names)), before)
        test.assertEqual(graph("road.xml", 5)["status"], "published")
        sim.simulationStep(31)
        test.assertFalse(sim.vehicle.getIDList())
    finally:
        sim.close()


class LaneRestoration(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        (self.d / "road.xml").write_text(split_road())
        extra = ET.fromstring(add_side_road(split_road()))
        extra.find("edge[@id='side']/lane").set("allow", "bus passenger")
        ET.ElementTree(extra).write(self.d / "extra.xml")
        (self.d / "demand.xml").write_text('<routes><vType id="car" sigma="0" speedDev="0"/>' +
            car("one", "a b", 26, 4) + car("two", "a b", 9, 2, 5) + '</routes>')

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_embedded_lifecycle(self):
        env = self.env.copy()
        env.update(PYTHONPATH=os.pathsep.join([str(ROOT / "experimental/inprocess"), str(ROOT / "tests")]),
                   LIBSUMO_AS_TRACI="quiet")
        subprocess.run([sys.executable, Path(__file__).resolve(), "owner"], env=env, cwd=self.d, timeout=45, check=True)

    def run_plan(self, plan, *opts, fail=False):
        (self.d / "plan").write_text(plan)
        result = subprocess.run([LAUNCH, "-n", "road.xml", "-r", "demand.xml", "--end", "32",
                                 "--step-length", "0.2", "--psim2.net-updates", "plan", "--fcd-output", "f.xml",
                                 "--tripinfo-output", "trips.xml", "--no-step-log", *opts],
                                cwd=self.d, env=self.env, capture_output=True, text=True, timeout=50)
        if fail:
            self.assertNotEqual(result.returncode, 0)
            return result.stderr
        self.assertEqual(result.returncode, 0, result.stderr[-700:])
        log = [json.loads(x) for x in (self.d / "plan.jsonl").read_text().splitlines()]
        frames = [(float(t.get("time")), ET.tostring(t)) for t in ET.parse(self.d / "f.xml").iter("timestep")]
        return log, frames, (self.d / "trips.xml").read_bytes()

    def test_replay_and_publication(self):
        plan = ("1 0 publish extra.xml\n2 1 limits side_0 4\n2 2 access side_0 none\n"
                "3 3 restore side_0 missing\n3 3 dryRestore side_0\n3 3 publish road.xml\n"
                "4 3 restore side_0\n4 4 publish road.xml\n")
        _, expected, trips = self.run_plan("1 0 publish extra.xml\n4 1 publish road.xml\n")
        events, frames, actual = self.run_plan(plan, "--save-state.times", "2.4,5",
                                               "--save-state.files", "edited.xml,clean.xml")
        self.assertEqual(frames, expected)
        self.assertEqual(actual, trips)
        self.assertEqual([e["status"] for e in events], ["published"] * 3 +
                         ["rejected", "preview", "rejected", "published", "published"])
        self.assertEqual([e["revision"] for e in events], [1, 2, 3, 3, 3, 3, 4, 5])
        self.assertIn("missing edited lane", events[5]["reason"])
        self.assertIn("revision=10 ", (self.d / "edited.xml").read_text())
        self.assertIn("revision=4 ", (self.d / "clean.xml").read_text())
        for when, name in [(2.4, "edited.xml"), (5, "clean.xml")]:
            log, tail, resumed = self.run_plan(plan, "--load-state", name, "--threads", "4")
            self.assertEqual(log, [e for e in events if e["timeMs"] >= when * 1000])
            self.assertEqual(tail, [item for item in frames if item[0] >= when])
            self.assertEqual(resumed, trips)

    def test_rules_before_and_after_checkpoint(self):
        args = ("--psim2.reference-random", "--psim2.ordered-parallel")
        plan = ("1 0 dryRules b_0 2 none b_1 5 passenger,bus\n1 0 rules b_0 2 none b_1 5 passenger,bus\n"
                "1 0 rules b_0 9 all\n3 1 build extra.xml\n12 2 restore b_0 b_1\n")
        events, frames, trips = self.run_plan(plan, *args, "--save-state.times", "0.8,2,5",
                                               "--save-state.files", "before.xml,active.xml.gz,built.xml")
        self.assertEqual([e["status"] for e in events],
                         ["preview", "published", "rejected", "published", "published"])
        self.assertEqual([e["revision"] for e in events], [0, 1, 1, 2, 3])
        self.assertIn("revision=12 ", (self.d / "before.xml").read_text())
        expected = self.run_plan("1 0 limits b_0 2 b_1 5\n1 1 access b_0 none b_1 passenger,bus\n"
                                 "3 2 build extra.xml\n12 3 restore b_0 b_1\n", *args)
        self.assertEqual((frames, trips), expected[1:])
        self.assertNotEqual(frames, self.run_plan("", *args)[1])
        for t, name in ((0.8, "before.xml"), (2, "active.xml.gz"), (5, "built.xml")):
            log, tail, resumed = self.run_plan(plan, *args, "--load-state", name, "--threads", "4")
            self.assertEqual(log, [e for e in events if e["timeMs"] >= t * 1000])
            self.assertEqual(tail, [f for f in frames if f[0] >= t])
            self.assertEqual(resumed, trips)

    def test_construction_map_preserves_unrelated_rules(self):
        # The map changes only b. An override on a must survive a
        # replacement and a cut, then return to its original value.
        from test_net_updates import road
        (self.d / "single.xml").write_text(road())
        (self.d / "merge").write_text("b_0 b_0\nb_1 b_0\n")
        plan = ("0.2 0 rules a_0 4 passenger\n0.4 1 publish single.xml merge\n"
                "0.4 1 dryBuild single.xml merge\n0.4 1 build single.xml merge\n"
                "3 2 restore a_0\n")
        rows, frames, trips = self.run_plan(plan, "--save-state.times", "2", "--save-state.files", "live.xml")
        self.assertEqual([row["status"] for row in rows],
                         ["published", "rejected", "preview", "published", "published"])
        self.assertEqual([row["revision"] for row in rows], [1, 1, 1, 2, 3])
        self.assertEqual(rows[2]["physicalMigration"], rows[3]["physicalMigration"])
        log, tail, resumed = self.run_plan(plan, "--load-state", "live.xml", "--threads", "4")
        self.assertEqual((log, tail, resumed), (rows[-1:], [r for r in frames if r[0] >= 2], trips))
        # Redirecting an edited lane, or merging onto it, still fails.
        for lane in ("b_0", "b_1"):
            blocked = f"0.2 0 rules {lane} 4 passenger\n0.4 1 build single.xml merge\n"
            attempts, *out = self.run_plan(blocked)
            self.assertEqual((attempts[-1]["status"], attempts[-1]["revision"]), ("rejected", 1))
            self.assertEqual(tuple(out), self.run_plan(blocked.splitlines()[0]+"\n")[1:])

    def test_invalid_rules_are_atomic(self):
        plan = ("1 0 rules b_0 1 none b_1 3 unknown\n1 0 rules b_0 1 none b_0 2 all\n"
                "2 0 rules b_0 -1 bus\n2 0 rules b_0 2 bus b_missing 1 all\n2 0 restore b_0\n")
        rows, frames, trips = self.run_plan(plan)
        self.assertEqual([(e["status"], e["revision"]) for e in rows], [("rejected", 0)] * 5)
        self.assertEqual((frames, trips), self.run_plan("")[1:])
        for bad in ("b_0", "b_0 0", "b_0 5 all,", "b_0 nan bus"):
            self.run_plan(f"2 0 rules {bad}\n", fail=True)

    def test_reject_empty_request(self):
        self.assertIn("lane IDs", self.run_plan("1 0 restore\n", fail=True))


if __name__ == "__main__":
    if sys.argv[1:] == ["owner"]:
        owner()
    else:
        unittest.main()
