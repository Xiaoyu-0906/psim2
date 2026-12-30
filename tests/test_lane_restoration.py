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

    def test_reject_empty_request(self):
        self.assertIn("lane IDs", self.run_plan("1 0 restore\n", fail=True))


if __name__ == "__main__":
    if sys.argv[1:] == ["owner"]:
        owner()
    else:
        unittest.main()
