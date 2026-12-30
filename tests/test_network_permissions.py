"""Versioned lane permissions, including pending vehicles and future requests."""
from pathlib import Path
import json
import os
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import LIB, ROOT, LAUNCH, add_side_road, car, split_road


def owner():
    import libsumo as sim
    from traci.constants import LANE_ALLOWED
    from traci.exceptions import FatalTraCIError
    from concurrent.futures import ThreadPoolExecutor

    def run(batch):
        sim.start(["sumo", "-n", "road.xml", "-r", "demand.xml", "--step-length", "0.2", "--threads", "4"])
        v = sim.vehicle
        lane = sim.lane
        change = sim.setLanePermissions
        active = {"b_0": [], "b_1": ["passenger", "custom2"]}
        def state():
            return [(l, lane.getAllowed(l), lane.getDisallowed(l)) for l in active]
        try:
            sim.simulationStep(1)
            before = state()
            if batch:
                sim.simulation.saveState("old.xml")
                with ThreadPoolExecutor(1) as workers:
                    with unittest.TestCase().assertRaises(FatalTraCIError):
                        workers.submit(change, active, expectedRevision=0).result(timeout=10)
                for data in ({}, {"b_0": "bus"}, {"b_0": ["car,bus"]}, {"a_0": [1]}, {"a_0": [[]]}, {"": []}):
                    with unittest.TestCase().assertRaises(ValueError):
                        change(data, expectedRevision=0)
                for data in ({"b_0": [], "missing": []}, {"b_0": [], "b_1": ["no-such-class"]}):
                    row = change(data, expectedRevision=0)
                    assert row["status"] == "rejected" and row["revision"] == 0 and state() == before, row
                shared = ["passenger", "bus"]
                trial = {"b_0": shared, "b_1": shared}
                assert change(trial, expectedRevision=0, dryRun=True)["status"] == "preview"
                shared.append("unknown")
                assert change(trial, expectedRevision=0)["status"] == "rejected" and state() == before
                row = change(active, expectedRevision=0, dryRun=True)
                assert row["status"] == "preview" and row["dryRun"] and state() == before
                assert sim.getNetworkRevision() == 0
                row = change(active, expectedRevision=0)
                assert row["status"] == "published" and row["lanePermissionCount"] == 2 and row["revision"] == 1
                after = state()
                assert change({"b_0": ["all"]}, expectedRevision=0)["status"] == "rejected"
                assert state() == after
                sim.simulation.saveState("closed.xml.gz")
                sim.simulation.loadState("old.xml")
                assert sim.getNetworkRevision() == 0 and state() == before
                sim.simulation.loadState("closed.xml.gz")
                assert sim.getNetworkRevision() == 1 and state() == after
                row = sim.publishNetwork("extra.xml", expectedRevision=1, migrateOccupied=True)
                assert row["status"] == "published" and state() == after, row
            else:
                for l, classes in active.items():
                    lane.setAllowed(l, classes)
            assert lane.getAllowed("b_0") == () and "custom2" in lane.getAllowed("b_1")
            assert len(lane.getDisallowed("b_0")) > 30
            lane.subscribe("b_1", [LANE_ALLOWED])
            frames = []
            for i in range(125):
                if i == 55:
                    if batch:
                        row = change({l: ["all"] for l in active}, expectedRevision=2)
                        assert row["status"] == "published" and row["revision"] == 3 and state() == before, row
                    else:
                        for l in active:
                            lane.setAllowed(l, ["all"])
                sim.simulationStep()
                assert tuple(lane.getSubscriptionResults("b_1")[LANE_ALLOWED]) == lane.getAllowed("b_1")
                frames.append((state(), [(x, v.getLaneID(x), v.getLanePosition(x), v.getSpeed(x))
                                          for x in v.getIDList()]))
            return frames
        finally:
            sim.close()
    expected = run(False)
    assert any(lane == "b_1" for _, frames in expected for _, lane, _, _ in frames)
    assert run(True) == expected


class PermissionBatches(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        (self.d / "road.xml").write_text(split_road())
        (self.d / "extra.xml").write_text(add_side_road(split_road()))
        (self.d / "demand.xml").write_text('<routes><vType id="car" sigma="0" speedDev="0"/>' +
            car("one", "a b", 26, 4) + car("two", "a b", 9, 2, 5) + '</routes>')

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_embedded_rollback_restore_reopen(self):
        self.env.update(PYTHONPATH=str(ROOT / "experimental/inprocess"), LIBSUMO_AS_TRACI="quiet")
        subprocess.run([sys.executable, Path(__file__).resolve(), "owner"], env=self.env, cwd=self.d, timeout=45, check=True)

    def launch(self, plan, *more):
        (self.d / "plan").write_text(plan)
        p = subprocess.run([LAUNCH, "-n", "road.xml", "-r", "demand.xml", "--end", "32", "--step-length", "0.2",
                            "--psim2.net-updates", "plan", "--fcd-output", "f.xml", "--tripinfo-output", "t.xml",
                            "--no-step-log", *more], cwd=self.d, env=self.env, capture_output=True, text=True, timeout=45)
        self.assertEqual(p.returncode, 0, p.stderr[-800:])
        rows = [json.loads(line) for line in (self.d / "plan.jsonl").read_text().splitlines()]
        frames = [ET.tostring(t) for t in ET.parse(self.d / "f.xml").iter("timestep")]
        return rows, frames, self.d.joinpath("t.xml").read_bytes()

    def test_failed_requests_preserve_occupants(self):
        commands = ("1 0 dryAccess b_0 none b_1 passenger\n1 0 access b_0 none b_0 all\n"
                    "1 0 access b_0 none b_1 unknown\n1 0 access b_0 none missing all\n1 6 access b_0 none\n")
        rows, *output = self.launch(commands)
        self.assertEqual([r["status"] for r in rows], ["preview"] + ["rejected"] * 4)
        self.assertTrue(all(r["revision"] == 0 for r in rows))
        self.assertEqual(tuple(output), self.launch("")[1:])

    def test_resume_before_and_after_one_batch(self):
        plan = ("1 0 dryAccess b_0 none b_1 passenger,custom2\n1 0 access b_0 none b_1 passenger,custom2\n"
                "12 1 access b_0 all b_1 all\n13 2 limits b_0 5 b_1 5\n")
        rows, frames, trips = self.launch(plan, "--save-state.times", "0.8,6,14",
                                         "--save-state.files", "before.xml,mid.xml.gz,after.xml")
        self.assertEqual([(r["status"], r["revision"]) for r in rows],
                         [("preview", 0), ("published", 1), ("published", 2), ("published", 3)])
        self.assertTrue(all(r["lanePermissionCount"] == 2 for r in rows[:3]))
        self.assertNotEqual(frames, self.launch("")[1])
        for t, name in [(0.8, "before.xml"), (6, "mid.xml.gz"), (14, "after.xml")]:
            with self.subTest(t=t):
                result, tail, loaded = self.launch(plan, "--load-state", name, "--threads", "4")
                self.assertEqual(result, [r for r in rows if r["timeMs"] >= t * 1000])
                self.assertEqual(tail, frames[round(t * 5):])
                # This output opens at the cut. Already completed trips
                # stay in the first segment and must not be emitted twice.
                prior = ET.fromstring(trips).findall("tripinfo")
                actual = ET.fromstring(loaded).findall("tripinfo")
                self.assertEqual(len(prior), 2)
                self.assertEqual([r.attrib for r in actual], [r.attrib for r in prior if float(r.get("arrival")) >= t])

    def test_forced_parallel_matches_attribute_edits(self):
        def run(edits, plan, n, strict=False):
            (self.d / "edits").write_text(edits)
            (self.d / "plan").write_text(plan)
            args = [ROOT / "psim2/psim2", ROOT / "examples/grid3x3/scene.psim2", "--threads", str(n), "--end", "135",
                    "--fcd", "--out", "./", "--parallel-min-vehicles", "0", "--psim2.net-updates", "plan", "--edits", "edits"]
            if not strict:
                args.append("--ignore-route-errors")
            p = subprocess.run(args, cwd=self.d, capture_output=True, text=True, timeout=40)
            if strict:
                self.assertEqual(p.returncode, 1, p.stderr[-600:])
                self.assertIn("has no valid route", p.stderr)
                return p.stderr
            self.assertEqual(p.returncode, 0, p.stderr[-600:])
            records = [json.loads(r) for r in self.d.joinpath("plan.jsonl").read_text().splitlines()]
            self.assertEqual([r["status"] for r in records], ["published"] * len(plan.splitlines()))
            return [(self.d / f).read_bytes() for f in ("fcd.csv", "tripinfo.csv", "summary.csv", "collisions.csv")]
        rows = [(15, "bus"), (27, "all"), (48, "none"), (60, "all")]
        edits = "".join(f"{t} LANE_PERMISSIONS {lane} {mode}\n" for t, mode in rows for lane in ("A1B1_0", "A1A2_0"))
        plan = "".join(f"{t} {i} access A1B1_0 {m} A1A2_0 {m}\n" for i, (t, m) in enumerate(rows))
        # Closing a route used by a future departure is a strict error
        # with either input. Also compare all outputs under the discard policy.
        failure = run(edits, "", 1, strict=True)
        self.assertEqual(run("", plan, 4, strict=True), failure)
        base = run(edits, "", 1)
        self.assertNotEqual(run("", "", 1), base)
        self.assertEqual(run("", plan, 1), base)
        self.assertEqual(run("", plan, 4), base)


if __name__ == "__main__":
    if sys.argv[1:] == ["owner"]:
        owner()
    else:
        unittest.main()
