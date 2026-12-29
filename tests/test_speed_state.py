"""Scheduled and completed edits follow their lane ID through a publication."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import LIB, ROOT, car, road


class SpeedState(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.app = ROOT / "psim2/psim2"
        self.net = self.root / "old.xml"
        self.net.write_text(road())
        (self.root / "next.xml").write_text(road(speed=4))
        (self.root / "conflict.xml").write_text(road(speed=4).replace('speed="10"', 'speed="7"'))
        (self.root / "cars.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>'
                                           + car("first", "a b", 10, 2) + '</routes>')

    def test_file_edits(self):
        def call(*args):
            subprocess.run(list(map(str, args)), cwd=self.root, check=True, capture_output=True, timeout=30)
        call(sys.executable, ROOT / "tools/psim2scen.py", "old.xml", "cars.xml", "base.psim2", "--full-net")
        for name in ("next", "conflict"):
            call(sys.executable, ROOT / "tools/psim2net.py", name + ".xml", name + ".network")
        (self.root / "plan").write_text("1 0 publish next.network\n3 2 publish conflict.network\n"
                                       "4 2 dryRun next.network\n5 2 publish next.network\n")
        edits = self.root / "edits"
        edits.write_text("2 LANE_SPEED a_0 3\n")

        def run(*extra):
            call(self.app, "base.psim2", "--fcd", "--out", "./", "--edits", "edits", "--psim2.net-updates", "plan", *extra)
            return ([json.loads(row) for row in (self.root / "plan.jsonl").read_text().splitlines()],
                    (self.root / "fcd.csv").read_bytes().splitlines())
        rows, data = run("--save-state.times", "3,6", "--save-state.files", "s.xml,t.xml")
        self.assertEqual([x["status"] for x in rows], ["published", "rejected", "preview", "published"])
        self.assertEqual(rows[0]["revision"], 1)
        self.assertIn("conflicting speed", rows[1]["reason"])
        self.assertEqual(rows[-1]["revision"], 3)
        for cut, state in [(3, "s.xml"), (6, "t.xml")]:
            later, result = run("--threads", "4", "--load-state", state)
            self.assertEqual(later, [x for x in rows if x["timeMs"] >= 1000 * cut])
            self.assertEqual(result[1:], [r for r in data[1:] if float(r.split(b",")[0]) >= cut])
        speeds = [float(r.split(b",")[4]) for r in data[1:] if r.split(b",")[2] == b"a_0" and float(r.split(b",")[0]) > 6]
        self.assertTrue(speeds)
        self.assertLessEqual(max(speeds), 3.0)
        edits.write_text("2 LANE_PERMISSIONS a_0 passenger,bus\n")
        (self.root / "conflict.xml").write_text(road(speed=4).replace('id="a_0"', 'id="a_0" allow="bus"'))
        call(sys.executable, ROOT / "tools/psim2net.py", "conflict.xml", "conflict.network")
        rows, _ = run()
        self.assertEqual([r["status"] for r in rows], ["published", "rejected", "preview", "published"])
        self.assertIn("conflicting permissions", rows[1]["reason"])

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_batch_revision_subscription_and_rewind(self):
        env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"))
        subprocess.run([sys.executable, "-c", """
import libsumo as api
from traci.constants import VAR_MAXSPEED
api.start(["sumo", "-n", "old.xml", "-r", "cars.xml"])
try:
    api.simulationStep(1)
    def state():
        return (api.getNetworkRevision(), api.lane.getMaxSpeed("a_0"), api.lane.getMaxSpeed("b_0"))
    api.lane.subscribe("a_0", [VAR_MAXSPEED])
    batch = {"a_0": 4., "b_0": 3.}
    assert state() == (0, 10, 10)
    assert api.setLaneSpeeds(batch, expectedRevision=0, dryRun=True)["status"] == "preview"
    assert api.setLaneSpeeds({"a_0": 6, "missing": 2}, expectedRevision=0)["status"] == "rejected"
    assert state() == (0, 10, 10)
    for invalid in [{}, {"a_0": float("nan")}, {"b_0": -1}, {"b_0": True}]:
        try:
            api.setLaneSpeeds(invalid, expectedRevision=0)
        except ValueError:
            continue
        raise AssertionError(invalid)
    assert api.setLaneSpeeds(batch, expectedRevision=0)["revision"] == 1
    assert api.setLaneSpeeds({"a_0": 2}, expectedRevision=0)["status"] == "rejected"
    assert state() == (1, 4, 3)
    api.simulationStep(2)
    assert api.lane.getSubscriptionResults("a_0")[VAR_MAXSPEED] == 4
    api.lane.unsubscribe("a_0")
    # Stale editor work can outlive its candidate file. The revision guard
    # must still return the current revision, for both preview and publish.
    for dry in (False, True):
        stale = api.publishNetwork("no-longer-present.net.xml", expectedRevision=0, dryRun=dry)
        assert (stale["status"], stale["revision"], stale["dryRun"]) == ("rejected", 1, dry)
        assert "stale" in stale["reason"] and state() == (1, 4, 3)
    try:
        api.publishNetwork("no-longer-present.net.xml", expectedRevision=1)
    except FileNotFoundError:
        assert state() == (1, 4, 3)
    else:
        raise AssertionError("A current request must check the candidate file")
    api.lane.setAllowed("a_0", ["bus", "passenger"])
    assert api.getNetworkRevision() == 2
    api.simulation.saveState("rev.xml")
    api.edge.setMaxSpeed("a", 6)
    api.edge.setDisallowed("a", ["bus"])
    assert state() == (4, 6, 3)
    api.simulation.loadState("rev.xml")
    assert state() == (2, 4, 3)
    assert api.lane.getAllowed("a_0") == ("passenger", "bus")
    # The conflicting limit on b must not invalidate a previous override.
    assert api.publishNetwork("next.xml", expectedRevision=2, migrateOccupied=True)["status"] == "rejected"
    assert state() == (2, 4, 3)
    result = api.publishNetwork("old.xml", expectedRevision=2, migrateOccupied=True)
    assert result["status"] == "published", result
    assert state() == (3, 4, 3)
finally:
    api.close()
"""], env=env, cwd=self.root, check=True, timeout=45)

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_client(self):
        env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"))
        subprocess.run([sys.executable, "-c", """
import libsumo as api
api.start(["sumo", "-n", "old.xml", "-r", "cars.xml"])
try:
    api.simulationStep(1)
    api.lane.setMaxSpeed("a_0", 3)
    api.simulation.saveState("before.xml")
    for i in range(2):
        if i: api.simulation.loadState("before.xml")
        assert api.publishNetwork("next.xml", expectedRevision=0, migrateOccupied=True)["status"] == "rejected"
        assert api.publishNetwork("next.xml", expectedRevision=1, migrateOccupied=True)["revision"] == 2
        assert (api.lane.getMaxSpeed("a_0"), api.lane.getMaxSpeed("b_0")) == (3, 4)
        api.simulationStep(7)
        assert api.vehicle.getSpeed("first") <= 3
finally:
    api.close()
"""], env=env, cwd=self.root, check=True, timeout=30)


if __name__ == "__main__":
    unittest.main()
