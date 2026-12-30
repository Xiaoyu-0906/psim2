"""Subscription targets, E1 passages and signal records at a road replacement."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import LAUNCH, LIB, ROOT, add_side_road, car, signal


def exercise_client(with_loop):
    import libsumo as sim
    from traci import constants as tc

    args = ["sumo", "-n", "initial.xml", "-r", "cars.xml", "--step-length", "0.2"]
    if with_loop:
        args += ["-a", "devices.xml"]
    sim.start(args)
    try:
        sim.simulationStep(1)
        lane = sim.lane
        tls = sim.trafficlight
        e1 = sim.inductionloop
        sim.simulation.subscribe([tc.VAR_TIME])
        lane.subscribe("a_0", [tc.VAR_MAXSPEED, tc.LAST_STEP_VEHICLE_NUMBER])
        sim.edge.subscribe("a", [tc.LAST_STEP_VEHICLE_NUMBER])
        sim.vehicle.subscribe("one", [tc.VAR_LANE_ID, tc.VAR_SPEED])
        tls.subscribe("y", [tc.TL_CURRENT_PHASE])
        if with_loop:
            e1.subscribe("inside", [tc.LAST_STEP_VEHICLE_ID_LIST, tc.LAST_STEP_OCCUPANCY])

        def remove_side(dry):
            return sim.publishNetwork("plain.xml", expectedRevision=0, dryRun=dry, migrateOccupied=True)

        trial = remove_side(True)
        assert trial["status"] == "preview", trial
        # A new observer, even before its start time, prevents removing
        # its road. No user command may inherit the earlier approval.
        sim.edge.subscribe("side", [tc.LAST_STEP_VEHICLE_NUMBER], begin=4)
        blocked = remove_side(False)
        assert blocked["status"] == "rejected" and "side" in blocked["reason"], blocked
        assert sim.getNetworkRevision() == 0 and "side" in sim.edge.getIDList()
        sim.edge.unsubscribe("side")
        lane.subscribe("side_0", [tc.VAR_LENGTH])
        blocked = remove_side(True)
        assert blocked["status"] == "rejected" and "side_0" in blocked["reason"], blocked
        lane.unsubscribe("side_0")
        assert remove_side(True) == trial
        assert remove_side(False)["revision"] == 1
        assert "side_0" not in lane.getIDList()
        if with_loop:
            assert e1.getLaneID("inside") == "a_0"
            assert "one" in e1.getLastStepVehicleIDs("inside")

        for tick in (1.2, 2, 4, 7, 11):
            sim.simulationStep(tick)
            assert sim.simulation.getSubscriptionResults()[tc.VAR_TIME] == tick
            assert lane.getSubscriptionResults("a_0")[tc.VAR_MAXSPEED] == lane.getMaxSpeed("a_0")
            count = sim.edge.getLastStepVehicleNumber("a")
            assert lane.getSubscriptionResults("a_0")[tc.LAST_STEP_VEHICLE_NUMBER] == count
            assert sim.edge.getSubscriptionResults("a")[tc.LAST_STEP_VEHICLE_NUMBER] == count
            assert tls.getSubscriptionResults("y")[tc.TL_CURRENT_PHASE] == tls.getPhase("y")
            state = sim.vehicle.getSubscriptionResults("one")
            assert state[tc.VAR_LANE_ID] == sim.vehicle.getLaneID("one")
            assert state[tc.VAR_SPEED] == sim.vehicle.getSpeed("one")
            if with_loop:
                measured = e1.getSubscriptionResults("inside")
                assert measured[tc.LAST_STEP_OCCUPANCY] == e1.getLastStepOccupancy("inside")
                assert measured[tc.LAST_STEP_VEHICLE_ID_LIST] == e1.getLastStepVehicleIDs("inside")
            if tick == 2:
                result = sim.publishNetwork("initial.xml", expectedRevision=1, migrateOccupied=True)
                assert result["status"] == "published", result
                assert "side_0" in lane.getIDList()
    finally:
        sim.close()


class NetworkObservers(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        (self.d / "initial.xml").write_text(add_side_road(signal()))
        (self.d / "plain.xml").write_text(signal())
        demand = car("one", "a b", 10, 3) + car("two", "a b", 10, 3, 7)
        (self.d / "cars.xml").write_text('<routes><vType id="car" sigma="0" speedDev="0"/>' + demand + '</routes>')
        (self.d / "devices.xml").write_text(
            '<additional><inductionLoop id="inside" lane="a_0" pos="10" length="15" period="3" file="data.xml"/>'
            '<inductionLoop id="ahead" lane="b_0" pos="5" period="3" file="data.xml"/>'
            '<timedEvent type="SaveTLSProgram" source="y" dest="phases.xml"/></additional>')

    def launch(self, plan, *extra):
        (self.d / "plan").write_text(plan)
        cmd = [LAUNCH, "-n", "initial.xml", "-r", "cars.xml", "-a", "devices.xml", "--end", "34",
               "--step-length", "0.2", "--no-warnings", "--psim2.net-updates", "plan", *extra]
        subprocess.run(cmd, cwd=self.d, env=self.env, check=True, timeout=30)
        records = [json.loads(x) for x in (self.d / "plan.jsonl").read_text().splitlines()]
        return records, [(self.d / path).read_bytes() for path in ("data.xml", "phases.xml")]

    def test_occupied_loop_and_program_after_reindex(self):
        _, baseline = self.launch("")
        rows = ET.fromstring(baseline[0]).findall("interval")
        self.assertEqual(sum(int(r.get("nVehContrib")) for r in rows if r.get("id") == "inside"), 2)
        self.assertGreater(float(next(r for r in rows if r.get("id") == "inside").get("occupancy")), 0)
        self.assertGreater(len(ET.fromstring(baseline[1]).findall(".//phase")), 1)
        plan = "1 0 dryRun plain.xml\n1 0 publish plain.xml\n4 1 publish initial.xml\n"
        records, outputs = self.launch(plan, "--save-state.times", "2", "--save-state.files", "saved.xml.gz")
        self.assertEqual([r["status"] for r in records], ["preview", "published", "published"], records)
        self.assertEqual(outputs, baseline)
        records, outputs = self.launch(plan, "--threads", "4", "--load-state", "saved.xml.gz")
        self.assertEqual([r["revision"] for r in records], [2])
        self.assertEqual(outputs, baseline)
        (self.d / "plain.xml").write_text(signal().replace("0,0 100,0", "0,1 100,1"))
        records, outputs = self.launch("1 0 publish plain.xml\n")
        self.assertEqual(records[0]["status"], "rejected")
        self.assertIn("inside", records[0]["reason"])
        self.assertEqual(outputs, baseline)

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_preserve_subscriptions(self):
        self.env.update(LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"))
        for mode in ("plain", "loops"):
            with self.subTest(mode=mode):
                subprocess.run([sys.executable, Path(__file__).resolve(), mode], env=self.env,
                               cwd=self.d, timeout=30, check=True)


if __name__ == "__main__":
    if sys.argv[1:] in (["plain"], ["loops"]):
        exercise_client(sys.argv[1] == "loops")
    else:
        unittest.main()
