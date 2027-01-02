"""Paired SUMO 1.28 lane closure while one already routed car still awaits insertion."""
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import SUMO
from test_net_updates import LIB, ROOT
from test_network_routing import reference_scene

SEEDS = (11419, 12263, 12497, 12721, 13267)


def episode(api, reference, seed, folder, check):
    import traci.constants as tc
    folder.mkdir(parents=True)
    names = [row.get("id") for row in ET.parse("trips.xml").iter("trip")]
    check.assertEqual(len(names), 32)
    args = [str(SUMO) if reference else "sumo", "-n", "main.xml", "-r", "trips.xml",
            "--step-length", "0.5", "--seed", str(seed), "--end", "240", "--no-step-log",
            "--time-to-teleport", "90", "--device.rerouting.period", "0",
            "--fcd-output", str(folder / "positions.xml"), "--tripinfo-output", str(folder / "info.xml"),
            "--vehroute-output", str(folder / "routes.xml"), "--vehroute-output.last-route"]
    if not reference:
        args.extend(["--threads", "6", "--psim2.ordered-parallel", "--psim2.reference-random",
                     "--psim2.access-check", "verify"])
    api.start(args)
    ticks, observations = 0, []

    def advance(seconds):
        nonlocal ticks
        while ticks < 2 * seconds:
            api.simulationStep()
            check.assertEqual(api.simulation.getStartingTeleportNumber(), 0)
            for vehicle in api.simulation.getDepartedIDList():
                api.vehicle.subscribe(vehicle, [tc.VAR_LANE_ID, tc.VAR_LANEPOSITION, tc.VAR_POSITION, tc.VAR_SPEED])
            for vehicle, data in api.vehicle.getAllSubscriptionResults().items():
                lane = data[tc.VAR_LANE_ID]
                values = (*data[tc.VAR_POSITION], data[tc.VAR_LANEPOSITION], data[tc.VAR_SPEED])
                check.assertTrue(lane and all(math.isfinite(x) and x != tc.INVALID_DOUBLE_VALUE for x in values))
                # The file records the beginning of the step. Keep full
                # subscription precision for the numerical comparison.
                observations.append((ticks / 2, vehicle, lane, *values))
            ticks += 1

    try:
        if not reference:
            result = api.publishNetwork("main.xml", live=True, expectedRevision=0)
            check.assertEqual(result["status"], "published", result)
        advance(5)
        active = sorted(api.vehicle.getIDList())
        # A trip departing at 4.8 s can already have a computed path at
        # the 5 s boundary although the car has not entered its lane.
        affected = [v for v in names if "B" in api.vehicle.getRoute(v)]
        check.assertEqual(active, names[:3])
        check.assertEqual(affected, names[:4])
        if reference:
            api.lane.setAllowed("B_0", ["bus"])
            for vehicle in affected:
                api.vehicle.rerouteTraveltime(vehicle, currentTravelTimes=False)
        else:
            result = api.setLanePermissions({"B_0": ["bus"]}, expectedRevision=1)
            check.assertEqual(result["status"], "published", result)
        advance(5.5)
        for vehicle in affected:
            check.assertEqual(tuple(api.vehicle.getRoute(vehicle)), ("A", "C", "D"))
        advance(25)
        if reference:
            api.lane.setAllowed("B_0", ["all"])
        else:
            result = api.restoreLaneOverrides(["B_0"], expectedRevision=2)
            check.assertEqual(result["status"], "published", result)
        check.assertIn("passenger", api.lane.getAllowed("B_0"))
        check.assertFalse(api.lane.getDisallowed("B_0"))
        advance(225)
        check.assertEqual(api.simulation.getMinExpectedNumber(), 0)
    finally:
        api.close()
    frames = [(float(step.get("time")), v.get("id")) for step in ET.parse(folder / "positions.xml").iter("timestep")
              for v in step.iter("vehicle")]
    check.assertCountEqual(frames, [(t, v) for t, v, *_ in observations])
    check.assertEqual(len(set(frames)), len(frames))
    trips = {node.get("id"): [float(node.get(k)) for k in ("depart", "arrival", "duration", "waitingTime", "timeLoss")]
             for node in ET.parse(folder / "info.xml").iter("tripinfo")}
    paths = {node.get("id"): node.findall(".//route")[-1].get("edges")
             for node in ET.parse(folder / "routes.xml").iter("vehicle")}
    check.assertCountEqual(trips, names)
    check.assertCountEqual(paths.values(), ["A B D"] * 16 + ["A C D"] * 16)
    (folder / "observed.json").write_text(json.dumps(dict(samples=sorted(observations), routes=paths, trips=trips)))


@unittest.skipUnless(SUMO and LIB.is_file(), "requires Eclipse SUMO 1.28 and the in-process library")
class LiveReference(unittest.TestCase):
    def test_permission_closure_and_release(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            reference_scene(root, slow=False)
            env = dict(os.environ, PSIM2_CACHE_DIR=str(root / "cache"))
            env.pop("LIBSUMO_AS_TRACI", None)
            env.pop("LIBTRACI_AS_TRACI", None)
            for mode in ("reference", "candidate"):
                if mode == "candidate":
                    env.update(LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"))
                result = subprocess.run([sys.executable, str(Path(__file__).resolve()), "run", mode],
                                        cwd=root, env=env, capture_output=True, text=True, timeout=300)
                self.assertEqual(result.returncode, 0, result.stderr[-2300:])
            total = 0
            for seed in SEEDS:
                with self.subTest(seed=seed):
                    before, after = [json.loads((root / mode / str(seed) / "observed.json").read_text())
                                     for mode in ("reference", "candidate")]
                    self.assertEqual(before["routes"], after["routes"])
                    self.assertEqual(before["trips"], after["trips"])
                    self.assertTrue(before["samples"])
                    for a, b in zip(before["samples"], after["samples"], strict=True):
                        self.assertEqual(a[:3], b[:3])
                        for x, y in zip(a[3:], b[3:], strict=True):
                            self.assertAlmostEqual(x, y, delta=1e-6, msg=(seed, a, b))
                    total += len(before["samples"])
            # Pinned SUMO 1.28 fixture and seeds. Identical but incomplete
            # traces on both sides must not satisfy the comparison.
            self.assertEqual(total, 14261)


if __name__ == "__main__":
    if sys.argv[1:2] == ["run"]:
        reference = sys.argv[2] == "reference"
        if reference:
            import traci as api
        else:
            import libsumo as api
        for seed in SEEDS:
            episode(api, reference, seed, Path(sys.argv[2]) / str(seed), unittest.TestCase())
    else:
        unittest.main()
