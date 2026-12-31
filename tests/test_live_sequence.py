"""Metamorphic road edits with active and pending demand, rewinds and late reconnection."""
from collections import Counter
import hashlib
import json
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_live_roads import fixture
from test_measurements import SUMO
from test_net_updates import LIB, ROOT


def exercise(api, seed, threads):
    check = unittest.TestCase()
    kinds = ("open", "extra", "signal", "retimed", "turn", "closed", "gone", "cut", "noGoal", "noOrigin",
             "loop", "joined", "split", "merged")
    rng = random.Random(seed)
    sequence = [(rng.randrange(9, 28), rng.choice(kinds), bool(rng.getrandbits(1))) for _ in range(55)]
    sequence.append((16, "open", False))
    digest = hashlib.sha256()

    def sample():
        row = api.getMobilityFrame(includeRoutes=True, includeContext=True, includePending=True, includeFinished=True)
        # The renderer must reset its interpolation history on a rewind.
        row.pop("epoch")
        for vehicle in row["vehicles"]:
            vehicle.pop("segment")
        return row

    api.start(["sumo", "-n", "open.xml", "-r", "types.xml", "--seed", str(seed), "--threads", str(threads),
               "--step-length", "0.2", "--time-to-teleport", "120", "--no-step-log",
               "--device.rerouting.period", "7", "--device.rerouting.adaptation-steps", "5",
               "--statistic-output", "stat.xml", "--tripinfo-output", "trips.xml",
               "--vehroute-output", "routes.xml", "--vehroute-output.exit-times"])
    try:
        start = api.publishNetwork("open.xml", expectedRevision=0, live=True)
        check.assertEqual(start["status"], "published", start)
        tasks = [{"id": f"actor{i:03d}", "from": "A", "to": "D", "type": "car", "departMs": i * 2600}
                 for i in range(64)]
        names = [t["id"] for t in tasks]
        check.assertTrue(all(r["status"] == "accepted" for r in api.submitTrips(tasks, expectedRevision=1)["rows"]))
        for i, (wait, road, roam) in enumerate(sequence):
            api.simulationStep(api.simulation.getTime() + wait * .2)
            before = sample()
            holds = api.getRoadWorkState()
            cursor = api.getTransferEvents()
            opts = dict(expectedRevision=api.getNetworkRevision(), live=True, roam=roam, includePhysicalDetails=False)
            preview = api.publishNetwork(road + ".xml", dryRun=True, **opts)
            check.assertEqual(preview["status"], "preview", (seed, i, road, preview.get("reason")))
            check.assertEqual((sample(), api.getRoadWorkState(), api.getTransferEvents()), (before, holds, cursor))
            update = api.publishNetwork(road + ".xml", **opts)
            check.assertEqual(update["status"], "published", (seed, i, road, update.get("reason")))
            check.assertEqual(update["demandMigration"], preview["demandMigration"])
            current = sample()
            check.assertEqual([v["id"] for v in current["vehicles"]], names)
            work = api.getRoadWorkState()
            check.assertEqual(work["displaced"] - work["reinserted"], sum(h["offRoad"] for h in work["holds"]))
            digest.update(json.dumps(current, sort_keys=True).encode())
            if i % 11 == 4:
                api.simulation.saveState("saved.xml.gz")
                api.simulation.loadState("saved.xml.gz")
                check.assertEqual(sample(), current)
        api.simulationStep(800)
        check.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        check.assertTrue(all(v["state"] == "arrived" for v in sample()["vehicles"]))
        end = api.getRoadWorkState()
        check.assertGreater(end["displaced"], 0)
        check.assertEqual(end["displaced"], end["reinserted"])
        check.assertEqual(end["holds"], [])
    finally:
        api.close()
    stats = ET.parse("stat.xml")
    check.assertEqual(int(stats.find("safety").attrib["collisions"]), 0)
    check.assertEqual(int(stats.find("teleports").attrib["total"]), 0)
    completed = [v.get("id") for v in ET.parse("trips.xml").iter("tripinfo")]
    check.assertEqual(Counter(completed), Counter(names))
    return digest.hexdigest(), end["displaced"]


@unittest.skipUnless(LIB.is_file() and SUMO, "requires the psim2 in-process library and SUMO")
class LiveSequence(unittest.TestCase):
    def test_edit_preview_rewind_and_worker_order(self):
        with tempfile.TemporaryDirectory() as folder:
            fixture(Path(folder))
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(Path(folder) / "cache"))
            run = subprocess.run([sys.executable, str(Path(__file__).resolve()), "owner"],
                                 cwd=folder, env=env, capture_output=True, text=True, timeout=180)
            self.assertEqual(run.returncode, 0, run.stderr[-1800:])
            self.assertNotIn("emergency braking", run.stderr)


if __name__ == "__main__":
    if sys.argv[1:2] == ["owner"]:
        import libsumo
        for value in (25, 88, 971):
            unittest.TestCase().assertEqual(exercise(libsumo, value, 1), exercise(libsumo, value, 6))
    else:
        unittest.main()
