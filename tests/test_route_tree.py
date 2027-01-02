"""A search tree has one source, one driver and a single immutable clock."""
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

from test_live_roads import roads
from test_net_updates import LIB, ROOT, add_side_road


def check_queries(api, check, workers, randomized):
    network = add_side_road(roads("joined"))
    Path("place.xml").write_text(network)
    Path("types.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>'
                                 '<vType id="slow" maxSpeed="6" speedDev="0" sigma="0"/></routes>')
    api.start(["sumo", "-n", "place.xml", "-r", "types.xml", "--threads", str(workers),
               "--weights.random-factor", "2" if randomized else "1", "--no-step-log"])
    check.assertEqual(api.publishNetwork("place.xml", live=True, expectedRevision=0)["status"], "published")
    rows = []
    for i in range(330):
        rows.append({"id": f"job{i}", "from": ("A", "C", "D", "E", "F", "side")[i % 6],
                     "to": ("D", "E", "F", "A", "C", "side", "missing")[i % 7], "type": "slow" if i % 3 == 2 else "car",
                     "departPos": 1 + i / 32, "arrivalPos": 16 - i / 32})
    rng = random.Random(3373)
    rng.shuffle(rows)
    # Reach a distant, unreachable, duplicate, near, then a return
    # destination. Scalar planning deliberately bypasses tree grouping.
    front = [dict(id=f"z{i}", type="car", to=edge, departPos=15, arrivalPos=5, **{"from": "A"})
             for i, edge in enumerate(("D", "side", "D", "C", "A", "F"))]
    rows = front + rows
    digest = hashlib.sha256()

    def compare():
        revision = api.getNetworkRevision()
        batch = api.planRoutes(rows, expectedRevision=revision)
        expected = [api.planRoutes([row], expectedRevision=revision)["rows"][0] for row in rows]
        for got, want in zip(batch["rows"], expected, strict=True):
            check.assertEqual(got, want)
        check.assertEqual(batch["sharedLegs"] > 0, not randomized)
        check.assertTrue(any(row["status"] == "unreachable" for row in expected))
        check.assertTrue(any(row["status"] == "rejected" for row in expected))
        digest.update(json.dumps(expected, sort_keys=True).encode())
        check.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        return expected

    before = compare()
    check.assertEqual(before[0]["edges"], ["A", "C", "D"])
    check.assertEqual(before[4]["edges"], ["A", "E", "F", "A"])
    reply = api.setLanePermissions({"C_0": ["bus"]}, expectedRevision=1)
    check.assertEqual(reply["status"], "published", reply)
    closed = compare()
    check.assertEqual(closed[0]["status"], "unreachable")
    check.assertEqual(closed[3]["status"], "unreachable")
    check.assertEqual(api.restoreLaneOverrides(["C_0"], expectedRevision=2)["status"], "published")
    check.assertEqual(compare(), before)
    api.simulationStep()
    rows.reverse()
    compare()
    return digest.hexdigest()


def check_limits(api, check):
    Path("roads.xml").write_text(roads("open"))
    Path("fleet.xml").write_text(
        '<routes><vType id="car" speedDev="0" sigma="0"/><route id="main" edges="A B D"/>'
        '<vehicle id="lead" type="car" route="main" depart="0" departPos="70"/>'
        '<vehicle id="rear" type="car" route="main" depart="0" departPos="20"/></routes>')
    api.start(["sumo", "-n", "roads.xml", "-r", "fleet.xml", "--no-step-log"])
    published = api.publishNetwork("roads.xml", expectedRevision=0, live=True)
    check.assertEqual(published["status"], "published", published)
    check.assertFalse(published["unchanged"])
    api.simulationStep(2)
    check.assertEqual(len(api.getVehicleFrame().vehicles), 2)
    graph = ET.fromstring(roads("open"))
    graph.find("edge[@id='D']/lane").set("speed", "7")
    xml = ET.tostring(graph, encoding="unicode")
    for data, count, detailed in (("roads.xml", 0, True), (xml, 1, True), (xml, 0, False),
                                  ("roads.xml", 1, False)):
        before = api.getVehicleFrame().vehicles
        args = dict(live=True, expectedRevision=api.getNetworkRevision(), includePhysicalDetails=detailed)
        old = api.lane.getMaxSpeed("D_0")
        preview = api.publishNetwork(data, dryRun=True, **args)
        check.assertEqual(preview["status"], "preview", preview)
        check.assertEqual(api.lane.getMaxSpeed("D_0"), old)
        result = api.publishNetwork(data, **args)
        check.assertEqual(result["status"], "published", result)
        check.assertEqual((result["unchanged"], result["laneLimitCount"]), (not count, count))
        check.assertEqual(preview["physicalMigration"], result["physicalMigration"])
        migration = result["physicalMigration"]
        if detailed:
            check.assertEqual(len(migration["vehicles"]), 2)
            check.assertEqual(len(migration["followingChecks"]), 1)
            check.assertTrue(all(v["displacement"] == 0 for v in migration["vehicles"]))
        else:
            check.assertEqual((migration["vehicleCount"], migration["followingCheckCount"]), (2, 1))
        check.assertEqual(api.getVehicleFrame().vehicles, before)
        check.assertEqual(api.lane.getMaxSpeed("D_0"), 7 if data == xml else 10)
    # A policy switch activates work even when topology is unchanged.
    result = api.publishNetwork("roads.xml", expectedRevision=api.getNetworkRevision(), live=True, roam=True)
    check.assertFalse(result["unchanged"])
    check.assertEqual(result["status"], "published")
    api.simulationStep(90)
    check.assertEqual(api.simulation.getMinExpectedNumber(), 0)


@unittest.skipUnless(LIB.is_file(), "requires the psim2 in-process library")
class RouteTree(unittest.TestCase):
    def owner(self, mode, threads):
        with tempfile.TemporaryDirectory() as folder:
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(Path(folder) / "cache"))
            p = subprocess.run([sys.executable, str(Path(__file__).resolve()), mode, str(threads)],
                               cwd=folder, env=env, text=True, capture_output=True, timeout=90)
            self.assertEqual(p.returncode, 0, p.stderr[-2400:])
            return p.stdout.strip()

    def test_tree_matches_scalar(self):
        for mode in ("shared", "random"):
            with self.subTest(mode=mode):
                self.assertEqual(self.owner(mode, 1), self.owner(mode, 6))

    def test_speed_and_policy(self):
        self.owner("limits", 1)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[2].isdigit():
        import libsumo
        try:
            if sys.argv[1] == "limits":
                check_limits(libsumo, unittest.TestCase())
            else:
                print(check_queries(libsumo, unittest.TestCase(), int(sys.argv[2]), sys.argv[1] == "random"))
        finally:
            if libsumo.isLoaded():
                libsumo.close()
    else:
        unittest.main()
