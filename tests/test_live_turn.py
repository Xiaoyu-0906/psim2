"""Keep a car on a surviving internal turn when a later road disappears."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import SUMO
from test_net_updates import LIB, ROOT, car
from test_network_routing import reference_scene


def fixture(folder):
    reference_scene(folder, slow=False)
    nodes = ET.parse(folder / "nodes.xml")
    ET.SubElement(nodes.getroot(), "node", id="p", x="-100", y="0")
    ET.SubElement(nodes.getroot(), "node", id="q", x="0", y="100")
    nodes.write(folder / "nodes.xml")
    for name, remove in (("full", set()), ("bypass", {"B"}), ("closed", {"B", "C"})):
        edges = ET.parse(folder / "edges.xml").getroot()
        turns = ET.parse(folder / "turns.xml").getroot()
        for link in list(edges):
            if link.get("id") in remove:
                edges.remove(link)
        for conn in list(turns):
            if conn.get("from") in remove or conn.get("to") in remove:
                turns.remove(conn)
        for origin, road in (("p", "P"), ("q", "Q")):
            ET.SubElement(edges, "edge", {"from": origin, "to": "w", "id": road, "speed": "10"})
            ET.SubElement(turns, "connection", {"from": road, "to": "A"})
        ET.ElementTree(edges).write(folder / "roads.xml")
        ET.ElementTree(turns).write(folder / "links.xml")
        subprocess.run([Path(SUMO).with_name("netconvert"), "-n", "nodes.xml", "-e", "roads.xml", "-x", "links.xml",
                        "-o", name + ".net.xml", "--offset.disable-normalization", "--no-turnarounds"],
                       check=True, cwd=folder, timeout=30, stdout=subprocess.DEVNULL)
    (folder / "cars.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>'
                                     + car("now", "P A B D", 20, 5) + '</routes>')


def drive(api, test, kind, workers):
    api.start(["sumo", "-n", "full.net.xml", "-r", "cars.xml", "--threads", str(workers),
               "--step-length", "0.1", "--time-to-teleport", "2", "--psim2.access-check", "verify",
               "--no-step-log"])
    v = api.vehicle

    def change(name, shorten=False):
        kw = dict(expectedRevision=api.getNetworkRevision(), live=True)
        frozen = api.getVehicleFrame().vehicles
        before = v.getDistance("now")
        draft = api.publishNetwork(name + ".net.xml", dryRun=True, **kw)
        test.assertEqual(draft["status"], "preview", draft.get("reason"))
        test.assertEqual(api.getVehicleFrame().vehicles, frozen)
        result = api.publishNetwork(name + ".net.xml", **kw)
        test.assertEqual(result["status"], "published", result.get("reason"))
        test.assertEqual(result["demandMigration"], draft["demandMigration"])
        if shorten:
            # netconvert trims the end of A when it rebuilds the fork.
            # This time the car really is on the geometry being removed.
            test.assertGreater(frozen[0].lanePosition, api.lane.getLength("A_0"))
            test.assertEqual(result["demandMigration"]["displaced"], 1)
            test.assertEqual(api.getVehicleFrame().vehicles, ())
            api.simulationStep()
            after = api.getVehicleFrame().vehicles[0]
            test.assertEqual((after.slot, after.laneID), (frozen[0].slot, "A_0"))
            test.assertGreater(after.segment, frozen[0].segment)
            test.assertAlmostEqual(v.getDistance("now"), before)
            return
        test.assertEqual(result["demandMigration"]["displaced"], 0)
        test.assertEqual(api.getVehicleFrame().vehicles, frozen)
        test.assertAlmostEqual(v.getDistance("now"), before)

    def finish():
        if kind == "reopen":
            change("bypass")
        elif kind == "retry":
            revision = api.getNetworkRevision()
            for allowed in (["bus"], ["passenger"]):
                ans = api.setLanePermissions({"C_0": allowed}, expectedRevision=revision)
                test.assertEqual(ans["status"], "published")
                revision += 1
                api.simulationStep()
        if kind in ("held", "shorten"):
            api.simulationStep(40)
            test.assertEqual(v.getRoadID("now"), "A")
            test.assertEqual(v.getSpeed("now"), 0)
            test.assertEqual(api.simulation.getMinExpectedNumber(), 1)
            if kind == "shorten":
                change("bypass", shorten=True)
            else:
                result = api.restoreLaneOverrides(["C_0"], expectedRevision=api.getNetworkRevision())
                test.assertEqual(result["status"], "published")
                api.simulationStep()
        test.assertEqual(v.getRoute("now"), ("P", "A", "C", "D"))
        samples = []
        for _ in range(900):
            api.simulationStep()
            if api.simulation.getArrivedIDList():
                test.assertEqual(api.simulation.getArrivedIDList(), ("now",))
                break
            samples.append((v.getLaneID("now"), v.getDistance("now"), v.getSpeed("now")))
        test.assertIn("C_0", {r[0] for r in samples})
        test.assertTrue(all(a[1] <= b[1] for a, b in zip(samples, samples[1:])))
        test.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        events = api.getTransferEvents()["events"]
        expected = [("start", "road-work"), ("reinserted", "road-work")] if kind == "shorten" else []
        test.assertEqual([(e["event"], e["reason"]) for e in events], expected)
        test.assertEqual(api.getRoadWorkState()["holds"], [])
        return samples

    try:
        for _ in range(200):
            api.simulationStep()
            if v.getLaneID("now").startswith(":w_"):
                break
        test.assertTrue(v.getLaneID("now").startswith(":w_"))
        change("closed" if kind in ("shorten", "reopen") else "bypass")
        if kind == "held":
            result = api.setLanePermissions({"C_0": ["bus"]}, expectedRevision=api.getNetworkRevision())
            test.assertEqual(result["status"], "published")
        test.assertEqual(v.getRouteIndex("now"), 0)
        test.assertEqual(v.getRoute("now")[:2], ("P", "A"))
        api.simulation.saveState("turn.xml.gz")
        normal = finish()
        api.simulation.loadState("turn.xml.gz")
        test.assertEqual(finish(), normal)
        return normal
    finally:
        api.close()


@unittest.skipUnless(LIB.is_file() and SUMO, "requires netconvert and the in-process library")
class LiveTurn(unittest.TestCase):
    def test_detour_and_wait_after_an_unchanged_junction(self):
        with tempfile.TemporaryDirectory() as tmp:
            fixture(Path(tmp))
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(Path(tmp) / "cache"))
            subprocess.run([sys.executable, str(Path(__file__).resolve()), "owner"], check=True,
                           cwd=tmp, env=env, timeout=100)


if __name__ == "__main__":
    if sys.argv[1:] == ["owner"]:
        import libsumo
        check = unittest.TestCase()
        for variant in ("detour", "held", "reopen", "retry", "shorten"):
            check.assertEqual(drive(libsumo, check, variant, 1), drive(libsumo, check, variant, 6))
    else:
        unittest.main()
