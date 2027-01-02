"""Keep a car on a surviving internal turn when a later road disappears."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import SUMO
from test_live_roads import roads
from test_net_updates import LIB, ROOT, car
from test_network_routing import reference_scene


def fixture(folder):
    reference_scene(folder, slow=False)
    nodes = ET.parse(folder / "nodes.xml")
    ET.SubElement(nodes.getroot(), "node", id="p", x="-100", y="0")
    ET.SubElement(nodes.getroot(), "node", id="q", x="0", y="100")
    nodes.write(folder / "nodes.xml")
    ET.SubElement(nodes.getroot(), "node", id="o", x="-190", y="-10")
    nodes.write(folder / "upstream.xml")
    variants = (("full", set()), ("bypass", {"B"}), ("closed", {"B", "C"}),
                ("upstream", set()), ("lanes", {"C"}), ("lanes-cut", {"B", "C"}))
    for name, remove in variants:
        edges = ET.parse(folder / "edges.xml").getroot()
        turns = ET.parse(folder / "turns.xml").getroot()
        for link in list(edges):
            if link.get("id") in remove:
                edges.remove(link)
        for conn in list(turns):
            if conn.get("from") in remove or conn.get("to") in remove:
                turns.remove(conn)
        split = name.startswith("lanes")
        ET.SubElement(edges, "edge", {"from": "p", "to": "w", "id": "P", "speed": "10",
                                       "numLanes": "2" if split else "1"})
        ET.SubElement(turns, "connection", {"from": "P", "to": "A", "fromLane": "0", "toLane": "0"})
        if split:
            ET.SubElement(edges, "edge", {"from": "w", "to": "b", "id": "X", "speed": "6",
                                           "shape": "0,0 90,55 140,70 250,0"})
            ET.SubElement(turns, "connection", {"from": "P", "to": "X", "fromLane": "1", "toLane": "0"})
            ET.SubElement(turns, "connection", {"from": "X", "to": "D"})
        else:
            ET.SubElement(edges, "edge", {"from": "q", "to": "w", "id": "Q", "speed": "10"})
            ET.SubElement(turns, "connection", {"from": "Q", "to": "A"})
        if name == "upstream":
            ET.SubElement(edges, "edge", {"from": "o", "to": "p", "id": "O", "speed": "10"})
            ET.SubElement(turns, "connection", {"from": "O", "to": "P"})
        ET.ElementTree(edges).write(folder / "roads.xml")
        ET.ElementTree(turns).write(folder / "links.xml")
        node_file = "upstream.xml" if name == "upstream" else "nodes.xml"
        subprocess.run([Path(SUMO).with_name("netconvert"), "-n", node_file, "-e", "roads.xml", "-x", "links.xml",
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


def stopped_trip(api, case, retry):
    fleet = ET.parse("cars.xml")
    ET.SubElement(fleet.find("vehicle"), "stop", lane="A_0", endPos="50", duration="2")
    ET.SubElement(fleet.find("vehicle"), "stop", lane="D_0", endPos="50", duration="6")
    fleet.write("service.xml")
    api.start(["sumo", "-n", "full.net.xml", "-r", "service.xml", "--step-length", "0.1", "--threads", "6",
               "--psim2.access-check", "verify", "--time-to-teleport", "3", "--stop-output", "service-stops.xml",
               "--no-step-log"])
    try:
        case.assertEqual(api.publishNetwork("full.net.xml", expectedRevision=0, live=True)["status"], "published")
        api.simulationStep()
        closed = api.setLanePermissions({"B_0": ["bus"], "C_0": ["bus"]}, expectedRevision=1)
        case.assertEqual(closed["status"], "published")
        for _ in range(200):
            api.simulationStep()
            if api.vehicle.getLaneID("now").startswith(":w_"):
                break
        case.assertTrue(api.vehicle.getLaneID("now").startswith(":w_"))
        case.assertEqual(len(api.getRoadWorkState()["holds"]), 1)
        if retry:
            case.assertEqual(api.setLanePermissions({"Q_0": ["bus"]}, expectedRevision=2)["status"], "published")
            api.simulationStep()
            case.assertEqual(api.vehicle.getRoute("now"), ("P", "A", "B", "D"))
        update = api.restoreLaneOverrides(["C_0"], expectedRevision=api.getNetworkRevision())
        case.assertEqual(update["status"], "published")
        api.simulationStep()
        case.assertEqual(api.vehicle.getRoute("now"), ("P", "A", "C", "D"))
        api.simulationStep(100)
        case.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        case.assertEqual(api.getTransferEvents()["events"], [])
    finally:
        api.close()
    stops = ET.parse("service-stops.xml").findall("stopinfo")
    case.assertEqual([s.get("lane") for s in stops], ["A_0", "D_0"])
    for s, seconds in zip(stops, (2, 6)):
        case.assertAlmostEqual(float(s.get("ended")) - float(s.get("started")), seconds)
    return [s.attrib for s in stops]


def braking_and_history(api, case, kind):
    # Once past the last braking point the other exit is no longer an
    # option. Removing a road already behind the car is a separate case.
    near = kind == "braking"
    source = "lanes.net.xml" if near else "upstream.net.xml"
    length = float(ET.parse(source).find("edge[@id='P']/lane").get("length"))
    itinerary = "P A B D" if near else "O P A"
    item = ET.fromstring(car("now", itinerary, length - 3 if near else 15, 10))
    item.set("departLane", "0")
    if kind == "stop":
        ET.SubElement(item, "stop", lane="A_0", endPos="60", duration="2")
    cars = ET.parse("cars.xml")
    cars.getroot().remove(cars.find("vehicle"))
    cars.getroot().append(item)
    cars.write("history.xml")
    api.start(["sumo", "-n", source, "-r", "history.xml", "--step-length", "0.1", "--threads", "6",
               "--no-step-log", "--time-to-teleport", "3", "--stop-output", "prior-stops.xml"])
    v = api.vehicle
    try:
        api.simulationStep()
        if near:
            case.assertEqual(v.getLaneID("now"), "P_0")
            case.assertAlmostEqual(length - v.getLanePosition("now"), 3)
            case.assertAlmostEqual(v.getSpeed("now"), 10)
        else:
            for _ in range(300):
                if v.getLaneID("now").startswith(":w_") and v.getLanePosition("now") > 5:
                    break
                api.simulationStep()
            case.assertTrue(v.getLaneID("now").startswith(":w_"))
            case.assertGreater(v.getLanePosition("now"), 5)
        before = api.getVehicleFrame().vehicles
        update = api.publishNetwork("lanes-cut.net.xml" if near else "full.net.xml", expectedRevision=0, live=True)
        case.assertEqual(update["status"], "published", update.get("reason"))
        case.assertEqual(update["demandMigration"]["displaced"], 0)
        case.assertEqual(api.getVehicleFrame().vehicles, before)
        if near:
            case.assertEqual(v.getRoute("now")[:2], ("P", "A"))
            api.simulationStep(15)
            case.assertEqual(v.getRoadID("now"), "A")
            case.assertEqual(len(api.getRoadWorkState()["holds"]), 1)
            # Restore before reaching the end of A.
            again = api.publishNetwork(source, expectedRevision=1, live=True)
            case.assertEqual(again["status"], "published", again.get("reason"))
            case.assertIn("B", v.getRoute("now"))
        else:
            case.assertEqual(v.getRoute("now"), ("O", "P", "A"))
            case.assertEqual(v.getRouteIndex("now"), 1)
            case.assertEqual(update["demandMigration"]["searches"], 0)
        api.simulationStep(100)
        case.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        if not near:
            case.assertEqual(api.getTransferEvents()["events"], [])
    finally:
        api.close()
    if kind == "stop":
        case.assertEqual([s.get("lane") for s in ET.parse("prior-stops.xml").findall("stopinfo")], ["A_0"])


def repeated_destination(api, case, permission, reopen, record=False):
    # The car is committed to A, but only its second visit can finish the
    # journey. A full graph and a permission overlay have the same effect.
    full = roads("joined")
    closed = ET.fromstring(full)
    closed.find("edge[@id='E']/lane").set("allow", "bus")
    Path("loop.xml").write_text(full)
    Path("lap.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>'
                               + car("lap", "F A E F A", 107, 10) + "</routes>")
    output = ["--vehroute-output", "lap-routes.xml", "--vehroute-output.last-route"] if record else []
    api.start(["sumo", "-n", "loop.xml", "-r", "lap.xml", "--step-length", "0.1",
               "--threads", "6" if permission else "1", "--time-to-teleport", "3",
               "--psim2.access-check", "verify", "--no-step-log", *output])

    def publish(xml):
        result = api.publishNetwork(xml, live=True, expectedRevision=api.getNetworkRevision())
        case.assertEqual(result["status"], "published", result.get("reason"))

    def finish():
        if permission:
            result = api.restoreLaneOverrides(["E_0"], expectedRevision=api.getNetworkRevision())
            case.assertEqual(result["status"], "published")
        else:
            publish(full)
        visited = [first, api.vehicle.getRoadID("lap")]
        for tick in range(1000):
            api.simulationStep()
            if tick == 0:
                # The frozen prefix belongs to an active journey. The
                # engine releases it after writing the arrival outputs.
                live = api.getMobilityFrame(includeRoutes=True)["vehicles"][0]
                case.assertEqual(live["history"] + live["route"], ["F", "A", "E", "F", "A"])
            if api.simulation.getArrivedIDList():
                case.assertEqual(api.simulation.getArrivedIDList(), ("lap",))
                break
            road = api.vehicle.getRoadID("lap")
            if visited[-1] != road:
                visited.append(road)
        case.assertEqual(visited, ["F", "A", "E", "F", "A"])
        case.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        case.assertEqual(api.getTransferEvents()["events"], [])
        row = api.getMobilityFrame(includeRoutes=True, includeFinished=True)["vehicles"][0]
        case.assertEqual((row["state"], row["departedMs"]), ("arrived", 0))
        case.assertGreater(row["arrivedMs"], reopen * 1000)
        return row["arrivedMs"]

    try:
        publish(full)
        api.simulationStep()
        first = api.vehicle.getRoadID("lap")
        case.assertEqual(first, "F")
        if permission:
            result = api.setLanePermissions({"E_0": ["bus"]}, expectedRevision=1)
            case.assertEqual(result["status"], "published")
        else:
            publish(ET.tostring(closed, encoding="unicode"))
        api.simulationStep(reopen)
        state = api.getMobilityFrame(includeFinished=True)["vehicles"][0]
        case.assertEqual((state["state"], state["lane"]), ("waiting-road", "A_0"))
        if record:
            return finish()
        api.simulation.saveState("lap.xml.gz")
        expected = finish()
        api.simulation.loadState("lap.xml.gz")
        case.assertEqual(finish(), expected)
        return expected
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
        check.assertEqual(stopped_trip(libsumo, check, False), stopped_trip(libsumo, check, True))
        for variant in ("braking", "past", "stop"):
            braking_and_history(libsumo, check, variant)
        for reopen in (10, 30):
            reference = repeated_destination(libsumo, check, False, reopen)
            check.assertEqual(repeated_destination(libsumo, check, True, reopen), reference)
            check.assertEqual(repeated_destination(libsumo, check, True, reopen, record=True), reference)
            completed = ET.parse("lap-routes.xml").findall("vehicle")
            check.assertEqual([v.get("id") for v in completed], ["lap"])
            check.assertEqual(completed[0].find("route").get("edges").split(), ["F", "A", "E", "F", "A"])
    else:
        unittest.main()
