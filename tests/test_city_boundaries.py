"""Check physical endpoints, clocks and service admission independently of route scans."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_city_context import intersection
from test_measurements import SUMO
from test_net_updates import LIB, ROOT
from test_walk_edits import footways


def frame(api):
    return api.getMobilityFrame(includeRoutes=True, includeFinished=True, includePending=True)


def open_walk(api, net, person="", *args):
    Path("place.xml").write_text(net)
    Path("trips.xml").write_text('<routes><vType id="p" vClass="pedestrian" speedDev="0"/>' + person + '</routes>')
    api.start(["sumo", "-n", "place.xml", "-r", "trips.xml", "--threads", "6", "--step-length", ".5",
               "--pedestrian.striping.dawdling", "0", "--no-step-log", *args])
    reply = api.publishNetwork("place.xml", expectedRevision=0, live=True)
    if reply["status"] != "published":
        raise AssertionError(reply)


def check_walk_endpoints(api, case):
    net = footways("open")
    for late, edge in ((False, "D"), (True, "A")):
        open_walk(api, net)
        task = {"id": "p", "type": "p", "kind": "walk", "from": "A", "to": "D",
                "departPos": 126, "arrivalPos": 90, "departMs": 15000 if late else 0}
        case.assertEqual(api.submitTrips([task], expectedRevision=1)["rows"][0]["status"], "accepted")
        api.simulationStep(2)
        before = frame(api)
        for variant in ("open", "turn"):
            graph = ET.fromstring(footways(variant))
            graph.find(f"edge[@id='{edge}']/lane").set("length", "30")
            for preview in (True, False):
                reply = api.publishNetwork(ET.tostring(graph, encoding="unicode"), expectedRevision=1,
                                           dryRun=preview, live=True)
                case.assertEqual(reply["status"], "rejected", reply)
                case.assertIn("outside road", reply["reason"])
                case.assertEqual((api.getNetworkRevision(), frame(api)), (1, before))
        api.simulationStep(210)
        case.assertEqual(frame(api)["people"][0]["state"], "arrived")
        api.close()


def check_walking_area(api, case):
    from traci.exceptions import TraCIException
    plan = intersection()
    net = plan.compile()
    open_walk(api, net)
    for preview in (True, False):
        reply = api.setLanePermissions({"ni_0": []}, expectedRevision=1, dryRun=preview)
        case.assertEqual(reply["status"], "rejected")
        case.assertEqual(api.getNetworkRevision(), 1)
    with case.assertRaises(TraCIException):
        api.lane.setAllowed("ni_0", ["bus"])
    case.assertEqual(api.getNetworkRevision(), 1)
    walk = {"id": "p", "kind": "walk", "type": "p", "from": "si", "to": "si",
            "departPos": 5, "arrivalPos": 15}
    case.assertEqual(api.submitTrips([walk], expectedRevision=1)["rows"][0]["status"], "accepted")
    api.simulationStep(20)
    case.assertEqual(frame(api)["people"][0]["state"], "arrived")
    api.close()

    # XML lists only the two normal roads. Keep this explicit itinerary
    # while still walking on a sidewalk, in an area or on a crossing.
    length = float(ET.fromstring(net).find("edge[@id='ni']/lane").get("length"))
    person = (f'<person id="p" type="p" depart="0" departPos="{length-12}">'
              '<walk edges="ni no" speed="1.4" arrivalPos="10"/></person>')
    edited = plan.prohibit("wi", "no").compile()
    for target in ("ni", ":mid_w", ":mid_c"):
        open_walk(api, net, person)
        for _ in range(250):
            api.simulationStep()
            before = frame(api)["people"]
            if before[0]["pose"] and before[0]["pose"]["edge"].startswith(target):
                break
        else:
            case.fail("did not reach " + target)
        case.assertEqual(before[0]["route"], ["ni", "no"])
        for preview in (True, False):
            reply = api.publishNetwork(edited, expectedRevision=1, dryRun=preview, live=True)
            case.assertEqual(reply["status"], "preview" if preview else "published", reply)
            case.assertNotIn("walks", reply["demandMigration"])
            case.assertEqual(frame(api)["people"], before)
        api.simulationStep(180)
        case.assertEqual(frame(api)["people"][0]["state"], "arrived")
        api.close()


def check_slope(api, case):
    # Horizontal distance 80, rise 60, spatial length 100. The first
    # lane is flat and belongs to cars. The pedestrian is on lane 1.
    net = ('<net version="1.20"><edge id="walk" from="a" to="b">'
           '<lane id="walk_0" index="0" allow="passenger" speed="10" length="80" shape="0,-3,0 80,-3,0"/>'
           '<lane id="walk_1" index="1" allow="pedestrian" speed="2" length="80" shape="0,0,0 80,0,60"/>'
           '</edge><junction id="a" type="dead_end" incLanes="" intLanes=""/>'
           '<junction id="b" type="dead_end" incLanes="walk_0 walk_1" intLanes=""/></net>')
    person = ('<person id="p" type="p" depart="0" departPos="40">'
              '<walk edges="walk" speed="1.4" arrivalPos="70"/></person>')
    open_walk(api, net, person, "--fcd-output", "slope.xml")
    api.simulationStep()
    rider, = frame(api)["people"]
    case.assertEqual(rider["lane"], "walk_1")
    case.assertEqual([rider["pose"][k] for k in ("x", "z", "position")], [40, 30, 40])
    api.simulationStep(5)
    api.close()
    samples = list(ET.parse("slope.xml").iter("person"))
    case.assertGreater(len(samples), 5)
    for p in samples:
        case.assertAlmostEqual(float(p.get("x")), float(p.get("pos")), delta=.01)
        case.assertAlmostEqual(float(p.get("z")), float(p.get("pos")) * .75, delta=.01)


def check_clocks(api, case):
    from live_city import setup
    setup(Path.cwd())
    fleet = Path("types.xml")
    fleet.write_text(fleet.read_text().replace("</routes>",
        '<person id="file" type="walker" depart="0.5" departPos="75">'
        '<walk edges="path" arrivalPos="88" speed="1.4"/></person></routes>'))
    api.start(["sumo", "-n", "roads.xml", "-r", "types.xml", "-a", "stops.xml",
               "--begin", ".5", "--step-length", "1", "--threads", "6", "--no-step-log"])
    tasks = [
        {"id": "now", "kind": "walk", "type": "walker", "from": "path", "to": "path",
         "departPos": 5, "arrivalPos": 20},
        {"id": "later", "kind": "walk", "type": "walker", "from": "path", "to": "path",
         "departMs": 1501, "departPos": 30, "arrivalPos": 50},
        {"id": "passenger", "kind": "ride", "type": "walker", "line": "L", "stops": ["residential", "factory"]},
        {"id": "bus", "kind": "bus", "type": "shuttle", "line": "L", "edges": ["local"],
         "stops": ["residential", "factory"], "dwellMs": 6000, "departMs": 4500}]
    rows = api.submitTrips(tasks, expectedRevision=0)["rows"]
    case.assertEqual([r["status"] for r in rows], ["accepted"] * 4)
    api.simulationStep()
    initial = {p["id"]: p["state"] for p in frame(api)["people"]}
    case.assertEqual(initial, dict(file="walking", now="walking", later="scheduled", passenger="waiting-transit"))
    api.simulation.saveState("offset.xml")

    def run():
        rows = []
        for _ in range(85):
            api.simulationStep()
            rows.append(frame(api)["people"])
        by_name = [{p["id"]: p["state"] for p in sample} for sample in rows]
        case.assertEqual([s["later"] for s in by_name[:2]], ["scheduled", "walking"])
        case.assertTrue(any(s["passenger"] == "riding" for s in by_name))
        case.assertEqual(list(by_name[-1].values()), ["arrived"] * 4)
        case.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        return rows

    before = run()
    api.simulation.loadState("offset.xml")
    case.assertEqual(run(), before)
    api.close()
    api.start(["sumo", "-n", "roads.xml", "-r", "types.xml", "--step-length", "0.0014", "--no-step-log"])
    api.simulationStep()
    case.assertEqual(api.simulation.getDeltaT(), api.simulation.getTime())
    case.assertEqual(api.simulation.getTime(), .001)
    api.close()


def check_services(api, case):
    from live_city import setup, start
    from traci.exceptions import TraCIException
    setup(Path.cwd(), sidewalk=True)
    start(Path.cwd())
    stop = ["residential", "factory"]
    request = {"id": "l1", "kind": "bus", "type": "shuttle", "stops": stop}
    estimate = api.planRoutes([dict(request, **{"from": "local", "departPos": 40})], expectedRevision=1)
    case.assertEqual(estimate["rows"][0]["status"], "unreachable")
    service = dict(request, line="L", edges=["local"], dwellMs=6000, departMs=0)
    bad, good = api.submitTrips([dict(service, departLane=0), dict(service, departLane=1)], expectedRevision=1)["rows"]
    case.assertEqual((bad["status"], bad["reason"]), ("rejected", "invalid-departure-lane"))
    case.assertEqual((good["status"], good["slot"]), ("accepted", 0))
    for preview in (True, False):
        result = api.setLanePermissions({"local_1": ["passenger"]}, expectedRevision=1, dryRun=preview)
        case.assertEqual(result["status"], "rejected")
        case.assertIn("mandatory stop", result["reason"])
    with case.assertRaises(TraCIException):
        api.lane.setAllowed("local_1", ["passenger"])
    case.assertEqual(api.getNetworkRevision(), 1)
    api.simulationStep(75)
    bus, = frame(api)["vehicles"]
    case.assertEqual((bus["state"], bus["id"]), ("arrived", "l1"))
    api.close()


CHECKS = {"endpoints": check_walk_endpoints, "area": check_walking_area, "slope": check_slope,
          "clocks": check_clocks, "services": check_services}


@unittest.skipUnless(SUMO and LIB.is_file(), "requires SUMO and the psim2 in-process library")
class CityBoundaries(unittest.TestCase):
    def test_city_inputs_and_observations(self):
        paths = os.pathsep.join(str(ROOT / name) for name in ("experimental/inprocess", "examples"))
        for name in CHECKS:
            with self.subTest(name=name), tempfile.TemporaryDirectory() as folder:
                env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=paths,
                           PSIM2_CACHE_DIR=str(Path(folder) / "cache"))
                p = subprocess.run([sys.executable, str(Path(__file__).resolve()), "owner", name],
                                   env=env, cwd=folder, capture_output=True, text=True, timeout=90)
                self.assertEqual(p.returncode, 0, p.stderr[-2300:])


if __name__ == "__main__":
    if sys.argv[1:2] == ["owner"]:
        import libsumo
        try:
            CHECKS[sys.argv[2]](libsumo, unittest.TestCase())
        finally:
            if libsumo.isLoaded():
                libsumo.close()
    else:
        unittest.main()
