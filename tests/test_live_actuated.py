"""Removing one detected approach must not move another light's history."""
from copy import deepcopy
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import LIB, ROOT, car, signal


def junctions(removed=False, custom=False):
    graph = ET.fromstring(signal())
    logic = graph.find("tlLogic")
    logic.set("type", "actuated")
    for phase in logic.findall("phase"):
        if phase.get("duration") == "10":
            phase.attrib.update(minDur="5", maxDur="20")
    if custom:
        ET.SubElement(logic, "param", key="max-gap", value="2.5")
    # Delete the first approach at y. The surviving approach feeds index 1,
    # and the otherwise independent controller's loop numbers shift too.
    remote = deepcopy(graph)
    for element in remote.iter():
        for key in ("id", "from", "to", "incLanes", "tl"):
            if key in element.attrib:
                element.set(key, " ".join("r" + s for s in element.get(key).split()))
        if "shape" in element.attrib:
            parts = [pair.split(",") for pair in element.get("shape").split()]
            element.set("shape", " ".join(f"{int(x)+300},{y}" for x, y in parts))
    if removed:
        for match in ("edge[@id='a']", "junction[@id='x']", "connection[@from='a']"):
            graph.remove(graph.find(match))
        node = graph.find("junction[@id='y']")
        node.set("incLanes", "c_0")
        node[:] = [ET.Element("request", index="0", response="0", foes="0", cont="0")]
    joined = ET.Element("net", version="1.20")
    for kind in ("edge", "tlLogic", "junction", "connection"):
        joined.extend(graph.findall(kind) + remote.findall(kind))
    return ET.tostring(joined, encoding="unicode")


def episode(api, case, threads, restore_at, custom=False):
    for path, cut in (("open.xml", False), ("cut.xml", True)):
        Path(path).write_text(junctions(cut, custom))
    # At t=.5 both front bumpers have just reached detectors at 80 m.
    # Slow acceleration keeps both loops occupied through the minimum green.
    Path("cars.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0" accel="0.2"/>'
                                + car("here", "a b", 80.1) + car("far", "ra rb", 80.1) + "</routes>")
    api.start(["sumo", "-n", "open.xml", "-r", "cars.xml", "--threads", str(threads),
               "--step-length", "0.5", "--time-to-teleport", "120", "--no-step-log"])
    tl = api.trafficlight

    def clock(name):
        return tl.getPhase(name), tl.getNextSwitch(name), tl.getSpentDuration(name), tl.getRedYellowGreenState(name)

    def snapshot():
        frame = api.getMobilityFrame(includeRoutes=True, includeFinished=True)
        return clock("y"), clock("ry"), {v["id"]: v for v in frame["vehicles"]}

    def change(path, accepted=True):
        before = snapshot()
        work = api.getRoadWorkState()
        revision = api.getNetworkRevision()
        options = dict(expectedRevision=revision, live=True)
        preview = api.publishNetwork(path, dryRun=True, **options)
        case.assertEqual(snapshot(), before)
        case.assertEqual(api.getRoadWorkState(), work)
        case.assertEqual(api.getNetworkRevision(), revision)
        update = api.publishNetwork(path, **options)
        if not accepted:
            case.assertEqual((preview["status"], update["status"]), ("rejected", "rejected"))
            case.assertEqual(preview["reason"], update["reason"])
            case.assertEqual(snapshot(), before)
            case.assertEqual(api.getNetworkRevision(), revision)
            return
        case.assertEqual(preview["status"], "preview", preview.get("reason"))
        case.assertEqual(update["status"], "published", update.get("reason"))
        case.assertEqual(preview["demandMigration"], update["demandMigration"])
        case.assertEqual(snapshot()[:2], before[:2])
        case.assertEqual(api.getNetworkRevision(), revision + 1)

    def finish():
        trace = []
        for _ in range(240):
            api.simulationStep()
            y, other, frame = snapshot()
            trace.append((y, other, [(v["slot"], v["state"], v["pose"], v.get("arrivedMs"))
                                     for v in (frame["here"], frame["far"])]))
            if not api.simulation.getMinExpectedNumber():
                break
        case.assertTrue(all(v["state"] == "arrived" for v in frame.values()))
        work = api.getRoadWorkState()
        case.assertEqual((work["displaced"], work["reinserted"], work["holds"]), (1, 1, []))
        return trace

    try:
        api.simulationStep()
        start = snapshot()[2]["here"]
        change("cut.xml", not custom)
        if custom:
            api.simulationStep()
            case.assertEqual(snapshot()[2]["here"]["lane"], "a_0")
            return
        case.assertNotIn("a", api.edge.getIDList())
        held = snapshot()[2]["here"]
        case.assertIsNone(held["pose"])
        case.assertNotEqual(start["segment"], held["segment"])
        api.simulationStep(restore_at)
        if restore_at > 5:
            # The removed car cannot extend green. The distant car still can.
            case.assertEqual((clock("y")[0], clock("ry")[0]), (1, 0))
        api.simulation.saveState("cut-state.xml.gz")

        def recover():
            change("open.xml")
            api.simulationStep()
            back = snapshot()[2]["here"]
            case.assertEqual(back["lane"], "a_0")
            for field in ("id", "slot", "departedMs", "destination"):
                case.assertEqual(back[field], start[field])
            if restore_at < 5:
                api.simulationStep(5.5)
                # Insertion on the rebuilt loop extends the original green.
                case.assertEqual((clock("y")[0], clock("ry")[0]), (0, 0))
            return finish()

        one = recover()
        api.simulation.loadState("cut-state.xml.gz")
        case.assertIsNone(snapshot()[2]["here"]["pose"])
        case.assertEqual(recover(), one)
        return one
    finally:
        api.close()


def remove_whole_junction(api, case, actuated):
    graph = ET.fromstring(junctions())
    if not actuated:
        for light in graph.iter("tlLogic"):
            light.set("type", "static")
            for phase in light:
                phase.attrib.pop("minDur", None)
                phase.attrib.pop("maxDur", None)
    ET.ElementTree(graph).write("both.xml")
    graph[:] = [e for e in graph if e.get("id", e.get("from", "")).startswith("r")]
    ET.ElementTree(graph).write("remote.xml")
    # The remote vehicle is too close to stop. A shift in the numeric
    # controller slot from 1 to 0 cannot change its right of way.
    Path("both-cars.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>'
                                     + car("here", "a b", 35) + car("far", "ra rb", 98, 9) + "</routes>")
    api.start(["sumo", "-n", "both.xml", "-r", "both-cars.xml", "--step-length", "0.5",
               "--threads", "6", "--no-step-log"])
    try:
        api.simulationStep()
        tl = api.trafficlight

        def remote():
            far = next(r for r in api.getVehicleFrame().vehicles if r.id == "far")
            return far, tl.getPhase("ry"), tl.getNextSwitch("ry"), tl.getRedYellowGreenState("ry")

        before = remote()
        case.assertGreater(before[0].speed, 8)
        for revision, name in enumerate(("remote", "both")):
            opts = dict(expectedRevision=revision, live=True)
            draft = api.publishNetwork(name + ".xml", dryRun=True, **opts)
            case.assertEqual(draft["status"], "preview", draft.get("reason"))
            case.assertEqual(remote(), before)
            change = api.publishNetwork(name + ".xml", **opts)
            case.assertEqual(change["status"], "published", change.get("reason"))
            case.assertEqual(change["demandMigration"]["displaced"], 1 - revision)
            case.assertEqual(remote(), before)
            case.assertEqual(set(tl.getIDList()), {"ry"} if not revision else {"y", "ry"})
        api.simulationStep(90)
        case.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        events = api.getTransferEvents()["events"]
        case.assertEqual([(e["id"], e["event"]) for e in events], [("here", "start"), ("here", "reinserted")])
    finally:
        api.close()


def detector_coverage(api, case, mode):
    # A speed overlay changes what cars may do. It does not move an
    # existing detector. A long loop covers its full [80, 90] m interval.
    extended = mode in ("new", "relocate")
    initial = ET.fromstring(junctions())
    candidate = ET.fromstring(junctions(removed=True))
    if mode == "effective":
        candidate.find("edge[@id='ra']/lane").set("speed", "5")
    if mode == "new":
        initial.remove(initial.find("tlLogic[@id='y']"))
        initial.find("junction[@id='y']").set("type", "priority")
        for turn in initial.iter("connection"):
            if turn.get("tl") == "y":
                turn.attrib.pop("tl")
                turn.attrib.pop("linkIndex")
                turn.set("state", "M" if turn.get("from") == "a" else "m")
    ET.ElementTree(initial).write("source.xml")
    ET.ElementTree(candidate).write("local-cut.xml")
    Path("both.xml").write_text(junctions())
    trip = car("watch", "a b" if extended else "ra rb", 87 if extended else 80.1)
    Path("watch.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0" accel=".15"/>'
                                 + trip + "</routes>")
    api.start(["sumo", "-n", "source.xml", "-r", "watch.xml", "--step-length", "0.5", "--no-step-log",
               "--tls.actuated.detector-length", "10" if extended else "0"])
    try:
        api.simulationStep()
        if not extended:
            case.assertEqual(api.setLaneSpeeds({"ra_0": 5}, expectedRevision=0)["status"], "published")
        if mode != "new":
            edit = api.publishNetwork("local-cut.xml", expectedRevision=api.getNetworkRevision(), live=True)
            case.assertEqual(edit["status"], "published", edit.get("reason"))
        if extended:
            edit = api.publishNetwork("both.xml", expectedRevision=api.getNetworkRevision(), live=True)
            case.assertEqual(edit["status"], "published", edit.get("reason"))
        api.simulationStep(6)
        tl = "y" if extended else "ry"
        case.assertEqual(api.trafficlight.getPhase(tl), 0)
        case.assertGreater(api.trafficlight.getNextSwitch(tl), 6)
        if extended:
            case.assertEqual(api.getRoadWorkState()["reinserted"], int(mode == "relocate"))
            pos = api.vehicle.getLanePosition("watch")
            case.assertTrue(85 < pos < 90)
        else:
            case.assertEqual(api.lane.getMaxSpeed("ra_0"), 5)
            case.assertEqual(api.restoreLaneOverrides(["ra_0"], expectedRevision=2)["status"], "published")
            case.assertEqual(api.lane.getMaxSpeed("ra_0"), 10)
        return api.trafficlight.getNextSwitch(tl), api.vehicle.getLanePosition("watch")
    finally:
        api.close()


def phase_priority(api, case, speed):
    # Both approaches were served in the last cycle. Shortening the
    # detector setback at c cannot make it appear unserved for 240 s.
    graph = ET.fromstring(signal())
    program = graph.find("tlLogic")
    program.set("type", "actuated")
    green = dict(minDur="5", maxDur="10")
    phases = ((6, "rr", {"next": "1 3"}), (5, "Gr", green), (2, "yr", {}),
              (5, "rG", green), (2, "ry", {}))
    program[:] = [ET.Element("phase", duration=str(t), state=state, **settings) for t, state, settings in phases]
    ET.ElementTree(graph).write("baseline.xml")
    graph.find("edge[@id='c']/lane").set("speed", str(speed))
    ET.ElementTree(graph).write("shift.xml")
    Path("pair.xml").write_text('<routes><vType id="car" length="8" speedDev="0" sigma="0" accel=".10"/>'
                                + car("first", "a b", 84.25, 0, 242) + car("next", "c b", 84.25, 0, 242) + "</routes>")
    api.start(["sumo", "-n", "baseline.xml", "-r", "pair.xml", "--step-length", "0.5", "--no-step-log"])
    try:
        api.simulationStep(241)
        light = api.trafficlight
        case.assertEqual((light.getPhase("y"), light.getNextSwitch("y")), (0, 246))
        edit = api.publishNetwork("shift.xml", expectedRevision=0, live=True)
        case.assertEqual(edit["status"], "published", edit.get("reason"))
        api.simulationStep(247)
        case.assertEqual((light.getPhase("y"), light.getNextSwitch("y")), (1, 251))
    finally:
        api.close()


@unittest.skipUnless(LIB.is_file(), "build the in-process library")
class LiveActuated(unittest.TestCase):
    def test_remove_and_return_with_a_second_active_light(self):
        with tempfile.TemporaryDirectory() as tmp:
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(Path(tmp) / "cache"))
            subprocess.run([sys.executable, str(Path(__file__).resolve()), "owner"], check=True,
                           env=env, cwd=tmp, timeout=120)


if __name__ == "__main__":
    if sys.argv[1:] == ["owner"]:
        import libsumo
        test = unittest.TestCase()
        for actuated in (False, True):
            remove_whole_junction(libsumo, test, actuated)
        test.assertEqual(detector_coverage(libsumo, test, "base"), detector_coverage(libsumo, test, "effective"))
        for mode in ("new", "relocate"):
            detector_coverage(libsumo, test, mode)
        for speed in (10, 8):
            phase_priority(libsumo, test, speed)
        episode(libsumo, test, 1, 2, custom=True)
        for moment in (2, 6):
            test.assertEqual(episode(libsumo, test, 1, moment), episode(libsumo, test, 6, moment))
    else:
        unittest.main()
