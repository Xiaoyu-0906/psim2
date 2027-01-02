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
        episode(libsumo, test, 1, 2, custom=True)
        for moment in (2, 6):
            test.assertEqual(episode(libsumo, test, 1, moment), episode(libsumo, test, 6, moment))
    else:
        unittest.main()
