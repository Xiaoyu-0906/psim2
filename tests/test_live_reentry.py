"""A second edit must respect an existing trip, including an invisible one."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_live_roads import fixture as roads
from test_transfer_routing import fixture as gridlock
from test_net_updates import LIB, ROOT


def exercise(api, check, mode, threads):
    root = Path.cwd()
    summary = hashlib.sha256()

    def start(net, trips, step, *args):
        api.start(["sumo", "-n", net, "-r", trips, "--threads", str(threads), "--step-length", step,
                   "--time-to-teleport", "2", "--no-step-log", "--psim2.access-check", mode, *args])

    def publish(xml):
        rev = api.getNetworkRevision()
        before = capture()
        proposal = api.publishNetwork(xml, expectedRevision=rev, live=True, dryRun=True)
        check.assertEqual(proposal["status"], "preview", proposal)
        check.assertEqual((capture(), api.getNetworkRevision()), (before, rev))
        actual = api.publishNetwork(xml, expectedRevision=rev, live=True)
        check.assertEqual(actual["status"], "published", actual)
        check.assertEqual(proposal["demandMigration"], actual["demandMigration"])

    def capture():
        return api.getMobilityFrame(includePending=True, includeFinished=True, includeRoutes=True)["vehicles"]

    def car(name):
        return next(row for row in capture() if row["id"] == name)

    def run_until(limit, name):
        rows, arrivals = [], []
        # A rewind starts a fresh observer epoch. Compare every segment
        # transition relative to this epoch, and every other field exactly.
        first = car(name)["segment"]
        count = round((limit - api.simulation.getTime()) / api.simulation.getDeltaT())
        for _ in range(count):
            api.simulationStep()
            row = car(name)
            rows.append(dict(row, segment=row["segment"] - first))
            arrivals.extend(i for i in api.simulation.getArrivedIDList() if i == name)
        check.assertAlmostEqual(api.simulation.getTime(), limit)
        summary.update(json.dumps(rows, sort_keys=True).encode())
        return rows, arrivals

    def compare(before, after):
        check.assertEqual(before[1], after[1])
        check.assertEqual(len(before[0]), len(after[0]))
        for i, (old, new) in enumerate(zip(before[0], after[0], strict=True)):
            check.assertEqual(old, new, f"replay diverged at sample {i}")

    def close(*lanes):
        changes = {lane: ["bus"] for lane in lanes}
        answer = api.setLanePermissions(changes, expectedRevision=api.getNetworkRevision())
        check.assertEqual(answer["status"], "published", answer)

    def reopen(*lanes):
        reply = api.restoreLaneOverrides(list(lanes), expectedRevision=api.getNetworkRevision())
        check.assertEqual(reply["status"], "published", reply)

    def events():
        return [row["event"] for row in api.getTransferEvents()["events"] if row["id"] == "ego"]

    def transfer(mask, period):
        gridlock(root)
        start("place.xml", "demand.xml", ".5", "--device.rerouting.explicit", "ego",
              "--device.rerouting.period", period, "--device.rerouting.adaptation-steps", "5")
        publish("place.xml")
        api.simulationStep(4)
        check.assertEqual((car("ego")["state"], events()), ("teleporting", ["start"]))
        close(*mask)
        if mask == ("C_0",):
            api.simulationStep()
            v = car("ego")
            check.assertEqual((v["lane"], v["route"][-3:]), ("B_1", ["B", "D", "E"]))
            _, arrivals = run_until(46, "ego")
            check.assertEqual(arrivals, ["ego"])
            check.assertEqual(events(), ["start", "reinserted"])
        else:
            records, arrivals = run_until(33, "ego")
            check.assertFalse(arrivals)
            check.assertTrue(all(r["state"] == "teleporting" and r["pose"] is None and
                                 r["destination"] == "E" and "arrivedMs" not in r for r in records))
            check.assertEqual(events(), ["start"])
            work = api.getRoadWorkState(includeAccess=True)
            check.assertIn("ego", [r["id"] for r in work["holds"]])
            check.assertEqual(work["displaced"], 0)
            api.simulation.saveState("hold.xml")
            reopen(*mask)
            result = run_until(89, "ego")
            check.assertEqual(result[1], ["ego"])
            check.assertEqual(events(), ["start", "reinserted"])
            api.simulation.loadState("hold.xml")
            check.assertNotEqual(work["epoch"], api.getMobilityClock().epoch)
            check.assertEqual((car("ego")["segment"], car("ego")["state"]), (0, "teleporting"))
            reopen(*mask)
            compare(result, run_until(89, "ego"))
            check.assertEqual(events(), ["reinserted"])
        api.close()

    for period in ("0", "4.5"):
        for mask in (("C_0",), ("C_0", "D_0"), ("E_0",), ("B_0", "B_1")):
            transfer(mask, period)

    # Here the two downstream roads are physically removed, including
    # the old turns. Keep the virtual lane and its detector reminder.
    gridlock(root)
    start("place.xml", "demand.xml", ".5")
    publish("place.xml")
    api.simulationStep(4)
    check.assertEqual(events(), ["start"])
    api.vehicle.remove("block")

    def bridge(open_bypass):
        graph = ET.parse("place.xml").getroot()
        removed = {"C"} if open_bypass else {"C", "D"}
        for edge in graph.findall("edge"):
            if edge.get("id") in removed:
                graph.remove(edge)
        for link in graph.findall("connection"):
            if link.get("from") in removed or link.get("to") in removed:
                graph.remove(link)
            elif link.get("from") == "D":
                link.set("state", "M")
        graph.find("junction[@id='m']").set("incLanes", "D_0" if open_bypass else "")
        for node in ("b", "m"):
            junction = graph.find(f"junction[@id='{node}']")
            for row in list(junction):
                junction.remove(row)
            if open_bypass:
                ET.SubElement(junction, "request", index="0", response="0", foes="0", cont="0")
            else:
                junction.set("type", "dead_end")
        return ET.tostring(graph, encoding="unicode")

    publish(bridge(False))
    rows, arrivals = run_until(36, "ego")
    check.assertFalse(arrivals)
    check.assertTrue(all(r["state"] == "teleporting" and r["pose"] is None and r["destination"] == "E" for r in rows))
    check.assertEqual(events(), ["start"])
    publish(bridge(True))
    api.simulationStep()
    check.assertEqual((car("ego")["lane"], car("ego")["route"]), ("B_1", ["B", "D", "E"]))
    check.assertEqual(run_until(84, "ego")[1], ["ego"])
    check.assertEqual(events(), ["start", "reinserted"])
    api.close()

    # Let a vehicle clear its newly restricted current road. No further
    # command is sent until it has waited beyond the gridlock timeout.
    gridlock(root)
    Path("moving.xml").write_text(
        '<routes><vType id="car" sigma="0" speedDev="0"/>'
        '<vehicle id="ego" type="car" depart="0" departPos="6" departSpeed="0" departLane="0">'
        '<route edges="B C E"/></vehicle></routes>')
    start("place.xml", "moving.xml", ".5")
    publish("place.xml")
    api.simulationStep(.5)
    close("B_0", "B_1", "E_0")
    rows, arrivals = run_until(40, "ego")
    check.assertFalse(arrivals)
    check.assertEqual((rows[-1]["lane"], rows[-1]["state"], events()), ("C_0", "waiting-road", []))
    reopen("E_0")
    check.assertEqual(run_until(80, "ego")[1], ["ego"])
    check.assertEqual(events(), [])
    api.close()

    # A named route can fork into a private candidate slot. Both its
    # original arrival lane and its prior lane choices belong to the old graph.
    roads(root)
    for past in (False, True):
        start("open.xml", "types.xml", ".2")
        api.route.add("r", ["A", "B", "D"])
        api.vehicle.add("v", "r", typeID="car", arrivalLane="current" if past else "0")
        api.simulationStep(31 if past else 1)
        publish("gone.xml" if past else "turn.xml")
        check.assertEqual(api.vehicle.getRoute("v"), ("A", "B" if past else "C", "D"))
        if not past:
            check.assertEqual(api.route.getEdges("r"), ("A", "B", "D"))
        check.assertEqual(run_until(70, "v")[1], ["v"])
        api.close()

    # A selected construction path is provisional until admission.
    # Both a second permission edit and a permanent size restriction can
    # make it unusable while C is still an admissible replacement.
    for case in ("first", "late", "narrow", "second-cut"):
        start("open.xml", "types.xml", ".2")
        api.route.add("od", ["A", "D"])
        api.vehicle.add("v", "od", typeID="car")
        api.simulationStep(24 if case == "late" else 21)
        prior = car("v")
        check.assertEqual(prior["lane"], "B_0")
        split = ET.parse("split.xml")
        if case == "narrow":
            split.find("edge[@id='west']/lane").set("width", "1.0")
        publish(ET.tostring(split.getroot(), encoding="unicode"))
        check.assertIsNone(car("v")["pose"])
        if case == "second-cut":
            close("west_0", "C_0")
            trace, arrivals = run_until(28, "v")
            check.assertFalse(arrivals)
            check.assertTrue(all(r["state"] == "relocating" and r["pose"] is None for r in trace))
            reopen("C_0")
        elif case != "narrow":
            close("east_0" if case == "late" else "west_0")
        api.simulation.saveState("relocate.xml")
        prior_epoch = api.getMobilityClock().epoch

        def resume():
            hidden = car("v")
            check.assertIsNone(hidden["pose"])
            api.simulationStep()
            v = car("v")
            check.assertEqual((v["id"], v["slot"], v["lane"], v["departedMs"]),
                              ("v", prior["slot"], "C_0", prior["departedMs"]))
            check.assertEqual(v["segment"], hidden["segment"] + 1)
            check.assertEqual(api.getRoadWorkState()["reinserted"], 1)
            result = run_until(82, "v")
            check.assertEqual(result[1], ["v"])
            return result

        result = resume()
        api.simulation.loadState("relocate.xml")
        check.assertNotEqual(prior_epoch, api.getMobilityClock().epoch)
        check.assertEqual(car("v")["segment"], 0)
        compare(result, resume())
        api.close()
    return summary.hexdigest()


@unittest.skipUnless(LIB.is_file(), "requires the psim2 in-process library")
class LiveReentry(unittest.TestCase):
    def test_transfer_and_relocation(self):
        traces = set()
        for mode, threads in (("full", 1), ("indexed", 1), ("verify", 6)):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as folder:
                env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                           PSIM2_CACHE_DIR=str(Path(folder) / "cache"))
                p = subprocess.run([sys.executable, str(Path(__file__).resolve()), mode, str(threads)],
                                   cwd=folder, env=env, capture_output=True, text=True, timeout=125)
                self.assertEqual(p.returncode, 0, p.stderr[-2300:])
                traces.add(p.stdout.strip().splitlines()[-1])
        self.assertEqual(len(traces), 1)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[2].isdigit():
        import libsumo
        try:
            print(exercise(libsumo, unittest.TestCase(), sys.argv[1], int(sys.argv[2])))
        finally:
            if libsumo.isLoaded():
                libsumo.close()
    else:
        unittest.main()
