"""Live footway edits, including people already crossing or waiting."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_city_context import intersection
from test_live_roads import roads
from test_net_updates import LIB, ROOT


def footways(variant):
    graph = ET.fromstring(roads(variant))
    for lane in graph.iter("lane"):
        lane.set("allow", "pedestrian")
    return ET.tostring(graph, encoding="unicode")


def run(api, check, case, threads):
    crossing = case in ("approach", "inside", "area", "cross-detour", "renumbered")
    if crossing:
        plan = intersection()
        if case in ("cross-detour", "renumbered"):
            for arm in "esw":
                plan.crossing("walk" + arm, "mid", [arm + "i", arm + "o"], width=4)
        network = plan.compile()
        first, last = "ni", "no"
        start = float(ET.fromstring(network).find("edge[@id='ni']/lane").get("length")) - 12
    else:
        network, first, last, start = footways("open"), "A", "D", 126
    Path("place.xml").write_text(network)
    Path("types.xml").write_text('<routes><vType id="p" vClass="pedestrian" speedDev="0"/></routes>')
    outputs = ["--vehroute-output", "partial.xml", "--vehroute-output.route-length",
               "--vehroute-output.write-unfinished"] if case == "partial" else []
    api.start(["sumo", "-n", "place.xml", "-r", "types.xml", "--step-length", "0.5",
               "--pedestrian.striping.dawdling", "0", "--threads", str(threads), "--no-step-log", *outputs])

    def frame():
        return api.getMobilityFrame(includePending=True, includeFinished=True, includeRoutes=True)["people"]

    def publish(xml, expected="published"):
        rev = api.getNetworkRevision()
        before = frame()
        preview = api.publishNetwork(xml, dryRun=True, expectedRevision=rev, live=True)
        check.assertEqual(preview["status"], "preview" if expected == "published" else "rejected", preview)
        check.assertEqual((api.getNetworkRevision(), frame()), (rev, before))
        reply = api.publishNetwork(xml, expectedRevision=rev, live=True)
        check.assertEqual(reply["status"], expected, reply)
        if expected == "published":
            check.assertEqual(api.getNetworkRevision(), rev + 1)
            check.assertEqual(preview["demandMigration"], reply["demandMigration"])
        else:
            check.assertEqual((api.getNetworkRevision(), frame()), (rev, before))
        return reply["demandMigration"].get("walks")

    def permissions(before):
        from traci.exceptions import TraCIException
        rev = api.getNetworkRevision()
        check.assertEqual(api.setLanePermissions({"A_0": []}, expectedRevision=rev)["status"], "rejected")
        with check.assertRaises(TraCIException):
            api.lane.setAllowed("A_0", ["bus"])
        check.assertEqual(api.getNetworkRevision(), rev)
        check.assertEqual(api.lane.getAllowed("A_0"), ("pedestrian",))
        check.assertEqual(frame()[0], before)
        proposal = {"B_0": ["bus"]}
        check.assertEqual(api.setLanePermissions(proposal, dryRun=True, expectedRevision=rev)["status"], "preview")
        check.assertEqual(frame()[0], before)
        check.assertEqual(api.setLanePermissions(proposal, expectedRevision=rev)["status"], "published")
        check.assertEqual(frame()[0]["route"], ["A", "C", "D"])
        api.edge.setAllowed("C", ["bus"])
        held = frame()[0]
        check.assertEqual((held["state"], held["destination"], held["route"]), ("waiting-path", "D", ["A"]))
        api.simulationStep(12)
        check.assertEqual(frame()[0], held)
        # New trips must see the closed foot graph too.
        attempt = api.submitTrips([dict(trip, id="new")], expectedRevision=api.getNetworkRevision())
        check.assertEqual(attempt["rows"][0]["reason"], "no-walking-route")
        rev = api.getNetworkRevision()
        check.assertEqual(api.restoreLaneOverrides(["C_0"], expectedRevision=rev)["status"], "published")
        check.assertEqual(frame()[0]["route"], ["A", "C", "D"])
        check.assertEqual(frame()[0]["pose"], held["pose"])
        check.assertEqual(frame()[0]["state"], "walking")

    publish(network)
    trip = {"id": "walk", "kind": "walk", "type": "p", "from": first, "to": last,
            "departPos": start, "arrivalPos": 10}
    tasks = [trip]
    if case in ("cut", "detour", "missing"):
        tasks.append(dict(trip, id="later", departMs=8000, departPos=110))
    rows = api.submitTrips(tasks, expectedRevision=1)["rows"]
    check.assertEqual([r["status"] for r in rows], ["accepted"] * len(tasks), rows)
    api.simulationStep(2)
    if crossing:
        target = {"approach": "ni", "area": ":mid_w", "inside": ":mid_c",
                  "cross-detour": "ni", "renumbered": ":mid_c"}[case]
        for _ in range(290):
            pose = frame()[0]["pose"]
            if pose and pose["edge"].startswith(target):
                break
            api.simulationStep()
        else:
            check.fail(f"never reached {target}")
        before = frame()
        # Reject removal of the crossing and a global change in walk model.
        publish(intersection().remove_crossing("north").compile(), "rejected")
        if case == "cross-detour":
            result = publish(plan.remove_crossing("north").compile())
            check.assertEqual(result, dict(searches=1, detours=1, waiting=0, resumed=0))
            check.assertEqual(frame()[0]["pose"], before[0]["pose"])
            check.assertEqual(sum(e.startswith(":mid_c") for e in frame()[0]["route"]), 3)
        elif case == "renumbered":
            # netconvert reuses the old crossing ID for another physical strip.
            xml = plan.remove_crossing("north").compile()
            check.assertIsNotNone(ET.fromstring(xml).find("edge[@id=':mid_c0']"))
            publish(xml, "rejected")
        else:
            check.assertIsNone(publish(plan.prohibit("wi", "no").compile()))
            check.assertEqual(before, frame())
    else:
        before = frame()[0]
        check.assertEqual(before["route"], ["A", "B", "D"])
        # Identity alone must not authorize moving an occupied strip.
        changed = ET.fromstring(network)
        changed.find("edge[@id='A']/lane").set("shape", "0,2 150,2")
        publish(ET.tostring(changed, encoding="unicode"), "rejected")
        publish(footways("noOrigin"), "rejected")
        if case == "partial":
            publish(footways("noGoal"))
            api.simulationStep(14)
            held = frame()[0]
            check.assertEqual((held["state"], held["destination"]), ("waiting-path", "D"))
            api.close()
            person = ET.parse("partial.xml").find("person")
            check.assertIsNone(person.get("arrival"))
            leg = person.find("walk")
            check.assertEqual(leg.get("edges"), "A")
            check.assertAlmostEqual(float(leg.get("arrivalPos")), held["pose"]["position"], delta=.0051)
            check.assertAlmostEqual(float(leg.get("routeLength")), held["pose"]["position"] - start, delta=.0051)
            return [held]
        if case == "permissions":
            permissions(before)
        if case in ("cut", "missing"):
            missing = case == "missing"
            patch = footways("noGoal" if missing else "cut")
            check.assertEqual(publish(patch), dict(searches=0 if missing else 2, detours=0, waiting=2, resumed=0))
            first_row, late = frame()
            check.assertEqual(late["state"], "scheduled")
            check.assertEqual(first_row["state"], "waiting-path")
            check.assertEqual(first_row["reason"], "missing-destination" if missing else "disconnected")
            check.assertEqual((first_row["finalDestination"], late["finalDestination"]), ("D", "D"))
            check.assertEqual(first_row["pose"], dict(before["pose"], speed=0))
            check.assertEqual(first_row["route"], ["A"])
            check.assertEqual(first_row["destination"], "D")
            api.simulation.saveState("before-depart.xml")
            api.simulationStep(15)
            blocked = frame()
            check.assertEqual([p["state"] for p in blocked], ["waiting-path"] * 2)
            check.assertEqual(blocked[0], first_row)
            check.assertEqual(blocked[1]["pose"]["position"], 110)
            check.assertEqual(api.simulation.getMinExpectedNumber(), 2)
            api.simulation.saveState("blocked.xml")
            publish(footways("noOrigin"), "rejected")
            if missing:
                # An unrelated road edit or a reused slot cannot satisfy a retired goal.
                wrong = ET.fromstring(footways("cut"))
                wrong.find("edge[@id='D']").set("from", "w")
                publish(ET.tostring(wrong, encoding="unicode"), "rejected")
                check.assertEqual(publish(patch)["waiting"], 2)
                check.assertEqual(frame(), blocked)

            def resume():
                check.assertEqual(publish(footways("gone")), dict(searches=2, detours=0, waiting=0, resumed=2))
                check.assertEqual([p["pose"] for p in frame()], [p["pose"] for p in blocked])
                return finish()

        if case == "detour":
            check.assertEqual(publish(footways("gone")), dict(searches=2, detours=2, waiting=0, resumed=0))
            check.assertEqual(frame()[0]["pose"], before["pose"])
            check.assertIsNone(publish(footways("open")))  # no shortcut on unrelated reopening
            check.assertEqual(frame()[0]["route"], ["A", "C", "D"])

    def finish():
        trace = [frame()]
        protected = False
        for _ in range(360):
            api.simulationStep()
            trace.append(frame())
            if (case == "missing" and not protected and trace[-1][0].get("pose")
                    and trace[-1][0]["pose"]["edge"] == "D"):
                # Once the pedestrian stands on D, even a terminal goal
                # cannot be deleted under their feet.
                publish(footways("noGoal"), "rejected")
                protected = True
            if all(person["state"] == "arrived" for person in trace[-1]):
                break
        if case == "missing":
            check.assertTrue(protected)
        check.assertEqual([row["state"] for row in trace[-1]], ["arrived"] * len(tasks))
        check.assertEqual(api.simulation.getMinExpectedNumber(), 0)
        for index in range(len(tasks)):
            visited = {f[index]["pose"]["edge"] for f in trace if f[index]["pose"]}
            check.assertIn(last, visited)
            if case == "cross-detour":
                check.assertEqual(sum(edge.startswith(":mid_c") for edge in visited), 3)
            if not crossing:
                check.assertIn("C", visited)
                check.assertNotIn("B", visited)
        return trace

    if case in ("cut", "missing"):
        trace = resume()
        for name in ("before-depart.xml", "blocked.xml"):
            api.simulation.loadState(name)
            if name.startswith("before"):
                api.simulationStep(15)
            check.assertEqual(blocked, frame())
            check.assertEqual(resume(), trace)
        return trace
    return finish()


@unittest.skipUnless(LIB.is_file(), "requires the psim2 in-process library")
class WalkEdits(unittest.TestCase):
    def test_edit_while_walking(self):
        for case in ("approach", "area", "inside", "cross-detour", "renumbered", "detour", "cut",
                     "permissions", "missing", "partial"):
            with self.subTest(case=case), tempfile.TemporaryDirectory() as folder:
                env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                           PSIM2_CACHE_DIR=str(Path(folder) / "cache"))
                for threads in (1, 6):
                    proc = subprocess.run([sys.executable, str(Path(__file__).resolve()), case, str(threads)],
                                          cwd=folder, env=env, text=True, capture_output=True, timeout=90)
                    self.assertEqual(proc.returncode, 0, proc.stderr[-2500:])
                self.assertEqual((Path(folder) / "1.json").read_bytes(), (Path(folder) / "6.json").read_bytes())


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[2].isdigit():
        import libsumo
        try:
            rows = run(libsumo, unittest.TestCase(), sys.argv[1], int(sys.argv[2]))
            Path(sys.argv[2] + ".json").write_text(json.dumps(rows, sort_keys=True))
        finally:
            if libsumo.isLoaded():
                libsumo.close()
    else:
        unittest.main()
