"""Compare sparse permission wakeups with the exhaustive owner scan."""
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_live_roads import roads
from test_net_updates import LIB, ROOT, add_side_road


def scenario(api, check, mode, workers):
    from traci.exceptions import TraCIException
    path, car, clock = api.route, api.vehicle, api.simulation
    fleet = ['<routes><vType id="car" speedDev="0" sigma="0"/>',
             '<route id="commute" edges="A B D"/><route id="park" edges="side"/>',
             '<vehicle id="first" type="car" depart="0" route="commute" departPos="30"/>',
             '<vehicle id="second" type="car" depart="8" route="commute"/>']
    for i in range(300):
        fleet.append(f'<vehicle id="far{i}" type="car" depart="120" route="park"/>')
    Path("fleet.xml").write_text("".join(fleet) + "</routes>")
    Path("place.xml").write_text(roads("extra"))
    api.start(["sumo", "-n", "place.xml", "-r", "fleet.xml", "--threads", str(workers),
               "--route-steps", "0", "--step-length", "0.2", "--psim2.access-check", mode, "--no-step-log"])
    check.assertEqual(api.publishNetwork("place.xml", live=True, expectedRevision=0)["status"], "published")
    api.simulationStep(1)
    data = hashlib.sha256()

    def state():
        return api.getRoadWorkState(includeAccess=True)

    def sample():
        frame = api.getMobilityFrame(includeRoutes=True, includePending=True, includeFinished=True)
        work = api.getRoadWorkState(includeRoads=True)
        frame.pop("epoch")
        work.pop("epoch")
        return [frame, work, path.getEdges("commute")]

    def step():
        api.simulationStep()
        stat = state()["lastAccess"]
        check.assertEqual(stat["indexed"], mode != "full")
        check.assertEqual(stat["verified"], mode == "verify")
        if mode == "full":
            check.assertEqual(stat["inspected"], stat["slots"])
        data.update(json.dumps(sample(), sort_keys=True).encode())
        return stat

    def allow(edge, mask):
        patch = {edge + "_0": mask}
        rev = api.getNetworkRevision()
        before = state()
        check.assertEqual(api.setLanePermissions(patch, dryRun=True, expectedRevision=rev)["status"], "preview")
        check.assertEqual(state(), before)
        check.assertEqual(api.setLanePermissions(patch, expectedRevision=rev)["status"], "published")
        check.assertTrue(state()["accessPending"])

    check.assertIsNone(state()["lastAccess"])
    with check.assertRaises(ValueError):
        api.getRoadWorkState(includeAccess=1)
    allow("B", ["bus"])
    stats = step()
    check.assertEqual((stats["slots"], stats["repairs"]), (302, 2))
    check.assertEqual(path.getEdges("commute"), ("A", "B", "D"))
    check.assertEqual(car.getRoute("first"), ("A", "C", "D"))
    allow("B", ["all"])
    stats = step()
    if mode != "full":
        check.assertLessEqual(stats["inspected"], 2)
    # A changed private route, and a new slot on a previously empty
    # template, must both enter the reverse index before inspection.
    car.setRoute("first", ["A", "B", "D"])
    car.add("later", "commute", typeID="car", depart="11")
    allow("B", ["bus"])
    check.assertEqual(step()["repairs"], 2)
    allow("C", [])
    check.assertEqual(step()["repairs"], 3)
    check.assertEqual(len(state()["holds"]), 3)
    car.remove("later")
    check.assertEqual(len(state()["holds"]), 2)
    allow("B", ["all"])  # B has disappeared from both broken suffixes
    clock.saveState("before-step.xml")
    check.assertEqual(step()["repairs"], 2)
    check.assertEqual(state()["holds"], [])
    check.assertEqual(car.getRoute("second"), ("A", "B", "D"))
    saved = sample()
    allow("B", [])
    allow("C", ["all"])
    check.assertEqual(step()["repairs"], 2)
    clock.loadState("before-step.xml")
    check.assertIsNone(state()["lastAccess"])
    check.assertEqual(step()["repairs"], 2)
    check.assertEqual(sample(), saved)
    # Rollback and a new template must leave ownership exact.
    with check.assertRaises(TraCIException):
        car.setRoute("first", ["D"])
    path.add("short", ["A", "B"])
    car.add("turn", "short", typeID="car", depart="20")
    allow("B", [])
    allow("C", ["all"])
    check.assertEqual(step()["repairs"], 3)
    check.assertEqual([row["id"] for row in state()["holds"]], ["turn"])
    result = api.restoreLaneOverrides(["B_0", "C_0"], expectedRevision=api.getNetworkRevision())
    check.assertEqual(result["status"], "published", result)
    check.assertEqual(step()["repairs"], 1)
    check.assertEqual(state()["holds"], [])
    # A topology publication must retire derived edge and membership indices.
    extension = add_side_road(roads("open")).replace("side", "other").replace("left", "left2").replace("right", "right2")
    # Include both disconnected components to preserve all future origins.
    extra = add_side_road(extension)
    result = api.publishNetwork(extra, expectedRevision=api.getNetworkRevision(), live=True)
    check.assertEqual(result["status"], "published", result)
    check.assertIsNone(state()["lastAccess"])
    for i in range(24):
        allow("B" if i % 4 < 2 else "C", [] if i % 2 == 0 else ["all"])
        stats = step()
        if mode != "full" and i:
            check.assertLessEqual(stats["inspected"], 3)
    return data.hexdigest()


def repeated(api, check, mode, workers):
    # Every member references the same three roads several times. Closing
    # two of them must leave the named template unchanged and create one
    # private repair per member. The following edit exercises swap-removal.
    loop = ("A", "E", "F") * 4 + ("A", "C", "D")
    Path("loop.xml").write_text(add_side_road(roads("joined")))
    fleet = ['<routes><vType id="car" sigma="0" speedDev="0"/>',
             '<route id="circuit" edges="' + " ".join(loop) + '"/><route id="other" edges="side"/>']
    for i in range(448):
        name = "circuit" if i < 128 else "other"
        fleet.append(f'<vehicle id="v{i}" type="car" depart="100" route="{name}"/>')
    Path("fleet.xml").write_text("".join(fleet) + "</routes>")
    api.start(["sumo", "-n", "loop.xml", "-r", "fleet.xml", "--threads", str(workers),
               "--route-steps", "0", "--psim2.access-check", mode, "--no-step-log"])
    reply = api.publishNetwork("loop.xml", live=True, expectedRevision=0)
    check.assertEqual(reply["status"], "published", reply)
    for i, (changes, repairs) in enumerate([({"D_0": ["all"]}, 0), ({"E_0": [], "F_0": []}, 128),
                                             ({"C_0": []}, 128), ({"C_0": ["all"]}, 128),
                                             ({"E_0": ["all"], "F_0": ["all"]}, 0)]):
        result = api.setLanePermissions(changes, expectedRevision=i + 1)
        check.assertEqual(result["status"], "published", result)
        api.simulationStep()
        work = api.getRoadWorkState(includeAccess=True)
        check.assertEqual(work["lastAccess"]["repairs"], repairs)
        if mode != "full" and i:
            check.assertLessEqual(work["lastAccess"]["inspected"], 128)
        check.assertEqual(len(work["holds"]), 128 if i == 2 else 0)
        check.assertEqual(api.route.getEdges("circuit"), loop)
    rows = api.getMobilityFrame(includePending=True, includeRoutes=True)["vehicles"]
    check.assertEqual(len(rows), 448)
    check.assertTrue(all(r["route"] == ["A", "C", "D"] for r in rows[:128]))
    return hashlib.sha256(json.dumps(rows, sort_keys=True).encode()).hexdigest()


@unittest.skipUnless(LIB.is_file(), "requires the psim2 in-process library")
class LiveAccess(unittest.TestCase):
    def test_sparse_matches_exhaustive(self):
        results = []
        for mode, threads in (("full", 1), ("indexed", 1), ("verify", 6), ("auto", 6)):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as folder:
                env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                           PSIM2_CACHE_DIR=str(Path(folder) / "cache"))
                result = subprocess.run([sys.executable, str(Path(__file__).resolve()), mode, str(threads)],
                                        cwd=folder, env=env, text=True, capture_output=True, timeout=90)
                self.assertEqual(result.returncode, 0, result.stderr[-2500:])
                results.append(result.stdout.strip().splitlines()[-1])
        if results:
            self.assertEqual(len(set(results)), 1)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[2].isdigit():
        import libsumo
        try:
            normal = scenario(libsumo, unittest.TestCase(), sys.argv[1], int(sys.argv[2]))
            libsumo.close()
            loops = repeated(libsumo, unittest.TestCase(), sys.argv[1], int(sys.argv[2]))
            print(normal, loops)
        finally:
            if libsumo.isLoaded():
                libsumo.close()
    else:
        unittest.main()
