"""The same compiled demand can produce checkpoints with or without an attached client."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import LIB, ROOT, car, road


def owner():
    import libsumo as api
    from sumo_launcher import prepare
    from traci.exceptions import TraCIException

    case = unittest.TestCase()

    def record():
        v, sim = api.vehicle, api.simulation
        ids = v.getIDList()
        case.assertEqual(len(ids), v.getIDCount())
        if hasattr(api, "getVehicleFrame"):
            case.assertEqual(tuple(ids), tuple(t.id for t in api.getVehicleFrame().vehicles))
        live = [(i, v.getRouteID(i), v.getLaneID(i), v.getLanePosition(i), v.getSpeed(i),
                 v.getWaitingTime(i), v.getAccumulatedWaitingTime(i)) for i in ids]
        return sim.getTime(), sim.getMinExpectedNumber(), live

    def branch(cut):
        api.simulation.loadState(cut)
        initial = record()
        case.assertFalse(api.simulation.getLoadedIDList())
        rows = [initial]
        for t in (3, 4, 9, 18, 22):
            api.simulationStep(t)
            rows.append(record())
        return rows

    def scenario(demand, named, count, expected):
        Path("a.xml").write_text(road())
        Path("r.xml").write_text('<routes><vType id="car" sigma="0" speedDev="0"/><route id="r" edges="a b"/>'
                                 + demand + '</routes>')
        opts = ["-n", "a.xml", "-r", "r.xml", "--route-steps", "3", "--step-length", "0.2", "--no-warnings"]
        # Hold the input fingerprint constant. A batch launcher can normally
        # drop unused routes, but a later client can still assign those.
        scene = prepare(opts, embedded=True)
        def batch(t, name, *extra):
            subprocess.run([ROOT / "psim2/psim2", *scene, "--save-state.times", str(t),
                            "--save-state.files", name, "--end", "24", "--threads", "1", *extra],
                           timeout=40, capture_output=True, check=True)
        batch(2, "no-client.xml")
        api.start(["sumo", *opts, "--threads", "4"])
        try:
            api.simulationStep(2)
            now = record()
            case.assertEqual(api.vehicle.getIDList(), tuple(named))
            case.assertEqual(api.simulation.getMinExpectedNumber(), count)
            api.simulation.saveState("client.xml")
            control = branch("client.xml")
            case.assertEqual(control[0], now)
            case.assertEqual(branch("no-client.xml"), control)
            api.simulation.loadState("no-client.xml")
            for i in expected:
                case.assertEqual(api.vehicle.getRoute(i), ("a", "b"))
            for i in ("done", "late"):
                with case.assertRaises(TraCIException):
                    api.vehicle.getRoute(i)
            if count == 2:
                with case.assertRaises(TraCIException):
                    api.vehicle.getRoute("far")
            batch(4, "continued.xml.gz", "--load-state", "client.xml")
            api.simulation.loadState("continued.xml.gz")
            case.assertEqual(record(), control[2])
            api.simulationStep(9)
            case.assertEqual(record(), control[3])
        finally:
            api.close()
        api.start(["sumo", *opts, "--load-state", "no-client.xml"])
        try:
            case.assertEqual(record(), now)
        finally:
            api.close()

    scenario(car("done", "b", 36, 5) + car("first", "a b", 10, 4) + car("second", "a b", 15, 3, 3)
             + car("late", "a b", 10, 1, 8) + car("far", "a b", 12, 1, 50),
             ["first"], 2, ["first", "second"])
    scenario('<vehicle id="first" route="r" type="car" depart="0" departSpeed="4" departPos="25"/>'
             '<flow id="a" type="car" route="r" begin="1" end="19" period="4"/>' + car("far", "a b", 20, 3, 50),
             ["a.0", "first"], 4, ["first", "a.0", "far"])


@unittest.skipUnless(LIB.is_file(), "build the in-process library")
class CheckpointHandoff(unittest.TestCase):
    def test_batch_to_client_and_back(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.pathsep.join(str(ROOT / sub) for sub in ("experimental/inprocess", "tools"))
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=path, PSIM2_CACHE_DIR=str(Path(d) / "cache"))
            subprocess.run([sys.executable, Path(__file__).resolve(), "owner"], cwd=d, env=env, check=True, timeout=70)


if __name__ == "__main__":
    if sys.argv[1:] == ["owner"]:
        owner()
    else:
        unittest.main()
