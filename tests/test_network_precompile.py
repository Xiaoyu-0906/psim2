"""Workers prepare static inputs. The owner rechecks current input and traffic."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from threading import Event

from test_net_updates import LIB, ROOT, add_side_road, car, road
from test_network_inputs import restriction


def native_checks(api, start):
    from traci.exceptions import FatalTraCIError
    case = unittest.TestCase()
    candidate = Path("annex.xml")
    original = candidate.read_text()
    alternate = original.replace('id="side_0" index="0" speed="10"', 'id="side_0" index="0" speed="11"')
    with ThreadPoolExecutor(1) as workers:
        def build(target=candidate):
            return api.precompileNetwork(target, executor=workers, native=True)

        def request(rev, trial=False):
            return api.publishNetwork(candidate, expectedRevision=rev, construction=True, dryRun=trial)

        start()
        try:
            with case.assertRaises(ValueError):
                api.precompileNetwork(candidate, executor=workers, native=1)
            with case.assertRaises(ValueError):
                build("<net>").result(timeout=10)
            job = build()
            api.simulationStep(1)
            path = job.result(timeout=10)
            before = api.getVehicleFrame()
            case.assertEqual(before.revision, 0)
            with case.assertRaises(FatalTraCIError):
                workers.submit(api.discardNetworkPreparation).result(timeout=10)
            case.assertTrue(request(0, True)["preloaded"])
            build().result(timeout=10)
            api.discardNetworkPreparation()
            api.discardNetworkPreparation()
            case.assertEqual(api.getVehicleFrame(), before)
            case.assertNotIn("preloaded", request(0, True))
            api.discardNetworkPreparation()
            build().result(timeout=10)
            case.assertEqual(request(7)["status"], "rejected")
            row = request(0, True)
            case.assertTrue(row["preloaded"])
            case.assertEqual(row["timeMs"], 1000)
            case.assertEqual(row["physicalMigration"]["vehicles"][0]["positionBefore"], before.vehicles[0].lanePosition)
            # Drawing the current road while deciding on the proposal
            # must neither consume the draft nor display the proposed map.
            case.assertNotIn("side_0", api.lane.getIDList())
            case.assertEqual(api.lane.getLength("a_0"), 100)
            case.assertEqual(api.lane.getShape("a_0"), ((0., 0.), (100., 0.)))
            case.assertEqual(api.lane.getEdgeID("a_0"), "a")
            case.assertEqual(api.simulation.getTime(), 1.)
            case.assertEqual(api.simulation.getDeltaT(), 0.2)
            case.assertEqual(api.trafficlight.getIDCount(), 0)
            car = before.vehicles[0]
            case.assertIn(car.id, api.vehicle.getIDList())
            case.assertEqual(api.vehicle.getPosition(car.id), (car.x, car.y))
            case.assertEqual(api.vehicle.getSpeed(car.id), car.speed)
            case.assertEqual(api.vehicle.getAngle(car.id), car.angle)
            case.assertEqual(api.vehicle.getLaneID(car.id), car.laneID)
            case.assertEqual(api.getVehicleFrame(), before)
            published = request(0)
            case.assertTrue(published.get("preloaded"), "drawing query lost the prepared graph")
            case.assertEqual(published["revision"], 1)
            case.assertEqual(published["physicalMigration"], row["physicalMigration"])

            # Exact bytes also guard a compiled artifact replaced under
            # the same filename with equal size and timestamp.
            first = path.read_bytes()
            second = api.precompileNetwork(alternate, executor=workers).result(timeout=10).read_bytes()
            case.assertNotEqual(first, second)
            case.assertEqual(len(first), len(second))
            build().result(timeout=10)
            stamp = path.stat().st_mtime_ns
            try:
                path.write_bytes(second)
                os.utime(path, ns=(stamp, stamp))
                row = request(1)
                case.assertNotIn("preloaded", row)
                case.assertEqual(row["status"], "published")
                case.assertEqual(api.lane.getMaxSpeed("side_0"), 11)
            finally:
                path.write_bytes(first)

            build().result(timeout=10)
            case.assertEqual(api.setLaneSpeeds({"b_0": 6}, expectedRevision=2)["revision"], 3)
            row = request(3)
            case.assertNotIn("preloaded", row)
            case.assertEqual(row["status"], "published")
            case.assertEqual(api.lane.getMaxSpeed("b_0"), 6)
            case.assertEqual(api.lane.getMaxSpeed("side_0"), 10)

            ready = Event()
            waiting = workers.submit(ready.wait, 15)
            try:
                cancelled = build()
                case.assertTrue(cancelled.cancel())
                delayed = build()
                api.close()
                start()
            finally:
                ready.set()
            case.assertTrue(waiting.result(timeout=10))
            case.assertEqual(delayed.result(timeout=10), path)
            api.simulationStep(1)
            row = request(0)
            case.assertNotIn("preloaded", row)
            case.assertEqual(row["status"], "published")
        finally:
            if api.isLoaded():
                api.close()


def client(native=False):
    import libsumo as api
    from traci.exceptions import FatalTraCIError

    def start():
        api.start(["sumo", "-n", "base.xml", "-r", "demand.xml", "-a", "rules.xml", "--step-length", "0.2"])

    def publish(path, version=0):
        return api.publishNetwork(path, expectedRevision=version, migrateOccupied=True)

    if native:
        native_checks(api, start)
        return
    start()
    candidate = Path("annex.xml")
    xml = candidate.read_text()
    try:
        with ThreadPoolExecutor(4) as workers:
            with unittest.TestCase().assertRaises(FatalTraCIError):
                workers.submit(api.precompileNetwork, candidate, executor=workers).result(timeout=10)
            jobs = [api.precompileNetwork(s, executor=workers) for s in (candidate, xml, str(candidate), xml)]
            api.simulationStep(1)
            paths = {j.result(timeout=10) for j in jobs}
            assert paths == set(Path("cache").resolve().glob("*.network")) and len(paths) == 1
            assert api.getNetworkRevision() == 0 and "side_0" not in api.lane.getIDList()
            with unittest.TestCase().assertRaises(ValueError):
                api.precompileNetwork("<net>", executor=workers).result(timeout=10)
            assert api.getNetworkRevision() == 0 and api.simulation.getTime() == 1

            stat = candidate.stat()
            candidate.write_text(xml.replace('id="side_0" index="0" speed="10"', 'id="side_0" index="0" speed="11"'))
            os.utime(candidate, ns=(stat.st_atime_ns, stat.st_mtime_ns))
            row = publish(candidate)
            assert row["revision"] == 1 and api.lane.getMaxSpeed("side_0") == 11, row
            candidate.unlink()
            assert "stale" in publish(candidate)["reason"]
            with unittest.TestCase().assertRaises(FileNotFoundError):
                publish(candidate, 1)
            assert publish(xml, 1)["revision"] == 2 and api.lane.getMaxSpeed("side_0") == 10

        # Hold the only worker at a real barrier while the episode is
        # replaced. The waiting job still belongs to the original rules.
        ready = Event()
        with ThreadPoolExecutor(1) as workers:
            delayed = workers.submit(ready.wait, 15)
            try:
                candidate.write_text(xml)
                job = api.precompileNetwork(candidate, executor=workers)
                cancelled = api.precompileNetwork(xml, executor=workers)
                assert cancelled.cancel()
                api.close()
                Path("rules.xml").write_text(restriction(7))
                os.environ["PSIM2_CACHE_DIR"] = str(Path("elsewhere").resolve())
                start()
            finally:
                ready.set()
            assert delayed.result(timeout=10)
            assert job.result(timeout=10) in paths
            assert not list(Path("elsewhere").glob("*.network"))
            row = publish(candidate)
            assert row["status"] == "published", row
            api.simulationStep(6)
            assert 4 < api.vehicle.getSpeed("one") <= 7
    finally:
        if api.isLoaded():
            api.close()


@unittest.skipUnless(LIB.is_file(), "build the in-process library")
class Precompile(unittest.TestCase):
    def test_concurrent_compile_and_session_change(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            base = road().replace('id="a" from=', 'id="a" type="local" from=')
            (d / "base.xml").write_text(base)
            (d / "annex.xml").write_text(add_side_road(base))
            (d / "rules.xml").write_text(restriction(4))
            (d / "demand.xml").write_text('<routes><vType id="car" sigma="0" speedDev="0"/>' +
                                          car("one", "a b", 8, 3) + '</routes>')
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(d / "cache"))
            subprocess.run([sys.executable, Path(__file__).resolve(), "native"], cwd=d,
                           env=dict(env, PSIM2_CACHE_DIR=str(d / "native-cache")), timeout=50, check=True)
            subprocess.run([sys.executable, Path(__file__).resolve(), "client"], cwd=d, env=env, timeout=50, check=True)


if __name__ == "__main__":
    if sys.argv[1:] == ["client"]:
        client()
    elif sys.argv[1:] == ["native"]:
        client(native=True)
    else:
        unittest.main()
