"""Only conversion can run on a worker. The owner rechecks current input and traffic."""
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


def client():
    import libsumo as api
    from traci.exceptions import FatalTraCIError

    def start():
        api.start(["sumo", "-n", "base.xml", "-r", "demand.xml", "-a", "rules.xml", "--step-length", "0.2"])

    def publish(path, version=0):
        return api.publishNetwork(path, expectedRevision=version, migrateOccupied=True)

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
            subprocess.run([sys.executable, Path(__file__).resolve(), "client"], cwd=d, env=env, timeout=50, check=True)


if __name__ == "__main__":
    if sys.argv[1:] == ["client"]:
        client()
    else:
        unittest.main()
