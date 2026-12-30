"""Route-level stops can be assigned by the client after a road has been replaced."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import ROOT, LIB, add_side_road, car, road


@unittest.skipUnless(LIB.is_file(), "build the in-process library")
class ScheduledRoute(unittest.TestCase):
    def test_template_before_and_after_publication(self):
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder)
            (d / "full.xml").write_text(add_side_road(road()))
            (d / "base.xml").write_text(road())
            (d / "moved.xml").write_text(road().replace("0,0 100,0", "0,1 100,1"))
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(d / "cache"))
            for where in ('lane="a_0"', 'edge="a"'):
                with self.subTest(stop=where):
                    (d / "cars.xml").write_text(
                        '<routes><vType id="car" sigma="0" speedDev="0"/><route id="jobs" edges="a b">'
                        f'<stop {where} endPos="72" duration="3"/></route>' + car("first", "a b", 8, 2) + '</routes>')
                    subprocess.run([sys.executable, "-c", CLIENT], cwd=d, env=env, check=True, timeout=30)


CLIENT = """
import libsumo as sim
sim.start(["sumo", "-n", "full.xml", "-r", "cars.xml", "--step-length", "0.2"])
v = sim.vehicle
try:
    sim.simulationStep(1)
    sim.simulation.saveState("original.xml.gz")
    def check(name, rev, state, dry=False):
        row = sim.publishNetwork(name, expectedRevision=rev, dryRun=dry, migrateOccupied=True)
        assert row["status"] == state, row
        assert sim.getNetworkRevision() == rev + (state == "published")
        return row

    def follow():
        v.setRouteID("first", "jobs")
        v.add("second", "jobs", "car", depart="6")
        frames = []
        for i in range(125):
            sim.simulationStep()
            for x in v.getIDList():
                stops = tuple((q.lane, q.endPos, q.duration) for q in v.getStops(x))
                frames.append((i, x, v.getLaneID(x), v.getLanePosition(x), v.getSpeed(x), v.isStopped(x), stops))
        for x in ("first", "second"):
            assert any(r[1] == x and r[5] and r[2] == "a_0" and r[6][0][1] == 72 for r in frames)
        return frames

    original = follow()
    sim.simulation.loadState("original.xml.gz")
    assert "stop" in check("moved.xml", 0, "rejected")["reason"]
    check("base.xml", 0, "preview", True)
    check("base.xml", 0, "published")
    assert "side_0" not in sim.lane.getIDList()
    sim.simulation.saveState("new.xml.gz")
    assert follow() == original
    sim.simulation.loadState("new.xml.gz")
    check("full.xml", 1, "published")
    assert follow() == original
finally:
    sim.close()
"""

if __name__ == "__main__":
    unittest.main()
