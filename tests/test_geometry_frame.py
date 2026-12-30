"""Road snapshots are versioned independently of rendering and vehicle continuity."""
import os
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import LIB, ROOT, add_side_road, car, road


def exercise():
    import libsumo as sim
    from traci.exceptions import FatalTraCIError
    case = unittest.TestCase()
    with case.assertRaises(FatalTraCIError):
        sim.getLaneGeometry()
    Path("base.xml").write_text(road())
    Path("next.xml").write_text(add_side_road(road()))
    Path("trips.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>' +
                                 car("one", "a b", 10, 4) + '</routes>')
    sim.start(["sumo", "-n", "base.xml", "-r", "trips.xml", "--threads", 4])
    try:
        sim.simulationStep(1)
        sim.simulation.saveState("unobserved.xml.gz")
        # The first frame can arrive after, not before, a preview.
        # A clipped view still starts tracking every slot.
        shifted = road().replace("0,0 100,0", "0,1 100,1")
        request = dict(networkXML=shifted, expectedRevision=0, construction=True)
        with ThreadPoolExecutor(1) as pool:
            sim.precompileNetwork(shifted, executor=pool, native=True).result(timeout=10)
            assert sim.publishNetwork(**request, dryRun=True)["preloaded"]
            empty = sim.getVehicleFrame(bounds=(-200, -200, -190, -190))
            assert not empty.vehicles
            start = sim.getVehicleFrame().vehicles[0]
            result = sim.publishNetwork(**request)
            assert result["status"] == "published" and result.get("preloaded"), "first frame lost preview"
            projected = sim.getVehicleFrame().vehicles[0]
            assert projected.slot == start.slot and projected.segment == start.segment + 1
            assert projected.y == 1. and start.y == 0.
        sim.simulation.loadState("unobserved.xml.gz")
        # Extend a nonempty counter vector after a client adds a vehicle.
        # An already observed slot must not receive a second increment.
        sim.getVehicleFrame()
        for rev, dy in enumerate((.5, 0.)):
            assert sim.setLaneOffsets({"a_0": (0, dy)}, expectedRevision=rev)["status"] == "published"
        sim.route.add("again", ["a", "b"])
        sim.vehicle.add("added", "again", typeID="car", depart="now", departPos="60", departSpeed="1")
        sim.simulationStep(2)
        with ThreadPoolExecutor(1) as pool:
            sim.precompileNetwork(shifted, executor=pool, native=True).result(timeout=10)
            request["expectedRevision"] = 2
            assert sim.publishNetwork(**request, dryRun=True)["preloaded"]
            slots = sim.getVehicleFrame()
            assert {v.id: v.segment for v in slots.vehicles} == {"one": 2, "added": 0}
            assert sim.getVehicleFrame() == slots
            assert sim.publishNetwork(**request)["preloaded"]
            assert {v.id: v.segment for v in sim.getVehicleFrame().vehicles} == {"one": 3, "added": 1}
        sim.simulation.loadState("unobserved.xml.gz")
        baseline = sim.getLaneGeometry()
        first = sim.getVehicleFrame()
        assert first.epoch != empty.epoch
        assert baseline[:4] == (first.timeMs, first.revision, first.epoch, 0) and not baseline.lanes
        with ThreadPoolExecutor(1) as pool:
            with case.assertRaises(FatalTraCIError):
                pool.submit(sim.getLaneGeometry).result(timeout=5)
        for bad in ("b_0", [], [None], [""], ["b_0\0"], ["a_0", "a_0"]):
            with case.assertRaises(ValueError):
                sim.getLaneGeometry(bad)
        with case.assertRaises(FatalTraCIError):
            sim.getLaneGeometry(["a_0", "missing"])
        assert sim.getLaneGeometry() == baseline and sim.getVehicleFrame() == first
        ids = ("b_0", "a_0")
        initial = sim.getLaneGeometry(ids)
        assert tuple(l.laneID for l in initial.lanes) == ids
        for l in initial.lanes:
            assert l.points == sim.lane.getShape(l.laneID)
            assert l.length == sim.lane.getLength(l.laneID) and l.width > 0
        points = [(float(i) / 4, float(i % 2)) for i in range(401)]
        edit = dict(shapes={"a_0": points}, expectedRevision=0)
        assert sim.setLaneShapes(**edit, dryRun=True)["status"] == "preview"
        assert sim.getLaneGeometry() == baseline
        assert sim.setLaneShapes(**edit)["status"] == "published"
        bend = sim.getLaneGeometry()
        assert bend.revision == 1 and len(bend.lanes) == 1
        assert bend.lanes[0].points == tuple(points) == sim.lane.getShape("a_0")
        assert sim.setLaneOffsets({"b_0": (0, 2)}, expectedRevision=1)["status"] == "published"
        current = sim.getLaneGeometry()
        assert current[:4] == (first.timeMs, 2, first.epoch, 0)
        assert current.lanes == sim.getLaneGeometry(["a_0", "b_0"]).lanes
        assert current.lanes[0] == bend.lanes[0] and current.lanes[1].points == ((100., 2.), (140., 2.))
        raw = sim.getLaneGeometryBytes()
        assert sim._decode_geometry(raw) == current
        sim.simulation.saveState("work.xml.gz")
        assert sim.setLaneShapes({"a_0": None}, expectedRevision=2)["status"] == "published"
        assert sim.getLaneGeometry().lanes == (current.lanes[1],)
        assert sim.setLaneOffsets({"b_0": (0, 0)}, expectedRevision=3)["status"] == "published"
        assert sim.getLaneGeometry().lanes == ()
        assert sim.getLaneGeometry(ids).lanes == initial.lanes
        assert sim._decode_geometry(raw) == current
        sim.simulation.loadState("work.xml.gz")
        rewind = sim.getLaneGeometry()
        assert rewind.lanes == current.lanes and rewind.epoch != current.epoch
        assert rewind[:3] == sim.getVehicleFrame()[:3]
        # An unrelated graph change can reindex every lane. Lookup is by ID.
        req = dict(networkXML="next.xml", expectedRevision=2, construction=True)
        with ThreadPoolExecutor(1) as pool:
            sim.precompileNetwork("next.xml", executor=pool, native=True).result(timeout=10)
            assert sim.publishNetwork(**req, dryRun=True)["preloaded"]
            assert sim.getLaneGeometry() == rewind
            assert sim.publishNetwork(**req)["preloaded"]
        published = sim.getLaneGeometry()
        assert published[:4] == (rewind.timeMs, 3, rewind.epoch, 3) and published.lanes == current.lanes
        assert sim.getLaneGeometry(["side_0"]).lanes[0].points == ((0., 40.), (20., 40.))
        assert sim.getVehicleFrame()[:3] == published[:3]
    finally:
        sim.close()


@unittest.skipUnless(LIB.is_file(), "build the in-process library")
class GeometryFrameTest(unittest.TestCase):
    def test_lanes_survive_rewind_and_publication(self):
        with tempfile.TemporaryDirectory() as directory:
            env = dict(os.environ, PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(Path(directory) / "cache"), LIBSUMO_AS_TRACI="quiet")
            subprocess.run([sys.executable, Path(__file__).resolve(), "--exercise"],
                           cwd=directory, env=env, check=True, timeout=40)


if __name__ == "__main__":
    if sys.argv[1:] == ["--exercise"]:
        exercise()
    else:
        unittest.main()
