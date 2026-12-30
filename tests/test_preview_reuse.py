"""The current state and files govern a publication, even after an adjacent preview."""
import ctypes as ct
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import LIB, ROOT, add_side_road, car, road


def exercise():
    import libsumo as api

    def submit(preview=True, **kwargs):
        return api.publishNetwork("expanded.xml", expectedRevision=0, dryRun=preview,
                                  migrateOccupied=kwargs.pop("migrateOccupied", True), **kwargs)

    def preview():
        receipt = submit()
        assert receipt["status"] == "preview" and api.getNetworkRevision() == 0, receipt
        return receipt

    def start():
        api.start(["sumo", "-n", "old.xml", "-r", "cars.xml", "--step-length", "0.2"])
        api.simulationStep(1)

    start()
    try:
        api.simulation.saveState("start.xml")
        a = preview()
        assert preview() == a
        assert "occupied graph" in submit(False, migrateOccupied=False)["reason"]
        preview()
        assert "displacement" in submit(False, maxDisplacement=0.5)["reason"]
        preview()
        assert "missing" in submit(False, laneReplacements={"missing": "a_0"})["reason"]

        # On the first frame the client starts observing continuity.
        # Reading later windows between preview and commit is allowed.
        mapping = Path("explicit")
        mapping.write_bytes(b"a_0 a_0")
        stamp = mapping.stat().st_mtime_ns
        assert submit(laneReplacements=mapping)["status"] == "preview"
        original = api.getVehicleFrame()
        assert submit(laneReplacements=mapping)["status"] == "preview"
        assert original == api.getVehicleFrame(bounds=(-500, -500, 500, 500))
        mapping.write_bytes(b"a_0 b_0")
        os.utime(mapping, ns=(stamp, stamp))
        assert "ordinary edge" in submit(False, laneReplacements=mapping)["reason"]
        assert api.getVehicleFrame() == original
        # The dictionary adapter uses a fresh path for each call.
        previewed = submit(laneReplacements={"a_0": "a_0"})
        assert previewed["status"] == "preview"
        assert api.getVehicleFrame() == original
        done = submit(False, laneReplacements={"a_0": "a_0"})
        assert done["status"] == "published" and done["physicalMigration"] == previewed["physicalMigration"]
        shifted = api.getVehicleFrame()
        assert shifted.epoch == original.epoch and shifted.vehicles[0].segment == original.vehicles[0].segment + 1
        api.simulation.loadState("start.xml")

        # Same clock and network revision. A new route is still a mutation.
        preview()
        api.route.add("after", ["a", "b"])
        assert submit(False)["status"] == "published"
        assert tuple(api.route.getEdges("after")) == ("a", "b")
        api.simulation.loadState("start.xml")
        api.route.add("discard", ["a", "b"])
        preview()
        api.simulation.loadState("start.xml")
        published = submit(False)
        assert published["physicalMigration"] == a["physicalMigration"]
        assert "discard" not in api.route.getIDList()

        api.simulation.loadState("start.xml")
        preview()
        api.simulationStep(2)
        pos = api.vehicle.getLanePosition("one")
        assert submit(False)["physicalMigration"]["vehicles"][0]["positionBefore"] == pos

        api.simulation.loadState("start.xml")
        preview()
        assert api.setLaneSpeeds({"b_0": 4}, expectedRevision=0)["status"] == "published"
        assert "stale" in submit(False)["reason"]
        assert api.lane.getMaxSpeed("b_0") == 4
        api.simulation.loadState("start.xml")
        preview()
    finally:
        api.close()

    # Directly exercise the compiled file input, bypassing the XML content
    # key. A replacement may have the same path, timestamp and byte count.
    start()
    try:
        def native(dry):
            result = ct.c_char_p()
            error = api._lib.psim2_publish_network(b"native", b"", 0, dry, True, 10., ct.byref(result))
            assert error is None, error
            return json.loads(result.value)

        target = Path("native")
        first, second = (Path(f"speed{n}.net").read_bytes() for n in (4, 7))
        assert len(first) == len(second) and first != second
        target.write_bytes(first)
        stamp = target.stat().st_mtime_ns
        assert native(True)["status"] == "preview"
        target.write_bytes(second)
        os.utime(target, ns=(stamp, stamp))
        assert native(False)["status"] == "published"
        assert api.lane.getMaxSpeed("b_0") == 7
    finally:
        api.close()


@unittest.skipUnless(LIB.is_file(), "build the in-process library")
class PreviewReuse(unittest.TestCase):
    def test_preview_is_not_a_reservation(self):
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder)
            (d / "old.xml").write_text(road())
            (d / "expanded.xml").write_text(add_side_road(road().replace("0,0 100,0", "0,1 100,1")))
            (d / "cars.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>' +
                                        car("one", "a b", 10, 3) + '</routes>')
            for speed in (4, 7):
                (d / "change.xml").write_text(road(speed=speed))
                subprocess.run([sys.executable, ROOT / "tools/psim2net.py", "change.xml", f"speed{speed}.net"],
                               cwd=d, check=True, timeout=30)
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(d / "cache"))
            subprocess.run([sys.executable, Path(__file__).resolve(), "--exercise-api"], env=env,
                           cwd=d, timeout=30, check=True)


if __name__ == "__main__":
    if sys.argv[1:] == ["--exercise-api"]:
        exercise()
    else:
        unittest.main()
