"""Omitting per-vehicle rows must never omit migration checks."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import LIB, ROOT, car, road


@unittest.skipUnless(LIB.is_file(), "build the in-process library")
class MigrationSummary(unittest.TestCase):
    def test_summary_and_full_rows(self):
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder)
            (d / "old.xml").write_text(road())
            (d / "next.xml").write_text(road().replace("0,0 100,0", "0,1 100,1"))
            demand = car("front", "a b", 62, 3) + car("back", "a b", 10, 3)
            (d / "cars.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>' + demand + '</routes>')
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(d / "cache"))
            subprocess.run([sys.executable, "-c", """
import libsumo as sim
sim.start(["sumo", "-n", "old.xml", "-r", "cars.xml", "--step-length", "0.2"])
try:
    sim.simulationStep(1)
    sim.simulation.saveState("base.xml")
    def change(dry, **opts):
        return sim.publishNetwork("next.xml", expectedRevision=0, migrateOccupied=True, dryRun=dry, **opts)
    try:
        change(True, includePhysicalDetails=0)
    except ValueError:
        pass
    else:
        raise AssertionError("integer instead of boolean")
    rejected = change(False, includePhysicalDetails=False, maxDisplacement=0.5)
    assert rejected["revision"] == 0 and "displacement" in rejected["reason"], rejected
    assert "vehicles" not in rejected["physicalMigration"]
    compact = change(True, includePhysicalDetails=False)
    full = change(True)
    rows = full["physicalMigration"]
    short = compact["physicalMigration"]
    assert "vehicles" not in short and "followingChecks" not in short
    assert short["vehicleCount"] == len(rows["vehicles"]) == 2
    assert short["followingCheckCount"] == len(rows["followingChecks"]) == 1
    assert short["largestDisplacement"] == max(x["displacement"] for x in rows["vehicles"]) == 1
    assert short["existingWidthExcessCount"] == 0
    assert compact["demandMigration"] == full["demandMigration"]
    result = change(False, includePhysicalDetails=False)
    assert result["revision"] == 1 and result["physicalMigration"] == short
    sim.simulationStep(5)
    def view():
        return [(v, sim.vehicle.getPosition(v), sim.vehicle.getSpeed(v)) for v in sim.vehicle.getIDList()]
    shifted = view()
    sim.simulation.loadState("base.xml")
    assert change(True, includePhysicalDetails=False) == compact
    assert change(False)["physicalMigration"] == rows
    sim.simulationStep(5)
    assert shifted == view() and len(shifted) == 2
finally:
    sim.close()
"""], cwd=d, env=env, timeout=30, check=True)


if __name__ == "__main__":
    unittest.main()
