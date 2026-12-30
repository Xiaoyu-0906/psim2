"""Check generated snapshot names and interactive saves against the XML sources."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import ROOT, LIB, LAUNCH, add_side_road, car, road


class CheckpointDestinations(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        self.net = self.d / "base.xml"
        self.net.write_text(road())
        (self.d / "extra.xml").write_text('<additional><include href="source.xml"/></additional>')
        (self.d / "source.xml").write_text('<additional/>')
        (self.d / "cars.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>'
                                          + car("go", "a b", 10, 3) + '</routes>')

    def call(self, *args):
        return subprocess.run(list(map(str, args)), cwd=self.d, env=self.env, timeout=35, capture_output=True, text=True)

    def test_periodic_checkpoint_cannot_be_a_future_candidate(self):
        candidate = self.d / "bridge_2.00.xml"
        candidate.write_text(add_side_road(road()))
        before = candidate.read_bytes()
        (self.d / "plan").write_text("5 0 publish bridge_2.00.xml\n")
        p = self.call(LAUNCH, "-n", self.net, "-r", "cars.xml", "--end", 10, "--psim2.net-updates", "plan",
                      "--save-state.period", 2, "--save-state.prefix", "bridge", "--save-state.suffix", ".xml")
        self.assertEqual(candidate.read_bytes(), before)
        self.assertNotEqual(p.returncode, 0)
        self.assertIn("conflict", p.stderr)

    @unittest.skipUnless(LIB.is_file(), "build the in-process library")
    def test_client_saves_preserve_expanded_and_original_sources(self):
        self.env.update(PYTHONPATH=str(ROOT / "experimental/inprocess"), LIBSUMO_AS_TRACI="quiet")
        result = self.call(sys.executable, "-c", """
import libsumo as sim
from traci.exceptions import TraCIException
from pathlib import Path
sim.start(["sumo", "-n", "base.xml", "-a", "extra.xml", "-r", "cars.xml"])
try:
    sim.simulationStep(1)
    failed = []
    for file in ("base.xml", "source.xml", "extra.xml", "cars.xml"):
        path = Path(file)
        original = path.read_bytes()
        try:
            sim.simulation.saveState(file)
        except TraCIException as err:
            assert "conflict" in str(err)
        else:
            failed.append(file)
        if original != path.read_bytes():
            failed.append("overwritten " + file)
    assert not failed, failed
    assert sim.simulation.getTime() == 1
    sim.simulation.saveState("safe.xml")
    sim.simulationStep(2)
    sim.simulation.loadState("safe.xml")
    assert sim.simulation.getTime() == 1 and sim.vehicle.getIDList() == ("go",)
finally:
    sim.close()
""")
        self.assertEqual(result.returncode, 0, result.stderr[-650:])

    def test_native_rejects_overlapping_writers(self):
        for outputs in [("--fcd-output", "a.xml", "--tripinfo-output", "b.xml"),
                        ("--fcd-output", "a.xml", "--measurement", "kind=edgeData\tid=road\tfile=b.xml")]:
            with self.subTest(outputs=outputs):
                a = self.d / "a.xml"
                b = self.d / "b.xml"
                a.write_bytes(b"untouched")
                os.link(a, b)
                try:
                    result = self.call(ROOT / "psim2/psim2", ROOT / "examples/grid3x3/scene.psim2",
                                       "--sumo-mode", "--end", "12", *outputs)
                    self.assertEqual(a.read_bytes(), b"untouched")
                    self.assertNotEqual(result.returncode, 0)
                    self.assertIn("conflict", result.stderr)
                finally:
                    b.unlink()


if __name__ == "__main__":
    unittest.main()
