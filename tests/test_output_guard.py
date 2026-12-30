"""A failed client restore or update must not destroy its own input."""
from pathlib import Path
import gzip
import os
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import ROOT, LAUNCH, road, car


class OutputGuard(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        self.base = [LAUNCH, "-n", "road.xml", "-r", "demand.xml", "-a", "extra.xml", "--end", "15"]
        self.app = ROOT / "psim2/psim2"
        (self.d / "road.xml").write_text(road())
        (self.d / "demand.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>' +
                                            car("one", "a b", 10, 3) + '</routes>')
        (self.d / "extra.xml").write_text('<additional><include href="source.xml"/></additional>')
        (self.d / "source.xml").write_text('<additional/>')

    def command(self, *args):
        return subprocess.run(list(map(str, args)), env=self.env, cwd=self.d, timeout=30, capture_output=True, text=True)

    def test_protect_xml_and_included_inputs(self):
        for src in ("source.xml", "extra.xml", "road.xml", "demand.xml"):
            p = self.d / src
            original = p.read_bytes()
            for link in ("hard", "symbolic"):
                for check in (True, False):
                    with self.subTest(src=src, link=link, check=check):
                        target = self.d / "out.xml"
                        if link == "hard":
                            os.link(p, target)
                        else:
                            target.symlink_to(src)
                        try:
                            result = self.command(*self.base, "--fcd-output", target,
                                                  *(["--psim2.check-json"] if check else []))
                            self.assertEqual(p.read_bytes(), original, src)
                            self.assertNotEqual(result.returncode, 0)
                            self.assertIn("conflict", (result.stdout + result.stderr).lower())
                        finally:
                            target.unlink()
                            if p.read_bytes() != original:
                                p.write_bytes(original)

    def test_protect_state_and_mapped_outputs_without_a_schedule(self):
        saved = self.d / "cut.xml"
        p = self.command(*self.base, "--save-state.times", 2, "--save-state.files", saved)
        self.assertEqual(p.returncode, 0, p.stderr)
        before = saved.read_bytes()
        alias = self.d / "alias.xml"
        os.link(saved, alias)
        for check in (True, False):
            with self.subTest(check=check):
                result = self.command(*self.base, "--load-state", saved, "--summary-output", alias,
                                      *(["--psim2.check-json"] if check else []))
                self.assertEqual(saved.read_bytes(), before)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("conflict", (result.stdout + result.stderr).lower())
        first = self.d / "one.xml"
        first.write_bytes(b"prior output")
        os.link(first, self.d / "two.xml")
        bad = self.command(*self.base, "--fcd-output", first, "--tripinfo-output", "two.xml")
        self.assertEqual(first.read_bytes(), b"prior output")
        self.assertNotEqual(bad.returncode, 0)

    def test_native_checkpoint_preserved_before_opening_csv(self):
        grid = ROOT / "examples/grid3x3/scene.psim2"
        saved = self.d / "native.xml"
        p = self.command(self.app, grid, "--out", "./", "--end", "8",
                         "--save-state.times", 2, "--save-state.files", saved)
        self.assertEqual(p.returncode, 0, p.stderr)
        before = saved.read_bytes()
        os.link(saved, self.d / "fcd.csv")
        p = self.command(self.app, grid, "--out", "./", "--end", "8", "--load-state", saved, "--fcd")
        self.assertEqual(saved.read_bytes(), before)
        self.assertNotEqual(p.returncode, 0)
        self.assertIn("conflict", p.stderr)

    def test_failed_route_keeps_parseable_partial_xml_and_nonzero_status(self):
        grid = ROOT / "examples/grid3x3/scene.psim2"
        (self.d / "edits").write_text("15 LANE_PERMISSIONS A1B1_0 bus\n15 LANE_PERMISSIONS A1A2_0 bus\n")
        for name in ("frame.xml", "frame.xml.gz"):
            with self.subTest(name=name):
                p = self.command(self.app, grid, "--sumo-mode", "--fcd-output", name,
                                 "--tripinfo-output", "trips.xml", "--edits", "edits", "--end", 135)
                self.assertNotEqual(p.returncode, 0)
                self.assertIn("has no valid route", p.stderr)
                with (gzip.open if name.endswith("gz") else open)(self.d / name, 'rb') as stream:
                    raw = stream.read()
                steps = ET.fromstring(raw).findall("timestep")
                self.assertGreater(len(steps), 0)
                self.assertLess(len(steps), 135)
                self.assertIn(b"partial", raw)
                self.assertEqual(ET.parse(self.d / "trips.xml").getroot().tag, "tripinfos")

    @unittest.skipUnless(Path("/dev/full").exists(), "requires a write failure device")
    def test_native_output_close_errors_surface(self):
        # Only test buffered I/O failures on files created in this temporary directory.
        for name in ("summary.csv", "lanechange.csv", "edgedata.csv", "tripinfo.csv", "collisions.csv", "summary.txt"):
            with self.subTest(name=name):
                dest = self.d / name
                dest.unlink(missing_ok=True)
                dest.symlink_to("/dev/full")
                try:
                    p = self.command(self.app, ROOT / "examples/grid3x3/scene.psim2", "--end", 40, "--out", "./",
                                     "--edgedata-period", 5)
                    self.assertNotEqual(p.returncode, 0)
                    self.assertIn(name, p.stderr)
                finally:
                    dest.unlink()


if __name__ == "__main__":
    unittest.main()
