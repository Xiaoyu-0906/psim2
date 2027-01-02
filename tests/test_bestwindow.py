"""An empty-start BeST comparison uses the same source and traffic in both engines."""
import gzip
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

TOOL = Path(__file__).resolve().parents[1] / "tools" / "bestwindow.py"


class BestWindow(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name) / "BeST & buses"
        (self.root / "cutouts").mkdir(parents=True)
        (self.root / "berlin.net.xml").write_text("<net/>")
        (self.root / "berlin_bus_stops.add.xml").write_text("<additional/>")

    def scenario(self, name, departures):
        prefix = self.root / name
        Path(str(prefix) + "_bus.rou.xml").write_text("<routes/>")
        with gzip.open(str(prefix) + ".rou.gz", "wt") as f:
            f.write('<routes><vType id="car" speedDev="0.1"/>')
            for ident, depart in departures:
                f.write(f'<vehicle id="{ident}" type="car" depart="{depart}" departSpeed="max">'
                        '<route edges="x y"/></vehicle>')
            f.write("</routes>")

    def prepare(self, name):
        return subprocess.run([sys.executable, TOOL, name, "--out", self.root / name],
                              env=dict(os.environ, PSIM2_BEST_DIR=str(self.root)),
                              capture_output=True, text=True, timeout=20)

    def test_windows_keep_whole_vehicles_and_original_bus_inputs(self):
        for name, prefix, begin, end, seed in (("mitte", "cutouts/mitte", 25200, 32400, 1),
                                               ("berlin", "berlin", 54000, 59400, 251920)):
            self.scenario(prefix, [("old", begin - 1), ("at-start", begin), ("late", end - .1), ("next", end)])
            result = self.prepare(name)
            self.assertEqual(result.returncode, 0, result.stderr)
            directory = self.root / name
            config = ET.parse(directory / "window.sumocfg")
            self.assertEqual([int(config.find(".//" + k).get("value")) for k in ("begin", "end", "seed")],
                             [begin, end, seed])
            self.assertEqual(config.find("input/route-files").get("value"),
                             "cars.rou.xml," + str(self.root.resolve() / (prefix + "_bus.rou.xml")))
            cars = ET.parse(directory / "cars.rou.xml")
            self.assertEqual(cars.find("vType").get("speedDev"), "0.1")
            self.assertEqual([v.get("id") for v in cars.findall("vehicle")], ["at-start", "late"])
            for car in cars.findall("vehicle"):
                self.assertEqual((car.get("departSpeed"), car.find("route").get("edges")), ("max", "x y"))
            original = (directory / "cars.rou.xml").read_bytes()
            self.assertNotEqual(self.prepare(name).returncode, 0)
            self.assertEqual((directory / "cars.rou.xml").read_bytes(), original)

    def test_invalid_or_empty_input_leaves_no_partial_window(self):
        for departures in ([("a", 25230), ("a", 25240)], [("a", 25240), ("b", 25230)],
                           [("early", 0)], [("bad", "nan")]):
            self.scenario("cutouts/mitte", departures)
            self.assertNotEqual(self.prepare("mitte").returncode, 0)
            self.assertFalse((self.root / "mitte").exists())


if __name__ == "__main__":
    unittest.main()
