"""Read exported attributes with the official tools, including gzip and early TraCI close."""
from pathlib import Path
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from xmlcheck import run

EXAMPLE = ROOT / "examples/signal"


class XmlTest(unittest.TestCase):
    def verify(self, output, cfg, steps, **kwargs):
        results = run(cfg, output, steps, **kwargs)
        for kind, r in results.items():
            with self.subTest(kind=kind):
                self.assertEqual(r["differences"], 0, r["first"])
                self.assertTrue(r["thread_bytes"])
                self.assertGreater(r["checked"], 0)

    def test_completed(self):
        with tempfile.TemporaryDirectory() as d:
            self.verify(Path(d), EXAMPLE / "scene.sumocfg", 120)

    def test_partial_gzip(self):
        with tempfile.TemporaryDirectory() as d:
            self.verify(Path(d), EXAMPLE / "scene.sumocfg", 13, compressed=True, client=True, sample=7)

    def test_mixed_and_elevated(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            net = ET.parse(EXAMPLE / "road.net.xml")
            for lane in net.getroot().findall("edge[@id='B1C1']/lane"):
                lane.set("shape", " ".join(pt + "," + str(i*9) for i, pt in enumerate(lane.get("shape").split())))
            net.write(folder/"road.net.xml")
            (folder/"demand.xml").write_text(
                '<routes><vType id="car" sigma="0" speedFactor="1" speedDev="0"/>'
                '<vType id="walker" vClass="pedestrian" speedFactor="1" speedDev="0"/>'
                '<vehicle id="car.0" depart="0" type="car"><route edges="A1B1 B1C1"/></vehicle>'
                '<person id="ped.0" depart="1" type="walker"><walk edges="A1B1" departPos="5" arrivalPos="12"/>'
                '<stop lane="A1B1_0" endPos="12" duration="3"/></person></routes>')
            cfg = folder/"scene.sumocfg"
            cfg.write_text('<configuration><input><net-file value="road.net.xml"/><route-files value="demand.xml"/>'
                           '</input><pedestrian_model><pedestrian.striping.dawdling value="0"/></pedestrian_model></configuration>')
            self.verify(folder/"results", cfg, 90)


if __name__ == "__main__":
    unittest.main()
