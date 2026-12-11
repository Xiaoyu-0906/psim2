"""Read exported attributes with the official tools, including gzip and early TraCI close."""
from pathlib import Path
import gzip
import shutil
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

    def test_right_on_red_with_conflicting_traffic(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            net = ET.parse(EXAMPLE / "road.net.xml")
            net.find("junction[@id='B1']").set("type", "traffic_light_right_on_red")
            # West-to-south may turn after stopping. North-to-south has green.
            for phase in net.find("tlLogic[@id='B1']"):
                phase.set("state", "rGrrrrrrrsrr")
            net.write(folder / "road.net.xml")
            (folder / "demand.rou.xml").write_text(
                '<routes><vType id="car" sigma="0" speedFactor="1" speedDev="0"/>'
                '<route id="turn" edges="A1B1 B1B0"/><route id="through" edges="B2B1 B1B0"/>'
                '<vehicle id="through" depart="0" type="car" route="through"/>'
                '<vehicle id="turn" depart="0" type="car" route="turn"/></routes>')
            cfg = folder / "scene.sumocfg"
            cfg.write_text('<configuration><input><net-file value="road.net.xml"/>'
                           '<route-files value="demand.rou.xml"/></input></configuration>')
            self.verify(folder / "results", cfg, 100, compressed=True)
            for name in ("fcd.xml.gz", "tripinfo.xml.gz", "summary.xml.gz"):
                self.assertEqual((folder / "results/one" / name).read_bytes(),
                                 (folder / "results/ordered" / name).read_bytes())
            with gzip.open(folder / "results/sumo/tripinfo.xml.gz") as f:
                trips = {v.get("id"): v for v in ET.parse(f).getroot()}
            self.assertEqual(set(trips), {"through", "turn"})
            self.assertGreater(float(trips["turn"].get("waitingTime")), 0)
            self.assertGreater(float(trips["turn"].get("arrival")), float(trips["through"].get("arrival")))

    def test_impatience(self):
        # A left turn from the minor road needs a gap in two opposing flows. In SUMO its first
        # vehicle arrives at 159 s by default. The global option and the type attribute change that.
        cases = [('<time-to-impatience value="30"/>', "", "47.00"), ("", ' impatience="0.5"', "68.00"),
                 ("", ' impatience="off"', "217.00")]
        for option, attribute, arrival in cases:
            with self.subTest(option=option, attribute=attribute), tempfile.TemporaryDirectory() as d:
                folder = Path(d)
                shutil.copy(EXAMPLE / "road.net.xml", folder)
                (folder / "demand.rou.xml").write_text(
                    f'<routes><vType id="car" sigma="0" speedFactor="1" speedDev="0"{attribute}/>'
                    '<route id="south" edges="A2A1 A1A0"/><route id="north" edges="A0A1 A1A2"/>'
                    '<route id="minor" edges="B1A1 A1A0"/>'
                    '<flow id="s" type="car" route="south" begin="0" end="200" period="3.5" departSpeed="max"/>'
                    '<flow id="n" type="car" route="north" begin="1" end="200" period="3.5" departSpeed="max"/>'
                    '<flow id="m" type="car" route="minor" begin="5" end="60" period="10"/></routes>')
                cfg = folder / "scene.sumocfg"
                cfg.write_text('<configuration><input><net-file value="road.net.xml"/>'
                               f'<route-files value="demand.rou.xml"/></input><processing>{option}</processing>'
                               '</configuration>')
                self.verify(folder / "results", cfg, 250, compressed=True)
                with gzip.open(folder / "results/four/tripinfo.xml.gz") as f:
                    trips = {v.get("id"): v for v in ET.parse(f).getroot()}
                self.assertEqual(trips["m.0"].get("arrival"), arrival)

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
