"""Check large FCD frames and the ordering of entities written by different paths."""
import gzip
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import LAUNCHER, EXAMPLE
from test_sumo_launcher import NETWORK


class BufferedFrames(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)

    def run_trace(self, net, name, *args):
        p = subprocess.run(list(map(str, [LAUNCHER, "-n", net, "-r", "traffic.xml", "--no-step-log",
                                          "--fcd-output", name, *args])),
                           cwd=self.d, env=dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache")),
                           capture_output=True, text=True, timeout=45)
        self.assertEqual(p.returncode, 0, p.stderr[-700:])
        data = self.d.joinpath(name).read_bytes()
        return gzip.decompress(data) if name.endswith(".gz") else data

    def test_frame_larger_than_one_batch(self):
        net = NETWORK.replace('length="100"', 'length="12000"').replace("0,0 100,0", "0,0,0 12000,0,120")
        self.d.joinpath("net.xml").write_text(net)
        names = [f"car&{k}" for k in range(720)]
        cars = ET.Element("routes")
        ET.SubElement(cars, "vType", id="fast&slow", sigma="0", speedDev="0")
        ET.SubElement(cars, "route", id="r", edges="ab")
        for i, name in enumerate(names):
            ET.SubElement(cars, "vehicle", id=name, route="r", type="fast&slow", depart="0",
                          departPos=str(10000 - i * 12), departSpeed="0")
        ET.ElementTree(cars).write(self.d / "traffic.xml")
        args = ("--end", "2", "--fcd-output.acceleration")
        raw = self.run_trace("net.xml", "frames.xml", "--threads", 1, *args)
        self.assertEqual(raw, self.run_trace("net.xml", "frames.xml.gz", "--threads", 4, *args))
        self.assertIn(b'fast&amp;slow', raw)
        steps = ET.fromstring(raw).findall("timestep")
        self.assertEqual(len(steps), 2)
        for step in steps:
            self.assertGreater(len(ET.tostring(step)), 64 * 1024)
            self.assertEqual([v.get("id") for v in step], sorted(names))
            self.assertTrue(all({"z", "slope", "acceleration"} <= v.attrib.keys() for v in step))
        self.assertEqual(steps[0][0].get("z"), "100.00")

    def test_riders_follow_their_vehicle(self):
        self.d.joinpath("traffic.xml").write_text(
            '<routes><vType id="v" speedDev="0" sigma="0"/>'
            '<vehicle id="b" type="v" line="bus" depart="1"><route edges="A1B1 B1C1"/>'
            '<stop busStop="out" duration="4"/></vehicle>'
            '<personFlow id="rider" begin="triggered" number="2">'
            '<ride from="A1B1" busStop="out" lines="b"/></personFlow>'
            '<vehicle id="other" type="v" depart="2"><route edges="B0B1 B1B2"/></vehicle></routes>')
        self.d.joinpath("stops.xml").write_text(
            '<additional><busStop id="out" lane="B1C1_0" startPos="25" endPos="40"/></additional>')
        raw = self.run_trace(EXAMPLE.parent / "road.net.xml", "rides.xml.gz", "-a", "stops.xml", "--end", 10)
        frames = [step for step in ET.fromstring(raw) if len(step) == 4]
        self.assertTrue(frames)
        for step in frames:
            self.assertEqual([v.get("id") for v in step], ["b", "rider.0", "rider.1", "other"])


if __name__ == "__main__":
    unittest.main()
