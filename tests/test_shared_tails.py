"""Rows from several workers can name the same predecessor lane at a stop line."""
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import ROOT


class SharedTails(unittest.TestCase):
    def test_many_rears_on_the_same_predecessors(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            network = ET.Element("net", version="1.20")
            count = 180
            for i in range(count):
                y = 15 * i
                for letter, left, right, length, lanes in (("a", "x", "y", 60, 1), ("b", "y", "z", 25, 2)):
                    edge = ET.SubElement(network, "edge", id=f"{letter}{i}",
                                         attrib={"from": f"{left}{i}", "to": f"{right}{i}"})
                    x = 0 if letter == "a" else 60
                    for j in range(lanes):
                        height = y + 3 * j
                        ET.SubElement(edge, "lane", id=f"{letter}{i}_{j}", index=str(j), length=str(length),
                                      speed="10", shape=f"{x},{height} {x + length},{height}")
            for i in range(count):
                ET.SubElement(network, "junction", id=f"x{i}", type="dead_end", incLanes="", intLanes="")
                junction = ET.SubElement(network, "junction", id=f"y{i}", type="priority", incLanes=f"a{i}_0", intLanes="")
                for j in ("0", "1"):
                    ET.SubElement(junction, "request", index=j, response="00", foes="00", cont="0")
                ET.SubElement(network, "junction", id=f"z{i}", type="dead_end", incLanes=f"b{i}_0 b{i}_1", intLanes="")
            for i in range(count):
                for j in ("0", "1"):
                    ET.SubElement(network, "connection",
                                  attrib={"from": f"a{i}", "to": f"b{i}", "fromLane": "0", "toLane": j,
                                          "dir": "s", "state": "M"})
            ET.ElementTree(network).write(directory / "net.xml")
            demand = ET.Element("routes")
            ET.SubElement(demand, "vType", id="long", length="11", speedDev="0", sigma="0")
            for j in (0, 1):
                for i in (range(count) if j == 0 else reversed(range(count))):
                    v = ET.SubElement(demand, "vehicle", id=f"bus{i}_{j}", type="long", depart="0",
                                      departPos=str(2 + j), departLane=str(j), insertionChecks="none")
                    ET.SubElement(v, "route", edges=f"b{i}")
            ET.ElementTree(demand).write(directory / "routes.xml")
            subprocess.run([sys.executable, ROOT / "tools/psim2scen.py", "net.xml", "routes.xml", "input",
                            "--full-net", "--step", ".2"], cwd=directory, timeout=30, check=True)
            def run(n, *opts):
                args = [ROOT / "psim2/psim2", "input", "--threads", str(n), "--parallel-min-vehicles", "0",
                        "--collision.action", "none", "--fcd", "--out", "./", "--end", "9", *opts]
                result = subprocess.run(args, cwd=directory, text=True, capture_output=True, timeout=30)
                self.assertEqual(result.returncode, 0, result.stderr[-700:])
                return (directory / "fcd.csv").read_bytes()

            for n in (1, 4, 8, 8):
                frames = run(n, "--save-state.times", "0.2", "--save-state.files", "cut.xml")
                checkpoint = (directory / "cut.xml").read_bytes()
                if n == 1:
                    self.assertEqual(sum(line.startswith(b"0.00,") for line in frames.splitlines()), 2 * count)
                    reference, expected = checkpoint, frames
                else:
                    self.assertTrue(checkpoint == reference, f"checkpoint changed at {n} workers")
                    self.assertEqual(frames, expected)
            resumed = run(6, "--load-state", "cut.xml")
            self.assertTrue(expected.endswith(resumed.split(b"\n", 1)[1]))


if __name__ == "__main__":
    unittest.main()
