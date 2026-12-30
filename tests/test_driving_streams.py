"""Car-following streams on more occupied lanes than reference RNGs."""
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import LAUNCHER, SUMO


MODELS = ("Krauss", "KraussOrig1", "KraussX", "W99", "Wiedemann", "BKerner",
          "SmartSK", "Daniel1", "PWagner2009", "EIDM", "NaSch")


def inputs(d, flows):
    # The first sixteen lane RNGs are shared. At full occupancy there
    # are 320 vehicles, beyond the automatic serial step threshold.
    net = ET.Element("net", version="1.20")
    demand = ET.Element("routes")
    types = ("BKerner", "W99", "Wiedemann", "KraussX") if flows else MODELS
    for model in types:
        ET.SubElement(demand, "vType", id=model, carFollowModel=model, sigma="0.25", speedDev="0")
    roads = [f"r{i:03}" for i in range(80)]
    for i, name in enumerate(roads):
        edge = ET.SubElement(net, "edge", {"id": name, "from": "a" + name, "to": "b" + name})
        ET.SubElement(edge, "lane", id=name + "_0", index="0", length="1500", speed="23",
                      shape=f"0,{i*12} 1500,{i*12}")
        ET.SubElement(demand, "route", id=name, edges=name)
    for i, name in enumerate(roads):
        ET.SubElement(net, "junction", id="a"+name, type="dead_end", incLanes="", intLanes="", x="0", y=str(12*i))
        ET.SubElement(net, "junction", id="b"+name, type="dead_end", incLanes=name+"_0", intLanes="", x="1500", y=str(12*i))
    for row in range(4):
        for i, name in enumerate(roads):
            attrs = dict(id=f"{name}_{row}", route=name, type=types[(i+3*row) % len(types)],
                         departLane="first", departPos=str(85-19*row), departSpeed="5")
            if flows:
                ET.SubElement(demand, "flow", begin=str(4*row), number="1", period="10", **attrs)
            else:
                ET.SubElement(demand, "vehicle", depart="0", **attrs)
    ET.ElementTree(net).write(d / "network.xml")
    ET.ElementTree(demand).write(d / "demand.xml")


def states(path):
    return {float(t.get("time")): {v.get("id"): tuple(v.get(k) for k in ("type", "lane", "pos", "speed"))
                                   for v in t.findall("vehicle")} for t in ET.parse(path).findall("timestep")}


@unittest.skipUnless(SUMO, "requires SUMO 1.28")
class SharedStreams(unittest.TestCase):
    def test_mixed_models_and_due_flows(self):
        for flows, seed, step in ((False, 42, 1), (False, 743, 0.5), (True, 42, 1)):
            with self.subTest(flows=flows, seed=seed, step=step), tempfile.TemporaryDirectory() as tmp:
                d = Path(tmp)
                inputs(d, flows)
                env = dict(os.environ, PSIM2_CACHE_DIR=str(d / "cache"))
                args = ["-n", "network.xml", "-r", "demand.xml", "--no-warnings", "--no-step-log",
                        "--seed", seed, "--step-length", step, "--end", 34]

                def run(exe, output, *flags):
                    cmd = [exe, *args, "--fcd-output", output, *flags]
                    result = subprocess.run(list(map(str, cmd)), cwd=d, env=env, capture_output=True, text=True, timeout=75)
                    self.assertEqual(result.returncode, 0, result.stderr[-780:])
                    return states(d / output)

                control = run(SUMO, "baseline.xml")
                self.assertGreater(sum(map(len, control.values())), 8000)
                mode = "--psim2.reference-random"
                serial = run(LAUNCHER, "one.xml", "--psim2.sumo-order", mode)
                self.assertEqual(serial.keys(), control.keys())
                for t, vehicles in control.items():
                    self.assertEqual(serial[t], vehicles, f"first difference at {t}")
                ordered = ("--psim2.ordered-parallel", mode, "--threads")
                run(LAUNCHER, "six.xml", *ordered, 6, "--save-state.times", 13, "--save-state.files", "cut.xml.gz")
                self.assertEqual(d.joinpath("one.xml").read_bytes(), d.joinpath("six.xml").read_bytes())
                tail = run(LAUNCHER, "four.xml", *ordered, 4, "--load-state", "cut.xml.gz")
                self.assertEqual(tail, {t: rows for t, rows in control.items() if t >= 13})


if __name__ == "__main__":
    unittest.main()
