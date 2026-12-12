"""TraCI phase changes and their observable history, using the public SUMO client."""
import gzip
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
from tracicheck import HOME, session, traci

EXAMPLE = ROOT / "examples/signal"
LAUNCHER = ROOT / "tools/psim2-sumo"


class SignalProgram(unittest.TestCase):
    def record(self, folder, binary, extra):
        folder.mkdir()
        additional = folder / "tls.add.xml"
        additional.write_text('<additional><timedEvent type="SaveTLSProgram" dest="history.xml.gz"/></additional>')
        trace = []
        with session(binary, ["-c", EXAMPLE / "scene.sumocfg", "-a", additional,
                              "--no-step-log", "--no-warnings", *extra]) as c:
            tl = c.trafficlight

            def advance(count):
                for _ in range(count):
                    c.simulationStep()
                    trace.append((tl.getProgram("B1"), tl.getPhase("B1"), tl.getNextSwitch("B1")))

            advance(2)
            green = tl.getRedYellowGreenState("B1")
            phases = [tl.Phase(4, green, name="one"), tl.Phase(2, green, name="two"),
                      tl.Phase(0, "r" * len(green), name="zero"), tl.Phase(1, "y" * len(green), name="y")]
            logic = tl.Logic("new", 0, 1, phases)
            tl.setProgramLogic("B1", logic)
            advance(9)
            tl.setProgramLogic("B1", logic)
            advance(8)
            if binary == LAUNCHER:
                # Even an unreachable loop is unsafe because setPhase can enter it.
                for bad in ([tl.Phase(0, green)], [tl.Phase(3, green), tl.Phase(0, green, next=(1,))],
                            [tl.Phase(0, green), tl.Phase(0, green)], [tl.Phase(-1, green)]):
                    with self.assertRaises(traci.TraCIException):
                        tl.setProgramLogic("B1", tl.Logic("bad", 0, 0, bad))
                    self.assertEqual(tl.getProgram("B1"), "new")
            advance(1)
        path = folder / "history.xml.gz"
        with gzip.open(path) as f:
            root = ET.parse(f).getroot()
        self.assertEqual(root.tag, "additional")
        self.assertEqual([x.get("programID") for x in root], ["0", "new"])
        self.assertNotIn("zero", [x.get("name") for x in root.iter("phase")])
        self.assertEqual(sum(float(x.get("duration")) for x in root.iter("phase")), len(trace))
        return (trace, [(x.tag, x.attrib) for x in root.iter()]), path.read_bytes()

    def test_program_history(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            expect, _ = self.record(root / "reference", HOME / "bin/sumo", [])
            one, first = self.record(root / "one", LAUNCHER, ["--threads", "1"])
            four, last = self.record(root / "four", LAUNCHER, ["--threads", "4"])
            self.assertEqual(expect, one)
            self.assertEqual(expect, four)
            self.assertEqual(first, last)

    def test_warnings(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            net = root / "net.xml"
            net.write_text((EXAMPLE / "road.net.xml").read_text().replace("yyyrrryyyrrr", "rrrrrrrrrrrr")
                           .replace("rrrGGgrrrGGg", "rrrrrrrrrrrr"))
            routes = root / "input.xml"
            routes.write_text((EXAMPLE / "demand.rou.xml").read_text().replace('id="car"', 'id="car" tau="0.2"'))

            def warnings(binary, *extra):
                executed = subprocess.run([binary, "-n", net, "-r", routes, "-e2", *extra], capture_output=True,
                                          text=True, timeout=15, check=True)
                return [s for s in executed.stderr.splitlines() if s.startswith("Warning:")]

            expected = warnings(HOME / "bin/sumo")
            self.assertEqual(len(expected), 3, expected)
            self.assertEqual(warnings(LAUNCHER), expected)
            self.assertEqual(warnings(LAUNCHER, "--no-warnings"), [])
            # The last program is active, but warnings follow definition order.
            tree = ET.parse(net)
            first = tree.find("tlLogic")
            second = ET.fromstring(ET.tostring(first))
            first.set("programID", "west")
            second.set("programID", "east")
            parent = tree.getroot()
            parent.insert(list(parent).index(first) + 1, second)
            tree.write(net)
            self.assertEqual(warnings(LAUNCHER), warnings(HOME / "bin/sumo"))
