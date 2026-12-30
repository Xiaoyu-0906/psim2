"""Small native report intervals, collision times and long identifiers."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import ROOT, car, road


class NativeReports(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.work = Path(temp.name)
        self.scene = ROOT / "examples/grid3x3/scene.psim2"

    def simulate(self, *args, fail=False):
        p = subprocess.run([ROOT / "psim2/psim2", self.scene, "--out", "./", "--end", "36", *args],
                           cwd=self.work, timeout=30, text=True, capture_output=True)
        self.assertEqual(p.returncode, 1 if fail else 0, p.stderr)
        return p.stderr

    def prepare(self, net, demand):
        (self.work / "net.xml").write_text(net)
        (self.work / "cars.xml").write_text("<routes>" + demand + "</routes>")
        self.scene = self.work / "scene.psim2"
        subprocess.run([sys.executable, ROOT / "tools/psim2scen.py", "net.xml", "cars.xml", self.scene,
                        "--full-net", "--step", "0.5"], cwd=self.work, timeout=30, check=True)

    def read(self, name):
        path = self.work / (name + ".csv")
        self.assertTrue(path.read_bytes().endswith(b"\n"), name)
        with path.open(newline="") as f:
            return list(csv.DictReader(f))

    def test_day_clock_and_malformed_time(self):
        dest = self.work / "summary.xml"
        self.simulate("--sumo-mode", "--begin", "1:0:0:1", "--end", "1:0:0:7",
                      "--summary-output", dest, "--sumo-summary-period", "0:02")
        self.assertEqual([float(r.get("time")) for r in ET.parse(dest).findall("step")],
                         [86401, 86403, 86405])
        original = dest.read_bytes()
        for option in ("--begin", "--end", "--sumo-summary-period"):
            for text in ("3:invalid", "2.5seconds", "inf", "1e30"):
                self.simulate("--sumo-mode", "--summary-output", dest, option, text, fail=True)
                self.assertEqual(dest.read_bytes(), original)

    def test_invalid_period_is_rejected_before_open(self):
        for option in ("--summary-period", "--edgedata-period"):
            for value in ("0.0001", "nan", "inf", "1e38", "12garbage"):
                with self.subTest(option=option, value=value):
                    self.assertIn(option, self.simulate(option, value, fail=True))
                    self.assertFalse((self.work / "summary.csv").exists())
                    self.assertFalse((self.work / "edgedata.csv").exists())

    def test_legacy_disabled_intervals(self):
        self.simulate("--summary-period", "-1", "--edgedata-period", "-1")
        self.assertFalse((self.work / "summary.csv").exists())
        self.assertFalse((self.work / "edgedata.csv").exists())

    def test_resume_with_summary_disabled(self):
        self.simulate("--summary-period", "0", "--save-state.times", "5", "--save-state.files", "cut.xml")
        self.simulate("--load-state", "cut.xml")
        self.assertFalse((self.work / "summary.csv").exists())
        self.simulate("--load-state", "cut.xml", "--summary-period", "1")
        self.assertEqual(self.read("summary")[0]["time"], "5")

    def test_tail_on_another_lane_and_repeated_warnings(self):
        # A departure on b can place its back over the vehicle on a.
        # The network has no internal links. Enabling junction checks
        # gives an independent full scan of the very same pairs.
        self.prepare(road(), '<vType id="car" sigma="0" speedDev="0"/>' +
                     car("upstream", "a b", 95) + car("exit", "b", 1, depart=0.5))
        for action in ("warn", "teleport"):
            def run(n, *extra):
                self.simulate("--parallel-min-vehicles", "0", "--insertion-checks", "none", "--fcd",
                              "--fcd-events", "--collision.action", action, "--threads", n, *extra)
                return {p.name: p.read_bytes() for p in self.work.iterdir() if p.suffix in (".csv", ".jsonl")}
            with self.subTest(action=action):
                full = run("1", "--collision.check-junctions")
                hits = self.read("collisions")
                self.assertTrue(hits)
                self.assertEqual((hits[0]["lane"], hits[0]["stage"], hits[0]["victim"]), ("a_0", "insertion", "exit"))
                if action == "warn":
                    self.assertGreater(sum(h["stage"] == "insertion" for h in hits), 1)
                for n in ("1", "4"):
                    self.assertEqual(run(n), full)

    def test_subsecond_collision_and_long_ids(self):
        front, rear = "x" * 700, "车" * 290
        self.prepare(road(), '<vType id="car" sigma="0" speedDev="0"/>' +
                     car(front, "a b", 22) + car(rear, "a b", 10, depart=0.5))
        args = ("--summary-period", "0.5", "--edgedata-period", "0.5", "--collision.mingap-factor", "5",
                "--collision.action", "teleport", "--parallel-min-vehicles", "0", "--fcd-events")
        for n in ("1", "4"):
            self.simulate(*args, "--threads", n)
            collision, = self.read("collisions")
            self.assertEqual((collision["collider"], collision["victim"]), (rear, front))
            self.assertEqual(float(collision["time"]), .5)
            event = json.loads((self.work / "fcd-events.jsonl").read_text().splitlines()[0])
            self.assertEqual((event["timeMs"], event["id"]), (500, rear))
            self.assertEqual({v["id"] for v in self.read("tripinfo")}, {front, rear})
            times = [float(r["time"]) for r in self.read("summary")]
            self.assertEqual(times, [i / 2 for i in range(len(times))])
            self.assertIn(.5, times)
            data = self.read("edgedata")
            self.assertTrue(data)
            self.assertTrue(all(float(r["end"]) - float(r["begin"]) == .5 for r in data))

    def test_long_walking_id(self):
        name = "walker" * 110
        self.prepare((ROOT / "examples/signal/road.net.xml").read_text(),
                     '<vType id="walker" vClass="pedestrian" speedFactor="1" speedDev="0"/>' +
                     f'<person id="{name}" type="walker" depart="1" departPos="5">'
                     '<walk edges="A1B1" arrivalPos="12"/></person>')
        self.simulate()
        record, = self.read("personinfo")
        self.assertEqual(record["id"], name)


if __name__ == "__main__":
    unittest.main()
