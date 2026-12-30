"""Entry-time type changes, including active intervals across compatible road replacement."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import add_side_road, road, split_road, LAUNCH
from test_measurements import SUMO


def control(edge="b", intervals=None):
    if intervals is None:
        intervals = '<flow begin="0" end="0:1:00" type="new"/>'
    return ('<additional><vType id="old" speedDev="0" sigma="0" accel="1" decel="1"/>'
            '<vType id="new" speedDev="0" sigma="0" accel="2" decel="2"/>'
            f'<calibrator id="change" edge="{edge}" pos="0" vTypes="old">{intervals}</calibrator></additional>')


class TypeCalibration(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        net = ET.fromstring(road(length=400).replace("100,0 140,0", "100,0 500,0"))
        for j, x in zip(net.findall("junction"), (0, 100, 500)):
            j.attrib.update(x=str(x), y="0")
        self.base = ET.tostring(net, encoding="unicode")
        (self.d / "net.xml").write_text(self.base)
        (self.d / "more.xml").write_text(add_side_road(self.base))
        (self.d / "rules.xml").write_text(control())
        (self.d / "cars.xml").write_text(
            '<routes><vehicle id="first" type="old" depart="0" departPos="94" departSpeed="4">'
            '<route edges="a b"/></vehicle></routes>')

    def launch(self, *args, engine=LAUNCH, failed=False):
        cmd = [engine, "-n", "net.xml", "-a", "rules.xml", "-r", "cars.xml", "--step-length", 1,
               "--end", 24, "--no-step-log", "--fcd-output", "trace.xml", *args]
        p = subprocess.run(list(map(str, cmd)), cwd=self.d, env=self.env, text=True,
                           capture_output=True, timeout=35)
        self.assertEqual(p.returncode == 0, not failed, (p.stderr[-400:], p.stdout[-400:]))
        if failed or "--psim2.check-json" in args:
            return p.stdout + p.stderr
        return {float(t.get("time")): {v.get("id"): tuple(v.get(k) for k in ("type", "lane", "speed", "pos"))
                                       for v in t.findall("vehicle")} for t in ET.parse(self.d / "trace.xml").iter("timestep")}

    def test_calibrator_on_surviving_edge(self):
        self.launch("--psim2.check-json")
        self.assertFalse((self.d / "trace.xml").exists())
        ref = self.launch()
        self.assertEqual(ref[0]["first"][0], "old")
        self.assertEqual(ref[3]["first"][0], "new")
        if SUMO:
            self.assertEqual(ref, self.launch(engine=SUMO))
        (self.d / "plan").write_text("1 0 dryRun more.xml\n1 0 publish more.xml\n6 1 publish net.xml\n")
        flags = ("--psim2.net-updates", "plan")
        frames = self.launch(*flags, "--threads", 6, "--save-state.times", "1,4",
                             "--save-state.files", "early.xml,changed.xml.gz")
        self.assertEqual(frames, ref)
        statuses = [json.loads(row)["status"] for row in (self.d / "plan.jsonl").read_text().splitlines()]
        self.assertEqual(statuses, ["preview", "published", "published"])
        for at, cut in ((1, "early.xml"), (4, "changed.xml.gz")):
            self.assertEqual(self.launch(*flags, "--threads", 1, "--load-state", cut),
                             {t: rows for t, rows in ref.items() if t >= at})

    def test_protect_controlled_road(self):
        (self.d / "net.xml").write_text(add_side_road(self.base))
        (self.d / "rules.xml").write_text(control("side"))
        (self.d / "less.xml").write_text(self.base)
        (self.d / "plan").write_text("2 0 dryBuild less.xml\n2 0 build less.xml\n")
        ref = self.launch()
        self.assertEqual(self.launch("--psim2.net-updates", "plan"), ref)
        events = list(map(json.loads, (self.d / "plan.jsonl").read_text().splitlines()))
        self.assertEqual(len(events), 2)
        for e in events:
            self.assertEqual((e["status"], e["revision"]), ("rejected", 0))
            self.assertIn("calibrator", e["reason"])

    def test_entry_clock_and_filter(self):
        (self.d / "rules.xml").write_text(control(intervals='<flow begin="2.4" end="6.9" type="new"/>'))
        (self.d / "cars.xml").write_text("<routes>" + "".join(
            f'<vehicle id="v{i}" type="old" depart="{i}" departPos="{25*i}" departSpeed="0">'
            '<route edges="b"/></vehicle>' for i in range(10)) + "</routes>")
        actual = self.launch("--psim2.ordered-parallel", "--threads", 4)
        self.assertEqual([i for i in range(10) if actual[i][f"v{i}"][0] == "new"], [4, 5, 6, 7])
        if SUMO:
            self.assertEqual(actual, self.launch(engine=SUMO))

    def test_multiple_intervals_and_explicit_omission(self):
        intervals = ('<flow begin="0" end="2" type="new"/>'
                     '<flow begin="4" end="6" type="new"/>')
        (self.d / "rules.xml").write_text(control(intervals=intervals))
        (self.d / "cars.xml").write_text("<routes>" + "".join(
            f'<vehicle id="v{i}" type="old" depart="{i}" departPos="{25*i}" departSpeed="0">'
            '<route edges="b"/></vehicle>' for i in range(9)) + "</routes>")
        self.launch("--psim2.check-json")
        active = self.launch("--psim2.ordered-parallel", "--threads", 6)
        self.assertEqual([i for i in range(9) if active[i][f"v{i}"][0] == "new"], [1, 2, 5, 6])
        if SUMO:
            self.assertEqual(active, self.launch(engine=SUMO))
        for flag in ("--lateral-resolution", "--lanechange.duration"):
            self.assertIn("calibrat", self.launch(flag, 1, "--psim2.check-json", failed=True))
            self.launch(flag, 1, failed=True)
        (self.d / "rules.xml").write_text(control().replace('id="new"', 'id="new" length="8"'))
        ignored = self.launch("--psim2.allow-unsupported")
        self.assertTrue(all(v[0] == "old" for frame in ignored.values() for v in frame.values()))

    def test_preflight_and_conversion_refuse_invalid_rules(self):
        tests = [control("missing"), control().replace('type="new"', 'type="missing"'),
                 control().replace('id="new"', 'id="new" length="7"'),
                 control().replace('pos="0"', 'pos="3"'),
                 control().replace('type="new"', 'vehsPerHour="50"'),
                 control().replace('id="new" speedDev="0"', 'id="new" speedDev="0.1"'),
                 control(intervals='<flow begin="2" end="8" type="new"/><flow begin="7" end="9" type="new"/>')]
        for bad in tests:
            with self.subTest(bad=bad):
                (self.d / "rules.xml").write_text(bad)
                self.assertIn("calibrat", self.launch("--psim2.check-json", failed=True).lower())
                self.launch(failed=True)
                self.assertFalse((self.d / "trace.xml").exists())
        (self.d / "rules.xml").write_text(control())
        (self.d / "net.xml").write_text(split_road())
        self.assertIn("calibrat", self.launch("--psim2.check-json", failed=True).lower())
        self.launch(failed=True)


if __name__ == "__main__":
    unittest.main()
