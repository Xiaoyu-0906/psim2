"""An open interval is keyed by surviving roads even when all indices move."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import LAUNCH, add_side_road, car, road


class Intervals(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        (self.d / "small.xml").write_text(road())
        (self.d / "large.xml").write_text(add_side_road(road()))
        (self.d / "shift.xml").write_text(road().replace("0,0 100,0", "0,1 100,1"))
        self.d.joinpath("routes.xml").write_text(
            '<routes><vType id="car" speedDev="0" sigma="0"/>' + car("v", "a b", 10, 3)
            + car("later", "a b", 15, 5, 8) + '</routes>')

    def launch(self, start, plan, *extra, selected='edges="b a a"', fail=False):
        (self.d / "devices.xml").write_text(
            f'<additional><edgeData id="roads" period="5" {selected} file="out.xml"/>'
            f'<laneData id="lanes" period="6" {selected} file="out.xml" vTypes="car"/>'
            f'<laneData id="future" period="10" begin="4" {selected} file="out.xml"/></additional>')
        (self.d / "plan").write_text(plan)
        args = [LAUNCH, "-n", start, "-r", "routes.xml", "-a", "devices.xml",
                "--step-length", "0.2", "--end", "28", "--psim2.net-updates", "plan", "--no-warnings", *extra]
        p = subprocess.run(args, cwd=self.d, env=self.env, capture_output=True, text=True, timeout=35)
        if fail:
            self.assertNotEqual(p.returncode, 0)
            return p.stderr
        self.assertEqual(p.returncode, 0, p.stderr)
        records = [json.loads(line) for line in (self.d / "plan.jsonl").read_text().splitlines()]
        return records, self.d.joinpath("out.xml").read_bytes()

    def test_index_change_keeps_rows_and_accumulated_values(self):
        _, baseline = self.launch("large.xml", "")
        doc = ET.fromstring(baseline)
        self.assertEqual([e.get("id") for e in doc.find("interval")], ["b", "a", "a"])
        self.assertGreater(float(doc.find("interval/edge[@id='a']").get("sampledSeconds")), 0)
        self.assertTrue(doc.findall("interval[@id='future']/edge/lane"))
        steps = "1 0 dryRun small.xml\n1 0 publish small.xml\n9 1 publish large.xml\n"
        rows, data = self.launch("large.xml", steps, "--save-state.times", "2", "--save-state.files", "cut.xml.gz")
        self.assertEqual([r["status"] for r in rows], ["preview", "published", "published"], rows)
        self.assertEqual(data, baseline)
        rows, data = self.launch("large.xml", steps, "--threads", "4", "--load-state", "cut.xml.gz")
        self.assertEqual([r["revision"] for r in rows], [2])
        self.assertEqual(data, baseline)
        errors = self.launch("large.xml", steps, "--load-state", "cut.xml.gz", selected='edges="a b a"', fail=True)
        self.assertIn("interval", errors)

    def test_default_selection_is_fixed_at_open(self):
        _, old = self.launch("small.xml", "", selected="")
        rows, new = self.launch("small.xml", "2 0 publish large.xml\n7 1 publish small.xml\n", selected="")
        self.assertEqual([r["status"] for r in rows], ["published", "published"], rows)
        self.assertEqual(new, old)
        self.assertNotIn(b'side', old)

    def test_refuse_removed_or_reshaped_measurement_edge(self):
        for selected, candidate in [('', 'small'), ('edges="a"', 'shift')]:
            with self.subTest(candidate=candidate):
                _, baseline = self.launch("large.xml", "", selected=selected)
                plan = f"1 0 dryRun {candidate}.xml\n1 0 publish {candidate}.xml\n"
                rows, data = self.launch("large.xml", plan, selected=selected)
                self.assertEqual([(r["status"], r["revision"]) for r in rows], [("rejected", 0)] * 2)
                self.assertIn("measurement", rows[0]["reason"])
                self.assertEqual(data, baseline)


if __name__ == "__main__":
    unittest.main()
