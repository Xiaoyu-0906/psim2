"""A hot schedule is tied to candidate content, even across a change of cache directory."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import LAUNCH, ROOT, road, add_side_road, car


class CacheMove(unittest.TestCase):
    def setUp(self):
        t = tempfile.TemporaryDirectory()
        self.addCleanup(t.cleanup)
        self.d = Path(t.name)
        (self.d / "initial.xml").write_text(road())
        (self.d / "annex.xml").write_text(add_side_road(road()))
        (self.d / "base.xml").write_text(road())
        (self.d / "cars.xml").write_text('<routes><vType id="car" sigma="0" speedDev="0"/>' +
                                          car("one", "a b", 10, 3) + car("later", "a b", 8, 2, 5) + '</routes>')
        (self.d / "plan").write_text("1 0 publish annex.xml\n7 1 publish base.xml\n")

    def launch(self, cache, *options, fail=False):
        cmd = [LAUNCH, "-n", "initial.xml", "-r", "cars.xml", "--psim2.net-updates", "plan", "--end", "32",
               "--step-length", "0.2", "--no-step-log", "--fcd-output", "frames.xml", "--tripinfo-output",
               "trips.xml", *options]
        env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / cache))
        p = subprocess.run(cmd, cwd=self.d, env=env, capture_output=True, timeout=40, text=True)
        self.assertEqual(p.returncode, 1 if fail else 0, p.stderr[-700:])
        if fail:
            return p.stderr
        receipts = list(map(json.loads, (self.d / "plan.jsonl").read_text().splitlines()))
        return receipts, [ET.tostring(t) for t in ET.parse(self.d / "frames.xml").iter("timestep")], (self.d / "trips.xml").read_bytes()

    def test_rebind_checked_candidates_on_resume(self):
        originals, frames, trips = self.launch("cache one", "--save-state.times", "3", "--save-state.files", "one.xml")
        self.assertEqual([x["status"] for x in originals], ["published", "published"])
        # The new run has only the original inputs, plan and checkpoint.
        (self.d / "cache one").rename(self.d / "unavailable")
        resumed, tail, after = self.launch("cache two", "--load-state", "one.xml", "--threads", "4",
                                           "--save-state.times", "5", "--save-state.files", "two.xml")
        self.assertEqual(resumed, originals[1:])
        self.assertEqual(tail, frames[15:])
        self.assertEqual(after, trips)
        (self.d / "cache two").rename(self.d / "also unavailable")
        resumed, tail, after = self.launch("third", "--load-state", "two.xml")
        self.assertEqual((resumed, tail, after), (originals[1:], frames[25:], trips))

        # Reject a changed future candidate, an altered published candidate,
        # and modified compiled bytes under an otherwise unchanged filename.
        for name in ("base.xml", "annex.xml"):
            path = self.d / name
            contents = path.read_text()
            path.write_text(contents.replace('speed="10"', 'speed="11"'))
            self.assertIn("schedule", self.launch("third", "--load-state", "two.xml", fail=True))
            path.write_text(contents)
        # Select the two files in the actual restored plan, independent of
        # any other, deliberately rejected, conversions in this cache.
        prior_plan, = (self.d / "also unavailable").glob("*.schedule")
        keys = [line.split()[3].strip('"') for line in prior_plan.read_text().splitlines()]
        self.assertEqual(len(keys), 2)
        for index, key in enumerate(keys):
            network = self.d / "third" / key
            raw = network.read_bytes()
            network.write_bytes(raw + b"\n")
            expected = "future network" if index else "published network"
            log = (self.d / "plan.jsonl").read_bytes()
            self.assertIn(expected, self.launch("third", "--load-state", "two.xml", fail=True))
            self.assertEqual((self.d / "plan.jsonl").read_bytes(), log)
            network.write_bytes(raw)

    def test_active_construction_rebinds_its_held_network(self):
        (self.d / "plan").write_text("0.2 0 drain annex.xml - a 30\n")
        rows, frames, trips = self.launch("cache A", "--save-state.times", "3", "--save-state.files", "cut.xml")
        self.assertEqual([r["status"] for r in rows], ["draining", "published"])
        (self.d / "cache A").rename(self.d / "offline")
        tail = self.launch("cache B", "--load-state", "cut.xml")
        self.assertEqual(tail, (rows[1:], frames[15:], trips))


class NativePaths(unittest.TestCase):
    def test_native_plan_does_not_rebind_same_named_networks(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            name = "a" * 64 + ".network"
            (d / "sub").mkdir()
            (d / "input.xml").write_text(road())
            (d / "other.xml").write_text(add_side_road(road()))
            (d / "traffic.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>' +
                                           car("one", "a b", 10, 3) + '</routes>')

            def run(*args):
                p = subprocess.run(args, cwd=d, timeout=30, capture_output=True, text=True)
                self.assertEqual(p.returncode, 0, p.stderr)

            run(sys.executable, ROOT / "tools/psim2scen.py", "input.xml", "traffic.xml", "scene", "--full-net")
            run(sys.executable, ROOT / "tools/psim2net.py", "input.xml", name)
            run(sys.executable, ROOT / "tools/psim2net.py", "other.xml", "sub/" + name)
            (d / "plan").write_text(f"1 0 publish sub/{name}\n5 1 publish {name}\n")
            command = [ROOT / "psim2/psim2", "scene", "--out", "./", "--end", "20", "--psim2.net-updates", "plan"]
            run(*command, "--save-state.times", "3", "--save-state.files", "cut.xml")
            trips = (d / "tripinfo.csv").read_bytes()
            run(*command, "--load-state", "cut.xml")
            self.assertEqual((d / "tripinfo.csv").read_bytes(), trips)


if __name__ == "__main__":
    unittest.main()
