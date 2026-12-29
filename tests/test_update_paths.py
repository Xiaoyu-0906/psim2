"""A schedule, candidate, lane map or receipt must never become an output of that same episode."""
from pathlib import Path
import json
import os
import subprocess
import sys
import tempfile
import unittest

from test_sumo_launcher import LAUNCHER, NETWORK, ROOT


class UpdatePaths(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        (self.d / "old.xml").write_text(NETWORK)
        (self.d / "cars.xml").write_text(
            '<routes><vehicle id="v" depart="0"><route edges="ab"/></vehicle></routes>')

    def command(self, *args):
        return subprocess.run(list(map(str, args)), cwd=self.d, env=self.env,
                              timeout=25, text=True, capture_output=True)

    def test_launcher_conflicts(self):
        plan = self.d / "schedule"
        for name, options in [
                ("receipt-is-network", ()),
                ("alias", ()),
                ("plan-output", ("--summary-output", plan)),
                ("network-output", ("--tripinfo-output", "next.xml")),
                ("checkpoint-output", ("--save-state.times", 0, "--save-state.files", "next.xml")),
                ("receipt-measurement", ("-a", "extras.xml"))]:
            with self.subTest(conflict=name):
                receipt = self.d / "schedule.jsonl"
                candidate = receipt if name == "receipt-is-network" else self.d / "next.xml"
                if receipt.exists():
                    receipt.unlink()
                candidate.write_text(NETWORK)
                if name == "alias":
                    os.link(candidate, receipt)
                plan.write_text(f"1 0 publish {candidate.name}\n")
                (self.d / "extras.xml").write_text(
                    '<additional><edgeData id="a" file="schedule.jsonl" period="10"/></additional>')
                for check in (True, False):
                    result = self.command(LAUNCHER, "-n", "old.xml", "-r", "cars.xml", "--end", 5,
                                          "--psim2.net-updates", plan, *options,
                                          *(["--psim2.check-json"] if check else []))
                    self.assertEqual(candidate.read_text(), NETWORK)
                    self.assertEqual(plan.read_text(), f"1 0 publish {candidate.name}\n")
                    self.assertNotEqual(result.returncode, 0, (name, check, result.stdout))
                    self.assertIn("conflict", (result.stdout + result.stderr).lower())
        self.assertFalse((self.d / "cache").exists())

    def test_repeated_candidate_is_fresh_on_next_launch(self):
        plan = self.d / "schedule"
        plan.write_text("0 0 dryRun next.xml\n0 0 publish next.xml\n1 1 publish next.xml\n")
        candidate = self.d / "next.xml"
        stamp = (self.d / "old.xml").stat().st_mtime_ns
        output = self.d / "frames.xml"
        frames = []
        for limit in ("4", "7"):
            candidate.write_text(NETWORK.replace('speed="10"', f'speed="{limit}"'))
            os.utime(candidate, ns=(stamp, stamp))
            result = self.command(LAUNCHER, "-n", "old.xml", "-r", "cars.xml", "--end", 8,
                                  "--psim2.net-updates", plan, "--fcd-output", output)
            self.assertEqual(result.returncode, 0, result.stderr)
            records = list(map(json.loads, (self.d / "schedule.jsonl").read_text().splitlines()))
            self.assertEqual([r["status"] for r in records], ["preview", "published", "published"])
            self.assertEqual([r["unchanged"] for r in records], [False, False, True])
            frames.append(output.read_bytes())
        self.assertNotEqual(frames[0], frames[1])
        self.assertEqual(len(list((self.d / "cache").glob("*.network"))), 2)

    def test_native_conflicts(self):
        run = self.command(sys.executable, ROOT / "tools/psim2scen.py", "old.xml", "cars.xml",
                           "base.psim2", "--full-net")
        self.assertEqual(run.returncode, 0, run.stderr)
        for target, extra in [("fcd.csv", ["--fcd"]), ("summary.csv", ["--summary-period", 1]),
                              ("tripinfo.csv", []), ("next.net", ["--save-state.times", 0,
                                                                   "--save-state.files", "next.net"])]:
            with self.subTest(target=target):
                candidate = self.d / target
                candidate.write_text("An existing candidate file\n")
                original = candidate.read_bytes()
                (self.d / "plan").write_text(f"2 0 publish {target}\n")
                p = self.command(ROOT / "psim2/psim2", "base.psim2", "--out", "./", "--end", 4,
                                 "--psim2.net-updates", "plan", *extra)
                self.assertEqual(candidate.read_bytes(), original)
                self.assertNotEqual(p.returncode, 0)
                self.assertIn("conflict", p.stderr.lower())
                self.assertFalse((self.d / "plan.jsonl").exists())

    def test_schedule_preflight_never_writes(self):
        plan = self.d / "schedule"
        receipt = self.d / "schedule.jsonl"
        receipt.write_text("previous episode")
        for line in ("nan 0 cancel", "1 -1 cancel", "1 0 wrong old.xml", "1 0 publish",
                     "2 0 drain old.xml - ab 2", "1 0 dryLimits ab_0", "1 0 publish missing.xml"):
            with self.subTest(line=line):
                plan.write_text("# changes\n" + line + "\n")
                result = self.command(LAUNCHER, "-n", "old.xml", "--psim2.net-updates", plan, "--psim2.check-json")
                self.assertNotEqual(result.returncode, 0)
                self.assertIn("schedule:2", result.stdout)
        plan.write_text('1 0 dryRun "old.xml"\n2 0 limits "ab_0" 4\n')
        result = self.command(LAUNCHER, "-n", "old.xml", "--psim2.net-updates", plan, "--psim2.check-json")
        self.assertEqual(result.returncode, 0, result.stdout)
        self.assertEqual(receipt.read_text(), "previous episode")
        self.assertFalse((self.d / "cache").exists())


if __name__ == "__main__":
    unittest.main()
