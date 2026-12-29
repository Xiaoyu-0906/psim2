"""Moving, held and future journeys through a lost turn, including a mandatory stop."""
import csv
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from test_measurements import ROOT, SUMO


@unittest.skipUnless(SUMO, "requires netconvert")
class Detours(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.d = Path(temp.name)
        self.d.joinpath("nodes.xml").write_text(
            '<nodes><node id="w" x="0" y="0"/><node id="a" x="150" y="0"/>'
            '<node id="s" x="225" y="-75"/><node id="b" x="300" y="0"/>'
            '<node id="e" x="450" y="0"/></nodes>')
        edges = [("entry", "w", "a"), ("middle", "a", "b"), ("exit", "b", "e"),
                 ("south", "a", "s"), ("north", "s", "b")]
        self.d.joinpath("edges.xml").write_text(
            "<edges>" + "".join(f'<edge id="{r}" from="{a}" to="{b}" speed="10"/>' for r, a, b in edges) + "</edges>")
        for name, turn in [("open", '<connection from="entry" to="middle"/>'), ("closed", "")]:
            self.d.joinpath("turns.xml").write_text(
                f'<connections>{turn}<connection from="entry" to="south"/><connection from="south" to="north"/>'
                '<connection from="north" to="exit"/><connection from="middle" to="exit"/></connections>')
            self.command(Path(SUMO).with_name("netconvert"), "-n", "nodes.xml", "-e", "edges.xml", "-x", "turns.xml",
                         "--no-turnarounds", "--offset.disable-normalization", "-o", name + ".net.xml")
            self.command(sys.executable, ROOT / "tools/psim2net.py", name + ".net.xml", name + ".network")

    def command(self, *args):
        p = subprocess.run(list(map(str, args)), cwd=self.d, timeout=30, text=True, capture_output=True)
        self.assertEqual(p.returncode, 0, p.stderr[-800:])

    def simulate(self, plan, stop, threads, *options):
        route = '<route edges="entry middle exit"/>'
        extra = '<stop lane="middle_0" endPos="75" duration="4"/>' if stop else ""
        self.d.joinpath("traffic.xml").write_text(
            '<routes><vType id="car" speedDev="0" sigma="0"/>'
            f'<vehicle type="car" depart="0" id="active">{route}{extra}</vehicle>'
            f'<vehicle type="car" depart="4" id="future">{route}{extra}</vehicle></routes>')
        self.command(sys.executable, ROOT / "tools/psim2scen.py", "open.net.xml", "traffic.xml",
                     "scene.psim2", "--full-net", "--step", ".2")
        self.d.joinpath("plan").write_text(plan)
        self.command(ROOT / "psim2/psim2", "scene.psim2", "--out", "./", "--fcd", "--end", 130,
                     "--threads", threads, "--time-to-teleport", 2, "--parallel-min-vehicles", 0,
                     "--psim2.net-updates", "plan", *options)
        with self.d.joinpath("tripinfo.csv").open() as stream:
            trips = list(csv.DictReader(stream))
        self.assertEqual({t["id"] for t in trips}, {"active", "future"})
        self.assertEqual(len(trips), 2)
        self.assertTrue(all(int(t["teleports"]) == 0 for t in trips))
        records = self.d.joinpath("plan.jsonl").read_text().splitlines()
        with self.d.joinpath("fcd.csv").open() as stream:
            return [json.loads(r) for r in records], list(csv.DictReader(stream)), trips

    def test_new_path_and_rewind(self):
        plan = "0.2 0 dryRun closed.network\n0.2 0 publish closed.network\n"
        events, fcd, trips = self.simulate(plan, False, 1, "--save-state.times", 3, "--save-state.files", "cut.xml")
        self.assertEqual([e["status"] for e in events], ["preview", "published"], events)
        self.assertEqual(events[0]["demandMigration"], events[1]["demandMigration"])
        jobs = {v["id"]: v["result"] for v in events[1]["demandMigration"]["vehicles"]}
        self.assertEqual(jobs, {"active": "repaired", "future": "deferred"})
        for v in ("active", "future"):
            used = {r["lane"] for r in fcd if r["id"] == v}
            self.assertTrue({"entry_0", "south_0", "north_0", "exit_0"} <= used)
            self.assertNotIn("middle_0", used)
        restarted = self.simulate(plan, False, 4, "--load-state", "cut.xml")
        self.assertEqual(restarted, ([], [r for r in fcd if float(r["time"]) >= 3], trips))

    def test_no_shortcut_past_a_required_stop(self):
        plan = "0.2 0 publish closed.network\n30 1 publish open.network\n"
        control = self.simulate(plan, True, 1, "--save-state.times", 15, "--save-state.files", "cut.xml.gz")
        events, fcd, trips = control
        self.assertEqual([e["status"] for e in events], ["published", "published"], events)
        self.assertEqual(events[0]["demandMigration"]["vehicles"][0]["result"], "waiting")
        self.assertTrue(any(float(r["time"]) == 29 and float(r["speed"]) == 0 and r["lane"] == "entry_0"
                            for r in fcd))
        self.assertTrue(all(r["lane"] != "south_0" for r in fcd))
        self.assertGreaterEqual(float(next(t for t in trips if t["id"] == "future")["depart"]), 30)
        for v in ("active", "future"):
            self.assertTrue(any(r["id"] == v and r["lane"] == "middle_0" and float(r["speed"]) == 0 for r in fcd))
        after = self.simulate(plan, True, 4, "--load-state", "cut.xml.gz")
        self.assertEqual(after, (events[-1:], [r for r in fcd if float(r["time"]) >= 15], trips))


if __name__ == "__main__":
    unittest.main()
