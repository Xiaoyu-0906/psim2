"""Moving, held and future journeys through a lost turn, including a mandatory stop."""
import csv
import json
import os
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from test_measurements import LAUNCHER, ROOT, SUMO
from test_net_updates import add_side_road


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
        for name in ("open", "closed", "removed", "isolated"):
            keep = set(e[0] for e in edges)
            if name in ("removed", "isolated"):
                keep.remove("middle")
            if name == "isolated":
                keep.difference_update(("north", "south"))
            self.d.joinpath("edges.xml").write_text(
                "<edges>" + "".join(f'<edge id="{r}" from="{a}" to="{b}" speed="10"/>'
                                    for r, a, b in edges if r in keep) + "</edges>")
            links = [("entry", "south"), ("south", "north"), ("north", "exit"), ("middle", "exit")]
            if name == "open":
                links.insert(0, ("entry", "middle"))
            self.d.joinpath("turns.xml").write_text(
                "<connections>" + "".join(f'<connection from="{a}" to="{b}"/>'
                                          for a, b in links if a in keep and b in keep) + "</connections>")
            self.command(Path(SUMO).with_name("netconvert"), "-n", "nodes.xml", "-e", "edges.xml", "-x", "turns.xml",
                         "--no-turnarounds", "--offset.disable-normalization", "-o", name + ".net.xml")
            self.command(sys.executable, ROOT / "tools/psim2net.py", name + ".net.xml", name + ".network")

    def command(self, *args):
        p = subprocess.run(list(map(str, args)), cwd=self.d, timeout=30, text=True, capture_output=True)
        self.assertEqual(p.returncode, 0, p.stderr[-800:])

    def simulate(self, plan, stop, threads, *options, sharing=False, via=False):
        route = '<route edges="entry middle exit"/>'
        extra = '<stop lane="middle_0" endPos="75" duration="4"/>' if stop else ""
        declaration, attrs = "", ""
        if sharing:
            declaration = route.replace("<route ", '<route id="named" ')
            attrs, route = ' route="named"', ""
        self.d.joinpath("traffic.xml").write_text(
            '<routes><vType id="car" speedDev="0" sigma="0"/>'
            f'{declaration}<vehicle type="car" depart="0" id="active"{attrs}>{route}{extra}</vehicle>'
            f'<vehicle type="car" depart="4" id="future"{attrs}>{route}{extra}</vehicle></routes>')
        self.command(sys.executable, ROOT / "tools/psim2scen.py", "open.net.xml", "traffic.xml",
                     "scene.psim2", "--full-net", "--step", ".2")
        if via:
            # In SUMO 1.28 parseFromViaTo handles trips and flows. A
            # vehicle with an explicit route ignores an XML via attribute.
            # Exercise the engine's actual required-via record directly.
            scene = self.d / "scene.psim2"
            records = scene.read_text().splitlines()
            for name in ("active", "future"):
                at = next(i for i, row in enumerate(records) if row.startswith(f"VEH {name} "))
                records.insert(at + 1, f"VOPT {name} via=middle")
            scene.write_text("\n".join(records) + "\n")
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

    def test_remove_middle_road_keeps_private_journeys(self):
        plan = ("0.2 0 publish removed.network\n0.2 0 dryBuild removed.network\n"
                "0.2 0 build removed.network\n4 1 build open.network\n")
        rows, frames, trips = self.simulate(plan, False, 1, "--save-state.times", 2, "--save-state.files", "cut.xml")
        self.assertEqual([r["status"] for r in rows], ["rejected", "preview", "published", "published"], rows)
        self.assertEqual(rows[1]["demandMigration"], rows[2]["demandMigration"])
        changed = rows[2]["demandMigration"]["vehicles"]
        self.assertEqual({r["id"] for r in changed}, {"active", "future"})
        for row in changed:
            self.assertEqual(row["removedAhead"], ["middle"])
            self.assertEqual(row["edges"], ["entry", "south", "north", "exit"])
            self.assertTrue(row["detoured"])
            seen = {f["lane"] for f in frames if f["id"] == row["id"]}
            self.assertTrue({"entry_0", "south_0", "north_0", "exit_0"} <= seen)
            self.assertNotIn("middle_0", seen)
        self.assertEqual(self.simulate(plan, False, 6, "--load-state", "cut.xml"),
                         (rows[3:], [r for r in frames if float(r["time"]) >= 2], trips))

    def test_removal_keeps_promises_or_rejects(self):
        for source, stops, kwargs in [("isolated", False, {}), ("removed", True, {}),
                                      ("removed", False, {"sharing": True}), ("removed", False, {"via": True})]:
            with self.subTest(source=source, stops=stops, kwargs=kwargs):
                rows, *out = self.simulate(f"0.2 0 build {source}.network\n", stops, 4, **kwargs)
                self.assertEqual((rows[0]["status"], rows[0]["revision"]), ("rejected", 0))
                if kwargs.get("via"):
                    self.assertIn("required via", rows[0]["reason"])
                if stops:
                    self.assertIn("required stop", rows[0]["reason"])
                if source == "isolated":
                    self.assertIn("no detour", rows[0]["reason"])
                self.assertEqual(tuple(out), self.simulate("", stops, 1, **kwargs)[1:])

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

    def test_parallel_projection_preserves_vehicle_order(self):
        # One shared route crosses a 4096-slot migration batch. A failure
        # must report the first requested lane in demand order, preserving
        # the live route for the following successful proposal.
        total = 4165
        names = [f"car{i:05d}" for i in range(total)]
        trips = ['<routes><vType id="car" speedDev="0" sigma="0"/>',
                 '<route id="same" edges="entry middle exit"/>']
        for i, name in enumerate(names):
            lane = ' arrivalLane="0"' if i in (33, 62, 340, 4123) else ""
            trips.append(f'<vehicle id="{name}" type="car" route="same" depart="{90 if i else 0}"{lane}/>')
        self.d.joinpath("bulk.xml").write_text("".join(trips) + "</routes>")
        self.command(sys.executable, ROOT / "tools/psim2scen.py", "open.net.xml", "bulk.xml",
                     "bulk.psim2", "--full-net", "--step", ".2")
        closed = ET.parse(self.d / "closed.net.xml")
        closed.find(".//lane[@id='exit_0']").set("allow", "bus")
        closed.write(self.d / "restricted.xml")
        self.command(sys.executable, ROOT / "tools/psim2net.py", "restricted.xml", "restricted.network")
        self.d.joinpath("changes").write_text(
            "0.2 0 build restricted.network\n0.2 0 dryBuild closed.network\n0.2 0 build closed.network\n"
            "0.6 1 build open.network\n")

        def run(threads, *flags):
            self.command(ROOT / "psim2/psim2", "bulk.psim2", "--out", "./", "--fcd", "--end", 2,
                         "--threads", threads, "--parallel-min-vehicles", 0, "--psim2.net-updates", "changes", *flags)
            return tuple(self.d.joinpath(file).read_bytes() for file in ("changes.jsonl", "fcd.csv", "collisions.csv"))

        serial = run(1, "--save-state.times", ".4", "--save-state.files", "bulk.cut")
        rows = [json.loads(line) for line in serial[0].splitlines()]
        self.assertEqual([r["status"] for r in rows], ["rejected", "preview", "published", "published"])
        self.assertEqual(rows[0]["reason"], "requested lane excludes " + names[33])
        self.assertEqual(rows[0]["revision"], 0)
        affected = rows[2]["demandMigration"]["vehicles"]
        self.assertEqual(rows[1]["demandMigration"], rows[2]["demandMigration"])
        self.assertEqual([x["id"] for x in affected], names)
        self.assertEqual(affected[0]["result"], "repaired")
        self.assertTrue(all(x["result"] == "deferred" for x in affected[1:]))
        self.assertEqual(rows[3]["demandMigration"]["vehicles"], [])
        self.assertTrue(run(6) == serial, "ordered receipts or trajectories changed")
        tail = run(4, "--load-state", "bulk.cut")
        self.assertEqual([json.loads(x) for x in tail[0].splitlines()], rows[3:])
        expected = [r for r in csv.DictReader(serial[1].decode().splitlines()) if float(r["time"]) >= .4]
        self.assertEqual(list(csv.DictReader(tail[1].decode().splitlines())), expected)

    def test_reference_equipment_and_via_draws(self):
        self.d.joinpath("paths.xml").write_text(
            '<routes><vType id="car" speedDev="0" sigma="0"/>'
            '<route id="long" edges="entry south north exit"/>' +
            ''.join(f'<vehicle id="v{i}" type="car" depart="{i * 6}" route="long"/>' for i in range(18)) +
            '</routes>')
        self.d.joinpath("choice.xml").write_text(
            '<additional><rerouter id="choice" edges="entry" probability="0.7"><interval begin="0" end="300">'
            '<viaProbReroute id="middle" probability="0.65"/><viaProbReroute id="south" probability="0.35"/>'
            '</interval></rerouter></additional>')
        env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))

        def run(app, seed, *flags):
            p = subprocess.run([app, "-n", "open.net.xml", "-r", "paths.xml", "--seed", str(seed),
                                "--no-step-log", "--fcd-output", "frames.xml", "--end", "180", *flags],
                               cwd=self.d, capture_output=True, text=True, timeout=45, env=env)
            self.assertEqual(p.returncode, 0, p.stderr[-760:])
            return [(float(frame.get("time")), v.get("id"), v.get("lane"), v.get("pos"), v.get("speed"))
                    for frame in ET.parse(self.d / "frames.xml").iter("timestep") for v in frame]

        # With both rerouting periods zero, an explicit route is kept
        # even by equipped vehicles. Leave the normal pre-period on for
        # the assignment comparison.
        disabled = ("--device.rerouting.probability", "0.5", "--device.rerouting.pre-period", "0")
        unchanged = run(SUMO, 42, *disabled)
        self.assertFalse(any(lane == "middle_0" for _, _, lane, *_ in unchanged))
        self.assertEqual(unchanged, run(LAUNCHER, 42, *disabled, "--psim2.sumo-order", "--psim2.reference-random"))
        for flags in [("--device.rerouting.probability", "0.5"),
                      ("-a", "choice.xml")]:
            for seed in (1, 42, 73):
                with self.subTest(flags=flags, seed=seed):
                    expected = run(SUMO, seed, *flags)
                    left = {v for _, v, lane, *_ in expected if lane == "middle_0"}
                    right = {v for _, v, lane, *_ in expected if lane == "south_0"}
                    self.assertTrue(left and right and len(left | right) == 18)
                    settings = [*flags, "--psim2.reference-random"]
                    for schedule in (["--psim2.sumo-order"], ["--psim2.ordered-parallel", "--threads", "6"]):
                        got = run(LAUNCHER, seed, *settings, *schedule,
                                  "--save-state.times", "37", "--save-state.files", "cut.xml.gz")
                        self.assertEqual(got, expected)
                    tail = run(LAUNCHER, seed, *settings, "--psim2.sumo-order", "--load-state", "cut.xml.gz")
                    self.assertEqual(tail, [row for row in expected if row[0] >= 37])

        # A route loader reads explicit vehicles ahead of their departure.
        # Repetitions of a flow receive devices only when they become due.
        self.d.joinpath("paths.xml").write_text(
            '<routes><vType id="car" speedDev="0" sigma="0"/>'
            '<route id="long" edges="entry south north exit"/>'
            '<flow id="stream" type="car" begin="0" period="12" number="9" route="long"/>' +
            ''.join(f'<vehicle id="v{i}" type="car" depart="{6 + 12*i}" route="long"/>' for i in range(9)) +
            '</routes>')
        for routes in (10, 200):
            flags = ("--device.rerouting.probability", "0.5", "--route-steps", str(routes))
            with self.subTest(route_steps=routes):
                expected = run(SUMO, 42, *flags)
                got = run(LAUNCHER, 42, *flags, "--psim2.ordered-parallel", "--threads", "6",
                          "--psim2.reference-random")
                self.assertEqual(got, expected)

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

        # An unrelated publication between retries must keep the hold
        # for both the stopped car and the future departure. Losing it
        # would allow a teleport or an early insertion on the broken path.
        extra = add_side_road((self.d / "closed.net.xml").read_text())
        (self.d / "extra.xml").write_text(extra)
        self.command(sys.executable, ROOT / "tools/psim2net.py", "extra.xml", "extra.network")
        staged = "0.2 0 publish closed.network\n0.6 1 publish extra.network\n30 2 publish open.network\n"
        changes, frames, finished = self.simulate(staged, True, 6)
        self.assertEqual([e["status"] for e in changes], ["published"] * 3, changes)
        self.assertEqual(changes[1]["demandMigration"]["vehicles"], [])
        self.assertEqual((frames, finished), (fcd, trips))


if __name__ == "__main__":
    unittest.main()
