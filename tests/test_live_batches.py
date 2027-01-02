"""Bulk rerouting during an occupied-road deletion. No installed SUMO needed."""
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import ROOT
from test_live_roads import roads

ENGINE = Path(os.environ.get("PSIM2_BIN", ROOT / "psim2/psim2")).resolve()


class LiveBatches(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        for variant in ("open", "turn", "gone", "cut"):
            (self.root / (variant + ".xml")).write_text(roads(variant))
            self.run_ok(sys.executable, ROOT / "tools/psim2net.py", variant + ".xml", variant + ".network")

    def run_ok(self, *args):
        p = subprocess.run(list(map(str, args)), capture_output=True, text=True, cwd=self.root, timeout=65)
        self.assertEqual(p.returncode, 0, p.stderr[-1200:])

    def load(self, total):
        rows = ['<routes><vType id="car" speedDev="0" sigma="0"/>',
                '<vType id="other" speedDev="0" sigma="0" maxSpeed="8"/>']
        for i in range(total):
            vehicle_type = "other" if i % 3 == 2 else "car"
            rows.append(f'<trip id="car{i:05d}" type="{vehicle_type}" depart="0" from="A" to="D"/>')
        (self.root / "trips.xml").write_text(''.join(rows) + '</routes>')
        self.run_ok(sys.executable, ROOT / "tools/psim2scen.py", "open.xml", "trips.xml", "scene.psim2",
                    "--step", "0.2", "--full-net")

    def simulate(self, threads, horizon, commands, *flags, force=True):
        (self.root / "plan").write_text(commands)
        self.run_ok(ENGINE, "scene.psim2", "--out", "./", "--end", horizon, "--threads", threads,
                    *(("--parallel-min-vehicles", 0) if force else ()), "--fcd", "--time-to-teleport", 5,
                    "--psim2.net-updates", "plan", *flags)
        return tuple((self.root / path).read_bytes() for path in
                     ("plan.jsonl", "fcd.csv", "tripinfo.csv", "collisions.csv"))

    def test_group_only_equal_departures(self):
        total = 1064
        self.load(total)

        def run(workers, weight):
            body = self.simulate(workers, 1, "", "--weights.random-factor", weight,
                                 "--save-state.times", "0.2", "--save-state.files", "depart.xml", force=False)
            if workers > 1:
                self.assertRegex((self.root / "summary.txt").read_text(), r"pool\.route calls=[1-9]")
            summary = dict(line.split() for line in (self.root / "summary.txt").read_text().splitlines()
                           if len(line.split()) == 2)
            self.assertEqual(int(summary["sharedDepartureSearches"]), total - 2 if weight == 1 else 0)
            self.assertEqual(int(summary["inserted"]) + int(summary["waiting"]), total)
            state = ET.parse(self.root / "depart.xml")
            routes = {r.get("id"): r.get("edges").split() for r in state.iter("route")}
            decisions = [(v.get("id"), routes[v.get("route")]) for v in state.iter("vehicle")]
            self.assertEqual(len(decisions), total)
            for _, path in decisions:
                self.assertIn(path, (["A", "B", "D"], ["A", "C", "D"]))
            return body, decisions

        for factor in (1, 4):
            one = run(1, factor)
            self.assertEqual(one, run(6, factor))
            self.assertEqual(len({p[1] for _, p in one[1]}), 1 if factor == 1 else 2)

    def test_permission_index_after_parallel_route_changes(self):
        # The index first sees unresolved endpoint pairs. The departure
        # workers then replace hundreds of those routes before the next
        # closure, and the same-boundary commands must be combined.
        self.load(384)
        plan = ("0 0 live open.network\n0 1 access B_0 bus\n"
                "0.2 2 access C_0 bus\n0.6 3 access B_0 all\n"
                "2 4 access B_0 bus\n2 5 access C_0 all\n"
                "6 6 access B_0 all\n7 7 access C_0 bus\n")

        def run(workers, policy, *args):
            return self.simulate(workers, 14, plan, "--psim2.access-check", policy,
                                 "--device.rerouting.period", 3, "--seed", 17, *args)

        expected = run(1, "full")
        changes = list(map(json.loads, expected[0].splitlines()))
        self.assertEqual([r["status"] for r in changes], ["published"] * 8)
        self.assertEqual([r["revision"] for r in changes], list(range(1, 9)))
        self.assertGreater(len(list(csv.DictReader(expected[1].decode().splitlines()))), 5)
        self.assertEqual(run(6, "verify", "--save-state.times", 1, "--save-state.files", "indexed.xml"), expected)
        resumed = run(4, "verify", "--load-state", "indexed.xml")
        self.assertTrue(expected[0].endswith(resumed[0]))
        self.assertTrue(expected[1].endswith(resumed[1].split(b"\n", 1)[1]))
        self.assertEqual(expected[2:], resumed[2:])

    def test_future_flow_can_lose_its_only_edge_before_a_seed_change(self):
        (self.root / "future.xml").write_text(
            '<routes><route id="r" edges="B"/><flow id="f" route="r" begin="90" end="100" number="1"/></routes>')
        self.run_ok(sys.executable, ROOT / "tools/psim2scen.py", "open.xml", "future.xml",
                    "scene.psim2", "--full-net")
        plan = "0 0 live gone.network\n5 1 live open.network\n"
        receipt = self.simulate(1, 2, plan, "--seed", 17, "--save-state.times", "1",
                                "--save-state.files", "empty.xml")[0]
        initial, skipped = map(json.loads, receipt.splitlines())
        self.assertEqual(initial["demandMigration"]["waiting"], 1)
        self.assertEqual(skipped["status"], "skipped")
        for seed in (17, 23):
            with self.subTest(seed=seed):
                opened, frames, trips, _ = self.simulate(6, 120, plan, "--seed", seed,
                                                         "--load-state", "empty.xml")
                self.assertEqual(json.loads(opened)["status"], "published")
                self.assertEqual({r["lane"] for r in csv.DictReader(frames.decode().splitlines())}, {"B_0"})
                self.assertEqual(len(trips.splitlines()), 2)
        # Removing the held departure on load cannot leave a ghost job.
        opened, frames, trips, _ = self.simulate(1, 120, plan, "--seed", 17, "--load-state", "empty.xml",
                                                 "--load-state.remove-vehicles", "f.0")
        self.assertEqual(len(frames.splitlines()), 1)
        self.assertEqual(len(trips.splitlines()), 1)
        self.assertEqual(json.loads(opened)["demandMigration"]["waiting"], 0)

    def test_timed_edits_check_the_final_permissions_atomically(self):
        (self.root / "walks.xml").write_text(
            '<routes><vType id="p" vClass="pedestrian" speedDev="0"/>'
            '<person id="p" type="p" depart="0" departPos="130">'
            '<walk edges="A B D" arrivalPos="5" speed="1.4"/></person></routes>')
        self.run_ok(sys.executable, ROOT / "tools/psim2scen.py", "open.xml", "walks.xml", "scene.psim2",
                    "--step", "0.5", "--full-net")
        for restore in (False, True):
            edits = "2 LANE_SPEED A_0 4\n2 LANE_PERMISSIONS A_0 bus\n"
            if restore:
                edits += "2 LANE_PERMISSIONS A_0 all\n"
            (self.root / "edits").write_text(edits)
            rev = 2 if restore else 1
            (self.root / "plan").write_text(f"0 0 live open.network\n5 {rev} access B_0 bus\n")
            result = subprocess.run([ENGINE, "scene.psim2", "--threads", "6", "--out", "./", "--end", "180",
                                     "--edits", "edits", "--psim2.net-updates", "plan", "--fcd"],
                                    cwd=self.root, text=True, capture_output=True, timeout=65)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual("Rejected edit batch at 2000 ms" in result.stderr, not restore)
            a, b = map(json.loads, (self.root / "plan.jsonl").read_text().splitlines())
            self.assertEqual((a["status"], b["status"], b["revision"]), ("published", "published", rev + 1))
            self.assertIn(",C,", (self.root / "personfcd.csv").read_text())

    def test_bulk_walking_repair_preserves_duplicate_legs_and_restore(self):
        rows = ['<routes><vType id="person" vClass="pedestrian" speedDev="0"/>']
        for i in range(640):
            rows.append(f'<person id="walker{i}" type="person" depart="{6 + i * .5}" departPos="130">'
                        f'<walk edges="A B D" speed="1.4" arrivalPos="{1 + (i % 320) * .25}"/></person>')
        (self.root / "walks.xml").write_text("".join(rows) + "</routes>")
        self.run_ok(sys.executable, ROOT / "tools/psim2scen.py", "open.xml", "walks.xml", "scene.psim2",
                    "--step", "0.5", "--full-net")
        plan = ("0.5 0 live cut.network\n2 1 dryLive gone.network\n2 1 live gone.network\n")

        def run(threads, *flags):
            log = self.simulate(threads, 42, plan, "--pedestrian.striping.dawdling", "0", *flags, force=False)[0]
            if threads > 1:
                self.assertRegex((self.root / "summary.txt").read_text(), r"pool\.route calls=[1-9]")
            return list(map(json.loads, log.splitlines())), (self.root / "personfcd.csv").read_bytes()

        events, positions = run(1)
        self.assertEqual([e["status"] for e in events], ["published", "preview", "published"])
        cut, preview, opened = (e["demandMigration"]["walks"] for e in events)
        self.assertEqual(cut, dict(searches=0, detours=0, waiting=640, resumed=0, separated=640))
        self.assertEqual(opened, dict(searches=320, detours=0, waiting=0, resumed=640, shared=320))
        self.assertEqual(preview, opened)
        self.assertIn(b",C,", positions)
        self.assertNotIn(b",B,", positions)
        self.assertEqual(run(6, "--save-state.times", 1, "--save-state.files", "waiting.xml"), (events, positions))
        self.assertEqual(run(4, "--load-state", "waiting.xml"), (events[1:], positions))

    def test_replacement_entrances_and_individual_gaps(self):
        # Two distinct bridges to one destination. Every lost source
        # has slot -1, but a car must reenter at its own upstream node.
        def graph(names, y_offset):
            root = ET.Element("net", version="1.20")
            for name, start, end, y in ((names[0], "left", "merge", y_offset),
                                        (names[1], "right", "merge", y_offset + 20),
                                        ("goal", "merge", "end", 10)):
                edge = ET.SubElement(root, "edge", id=name, attrib={"from": start, "to": end})
                x = 100 if name == "goal" else 0
                ET.SubElement(edge, "lane", id=name + "_0", index="0", length="100", speed="10",
                              shape=f"{x},{y} {x+100},{y}")
            for node, incoming in (("left", ""), ("right", ""), ("end", "goal_0")):
                ET.SubElement(root, "junction", id=node, type="dead_end", incLanes=incoming, intLanes="")
            junction = ET.SubElement(root, "junction", id="merge", type="priority",
                                     incLanes=" ".join(k + "_0" for k in names), intLanes="")
            for i, name in enumerate(names):
                ET.SubElement(junction, "request", index=str(i), response="00" if not i else "01",
                              foes="10" if not i else "01", cont="0")
                ET.SubElement(root, "connection", attrib={"from": name, "to": "goal"}, fromLane="0", toLane="0",
                              dir="s", state="M" if not i else "m")
            return ET.tostring(root, encoding="unicode")

        (self.root / "open.xml").write_text(graph(("oldL", "oldR"), 0))
        (self.root / "new.xml").write_text(graph(("newL", "newR"), 2))
        self.run_ok(sys.executable, ROOT / "tools/psim2net.py", "new.xml", "new.network")
        for order in ("ordered", "mixed", "reversed"):
            demand = ['<routes><vType id="car" sigma="0" speedDev="0"/>',
                      '<vType id="other" sigma="0" speedDev="0" minGap="3"/>']
            positions = list(range(9, 91, 9))
            if order == "reversed":
                positions.reverse()
            origins = {}
            for side in "LR":
                for i, pos in enumerate(positions):
                    name = f"{side}{i}"
                    kind = "other" if order == "mixed" and i % 2 else "car"
                    origins[name] = (f"new{side}_0", pos)
                    demand.append(f'<vehicle type="{kind}" id="{name}" depart="0" departSpeed="0" departPos="{pos}">'
                                  f'<route edges="old{side} goal"/></vehicle>')
            (self.root / "trips.xml").write_text(''.join(demand) + '</routes>')
            self.run_ok(sys.executable, ROOT / "tools/psim2scen.py", "open.xml", "trips.xml", "scene.psim2",
                        "--step", "0.2", "--full-net")
            for factor in (1, 2):
                plan = "0.2 0 live new.network\n"
                result = self.simulate(1, 2, plan, "--weights.random-factor", factor)
                migration = json.loads(result[0])["demandMigration"]
                self.assertEqual(migration["displaced"], len(origins))
                self.assertEqual(migration["searches"], len(origins) if factor > 1 else 4 if order == "mixed" else 2)
                samples = {f["id"]: (f["lane"], float(f["pos"])) for f in csv.DictReader(result[1].decode().splitlines())
                           if float(f["time"]) == .2}
                self.assertEqual(samples, origins)
                self.assertEqual(list(csv.DictReader(result[3].decode().splitlines())), [])
                self.assertEqual(self.simulate(6, 2, plan, "--weights.random-factor", factor), result)

    def test_grouped_checkpoint_with_a_live_payload(self):
        self.load(12)
        plan = "0.2 0 live cut.network\n6 1 live gone.network\n"
        flags = ("--grouped-parallel", "--reference-random")
        result = self.simulate(6, 130, plan, *flags, "--save-state.times", "3", "--save-state.files", "group.xml")
        self.assertIn("revision=15 ", (self.root / "group.xml").read_text())
        resumed = self.simulate(1, 130, plan, *flags, "--load-state", "group.xml")
        self.assertEqual(resumed[0], result[0].split(b"\n", 1)[1])
        self.assertTrue(result[1].endswith(resumed[1].split(b"\n", 1)[1]))
        self.assertEqual(resumed[2:], result[2:])
        self.assertEqual(len(list(csv.DictReader(result[2].decode().splitlines()))), 12)

    def test_waiting_batch_wakes_once_and_keeps_order(self):
        total = 96
        self.load(total)
        plan = ("0.2 0 dryLive cut.network\n0.2 0 live cut.network\n"
                "5 1 dryLive gone.network\n5 1 live gone.network\n")
        result = self.simulate(1, 350, plan, "--save-state.times", 3, "--save-state.files", "cut.xml.gz")
        events = list(map(json.loads, result[0].splitlines()))
        self.assertEqual([r["status"] for r in events], ["preview", "published", "preview", "published"])
        for at in (0, 2):
            a, b = (events[k]["demandMigration"] for k in (at, at + 1))
            self.assertEqual(a, b)
            self.assertEqual([v["slot"] for v in a["vehicles"]], list(range(total)))
            self.assertEqual(a["waiting"], total if at == 0 else 0)
            self.assertEqual(a["searches"], 2)
        trips = list(csv.DictReader(result[2].decode().splitlines()))
        self.assertCountEqual([row["id"] for row in trips], [f"car{i:05d}" for i in range(total)])
        self.assertFalse(any(int(row["teleports"]) for row in trips))
        self.assertFalse(list(csv.DictReader(result[3].decode().splitlines())))
        frames = list(csv.DictReader(result[1].decode().splitlines()))
        self.assertFalse(any(f["lane"] == "B_0" for f in frames))
        self.assertEqual({f["id"] for f in frames if f["lane"] == "C_0"}, {r["id"] for r in trips})
        self.assertTrue(result == self.simulate(6, 350, plan), "thread count changed arrival order or samples")
        resumed = self.simulate(4, 350, plan, "--load-state", "cut.xml.gz")
        self.assertEqual(list(map(json.loads, resumed[0].splitlines())), events[2:])
        self.assertEqual(resumed[2:], result[2:])
        self.assertTrue(list(csv.DictReader(resumed[1].decode().splitlines())) ==
                        [f for f in frames if float(f["time"]) >= 3])


if __name__ == "__main__":
    unittest.main()
