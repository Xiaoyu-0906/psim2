"""Use independent workers while preserving the order-sensitive vehicle sweep."""
from pathlib import Path
import json
import os
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import ROOT, LAUNCH, add_side_road
from test_long_lane_recovery import long_tail_scene
from test_stage_fallback import corridors


def short_approaches(count, urgent):
    """The rear car's route ends before it reaches the front car's road."""
    roads = ["STEP 1", "TYPE car passenger length=4 maxSpeed=20 sigma=0", "NETVERSION 1 20", "NOINTERNAL 1"]
    nodes = ["JUNC n0 dead_end - -"]
    turns = []
    masks = "8589934591 8589934591 8589934591"
    x = 0
    for i in range(count):
        length = 200 if i in (0, count - 1) else 35 if i == count - 2 else 4
        roads.append(f"EDGE r{i} normal n{i} n{i + 1} -1 -")
        # The first and penultimate roads have a single permitted exit.
        exits = 0 if i == count - 1 else 1 if i in (0, count - 2) else 2
        for j in range(2):
            y = 3.2 * j
            roads.append(f"LANE r{i}_{j} r{i} {j} 20 {length} 3.2 {masks} {x},{y};{x + length},{y}")
            if j < exits:
                turns.append(f"CONN r{i}_{j} r{i + 1}_{j} - s M - -1 - 1 0")
        kind = "priority" if exits else "dead_end"
        nodes.append(f"JUNC n{i + 1} {kind} r{i}_0,r{i}_1 -")
        bits = "0" * exits
        nodes.extend(f"REQ n{i + 1} {j} {bits} {bits} 0" for j in range(exits))
        x += length
    back, front = ("13 170", "0 4.5") if urgent else ("5 171", "5 5")
    cars = ["ROUTE a r0 r1", f"ROUTE b r{count - 2} r{count - 1}", f"ROUTE c r{count - 1}",
            f"VEH behind car a 0 1 {back} max - current current",
            f"VEH ahead car b 0 1 {front} max - current current",
            "VEH other car c 0 0 5 100 max - current current"]
    return "\n".join(roads + nodes + turns + cars) + "\n"


def two_approaches(priority_first, exit_lane):
    """Both cars need the same exit. The first car can still change its merge request."""
    lines = ["STEP 0.5", "TYPE car passenger length=4 sigma=0 maxSpeed=14", "NETVERSION 1 20"]
    masks = "8589934591 8589934591 8589934591"

    def edge(name, start, end, x, y, length, count=2):
        kind = "internal" if name.startswith(":") else "normal"
        lines.append(f"EDGE {name} {kind} {start} {end} -1 -")
        for i in range(count):
            row = y + 3.2 * i
            lines.append(f"LANE {name}_{i} {name} {i} 14 {length} 3.2 {masks} {x},{row};{x+length},{row}")

    # Newly active lanes enter the front in reverse index order.
    feeders = [("yield", "b", "m", 0, 20, 160), ("feed", "p", "n", 0, 0, 160)]
    for feeder in feeders if priority_first else reversed(feeders):
        edge(*feeder)
    edge("approach", "n", "m", 160, 0, 3)
    edge(":m_0", "m", "m", 163, 20, 5)
    edge(":m_2", "m", "m", 163, 0, 5)
    edge("both", "m", "z", 168, 0, 12)
    edge("exit", "z", "q", 180, 0, 200, 1)
    lines.extend(["JUNC p dead_end - -", "JUNC b dead_end - -",
                  "JUNC n priority feed_0,feed_1 -", "REQ n 0 00 00 0", "REQ n 1 00 00 0",
                  "JUNC m priority yield_0,yield_1,approach_0,approach_1 :m_0_0,:m_0_1,:m_2_0,:m_2_1",
                  "REQ m 0 0100 0100 0", "REQ m 1 1000 1000 0", "REQ m 2 0000 0001 0", "REQ m 3 0000 0010 0",
                  "JUNC z priority both_0,both_1 -", "REQ z 0 0 0 0", "JUNC q dead_end exit_0 -"])
    for i in range(2):
        lines.extend([f"CONN feed_{i} approach_{i} - s M - -1 - 1 0",
                      f"CONN yield_{i} both_{i} :m_0_{i} s m - -1 - 1 0",
                      f"CONN approach_{i} both_{i} :m_2_{i} s M - -1 - 1 0",
                      f"CONN :m_0_{i} both_{i} - s M - -1 - 1 0",
                      f"CONN :m_2_{i} both_{i} - s M - -1 - 1 0"])
    lines.extend([f"CONN both_{exit_lane} exit_0 - s M - -1 - 1 0",
                  "ROUTE main feed approach both exit", "ROUTE minor yield both exit",
                  f"VEH through car main 0 {1-exit_lane} 10 150 max - current current",
                  f"VEH merge car minor 0 {1-exit_lane} 10 142 max - current current"])
    return "\n".join(lines) + "\n"


class OrderedWorkers(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        self.binary = Path(os.environ.get("PSIM2_BIN", ROOT / "psim2/psim2")).resolve()
        self.grid = ROOT / "examples/grid3x3/scene.psim2"

    def run_process(self, *cli, error=False):
        result = subprocess.run(list(map(str, cli)), cwd=self.d, env=self.env, text=True,
                                capture_output=True, timeout=55)
        if error:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("conflicting lane change schedules", result.stderr + result.stdout)
        else:
            self.assertEqual(result.returncode, 0, result.stderr[-800:])

    def test_grouped_reads_distant_followers_in_sweep_order(self):
        def run(mode, n, report=True):
            options = ["--lanechange-output", "changes.xml"] if report else []
            self.run_process(self.binary, "short", "--sumo-mode", mode, "--threads", n,
                             "--parallel-min-vehicles", 0, "--end", 6, "--no-warnings",
                             "--fcd-output", "positions.xml", *options)
            changes = (self.d / "changes.xml").read_bytes() if report else None
            return (self.d / "positions.xml").read_bytes(), changes

        for count, urgent in [(5, False), (6, False), (6, True), (12, False), (18, False)]:
            with self.subTest(count=count, urgent=urgent):
                (self.d / "short").write_text(short_approaches(count, urgent))
                reference = run("--sumo-order", 1)
                first = ET.fromstring(reference[1]).find("change")
                self.assertEqual((first.get("id"), first.get("time"), first.get("followerGap")),
                                 ("ahead", "1.00", "None"))
                for n in (1, 6):
                    self.assertEqual(run("--grouped-parallel", n), reference)
                if urgent:
                    # Enabling the report must never determine the decision.
                    self.assertEqual(run("--grouped-parallel", 4, False)[0], reference[0])

    def test_grouped_merges_see_prior_registration_moves(self):
        def run(mode, workers, *extra):
            self.run_process(self.binary, "merge", "--sumo-mode", mode, "--threads", workers,
                             "--parallel-min-vehicles", 0, "--end", 4, "--no-warnings",
                             "--fcd-output", "positions.xml", "--lanechange-output", "changes.xml", *extra)
            return (self.d / "positions.xml").read_bytes(), (self.d / "changes.xml").read_bytes()

        for priority_first in (True, False):
            for lane in (0, 1):
                with self.subTest(priority_first=priority_first, lane=lane):
                    (self.d / "merge").write_text(two_approaches(priority_first, lane))
                    ref = run("--sumo-order", 1)
                    times = {c.get("id"): c.get("time") for c in ET.fromstring(ref[1]).iter("change")}
                    self.assertEqual(times, {"through": "0.50", "merge": "2.50" if priority_first else "0.50"})
                    for workers in (1, 6):
                        self.assertEqual(run("--grouped-parallel", workers), ref)
                    self.assertEqual(run("--grouped-parallel", 4, "--reference-random"),
                                     run("--ordered-parallel", 4, "--reference-random"))

    def test_grouped_merge_after_network_edit_and_rewind(self):
        scene = two_approaches(True, 0)
        (self.d / "merge").write_text(scene)
        base = scene[scene.index("NETVERSION"):scene.index("ROUTE main")]
        # Insert an unused road and two junctions ahead of the merge.
        # The IDs of the participants stay fixed while their indices change.
        extra = base.replace("EDGE ", "EDGE side normal x y -1 -\n"
                            "LANE side_0 side 0 14 100 3.2 8589934591 8589934591 8589934591 0,80;100,80\nEDGE ", 1)
        extra = extra.replace("JUNC ", "JUNC x dead_end - -\nJUNC y dead_end side_0 -\nJUNC ", 1)
        (self.d / "extra.net").write_text(extra)
        (self.d / "batch").write_text("0.5 0 build extra.net\n")

        def run(mode, n, *options):
            self.run_process(self.binary, "merge", "--sumo-mode", "--reference-random", mode, "--threads", n,
                             "--parallel-min-vehicles", 0, "--end", 4, "--fcd-output", "positions.xml",
                             "--no-warnings", *options)
            return {t.get("time"): ET.tostring(t) for t in ET.parse(self.d / "positions.xml").iter("timestep")}

        reference = run("--sumo-order", 1)
        plan = ("--psim2.net-updates", "batch")
        self.assertEqual(run("--grouped-parallel", 6, *plan, "--save-state.times", "0.5",
                             "--save-state.files", "cut.xml"), reference)
        self.assertEqual(json.loads((self.d / "batch.jsonl").read_text())["status"], "published")
        self.assertEqual(run("--grouped-parallel", 4, *plan, "--load-state", "cut.xml"),
                         {k: v for k, v in reference.items() if float(k) >= .5})
        self.assertEqual(json.loads((self.d / "batch.jsonl").read_text())["status"], "published")

    def test_same_bytes_and_real_workers(self):
        def run(option, threads, expected):
            self.run_process(self.binary, self.grid, "--threads", threads, option, "--end", 150,
                             "--parallel-min-vehicles", 0, "--fcd", "--fcd-events", "--summary-period", 2,
                             "--out", "./")
            self.assertIn(f"threads {expected}\n", (self.d / "summary.txt").read_text())
            result = {p.name: p.read_bytes() for p in self.d.iterdir() if p.suffix in (".csv", ".jsonl")}
            self.assertGreater(len(result["fcd.csv"]), 1500)
            return result
        reference = run("--sumo-order", 4, 1)
        for n in (1, 2, 4, 6):
            self.assertEqual(run("--ordered-parallel", n, n), reference)

    def test_reindex_and_load(self):
        example = ROOT / "examples/signal"
        net = (example / "road.net.xml").read_text()
        (self.d / "net.xml").write_text(net)
        (self.d / "extra.xml").write_text(add_side_road(net))
        (self.d / "plan").write_text("3 0 publish extra.xml\n21 1 publish net.xml\n")
        def launch(option, *args):
            self.run_process(LAUNCH, "-n", "net.xml", "-r", example / "demand.rou.xml", "--end", 80,
                             "--psim2.net-updates", "plan", "--threads", 4, "--fcd-output", "out.xml",
                             "--tripinfo-output", "trips.xml", "--no-step-log", option, *args)
            frames = [(float(t.get("time")), ET.tostring(t)) for t in ET.parse(self.d / "out.xml").findall("timestep")]
            return frames, (self.d / "trips.xml").read_bytes()
        frames, trips = launch("--psim2.sumo-order", "--save-state.times", 10, "--save-state.files", "state.xml")
        self.assertEqual(launch("--psim2.ordered-parallel"), (frames, trips))
        tail, again = launch("--psim2.ordered-parallel", "--load-state", "state.xml")
        self.assertEqual(tail, [r for r in frames if r[0] >= 10])
        self.assertEqual(again, trips)

    def test_movement_ranges_with_shared_random_streams(self):
        # More lanes than driving generators. One blocked road generates
        # a teleport inside the ordered sweep. Its neighbours can move
        # concurrently while the withdrawal remains in its original slot.
        self.d.joinpath("many").write_text(long_tail_scene(independent=150).replace("sigma=0", "sigma=0.6"))
        self.d.joinpath("edits").write_text("1 LANE_SPEED b60_0 0.01\n1 LANE_SPEED b60_1 0.01\n")

        def run(mode, threads, *extra):
            self.run_process(self.binary, "many", "--threads", threads, mode, "--end", 23, "--time-to-teleport", 2,
                             "--parallel-min-vehicles", 0, "--edits", "edits", "--reference-random",
                             "--sumo-seed", 42, "--seed", 42, "--fcd", "--fcd-events", "--out", "./", *extra)
            if threads > 1:
                self.assertRegex((self.d / "summary.txt").read_text(), r"pool\.exec calls=[1-9]")
            return {x.name: x.read_bytes() for x in self.d.iterdir() if x.suffix in (".csv", ".jsonl")}

        ref = run("--sumo-order", 1, "--save-state.times", 8, "--save-state.files", "eight.xml")
        self.assertTrue(ref["fcd-events.jsonl"])
        for n in (4, 6, 8):
            self.assertEqual(run("--ordered-parallel", n), ref)
        suffix = run("--ordered-parallel", 6, "--load-state", "eight.xml")
        self.assertTrue(ref["fcd.csv"].endswith(suffix["fcd.csv"].split(b"\n", 1)[1]))

    def test_ordered_movement_with_periodic_routing(self):
        # A routing device by itself has no route mutation in the move
        # phase. A timed teleport still has to withdraw its approaches
        # in SUMO order in the middle of these independent groups.
        self.d.joinpath("routed").write_text(long_tail_scene(independent=170).replace("sigma=0", "sigma=0.5"))
        self.d.joinpath("limits").write_text("1 LANE_SPEED b60_0 0.01\n1 LANE_SPEED b60_1 0.01\n")

        def run(mode, workers):
            self.run_process(self.binary, "routed", "--threads", workers, mode, "--end", 60,
                             "--parallel-min-vehicles", 0, "--device.rerouting.probability", 1,
                             "--device.rerouting.period", 8, "--edits", "limits", "--time-to-teleport", 2,
                             "--reference-random", "--sumo-seed", 42, "--seed", 42, "--fcd", "--fcd-events",
                             "--out", "./")
            if workers > 1:
                self.assertRegex((self.d / "summary.txt").read_text(), r"pool\.exec calls=[1-9]")
            return {x.name: x.read_bytes() for x in self.d.iterdir() if x.suffix in (".csv", ".jsonl")}

        reference = run("--sumo-order", 1)
        self.assertTrue(reference["fcd-events.jsonl"])
        for workers in (4, 6):
            self.assertEqual(run("--ordered-parallel", workers), reference)

    def test_walkers_do_not_serialize_distant_lanes(self):
        # Shared carriageways on three of the independent roads, with
        # both approaching cars and pedestrians present during the run.
        scene = long_tail_scene(independent=192).replace("sigma=0", "sigma=0.35")
        scene = scene.replace("NETVERSION", "TYPE foot pedestrian maxSpeed=1.5 length=0.3 width=0.6\nNETVERSION")
        scene += "".join(f"PERSON ped{i} foot 0 55 1\nPWALK ped{i} b{i} 1.3 - 420 - 0 -\n"
                         for i in (0, 64, 128))
        (self.d / "walking").write_text(scene)

        def run(workers):
            self.run_process(self.binary, "walking", "--threads", workers,
                             "--sumo-order" if workers == 1 else "--ordered-parallel",
                             "--reference-random", "--seed", 42, "--sumo-seed", 42,
                             "--parallel-min-vehicles", 0, "--end", 42, "--out", "./", "--fcd")
            if workers > 1:
                # A pedestrian on an ordinary road has finished moving
                # before the cars. It must not fragment the sweep.
                self.assertIn("pool.exec calls=41 ", (self.d / "summary.txt").read_text())
            data = {f.name: f.read_bytes() for f in self.d.glob("*.csv")}
            self.assertIn(b"ped64", data["personfcd.csv"])
            return data

        expected = run(1)
        for n in (4, 6):
            self.assertEqual(run(n), expected)

    def test_grouped_independent_roads_and_worker_threshold(self):
        scene = self.d / "corridors"
        scene.write_text(corridors(64))
        def run(workers, threshold, mode="--grouped-parallel"):
            self.run_process(self.binary, scene, "--threads", workers, mode, "--parallel-min-vehicles", threshold,
                             "--end", 24, "--fcd", "--fcd-events", "--out", "./")
            report = (self.d / "summary.txt").read_text().splitlines()
            calls = next(line for line in report if line.startswith("pool.lc ")).split()[1]
            return int(calls.split("=")[1]), {p.name: p.read_bytes() for p in self.d.glob("*.csv")}
        _, expected = run(1, 0, "--sumo-order")
        for n, threshold in ((1, 0), (6, 0), (4, 5000), (8, 0)):
            calls, rows = run(n, threshold)
            self.assertEqual(expected, rows)
            self.assertEqual(calls > 0, n > 1 and not threshold)

    def test_grouped_checkpoint_preserves_edits_and_rejects_schedule_change(self):
        self.d.joinpath("batch").write_text("2 0 reshape 4 A1B1_0 7.2,198.4;100,201;192.8,198.4\n"
                                             "20 1 reshape 4 A1B1_0 -\n25 2 offsets 3 A0A1_0 0 1\n"
                                             "29 3 offsets 3 A0A1_0 0 0\n")
        common = (self.binary, self.grid, "--psim2.net-updates", "batch", "--reference-random",
                  "--end", 120, "--out", "./", "--fcd", "--fcd-edit-events", "--parallel-min-vehicles", 0)
        def run(mode, workers, *extra):
            self.run_process(*common, mode, "--threads", workers, *extra)
            return self.d.joinpath("fcd.csv").read_bytes(), self.d.joinpath("batch.jsonl").read_bytes()
        full, receipts = run("--grouped-parallel", 6, "--save-state.times", 12, "--save-state.files", "group.xml")
        self.assertIn("revision=15 ", self.d.joinpath("group.xml").read_text())
        self.assertEqual(run("--grouped-parallel", 1), (full, receipts))
        tail, after = run("--grouped-parallel", 4, "--load-state", "group.xml")
        self.assertTrue(full.endswith(tail.split(b"\n", 1)[1]))
        self.assertEqual(after, b"".join(receipts.splitlines(keepends=True)[1:]))
        run("--ordered-parallel", 4, "--save-state.times", 12, "--save-state.files", "ordered.xml")
        for mode, cut in (("--grouped-parallel", "ordered.xml"), ("--ordered-parallel", "group.xml")):
            p = subprocess.run(list(map(str, (*common, mode, "--load-state", cut))), cwd=self.d, env=self.env,
                               timeout=35, capture_output=True, text=True)
            self.assertNotEqual(p.returncode, 0)
            self.assertIn("grouped lane-change schedule differs", p.stderr)

    def test_conflicting_schedules(self):
        switches = ("--sumo-order", "--ordered-parallel", "--grouped-parallel", "--lc-color",
                    "--lc-single", "--lc-levels", "--lc-dyncolor")
        protected = self.d / "fcd.csv"
        protected.write_text("previous output")
        for one in switches:
            self.run_process(self.binary, self.grid, one, "--end", 3, "--out", "./")
            for other in switches:
                if one != other:
                    self.run_process(self.binary, self.grid, one, other, "--fcd", "--out", "./", error=True)
                    self.assertEqual(protected.read_text(), "previous output")
        for other in ("--psim2.sumo-order", "--psim2.lc-color", "--psim2.grouped-parallel"):
            for check in ([], ["--psim2.check-json"]):
                self.run_process(LAUNCH, "-c", ROOT / "examples/signal/scene.sumocfg",
                                 "--psim2.ordered-parallel", other, *check, error=True)


if __name__ == "__main__":
    unittest.main()
