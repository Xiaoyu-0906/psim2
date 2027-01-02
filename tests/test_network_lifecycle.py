"""Rebuild a network across vehicles' departure, transfer and retirement."""
import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import ROOT, add_side_road, car, road, signal


class Lifecycle(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="live road ")
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)

    def command(self, *args, ok=True):
        p = subprocess.run(list(map(str, args)), cwd=self.d, timeout=45, capture_output=True, text=True)
        self.assertEqual(p.returncode, 0 if ok else 1, p.stderr)
        return p.stderr

    def prepare(self, network, vehicles, new=None):
        (self.d / 'original.xml').write_text(network)
        (self.d / 'candidate.xml').write_text(road() if new is None else new)
        (self.d / 'routes.xml').write_text(
            '<routes><vType id="car" sigma="0" speedDev="0"/>' + vehicles + '</routes>')
        self.command(sys.executable, ROOT / 'tools/psim2scen.py', 'original.xml', 'routes.xml',
                     'input.psim2', '--full-net', '--step', '0.2')
        self.command(sys.executable, ROOT / 'tools/psim2net.py', 'candidate.xml', 'next.network')

    def run_plan(self, plan, *args, fails=False):
        (self.d / 'plan').write_text(plan)
        result = self.command(ROOT / 'psim2/psim2', 'input.psim2', '--out', './', '--end', '35', '--fcd',
                              '--fcd-events', '--psim2.net-updates', 'plan', *args, ok=not fails)
        if fails:
            return result
        def lines(name):
            return [json.loads(line) for line in (self.d / name).read_text().splitlines()]
        return (lines('plan.jsonl'), lines('fcd-events.jsonl'), (self.d / 'fcd.csv').read_bytes(),
                (self.d / 'tripinfo.csv').read_bytes())

    def test_edit_events_are_opt_in_and_transactional(self):
        self.prepare(road(), car("moving", "a b", 10, 3) + car("still", "b", 8, 2),
                     road().replace("0,0 100,0", "0,2 100,2"))
        plan = ("0.2 0 dryOffsets 4 a_0 1 0\n0.2 0 offsets 4 a_0 1 0\n0.2 1 offsets 4 a_0 1 0\n"
                "0.2 1 offsets 4 a_0 0 0\n0.4 2 offsets 4 a_0 0 0\n"
                "0.6 3 reshape 3 a_0 0,0;50,2;100,0\n0.8 4 reshape 3 a_0 -\n1 5 limits b_0 7\n"
                "1.2 6 dryBuild next.network\n1.2 6 build next.network\n1.4 7 publish next.network\n")
        old = self.run_plan(plan)
        self.assertEqual(old[1], [])
        new = self.run_plan(plan, "--fcd-edit-events", "--save-state.times", 0.6, "--save-state.files", "cut.xml")
        self.assertEqual(new[:1] + new[2:], old[:1] + old[2:])
        receipts, events, _, trips = new
        self.assertEqual([r["status"] for r in receipts],
                         ["preview", "published", "published", "rejected", "published", "published",
                          "published", "published", "preview", "published", "published"], receipts)
        self.assertEqual([(e["timeMs"], e["revision"], e["reason"]) for e in events],
                         [(200, 1, "offsets"), (400, 3, "offsets"), (600, 4, "reshape"),
                          (800, 5, "reshape"), (1200, 7, "build")])
        for e in events:
            self.assertEqual((e["event"], e["kind"], e["id"], e["fromLane"], e["lane"]),
                             ("relocated", "network", "moving", "a_0", "a_0"))
        self.assertEqual(self.run_plan(plan, "--threads", 6, "--fcd-edit-events",
                                       "--parallel-min-vehicles", 0), new)
        _, tail, _, resumed = self.run_plan(plan, "--threads", 4, "--fcd-edit-events", "--load-state", "cut.xml")
        self.assertEqual(tail, events[2:])
        self.assertEqual(resumed, trips)
        # The extension includes transfer events and does not require
        # FCD sampling or a separate --fcd-events option.
        self.command(ROOT / "psim2/psim2", "input.psim2", "--out", "./", "--end", 35,
                     "--fcd-edit-events", "--psim2.net-updates", "plan")
        self.assertEqual([json.loads(line) for line in (self.d / "fcd-events.jsonl").read_text().splitlines()], events)

    def test_only_a_tail_changed_between_samples(self):
        self.prepare(road(), car("passing", "a b", 98, 5))
        plan = "0.6 0 offsets 4 a_0 0 3\n0.6 1 offsets 4 a_0 0 0\n"
        receipts, events, _, _ = self.run_plan(plan, "--fcd-edit-events", "--device.fcd.period", 2)
        self.assertEqual([r["physicalMigration"]["changedTailOnlyCount"] for r in receipts], [1, 1])
        self.assertEqual([(e["id"], e["timeMs"], e["revision"], e["lane"]) for e in events],
                         [("passing", 600, 1, "b_0"), ("passing", 600, 2, "b_0")])

    def test_moving_one_body_into_an_unmoved_lane_rolls_back(self):
        initial = add_side_road(road()).replace("0,40 20,40", "0,4 20,4")
        self.prepare(initial, car('stay', 'a b', 10) + car('move', 'side', 10),
                     initial.replace("0,4 20,4", "0,0 20,0"))
        base = self.run_plan('')
        rows, _, fcd, trips = self.run_plan('0.2 0 dryRun next.network\n0.2 0 publish next.network\n')
        for r in rows:
            self.assertEqual(r['status'], 'rejected')
            self.assertIn('body overlap', r['reason'])
            self.assertEqual(r['revision'], 0)
        self.assertEqual((fcd, trips), base[2:])

    def test_existing_width_excess_only_on_an_unchanged_lane(self):
        narrow = road().replace('id="a_0"', 'id="a_0" width="1.5"')
        traffic = car("wide", "a b", 10, 3)
        self.prepare(narrow, traffic, add_side_road(narrow))
        baseline = self.run_plan('')
        rows, _, fcd, trips = self.run_plan('1 0 publish next.network\n')
        self.assertEqual(rows[0]['status'], 'published', rows)
        occupant, = rows[0]['physicalMigration']['vehicles']
        self.assertEqual(occupant['displacement'], 0)
        self.assertGreater(occupant['existingWidthExcess'], 0)
        self.assertEqual((fcd, trips), baseline[2:])
        for old, new in [(road(), narrow), (narrow, narrow.replace("1.5", "1.4")),
                         (narrow, narrow.replace('shape="0,0 100,0"', 'shape="0,0.25 100,0.25"'))]:
            with self.subTest(old=old, new=new):
                self.prepare(old, traffic, new)
                before = self.run_plan('')
                rows, _, fcd, trips = self.run_plan('1 0 publish next.network\n')
                self.assertEqual(rows[0]['status'], 'rejected')
                self.assertIn('vehicle too wide', rows[0]['reason'])
                self.assertEqual((fcd, trips), before[2:])

    def test_retire_only_finished_implicit_routes(self):
        self.prepare(add_side_road(road()), car('gone', 'side', 16, 4) + car('live', 'a b', 10, 3))
        baseline = self.run_plan('')
        plan = '0.2 0 publish next.network\n4 0 dryRun next.network\n4 0 publish next.network\n'
        rows, _, fcd, trips = self.run_plan(plan, '--save-state.times', 5, '--save-state.files', 'after.xml')
        self.assertEqual([r['status'] for r in rows], ['rejected', 'preview', 'published'], rows)
        self.assertEqual(self.run_plan(plan), (rows, [], fcd, trips))
        self.assertIn("removed edge", rows[0]['reason'])
        self.assertEqual(rows[2]['demandMigration']['retiredRoutes'], [{'id': '!gone', 'edges': ['side']}])
        self.assertEqual((fcd, trips), baseline[2:])
        _, _, tail, loaded = self.run_plan(plan, '--load-state', 'after.xml', '--threads', 4)
        self.assertEqual(trips, loaded)
        self.assertTrue(fcd.endswith(tail.split(b'\n', 1)[1]))

    def test_named_and_future_routes_block_deletion(self):
        for vehicle in (car('later', 'side', 10, 3, 10),
                        '<route id="named" edges="side"/><vehicle id="gone" type="car" depart="0" '
                        'departPos="16" departSpeed="4" route="named"/>'):
            self.prepare(add_side_road(road()), car('live', 'a b', 10, 3) + vehicle)
            base = self.run_plan('')
            rows, _, fcd, trips = self.run_plan('4 0 publish next.network\n')
            self.assertIn('removed edge', rows[0]['reason'])
            self.assertEqual((fcd, trips), base[2:])

    def test_no_truncation_on_bad_restore_or_path_alias(self):
        self.prepare(road(), car('live', 'a b', 10, 3))
        plan = '1 0 limits a_0 5 b_0 4\n'
        self.run_plan(plan, '--save-state.times', 3, '--save-state.files', 'cut.xml')
        before = (self.d / 'plan.jsonl').read_bytes()
        self.assertTrue(before)
        self.assertIn("schedule", self.run_plan('2 0 limits b_0 7\n', '--load-state', 'cut.xml', fails=True))
        self.assertEqual((self.d / 'plan.jsonl').read_bytes(), before)
        for path in ('input.psim2', 'next.network', 'cut.xml'):
            old = (self.d / path).read_bytes()
            args = ('--load-state', 'cut.xml') if path == 'cut.xml' else ()
            action = plan if args else '3 0 publish next.network\n'
            error = self.run_plan(action, '--psim2.net-receipts', path, *args, fails=True)
            self.assertIn('replace', error)
            self.assertEqual(old, (self.d / path).read_bytes())

    def test_invalid_cycle_during_preview_or_publish(self):
        active = signal()
        for cycle in ("0", "0.0001", "-2", "nan", "1e25"):
            with self.subTest(cycle=cycle):
                candidate = active.replace('<phase duration="10"', '<phase earliestEnd="6" duration="10"', 1)
                candidate = candidate.replace('</tlLogic>', f'<param key="cycleTime" value="{cycle}"/></tlLogic>')
                self.prepare(active, car("moving", "a b", 10, 4), candidate)
                before = self.run_plan('')
                rows, *after = self.run_plan('1 0 dryRun next.network\n1 0 publish next.network\n')
                self.assertEqual([(r['status'], r['revision']) for r in rows], [('rejected', 0), ('rejected', 0)])
                for receipt in rows:
                    self.assertIn('cycleTime', receipt['reason'])
                self.assertEqual(tuple(after), before[1:])

    def test_variable_sign_remains_authoritative_after_initialization(self):
        self.prepare(road(), car('v', 'a b', 10, 3))
        with (self.d / 'input.psim2').open('a') as f:
            f.write('\nVSS future a_0 8:5 12:-\n')
        baseline = self.run_plan('')
        plan = '2 0 limits a_0 2\n'
        rows, trace, fcd, trips = self.run_plan(plan, '--save-state.times', 1, '--save-state.files', 'pre.xml')
        self.assertEqual(rows[0]['status'], 'rejected')
        self.assertIn('sign', rows[0]['reason'])
        self.assertEqual((trace, fcd, trips), baseline[1:])
        after = self.run_plan(plan, '--load-state', 'pre.xml')
        self.assertEqual(after[0], rows)
        self.assertEqual(after[3], trips)

    def test_restart_edit_targets_a_new_lane(self):
        self.prepare(road(), car('v', 'a b', 10, 3), add_side_road(road()))
        plan = '1 0 publish next.network\n8 2 limits a_0 5\n'
        rows = self.run_plan(plan, '--save-state.times', 3, '--save-state.files', 'cut.xml')[0]
        self.assertEqual([r['status'] for r in rows], ['published', 'rejected'])
        (self.d / 'branch.txt').write_text('6 LANE_SPEED side_0 7\n')
        after = self.run_plan(plan, '--edits', 'branch.txt', '--load-state', 'cut.xml')[0]
        self.assertEqual([(r['status'], r['revision']) for r in after], [('published', 3)])

    def test_future_edit_survives_reindex_and_restart(self):
        self.prepare(road(), car("v", "a b", 10, 3), add_side_road(road()))
        # A new lane before a_0 changes its numeric index. An edit
        # scheduled before the swap must still change a_0 at t=4.
        plan = '1 0 publish next.network\n8 2 limits b_0 7\n'
        (self.d / 'staged.txt').write_text('4 LANE_SPEED a_0 4\n')
        args = ('--edits', 'staged.txt', '--save-state.times', '3', '--save-state.files', 'staged.xml')
        rows, _, frames, trips = self.run_plan(plan, *args)
        self.assertEqual([(r['status'], r['revision']) for r in rows], [('published', 1), ('published', 3)])
        reference = self.run_plan('1 0 publish next.network\n4 1 limits a_0 4\n8 2 limits b_0 7\n')
        self.assertEqual((frames, trips), reference[2:])
        for extra in ((), ('--edits', 'staged.txt')):
            tail = self.run_plan(plan, '--load-state', 'staged.xml', *extra)
            self.assertEqual(tail[0], rows[1:])
            self.assertTrue(frames.endswith(tail[2].split(b'\n', 1)[1]))
            self.assertEqual(tail[3], trips)

    def test_transfer_keeps_clock_and_lane_after_reindex(self):
        self.check_transfer(road(length=10), 'b_0', 0)

    def test_transfer_waits_for_a_different_lane_than_its_detector(self):
        # transferAdd enters b_0 virtually. The failed reinsertion attempts
        # use b_1 because b_0 does not permit a passenger car.
        network = road(length=10, speed=1).replace(
            '<lane id="b_0"', '<lane id="b_0" index="0" allow="bus" speed="1" length="10" '
            'shape="100,-3 140,-3"/><lane id="b_1"').replace(
            'id="b_1" index="0"', 'id="b_1" index="1"').replace(
            'incLanes="b_0"', 'incLanes="b_0 b_1"').replace('toLane="0"', 'toLane="1"')
        self.check_transfer(network, 'b_1', 1)
        # The detector lane remains protected even when the car tried b_1.
        changed = network.replace('100,-3 140,-3', '100,-4 140,-4')
        (self.d / 'shift.xml').write_text(changed)
        self.command(sys.executable, ROOT / 'tools/psim2net.py', 'shift.xml', 'shift.network')
        rows, *outputs = self.run_plan('7 0 publish shift.network\n', '--time-to-teleport', '1')
        self.assertEqual(rows[0]['status'], 'rejected')
        self.assertIn('b_0', rows[0]['reason'])
        self.assertEqual(tuple(outputs), self.run_plan('', '--time-to-teleport', '1')[1:])
        # The construction policy may translate an uninstrumented lane
        # while retaining the virtual lane and separate insertion lane.
        args = ['--time-to-teleport', '1']
        plan = '7 0 dryBuild shift.network\n7 0 build shift.network\n'
        actual, timeline, fcd, trips = self.run_plan(plan, *args, '--save-state.times', 8,
                                                     '--save-state.files', 'moved.xml.gz')
        self.assertEqual([x["status"] for x in actual], ["preview", "published"], actual)
        self.assertEqual(actual[0]["physicalMigration"], actual[1]["physicalMigration"])
        self.assertEqual(actual[1]["physicalMigration"]["translatedTransferCount"], 1)
        self.assertEqual((fcd, trips), tuple(outputs[1:]))
        self.assertEqual(timeline, [dict(e, revision=int(e['timeMs'] >= 7000)) for e in outputs[0]])
        _, resumed, tail, saved = self.run_plan(plan, *args, '--load-state', 'moved.xml.gz', '--threads', 6)
        self.assertEqual(resumed, [e for e in timeline if e["timeMs"] >= 8000])
        self.assertTrue(fcd.endswith(tail.split(b"\n", 1)[1]))
        self.assertEqual(trips, saved)
        for shape, cap in (("100,-4 140,-4", 0.5), ("100,-5 140,-4", 10)):
            (self.d / "wrong.xml").write_text(network.replace("100,-3 140,-3", shape))
            self.command(sys.executable, ROOT / "tools/psim2net.py", "wrong.xml", "wrong.network")
            rejected, *remaining = self.run_plan(f"7 0 build wrong.network - {cap}\n", *args)
            self.assertEqual(rejected[0]["status"], "rejected")
            self.assertEqual(remaining, outputs)

    def check_transfer(self, network, lane, index):
        blocked = car('block', 'b', 6).replace('</vehicle>',
                  f'<stop lane="{lane}" endPos="6" duration="9" parking="false"/></vehicle>')
        blocked = blocked.replace('<vehicle ', f'<vehicle departLane="{index}" ')
        self.prepare(add_side_road(network), blocked + car('rear', 'a b', 93), network)
        args = ['--time-to-teleport', '1']
        base = self.run_plan('', *args)
        events = [e for e in base[1] if e['id'] == 'rear']
        self.assertEqual([e['event'] for e in events], ['start', 'reinserted'], base[1])
        self.assertEqual(events[1]['lane'], lane)
        self.assertLess(events[0]['timeMs'], 7000)
        self.assertGreater(events[1]['timeMs'], 8000)
        plan = '7 0 publish next.network\n'
        rows, trace, fcd, trips = self.run_plan(plan, *args, '--save-state.times', 8, '--save-state.files', 'cut.xml')
        self.assertEqual(rows[0]['status'], 'published', rows)
        self.assertEqual((fcd, trips), base[2:])
        self.assertEqual(trace, [dict(e, revision=int(e['timeMs'] >= 7000)) for e in base[1]])
        _, events, tail, loaded = self.run_plan(plan, *args, '--load-state', 'cut.xml', '--threads', 4)
        self.assertEqual(events, [e for e in trace if e['timeMs'] >= 8000])
        self.assertTrue(fcd.endswith(tail.split(b'\n', 1)[1]))
        self.assertEqual(loaded, trips)
        with (self.d / 'tripinfo.csv').open() as f:
            counts = {row['id']: int(row['teleports']) for row in csv.DictReader(f)}
        self.assertEqual(counts['rear'], 1)


if __name__ == '__main__':
    unittest.main()
