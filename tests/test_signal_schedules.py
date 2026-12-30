"""WAUT behavior on a live junction. Check emitted colors and actual traffic."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_measurements import LAUNCHER, ROOT, SUMO, rows, same_state
from test_net_updates import add_side_road


class ProgramSchedules(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name)
        self.env = dict(os.environ, PSIM2_CACHE_DIR=str(self.d / "cache"))
        net = (ROOT / "examples/signal/road.net.xml").read_text()
        (self.d / "net.xml").write_text(net)
        (self.d / "extra.xml").write_text(add_side_road(net))
        (self.d / "routes.xml").write_text(
            '<routes><vType id="car" sigma="0" speedFactor="1" speedDev="0"/>'
            '<route id="east" edges="A1B1 B1C1"/><route id="north" edges="B0B1 B1B2"/>'
            '<flow id="side" type="car" route="east" begin="0" period="4" end="164"/>'
            '<flow id="main" type="car" route="north" begin="1" period="3" end="159"/></routes>')
        self.define()

    def define(self, mode="", events=((13, "day"), (102, "0")), period="0", offset="0"):
        changes = "".join(f'<wautSwitch time="{at}" to="{p}"/>' for at, p in events)
        (self.d / "logic.xml").write_text(
            '<additional><timedEvent type="SaveTLSSwitchStates" source="B1" dest="events.xml"/>'
            f'<tlLogic id="B1" programID="day" type="static" offset="{offset}">'
            '<phase duration="8" state="GGgrrrGGgrrr"/><phase duration="2" state="yyyrrryyyrrr"/>'
            '<phase duration="8" state="rrrGGgrrrGGg"/><phase duration="2" state="rrryyyrrryyy"/>'
            '<param key="GSP" value="3"/></tlLogic>'
            f'<WAUT id="clock" startProg="0" period="{period}">{changes}</WAUT></additional>')
        (self.d / "binding.xml").write_text(
            f'<additional><wautJunction junctionID="B1" wautID="clock" {mode}/></additional>')

    def episode(self, engine, *opts, fail=False):
        args = [engine, "-n", "net.xml", "-r", "routes.xml", "-a", "logic.xml,binding.xml",
                "--no-step-log", "--no-warnings", "--end", 195, "--fcd-output", "fcd.xml", *opts]
        result = subprocess.run(list(map(str, args)), cwd=self.d, env=self.env,
                                capture_output=True, text=True, timeout=60)
        if fail:
            self.assertNotEqual(result.returncode, 0, result.stdout)
            return result.stderr + result.stdout
        self.assertEqual(result.returncode, 0, result.stderr[-1000:])
        return rows(self.d / "events.xml"), rows(self.d / "fcd.xml")

    @unittest.skipUnless(SUMO, "requires SUMO 1.28")
    def test_events_and_vehicles(self):
        for mode, events, period, step, begin in [
            ("", [(13, "day"), (72, "0")], 90, 1, 0),
            ("", [(9.5, "day"), (34, "0")], 45, 0.5, 16),
            ("", [(7.8, "day"), (29.5, "0")], 120, 1, 0),
            ("", [(40, "off"), (90, "0")], 0, 1, 0),
            ('procedure="GSP"', [(13, "day"), (102, "0")], 0, 1, 0),
            ('procedure="GSP" synchron="true"', [(13, "day"), (102, "0")], 0, 1, 0),
        ]:
            with self.subTest(mode=mode, events=events):
                self.define(mode, events, period, offset="3")
                opts = ("--begin", begin, "--step-length", step)
                expected, reference = self.episode(SUMO, *opts)
                self.assertGreater(len({x[1]["programID"] for x in expected}), 1)
                self.assertGreater(sum(tag == "vehicle" for tag, _ in reference), 500)
                observed, frames = self.episode(LAUNCHER, *opts, "--psim2.sumo-order")
                self.assertEqual(observed, expected)
                self.assertEqual(len(frames), len(reference))
                for ref, current in zip(reference, frames):
                    if not same_state(ref, current):
                        self.assertEqual(ref, current)

    def test_pending_gsp_across_graph_and_state(self):
        self.define('procedure="GSP"')
        expected, reference = self.episode(LAUNCHER)
        self.assertEqual(next(r["time"] for _, r in expected if r["programID"] == "day"), "90.00")
        (self.d / "plan").write_text("20 0 dryRun extra.xml\n20 0 publish extra.xml\n"
                                    "90 1 access A1B1_0 passenger,bus\n104 2 publish net.xml\n")
        args = ("--psim2.net-updates", "plan")
        events, frames = self.episode(LAUNCHER, *args, "--save-state.times", "33,103",
                                      "--save-state.files", "one.xml,two.xml")
        self.assertEqual(events, expected)
        self.assertEqual(frames, reference)
        receipts = list(map(json.loads, (self.d / "plan.jsonl").read_text().splitlines()))
        self.assertEqual([x["status"] for x in receipts], ["preview", "published", "published", "published"])
        for at, path in [(33, "one.xml"), (103, "two.xml")]:
            self.assertIn("revision=10 ", (self.d / path).read_text())
            changes, tail = self.episode(LAUNCHER, *args, "--load-state", path, "--threads", 4)
            self.assertEqual(changes, [e for e in events if float(e[1]["time"]) >= at])
            first = next(j for j, (k, v) in enumerate(frames) if k == "timestep" and float(v["time"]) == at)
            self.assertEqual(tail, frames[first:])
            self.assertEqual(list(map(json.loads, (self.d / "plan.jsonl").read_text().splitlines())),
                             [x for x in receipts if x["timeMs"] >= at * 1000])

    @unittest.skipUnless(SUMO, "requires SUMO 1.28")
    def test_switch_clock_with_fractional_events_and_off(self):
        old_path = sys.path.copy()
        sys.path.insert(0, str(ROOT / "tools"))
        try:
            from tracicheck import session
        finally:
            sys.path[:] = old_path
        self.define(events=[(6.35, "day"), (15, "off"), (98, "0"), (111, "off"), (180, "0")], offset="1.25")
        options = ["-n", self.d / "net.xml", "-a", f"{self.d / 'logic.xml'},{self.d / 'binding.xml'}",
                   "--no-step-log", "--no-warnings", "--step-length", 0.5, "--end", 195]
        times = (1, 6.5, 9, 9.5, 15.5, 16, 59.5, 60, 60.5, 98.5, 111.5, 120.5, 180.5, 188)

        def observe(binary):
            def advance(c, t):
                c.simulationStep(t)
                tl = c.trafficlight
                return tuple(getter("B1") for getter in (tl.getProgram, tl.getPhase, tl.getRedYellowGreenState,
                                                         tl.getNextSwitch, tl.getSpentDuration))

            with session(binary, options) as c:
                first = [advance(c, t) for t in times[:3]]
                path = str(self.d / "clock.xml")
                if binary == LAUNCHER:
                    c.simulation.saveState(path)
                tail = [advance(c, t) for t in times[3:]]
                if binary == LAUNCHER:
                    c.simulation.loadState(path)
                    self.assertEqual(tail, [advance(c, t) for t in times[3:]])
                return first + tail

        expected = observe(SUMO)
        self.assertEqual({item[0] for item in expected}, {"0", "day", "off"})
        self.assertEqual(observe(LAUNCHER), expected)

    def test_rejected_removal_retains_signal_clock(self):
        self.define('procedure="GSP"')
        expected = self.episode(LAUNCHER)
        (self.d / "plan").write_text("20 0 publish extra.xml\n90 1 access side_0 bus\n104 2 publish net.xml\n")
        actual = self.episode(LAUNCHER, "--psim2.net-updates", "plan")
        last = json.loads((self.d / "plan.jsonl").read_text().splitlines()[-1])
        self.assertEqual(last["status"], "rejected")
        self.assertIn("missing edited lane side_0", last["reason"])
        self.assertEqual(last["revision"], 2)
        self.assertEqual(actual, expected)

    def test_invalid_or_unsupported_schedule(self):
        for options, error in [({"mode": 'procedure="Stretch"'}, "Stretch"),
                               ({"mode": 'procedure="GSP" synchron="wrong"'}, "bool"),
                               ({"events": [(1, "missing")]}, "missing"),
                               ({"events": [(8, "day"), (8, "0")]}, "increasing")]:
            self.define(**options)
            for flags in ((), ("--psim2.check-json",)):
                self.assertIn(error, self.episode(LAUNCHER, *flags, fail=True))


if __name__ == "__main__":
    unittest.main()
