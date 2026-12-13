"""Compare route, stop and discrete lane-change XML with SUMO 1.28."""
import gzip
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import HOST_FIELDS, SUMO, EXAMPLE, LAUNCHER, compare, rows


FULL = ["--vehroute-output", "vr.xml.gz", "--vehroute-output.exit-times", "--vehroute-output.route-length",
        "--vehroute-output.sorted", "--vehroute-output.intended-depart", "--vehroute-output.write-unfinished",
        "--stop-output", "stops.xml", "--lanechange-output", "changes.xml"]
NET = EXAMPLE.parent / "road.net.xml"
FIXED = '<vType id="v" speedDev="0" sigma="0" speedFactor="1"/>'
TRIPS = f"""<routes>{FIXED}
    <route id="ab" edges="A1B1 B1C1"/>
    <vehicle id="a" type="v" route="ab" depart="0" departSpeed="max" departPos="base" departLane="best"
        arrivalPos="-5" arrivalLane="0" arrivalSpeed="0"><stop lane="A1B1_0" endPos="52" duration="3"/></vehicle>
    <vehicle id="b" type="v" route="ab" depart="0" line="pt"/>
    <vehicle id="c" type="v" route="ab" depart="1" departPos="6.5" departSpeed="0" color="0,255,0"
        speedFactor="1.20"><param key="test" value="a &amp; b"/></vehicle></routes>"""


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestVehicleOutput(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()

    def check(self, demand, options=FULL, *, add="<additional/>", end=120, net=NET):
        path = self.root / "trips.xml"
        path.write_text(demand)
        compare(self.root, ["-n", net, "-r", path, "-e", str(end)], add, options)
        with gzip.open(self.root / "four/vr.xml.gz") as f:
            return ET.parse(f).getroot()

    def test_planned_departures(self):
        rows = self.check(TRIPS, FULL + ["--tripinfo-output", "trips.xml"])
        self.assertEqual([v.get("depart") for v in rows], ["0.00", "0.00", "1.00"])
        self.assertEqual(rows[2].get("color"), "green")
        self.assertEqual(rows[2].find("param").get("value"), "a & b")

    def test_plain_actual_departures(self):
        rows = self.check(TRIPS, ["--vehroute-output", "vr.xml.gz"])
        self.assertEqual(rows[1].get("depart"), "2.00")
        self.assertIsNone(rows[0].find("route").get("exitTimes"))

    def test_unfinished_and_skip_pt(self):
        rows = self.check(TRIPS, FULL + ["--vehroute-output.skip-ptlines"], end=8)
        self.assertEqual([v.get("id") for v in rows], ["a", "c"])
        self.assertEqual(rows[0].find("stop").get("ended"), "-1")
        self.assertEqual(rows[0].find("route").get("exitTimes"), "-1 -1")

    def test_flow(self):
        compare(self.root, ["-c", EXAMPLE], "<additional/>", FULL)

    def test_simultaneous_flow(self):
        result = self.check(f'<routes>{FIXED}<flow id="f" type="v" begin="0" end="0" number="5">'
                            '<route edges="A1B1 B1C1"/></flow></routes>', FULL + ["--tripinfo-output", "trips.xml"])
        self.assertEqual([v.get("id") for v in result], [f"f.{i}" for i in range(5)])

    def test_triggered_flow(self):
        rows_out = self.check(f"""<routes>{FIXED}
          <vehicle id="b" type="v" line="bus" depart="1"><route edges="A1B1 B1C1"/>
          <stop busStop="out" duration="4"/></vehicle>
          <personFlow id="rider" begin="triggered" number="2">
          <ride from="A1B1" busStop="out" lines="b"/></personFlow></routes>""",
                              ["--vehroute-output", "vr.xml.gz", "--stop-output", "stops.xml"],
                              add='<additional><busStop id="out" lane="B1C1_0" startPos="25" endPos="40"/></additional>')
        self.assertEqual([r.get("id") for r in rows_out.findall("person")], ["rider.0", "rider.1"])
        self.assertEqual(ET.parse(self.root / "four/stops.xml").getroot()[0].get("unloadedPersons"), "2")

    def test_riding_a_flow(self):
        demand = f"""<routes>{FIXED}
            <flow id="service" type="v" line="bus" begin="1" number="2" period="120">
              <route edges="A1B1 B1C1"/><stop busStop="out" duration="4"/></flow>
            <personFlow id="rider" begin="triggered" number="2">
              <ride from="A1B1" busStop="out" lines="service"/></personFlow></routes>"""
        result = self.check(demand, ["--vehroute-output", "vr.xml.gz", "--vehroute-output.exit-times",
                                     "--vehroute-output.route-length", "--stop-output", "stops.xml"],
                            add='<additional><busStop id="out" lane="B1C1_0" startPos="25" endPos="40"/></additional>',
                            end=110)
        self.assertEqual([(e.get("vehicle"), e.get("started")) for e in result.findall("person/ride")],
                         [("service.0", "2.00")] * 2)

    def test_statistics(self):
        demand = self.root / "road.xml"
        demand.write_text(TRIPS)
        for i, flags in enumerate(([], ["--tripinfo-output", "trips.xml"], ["-e", "7", "--duration-log.statistics",
                                                                           "--tripinfo-output.write-unfinished"])):
            with self.subTest(flags=flags):
                target = self.root / f"statistics{i}.xml"
                for mode, binary, options in (("sumo", SUMO, []), ("reference", LAUNCHER, ["--psim2.sumo-order"]),
                                              ("1", LAUNCHER, ["--threads", "1"]), ("4", LAUNCHER, ["--threads", "4"])):
                    result = subprocess.run([binary, "-n", NET, "-r", demand, "--statistic-output", target,
                                             "--no-step-log", *options, *flags], cwd=self.root, capture_output=True,
                                            env=dict(os.environ, PSIM2_CACHE_DIR=str(self.root / "cache")), timeout=15)
                    self.assertEqual(result.returncode, 0, result.stderr)
                    actual = rows(target)
                    if mode == "sumo":
                        expected = actual
                        self.assertEqual(expected[0][0], "performance")
                        for name in HOST_FIELDS:
                            expected[0][1].pop(name)
                    else:
                        self.assertEqual(actual, expected)
                    if mode == "1":
                        one = target.read_bytes()
                    if mode == "4":
                        self.assertEqual(target.read_bytes(), one)
                    target.unlink()

    def test_boarding(self):
        self.check(f"""<routes>{FIXED}
          <person id="rider" depart="0" departPos="30"><ride from="A1B1" busStop="out" lines="bus"/></person>
          <vehicle id="b" type="v" line="bus" depart="1"><route edges="A1B1 B1C1"/>
          <stop busStop="in" duration="6" until="20"/><stop busStop="out" duration="4"/></vehicle></routes>""",
                   FULL + ["--person-summary-output", "people.xml", "--duration-log.disable"],
                   add="""<additional><busStop id="in" lane="A1B1_0" startPos="20" endPos="40"/>
                            <busStop id="out" lane="B1C1_0" startPos="25" endPos="40"/></additional>""")
        stops = ET.parse(self.root / "four/stops.xml").getroot()
        self.assertEqual((stops[0].get("loadedPersons"), stops[1].get("unloadedPersons")), ("1", "1"))

    def test_route_replacement(self):
        for last in (False, True):
            with self.subTest(last=last):
                self.root = self.root / str(last)
                self.root.mkdir()
                rows = self.check(f'<routes>{FIXED}<vehicle id="car" type="v" depart="1">'
                                  '<route edges="A1B1 B1C1"/></vehicle></routes>',
                                  FULL + (["--vehroute-output.last-route"] if last else []),
                                  add='<additional><route id="alt" edges="A1B1 B1B2"/>'
                                      '<rerouter id="diversion" edges="A1B1"><interval begin="0" end="90">'
                                      '<routeProbReroute id="alt" probability="1"/></interval></rerouter></additional>')
                self.assertEqual(len(rows.findall(".//route")), 1 if last else 2)
                self.root = self.root.parent

    def test_lane_changes_and_route_lengths(self):
        generator = Path(SUMO).with_name("netgenerate")
        if not generator.is_file() and not shutil.which("netgenerate"):
            self.skipTest("netgenerate is required")
        net = self.root / "turn.net.xml"
        subprocess.run([generator if generator.is_file() else "netgenerate", "--grid", "--grid.number", "3",
                        "--grid.length", "140", "--default.lanenumber", "3", "--no-turnarounds",
                        "--default-junction-type", "traffic_light", "--tls.default-type", "static",
                        "--seed", "1", "-o", net], capture_output=True, check=True)
        fleet = "".join(f'<vehicle id="v{i}" depart="{39+i}" type="v" departLane="best" departSpeed="max">'
                        '<route edges="A0A1 A1B1 B1B2 B2A2 A2A1"/></vehicle>' for i in range(4))
        rows = self.check(f"<routes>{FIXED}{fleet}</routes>", net=net, end=150)
        self.assertEqual(rows[0].get("routeLength"), "659.96")
        changes = ET.parse(self.root / "four/changes.xml").getroot()
        self.assertTrue(any(change.get("leaderGap") != "None" for change in changes))
        # Only a sublane maneuver has distinct start and end events.
        events = [ET.tostring(change) for change in changes]
        toggled = self.root / "toggled"
        toggled.mkdir()
        compare(toggled, ["-n", net, "-r", self.root / "trips.xml", "-e", "150"], "<additional/>",
                FULL + ["--lanechange-output.started", "--lanechange-output.ended"])
        self.assertEqual(events, [ET.tostring(c) for c in ET.parse(toggled / "four/changes.xml").getroot()])
        for flag in ("--lateral-resolution", "--lanechange.duration"):
            proc = subprocess.run([LAUNCHER, "-n", net, "-r", self.root / "trips.xml", flag, "1",
                                   "--lanechange-output", self.root / "unsupported.xml",
                                   "--lanechange-output.started", "--lanechange-output.ended"],
                                  text=True, capture_output=True, timeout=15)
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn("discrete lane changes", proc.stderr)
