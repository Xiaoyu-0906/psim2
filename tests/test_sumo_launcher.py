"""Exercise the executable, the shared cache and SUMO-style option precedence."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import gzip
import os
import shutil
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
LAUNCHER = ROOT / "tools/psim2-sumo"
# One self-contained, straight road. No SUMO installation is needed.
NETWORK = """<net version="1.20"><edge id="ab" from="a" to="b"><lane id="ab_0" index="0"
speed="10" length="100" shape="0,0 100,0"/></edge>
<junction id="a" type="dead_end" x="0" y="0" incLanes="" intLanes="" shape="0,0"/>
<junction id="b" type="dead_end" x="100" y="0" incLanes="ab_0" intLanes="" shape="100,0"/></net>"""


class Launcher(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        # The launcher sees the physical working directory, as sumo does. Resolve a symlinked
        # temporary directory (macOS /var) so expected relative paths do not depend on TMPDIR.
        self.root = Path(self.tmp.name).resolve()
        self.input = self.root / "config"
        self.input.mkdir()
        self.net = self.input / "road.net.xml"
        self.net.write_text(NETWORK)
        self.cwd = self.root / "cwd"
        self.cwd.mkdir()
        self.cache = self.root / "cache"
        self.env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", PSIM2_CACHE_DIR=str(self.cache))

    def launch(self, *args):
        return subprocess.run([LAUNCHER, *args], env=self.env, cwd=self.cwd,
                              capture_output=True, text=True, timeout=15)

    def test_port_already_in_use(self):
        import errno
        import socket

        with socket.socket() as reserved:
            reserved.bind(("127.0.0.1", 0))
            reserved.listen(1)
            port = str(reserved.getsockname()[1])
            result = self.launch("-n", self.net, "--remote-port", port)
        self.assertEqual(result.returncode, 1)
        self.assertEqual(result.stderr.splitlines(), [
            "Error: tcpip::Socket::accept() Unable to create listening socket: "
            f"{os.strerror(errno.EADDRINUSE)} (127.0.0.1:{port})",
            "Quitting (on error).",
        ])

    def test_unavailable_cc_model(self):
        import json

        route = self.input / "cc.xml"
        route.write_text('<routes><vType id="cc" carFollowModel="CC"/>'
                         '<vehicle id="v" depart="0" type="cc"><route edges="ab"/></vehicle></routes>')
        args = ["-n", self.net, "-r", route]
        check = self.launch(*args, "--psim2.check-json")
        self.assertEqual(check.returncode, 1, check.stdout)
        self.assertIn("CC", {issue["name"] for issue in json.loads(check.stdout)["issues"]})
        started = self.launch(*args)
        self.assertNotEqual(started.returncode, 0)
        self.assertIn("car-following model CC not supported", started.stderr)

    def test_microscopic_lane_queue(self):
        route = self.input / "car.xml"
        route.write_text('<routes><vehicle id="v" depart="0"><route edges="ab"/></vehicle></routes>')
        args = ["-n", self.net, "-r", route, "-e5", "--meso-lane-queue"]
        result = self.launch(*args, "--lanedata-output", "lanes.xml")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertNotIn("ignores", result.stderr)
        self.assertEqual(ET.parse(self.cwd / "lanes.xml").find(".//lane").get("id"), "ab_0")
        for extra in ([], ["--psim2.check-json"]):
            result = self.launch(*args, "--mesosim", *extra)
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("mesosim", result.stderr + result.stdout)

    def test_preflight_checks_shared_outputs_without_writing(self):
        add = self.input / "detectors.xml"
        loop = '<inductionLoop id="q" lane="ab_0" pos="5" file="out.xml"/>'
        mean = '<edgeData id="m" file="out.xml"/>'
        save = '<timedEvent type="SaveTLSProgram" source="absent" dest="out.xml"/>'
        for tags, flags, message in (
                (loop * 2, [], "Duplicate induction loop"),
                (loop + mean, [], "conflicts"),
                (mean, ["--summary-output", self.input / "out.xml"], "conflicts"),
                (save, [], "signal")):
            add.write_text("<additional>" + tags + "</additional>")
            args = ["-n", self.net, "-a", add, "-e1", *flags]
            before = set(self.cache.glob("*"))
            result = self.launch(*args, "--psim2.check-json")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(message, result.stdout)
            self.assertFalse((self.input / "out.xml").exists())
            self.assertEqual(before, set(self.cache.glob("*")))
            self.assertNotEqual(self.launch(*args).returncode, 0)

    def test_calibration_targets_are_not_traffic(self):
        extra = self.input / "control.xml"
        extra.write_text('<additional><calibrator id="count" edge="ab" pos="12">'
                         '<flow begin="0" end="10" vehsPerHour="3500"/></calibrator></additional>')
        args = ["-n", self.net, "-a", extra, "-e", "5", "--summary-output", "total.xml"]
        self.assertNotEqual(self.launch(*args).returncode, 0)
        result = self.launch(*args, "--psim2.allow-unsupported")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(ET.parse(self.cwd / "total.xml").getroot()[-1].get("loaded"), "0")

    def test_taxi_dispatch_is_not_silently_dropped(self):
        demand = self.input / "taxi.xml"
        demand.write_text('<routes><vehicle id="t" depart="0"><route edges="ab"/>'
                          '<param key="has.taxi.device" value="true"/></vehicle></routes>')
        args = ["-n", self.net, "-r", demand, "-e", "1"]
        result = self.launch(*args, "--psim2.allow-unsupported")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("has.taxi.device", result.stderr)
        for extra in ([], ["--psim2.check-json"]):
            strict = self.launch(*args, *extra)
            self.assertEqual(strict.returncode, 1)
            self.assertIn("has.taxi.device", strict.stdout + strict.stderr)

    def test_emergency_defaults(self):
        for value in ("decel", "7.2", "default", "bad"):
            with self.subTest(value=value):
                result = self.launch("-n", self.net, "-e", "1", "--default.emergencydecel", value,
                                     "--emergencydecel.warning-threshold", "2", "--time-to-teleport.bidi", "12")
                self.assertEqual(result.returncode == 0, value != "bad", result.stderr)

    def test_invalid_route_sources_and_models(self):
        demand = self.input / "invalid.rou.xml"
        for record, message in (
            ('<trip id="0" depart="0" fromJunction="missing" to="ab"/>', "Source junction 'missing' not known for trip '0'!"),
            ('<trip id="0" depart="0" fromTaz="missing" to="ab"/>', "Source taz 'missing' not known for trip '0'!"),
            ('<vType id="t" laneChangeModel="foo"/>', "Unknown lane change model 'foo' when parsing vType 't'"),
        ):
            with self.subTest(record=record):
                demand.write_text(f"<routes>{record}</routes>")
                result = self.launch("-n", self.net, "-r", demand)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(message, result.stderr)
        demand.write_text('<routes><vType id="t" laneChangeModel="JE2013"/></routes>')
        result = self.launch("-n", self.net, "-r", demand, "-e", "1")
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_departure_limits(self):
        for speed, extra, error in (("10.01", "", ""), ("10.05", "", "departure edge 'ab'"),
                                    ("10.05", 'speedFactor="1"', ""), ("56", "", "vehicle type 'c'")):
            with self.subTest(speed=speed, extra=extra):
                routes = self.input / "depart.xml"
                routes.write_text('<routes><vType id="c" speedFactor="1" speedDev="0"/>'
                                  f'<vehicle id="v" type="c" depart="0" departSpeed="{speed}" {extra}>'
                                  '<route edges="ab"/></vehicle></routes>')
                r = self.launch("-n", self.net, "-r", routes, "-e2")
                self.assertEqual(bool(r.returncode), bool(error), r.stderr)
                self.assertIn(error, r.stderr)
                if "edge" in error:
                    r = self.launch("-n", self.net, "-r", routes, "-e2", "--ignore-route-errors")
                    self.assertEqual(r.returncode, 0, r.stderr)

    def test_no_internal_junctions(self):
        net = ROOT / "examples/signal/road.net.xml"
        r = self.launch("-n", net, "-e1", "--no-internal-links")
        self.assertEqual(r.returncode, 0, r.stderr)
        for scene in self.cache.rglob("*.psim2"):
            self.assertNotIn("JUNC :", scene.read_text())

    def test_stop_lane_errors(self):
        net = ROOT / "examples/signal/road.net.xml"
        for lane, error in (("missing", "not known"), (":B1_0_0", "not downstream")):
            route = self.input / "stop.xml"
            route.write_text('<routes><vehicle id="v" depart="0"><route edges="A1B1 B1C1"/>'
                             f'<stop lane="{lane}" duration="4"/></vehicle></routes>')
            r = self.launch("-n", net, "-r", route, "-e1")
            self.assertNotEqual(r.returncode, 0)
            self.assertIn(error, r.stderr)

    def test_sublane_model_conflict(self):
        route = self.input / "conflict.xml"
        route.write_text('<routes><vType id="car" laneChangeModel="LC2013"/>'
                         '<vehicle id="v" depart="0" type="car"><route edges="ab"/></vehicle></routes>')
        r = self.launch("-n", self.net, "-r", route, "-e1", "--lateral-resolution", "0.5")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("not compatible with sublane", r.stderr)

    def test_millisecond_fcd(self):
        routes = self.input / "route.xml"
        routes.write_text('<routes><vehicle id="v" depart="0"><route edges="ab"/></vehicle></routes>')
        output = self.root / "out.xml"
        r = self.launch("-n", self.net, "-r", routes, "--step-length", ".001", "-e", ".005", "--fcd-output", output)
        self.assertEqual(r.returncode, 0, r.stderr)
        times = [step.get("time") for step in ET.parse(output).iter("timestep")]
        self.assertEqual(times, ["0.00" + str(i) for i in range(5)])

    def test_fcd_acceleration(self):
        routes = self.input / "route.xml"
        routes.write_text('<routes><vType id="c" sigma="0" speedDev="0" accel="2"/>'
                          '<vehicle id="v" type="c" depart="0" departSpeed="0"><route edges="ab"/></vehicle></routes>')
        output = self.root / "out.xml"
        args = ["-n", self.net, "-r", routes, "-e2", "--fcd-output", output]
        for option, expected in [([], [None, None]), (["--fcd-output.acceleration"], ["0.00", "2.00"])]:
            result = self.launch(*args, *option)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual([v.get("acceleration") for v in ET.parse(output).iter("vehicle")], expected)
        for mode in ("--lateral-resolution", "--lanechange.duration"):
            result = self.launch(*args, "--fcd-output.acceleration", mode, "1")
            self.assertNotEqual(result.returncode, 0)
            self.assertIn("discrete lane changes", result.stderr)

    def test_invalid_additional(self):
        net = ROOT / "examples/signal/road.net.xml"
        valid = '<phase duration="2" state="rrrrrrrrrrrr"/>'
        logic = '<tlLogic id="B1" type="static" programID="x">%s</tlLogic>'
        rerouter = '<rerouter id="a" edges="A1B1"/>'
        tests = [(logic % valid.replace('2"', '0"'), "is zero"),
                 (logic % valid.replace("/>", ' next="1"/>'), "Invalid nextPhase"),
                 (logic % (valid + valid.replace("rrr", "r")), "Mismatching phase"),
                 (logic % valid.replace('state="r', 'state="z'), "Illegal character"),
                 (logic % "", "duration of 0"), (logic % valid * 2, "Another logic"),
                 ('<tlLogic id="missing" offset="2"/>', "Attribute 'type'"),
                 ('<access lane="A1B1_0" pos="1"/>', "outside a stopping place"),
                 ('<busStop id="s" lane="A1B1_0" startPos="1" endPos="20">' +
                  '<access lane="B1A1_0" pos="2"/>' * 2 + '</busStop>', "Duplicate access"),
                 (rerouter * 2, "probably declared twice"),
                 ('<rerouter id="a" edges="A1B1"><interval begin="0" end="10">'
                  '<closingReroute id="B1C1" allow="bus,tram"/></interval></rerouter>', "Invalid character")]
        for xml, message in tests:
            with self.subTest(xml=xml):
                path = self.input / "invalid.xml"
                path.write_text("<additional>" + xml + "</additional>")
                r = self.launch("-n", net, "-a", path, "-e1")
                self.assertNotEqual(r.returncode, 0)
                self.assertIn(message, r.stderr)
        r = self.launch("-n", net, "-e1", "--device.rerouting.adaptation-interval", "-1")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("Negative value", r.stderr)

    def test_routing_initial_weights_without_a_weight_file(self):
        # The weights table is allocated only by the first WEIGHT record.
        # With none, initialize from the empty travel time and still route.
        scene = ROOT / "examples/signal"
        args = ["-n", scene / "road.net.xml", "-r", scene / "demand.rou.xml",
                "--device.rerouting.probability", "1", "--end", "70", "--no-step-log"]

        def trips(name, *flags):
            result = self.launch(*args, *flags, "--tripinfo-output", name)
            self.assertEqual(result.returncode, 0, result.stderr)
            return [row.attrib for row in ET.parse(self.cwd / name).iter("tripinfo")]

        baseline = trips("baseline.xml")
        self.assertCountEqual([row["id"] for row in baseline], ["north.0", "east.0", "east.1"])
        self.assertEqual(trips("init.xml", "--device.rerouting.init-with-loaded-weights"), baseline)

    def test_configuration(self):
        cfg = self.input / "road.sumocfg"
        cfg.write_text('<configuration><input><net-file value="road.net.xml"/><route-files value="missing.xml"/>'
                       '</input><time><end value="20"/></time></configuration>')
        for index in range(2):
            (self.cwd / f"r{index}.xml").write_text("<routes/>")
        r = self.launch("-c", cfg, "--route-files=r0.xml,r1.xml", "-b 2", "-e3", "--start", "--no-warnings=yes")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        self.assertEqual(sorted(p.name for p in self.cwd.iterdir()), ["r0.xml", "r1.xml"])

    def test_xml_stream_destinations(self):
        for token in ("stdout", "stderr"):
            result = self.launch("-n", self.net, "-e", "1", "--fcd-output", token, "--no-warnings")
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn("<fcd-export", getattr(result, token))
            self.assertFalse((self.cwd / token).exists())

    def test_append_files(self):
        (self.input / "first.xml").write_text("<routes/>")
        (self.cwd / "second.xml").write_text("<routes/>")
        cfg = self.input / "scenario.sumocfg"
        cfg.write_text('<configuration><input><net-file value="road.net.xml"/><route-files value="first.xml"/></input></configuration>')
        r = self.launch("-c", cfg, "+r", "second.xml", "+e", "2")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        r = self.launch("-c", cfg, "+r", "second.xml", "-r", "second.xml")
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("already set", r.stderr)

    def test_explicit_template_defaults(self):
        r = self.launch("-n", self.net, "-e1", "--time-to-teleport.highways=00:00:00",
                        "--routing-algorithm=dijkstra", "--mesosim=off", "--save-state.prefix=state")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        r = self.launch("-n", self.net, "-e1", "--time-to-teleport.highways=-0.0", "--weights.tls-penalty=-0.0")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        r = self.launch("-n", self.net, "-e1", "--save-state.prefix=custom", "--save-state.times=0")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        self.assertTrue((self.cwd / "custom_0.00.xml.gz").is_file())
        for opt in ("--routing-algorithm=astar", "--time-to-teleport.highways=0.5", "--weights.tls-penalty=1"):
            r = self.launch("-n", self.net, "-e1", opt)
            self.assertEqual(r.returncode, 1, r.stderr)
            self.assertIn("not implemented", r.stderr)

    def test_save_configuration_and_output_prefix(self):
        nested = self.cwd / "saved"
        nested.mkdir()
        (self.cwd / "001").mkdir()
        (self.input / "first.xml").write_text("<routes/>")
        (self.cwd / "two & more.xml").write_text("<routes/>")
        cfg = self.input / "base.sumocfg"
        cfg.write_text('<configuration><input><net-file value="road.net.xml"/><route-files value="first.xml"/>'
                       '</input></configuration>')
        saved = nested / "run.sumocfg"
        args = ["-c", cfg, "+r", "two & more.xml", "--output-prefix", "001/",
                "--tripinfo-output", "trip.xml.gz", "--end", "2", "--save-configuration"]
        r = self.launch(*args, saved)
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        self.assertFalse(self.cache.exists())
        doc = ET.parse(saved)
        self.assertEqual(doc.find("input/route-files").get("value"), "../../config/first.xml,../two%20&%20more.xml")
        self.assertEqual(doc.find("output/tripinfo-output").get("value"), "../trip.xml.gz")
        self.assertIsNone(doc.find(".//save-configuration"))
        r = self.launch("-c", saved)
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        with gzip.open(self.cwd / "001/trip.xml.gz") as f:
            self.assertEqual(ET.parse(f).getroot().tag, "tripinfos")
        for relative in (False, True):
            r = self.launch("-n", self.net, "--save-configuration", saved,
                            "--save-configuration.relative=" + str(relative))
            self.assertEqual(r.returncode, 0, r.stderr)
            value = ET.parse(saved).find("input/net-file").get("value")
            self.assertEqual(Path(value).is_absolute(), not relative)
            self.assertEqual((nested / value).resolve(), self.net)
        r = self.launch("-n", self.net, "--save-configuration", "-")
        self.assertEqual(ET.fromstring(r.stdout).tag, "sumoConfiguration")
        r = self.launch("-n", self.net, "-e1", "--output-prefix", "001/", "--tripinfo-output", "stdout")
        self.assertIn("<tripinfos", r.stdout)
        r = self.launch("-n", self.net, "-e1", "--output-prefix", "xTIME_", "--tripinfo-output", "dated.xml.gz")
        self.assertEqual(r.returncode, 0, r.stderr)
        dated, = self.cwd.glob("*dated.xml.gz")
        self.assertRegex(dated.name, r"^x\d{4}(-\d{2}){5}_dated\.xml\.gz$")

    def test_unavailable_additional_output(self):
        add = self.input / "requests.xml.gz"
        with gzip.open(add, "wt") as f:
            f.write('<additional><edgeData id="d" file="weights.xml"/><inductionLoop id="a" lane="ab_0" '
                    'pos="10" file="loops.xml"/><inductionLoop id="b" lane="ab_0" pos="20" file="loops.xml"/>'
                    '<e3Detector id="e" file="e3.xml"><detEntry lane="ab_0" pos="5"/><detExit lane="ab_0" '
                    'pos="90"/></e3Detector><timedEvent type="SaveTLSStates" source="t" dest="tls.xml"/>'
                    '<instantInductionLoop id="n" lane="ab_0" pos="30" file="NUL"/><WAUT refTime="0" id="w" '
                    'startProg="0"><wautSwitch time="10" to="off"/></WAUT><vaporizer id="ab" from="0" end="5"/>'
                    '</additional>')
        args = ["-n", self.net, "-a", add, "-e1"]
        strict = self.launch(*args, "--no-warnings")
        self.assertEqual(strict.returncode, 1)
        self.assertIn("requested additional outputs are not implemented: e3Detector (1), "
                      "timedEvent (1); additional elements are not implemented: "
                      "WAUT (1), vaporizer (1).", strict.stderr)
        discarded = self.input / "discarded.add.xml"
        discarded.write_text('<additional><inductionLoop id="q" lane="ab_0" pos="40" file="NUL"/></additional>')
        r = self.launch("-n", self.net, "-a", discarded, "-e1")
        self.assertEqual((r.returncode, r.stderr), (0, ""))
        allow = self.launch(*args, "--psim2.allow-unsupported")
        self.assertEqual(allow.returncode, 0, allow.stderr)
        self.assertEqual({row.get("id") for row in ET.parse(self.input / "loops.xml").findall("interval")}, {"a", "b"})
        self.assertEqual(allow.stderr.count("Warning:"), 1)
        quiet = self.launch(*args, "--psim2.allow-unsupported", "--no-warnings")
        self.assertEqual((quiet.returncode, quiet.stderr), (0, ""))

    def test_large_loop_list_and_cache_targets(self):
        add = self.input / "loops.add.xml"
        count = 800
        add.write_text("<additional>" + "".join(
            f'<e1Detector id="loop{i}" lane="ab_0" pos="20" period="1" file="events.xml"/>'
            for i in range(count)) + "</additional>")
        for prefix in ("a-", "b-"):
            p = self.launch("-n", self.net, "-a", add, "-e", "1", "--output-prefix", prefix)
            self.assertEqual(p.returncode, 0, p.stderr)
            output = self.input / (prefix + "events.xml")
            self.assertEqual(len(ET.parse(output).findall("interval")), count)

    def test_schedule_selection(self):
        common = ["-n", self.net, "-e1", "--psim2.lc-color"]
        self.assertEqual(self.launch(*common).returncode, 0)
        self.assertIn("conflicting lane change schedules", self.launch(*common, "--psim2.sumo-order").stderr)

    def test_preflight_rejects_conflicting_options_before_conversion(self):
        cases = [
            (["--psim2.lc-color", "--psim2.sumo-order"], "conflicting lane change schedules"),
            (["-b3", "-e2"], "--end"),
            (["--lanechange.duration", "2", "--lateral-resolution", "0.5"], "lateral-resolution"),
            (["--device.rerouting.adaptation-interval", "-1"], "adaptation-interval"),
        ]
        for args, message in cases:
            for mode in (["--psim2.check-json"], []):
                with self.subTest(args=args, mode=mode):
                    p = self.launch("-n", self.net, *args, *mode)
                    self.assertEqual(p.returncode, 1)
                    self.assertIn(message, p.stdout + p.stderr)
        self.assertFalse(self.cache.exists())
        p = self.launch("-n", self.net, "-b3", "-e-1", "--lanechange.duration", "0",
                        "--lateral-resolution", "0.5", "--psim2.sumo-order", "--psim2.lc-color=false")
        self.assertEqual(p.returncode, 0, p.stderr)

    def test_policy(self):
        for args,code,word in [
            (["--made-up"], 1, "No option"), (["--mesosim"], 1, "not implemented"),
            (["--mesosim", "--psim2.allow-unsupported"], 0, "Warning:"),
            (["--verbose", "--no-warnings", "off"], 0, "Warning:"),
            (["--no-step-log=invalid"], 1, "invalid"), (["-b0", "--begin=2"], 1, "already set"),
        ]:
            r = self.launch("-n", self.net, *args)
            self.assertEqual(r.returncode, code, r.stderr)
            self.assertIn(word, r.stderr)
        # sumo accepts GUI-only and console-quieting options without a message. psim2 already complies.
        # The rerouting thread count only sets sumo's own parallelism.
        r = self.launch("-n", self.net, "--start", "--window-size", "800,600", "--no-step-log", "--duration-log.disable",
                        "--device.rerouting.threads", "4")
        self.assertEqual((r.returncode, r.stderr), (0, ""))

    def test_static_check_is_exhaustive_and_does_not_run(self):
        import json

        extra = self.input / "extra.xml"
        extra.write_text('<additional><WAUT/><vaporizer/><laneAreaDetector file="out.xml"/>'
                         '<tlLogic id="t" type="NEMA"/><unknown/></additional>')
        self.net.write_text(NETWORK.replace('type="dead_end"', 'type="unhandled"'))
        demand = self.input / "demand.xml"
        demand.write_text('<routes><vType id="bad" carFollowModel="unknownCF" lcOpposite="1" bad="2"/>'
                          '<vType id="other"><carFollowing-otherCF/></vType><alien/>'
                          '<route id="broken" edges="ab missing_edge"/><personFlow begin="triggered"/></routes>')
        cfg = self.input / "all.sumocfg"
        cfg.write_text('<configuration><input><net-file value="road.net.xml"/>'
                       '<additional-files value="extra.xml,missing.xml"/><route-files value="demand.xml"/></input>'
                       '<output><save-configuration value="never.xml"/><unknown1 value="true"/>'
                       '<unknown2 value="2"/><mesosim value="true"/></output></configuration>')
        r = self.launch("-c", cfg, "--psim2.check-json", "--psim2.allow-unsupported")
        self.assertEqual(r.returncode, 1, r.stderr)
        report = json.loads(r.stdout)
        self.assertFalse(report["ok"])
        issues = {issue["name"] for issue in report["issues"]}
        for key in ("unhandled", "unknownCF", "otherCF", "unknown1", "unknown2", "mesosim", "alien",
                    "lcOpposite", "bad", "laneAreaDetector", "WAUT", "unknown", "NEMA", "vaporizer",
                    "additional-files", "missing_edge", "personFlow"):
            self.assertIn(key, issues)
        self.assertFalse(self.cache.exists())
        self.assertFalse((self.input / "never.xml").exists())
        self.net.write_text(NETWORK)
        r = self.launch("-n", self.net, "--psim2.check", "--remote-port", "12345", "--fcd-output", "never.xml")
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("passed", r.stdout)
        self.assertFalse(self.cache.exists())
        self.assertFalse((self.cwd / "never.xml").exists())

    def test_include_relative_outputs_cycle_and_cache(self):
        sub = self.input / "sub"
        sub.mkdir()
        add = self.input / "additional.xml"
        add.write_text('<additional><include href="sub/device.xml"/></additional>')
        included = sub / "device.xml"
        for name in ("first", "second"):
            included.write_text(f'<additional><inductionLoop id="{name}" lane="ab_0" pos="10" '
                                'file="measure.xml"/></additional>')
            r = self.launch("-n", self.net, "-a", add, "-e1")
            self.assertEqual(r.returncode, 0, r.stderr)
            self.assertEqual(ET.parse(sub / "measure.xml").find("interval").get("id"), name)
        self.assertEqual(len(list(self.cache.glob("*.psim2"))), 2)
        included.write_text('<additional><include href="../additional.xml"/></additional>')
        for mode in ([], ["--psim2.check"]):
            r = self.launch("-n", self.net, "-a", add, "-e1", *mode)
            self.assertEqual(r.returncode, 1)
            self.assertIn("cyclic", r.stdout + r.stderr)

    def test_warnings_at_every_run(self):
        """what the conversion had to say is repeated when its result comes from the cache"""
        back = """<edge id="ba" from="b" to="a"><lane id="ba_0" index="0" speed="10" length="100" shape="100,0 0,0"/></edge><junction id="a\""""
        self.net.write_text(NETWORK.replace('shape="0,0 100,0"/>', 'shape="0,0 100,0"><neigh lane="ba_0"/></lane>').replace('<junction id="a"', back))
        (self.input / "r.xml").write_text('<routes><person id="p" depart="0"><walk edges="ab"/></person></routes>')
        (self.input / "a.xml").write_text('<additional><rerouter id="r" edges="ab"><interval begin="0" end="9">'
                                          '<destProbReroute id="ab"/></interval></rerouter></additional>')
        seen = [self.launch("-n", self.net, "-r", self.input / "r.xml", "-a", self.input / "a.xml", "-e", "2") for _ in range(3)]
        for run in seen:
            self.assertEqual(run.returncode, 0, run.stderr)
            self.assertIn("overtaking on the opposite side", run.stderr)
            self.assertIn("walking persons keep theirs", run.stderr)
            self.assertEqual(run.stderr, seen[0].stderr)
        self.assertEqual(len(list(self.cache.glob("*.psim2"))), 1)

    def test_shared_cache(self):
        # Stage the real launcher. A test-only engine entry serializes simulations while
        # all eight independent launcher processes prepare the same cold conversion concurrently.
        tools = self.root / "tools"
        tools.mkdir()
        for filename in ("psim2-sumo", "sumo_launcher.py", "sumo_check.py", "sumo-options.tsv",
                         "psim2scen.py", "psim2net.py", "mapmatch.py", "signal_schedule.py"):
            shutil.copy2(ROOT / "tools" / filename, tools / filename)
        stage = self.root / "psim2"
        stage.mkdir()
        gate = stage / "psim2"
        gate.write_text("#!/usr/bin/env python3\nimport fcntl,sys,subprocess,os\n"
                        "with open(os.environ['TEST_SLOT'], 'a+') as lock:\n"
                        "    fcntl.flock(lock, fcntl.LOCK_EX)\n"
                        "    sys.exit(subprocess.call([os.environ['TEST_ENGINE'], *sys.argv[1:]]))\n")
        gate.chmod(0o755)
        def launch(_):
            env = dict(self.env, TEST_ENGINE=str(ROOT / "psim2/psim2"), TEST_SLOT=str(stage / "slot"))
            return subprocess.run([tools / "psim2-sumo", "-n", self.net, "-e", "2"], env=env,
                                  cwd=self.cwd, capture_output=True, text=True, timeout=30)
        with ThreadPoolExecutor(max_workers=8) as pool:
            for r in pool.map(launch, range(8)):
                self.assertEqual(r.returncode, 0, r.stderr)
        self.assertEqual(len(list(self.cache.glob("*.psim2"))), 1)
        self.assertFalse(any(self.cwd.iterdir()))
        old = next(self.cache.glob("*.psim2")).read_bytes()
        self.net.write_text(NETWORK.replace('speed="10"', 'speed="12"'))
        self.assertEqual(self.launch("-n", self.net, "-e", "2").returncode, 0)
        scenes = [p.read_bytes() for p in self.cache.glob("*.psim2")]
        self.assertEqual(len(set(scenes)), 2)
        self.assertIn(old, scenes)


if __name__ == "__main__":
    unittest.main()
