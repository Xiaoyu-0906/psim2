"""Small scenes without random behaviour: signal rules, lane permissions, stops, closings and junction attributes.
In SUMO's processing order every car must move as in SUMO 1.28. One and four threads must write the same bytes."""
import os
from pathlib import Path
import statistics
import subprocess
import tempfile
import unittest

from test_measurements import LAUNCHER, SUMO, rows, same_state

STILL = 'sigma="0" speedDev="0"'
LOOPS = "".join(f'<inductionLoop id="{name}" lane="{lane}" pos="{pos}" freq="600" file="NUL"{extra}/>'
                for name, lane, pos, extra in (("near", "Wc_0", -8, ""), ("far", "Wc_0", -60, ""), ("side", "Sc_0", -10, ""),
                                               ("bus", "Nc_0", -30, ' vTypes="long"')))


def cross(folder, *options, lanes=2, kind='type="priority"'):
    """Four arms (N, E, S, W) that meet in the junction c; their lengths differ because chance decides between cars that arrive together."""
    arms = dict(N=(0, 291), E=(304, 0), S=(0, -283), W=(-300, 0))
    nodes = "".join(f'<node id="{k}" x="{x}" y="{y}"/>' for k, (x, y) in arms.items())
    edges = "".join(f'<edge id="{k}c" from="{k}" to="c" numLanes="{lanes}" speed="13.89" priority="{p}"/>'
                    f'<edge id="c{k}" from="c" to="{k}" numLanes="{lanes}" speed="13.89" priority="{p}"/>'
                    for k, p in zip("NESW", (1, 2, 1, 2)))
    (folder / "a.nod.xml").write_text(f'<nodes>{nodes}<node id="c" x="0" y="0" {kind}/></nodes>')
    (folder / "a.edg.xml").write_text(f"<edges>{edges}</edges>")
    convert(folder, "-n", "a.nod.xml", "-e", "a.edg.xml", "--no-turnarounds", *options)


def road(folder, middle="", lefthand=False, lanes=3):
    """beg - middle - end, one direction, with a way around the middle"""
    (folder / "a.nod.xml").write_text('<nodes><node id="a" x="0" y="0"/><node id="b" x="400" y="0"/><node id="c" x="800" y="0"/>'
                                      '<node id="d" x="1200" y="0"/><node id="e" x="600" y="200"/></nodes>')
    (folder / "a.edg.xml").write_text(
        f'<edges><edge id="beg" from="a" to="b" numLanes="{lanes}" speed="20"/>'
        f'<edge id="middle" from="b" to="c" numLanes="{lanes}" speed="20">{middle}</edge>'
        f'<edge id="end" from="c" to="d" numLanes="{lanes}" speed="20"/>'
        '<edge id="up" from="b" to="e" speed="13.89"/><edge id="down" from="e" to="c" speed="13.89"/></edges>')
    convert(folder, "-n", "a.nod.xml", "-e", "a.edg.xml", *(["--lefthand"] if lefthand else []))


def convert(folder, *arguments):
    subprocess.run([Path(SUMO).with_name("netconvert"), *arguments, "-o", "net.xml"], cwd=folder, check=True,
                   capture_output=True, timeout=30)


def flows(*items, types=""):
    """(name, route, vehicles per hour, further attributes)"""
    body = []
    for name, route, n, more in items:
        a = dict(type="car", begin=0, end=400, period=f"{3600 / n:.2f}", departLane="best", departSpeed="max")
        a.update(more)
        body.append(f'<flow id="{name}" {" ".join(f'{k}="{v}"' for k, v in a.items())}><route edges="{route}"/></flow>')
    return (f'<routes><vType id="car" {STILL}/><vType id="long" vClass="bus" length="12" {STILL}/>'
            f'<vType id="slow" {STILL} maxSpeed="8"/>{types}{"".join(body)}</routes>')


TRAFFIC = flows(("w", "Wc cE", 700, {}), ("e", "Ec cW", 400, {}), ("s", "Sc cN", 260, {}), ("l", "Wc cN", 150, {}),
                ("n", "Nc cS", 60, {"type": "long"}), ("r", "Sc cE", 90, {}))


def program(rules, *attributes, phases=None, params=""):
    """An actuated program. States: 16 links, two lanes, no turnarounds."""
    phases = phases or ('<phase duration="30" minDur="6" maxDur="45" state="{main}"/><phase duration="4" state="{stop}"/>'
                        '<phase duration="20" minDur="5" maxDur="30" state="{side}"/><phase duration="4" state="{halt}"/>')
    return f'<tlLogic id="c" type="actuated" programID="rules" offset="0" {" ".join(attributes)}>{params}{phases}{rules}</tlLogic>'


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestSumoCases(unittest.TestCase):
    def positions(self, folder, name, binary, options):
        run = subprocess.run([binary, "-n", "net.xml", "-r", "cars.xml", *(["-a", "add.xml"] if (folder / "add.xml").exists() else []),
                              "--end", "480", "--fcd-output", name + ".xml", "--no-step-log", *options], cwd=folder,
                             capture_output=True, text=True, timeout=120, env=dict(os.environ, PSIM2_CACHE_DIR=str(folder / "cache")))
        self.assertEqual(run.returncode, 0, f"{name}: {run.stderr[-1500:]}")
        return folder / (name + ".xml")

    def compare(self, build, cars, additional="", *options, at_least=4000):
        """Returns SUMO's rows."""
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            build(folder)
            (folder / "cars.xml").write_text(cars)
            if additional:
                (folder / "add.xml").write_text(f"<additional>{self.fill(folder, additional)}</additional>")
            expected = rows(self.positions(folder, "sumo", SUMO, options))
            data = rows(self.positions(folder, "order", LAUNCHER, [*options, "--psim2.sumo-order"]))
            self.assertGreater(len(expected), at_least)
            for a, b in zip(expected, data):
                if not same_state(a, b):
                    self.assertEqual(a, b)
            self.assertEqual(len(expected), len(data))
            one = self.positions(folder, "one", LAUNCHER, [*options, "--threads", "1"]).read_bytes()
            four = self.positions(folder, "four", LAUNCHER, [*options, "--threads", "4"]).read_bytes()
            self.assertEqual(one, four)
            return expected

    @staticmethod
    def fill(folder, additional):
        """the states of the guessed program: {main}, {stop}, {side}, {halt}"""
        states = [p.get("state") for tag, p in ((t, a) for t, a in rows(folder / "net.xml")) if tag == "phase"]
        if len(states) >= 4 and "{main}" in additional:
            main = max(states, key=lambda s: s.count("G"))
            side = max((s for s in states if s != main), key=lambda s: sum(a in "rR" and b in "Gg" for a, b in zip(main, s)))
            yellow = lambda s: s.replace("G", "y").replace("g", "y")
            additional = additional.format(main=main, side=side, stop=yellow(main), halt=yellow(side))
        return additional

    # ---------------------------------------------------------------- traffic lights
    def lights(self, additional, *options, cars=TRAFFIC):
        return self.compare(lambda f: cross(f, "--tls.set", "c"), cars, additional, *options)

    def test_signal_conditions(self):
        """conditions with detectors, time and arithmetic; assignments; functions"""
        rules = ('<condition id="waiting" value="z:near &lt; 3 or (z:side &gt; 8 and g:0 &lt;= 20)"/>'
                 '<condition id="due" value="waiting and long:4"/>'
                 '<condition id="memory" value="0"/>'
                 '<assignment id="memory" check="a:side" value="memory + 1"/>'
                 '<function id="long" nArgs="1"><assignment id="$0" check="1" value="$1 &lt; 5 or memory &gt; 12"/></function>')
        phases = ('<phase duration="30" minDur="6" maxDur="45" state="{main}" next="1 3" finalTarget="due"/>'
                  '<phase duration="4" state="{stop}"/>'
                  '<phase duration="20" minDur="5" maxDur="30" state="{side}" earlyTarget="z:near &gt; 0"/><phase duration="4" state="{halt}"/>')
        self.lights(LOOPS + program(rules, phases=phases))

    def test_signal_detectors(self):
        """own loops, detector length, jam threshold, vehicle types and different gaps"""
        params = "".join(f'<param key="{k}" value="{v}"/>' for k, v in
                         (("Wc_0", "far"), ("Nc_0", "bus"), ("max-gap", 2.5), ("max-gap:Wc_1", 4), ("detector-gap", 1.5),
                          ("detector-length", 3), ("jam-threshold", 12), ("jam-threshold:Ec_0", 5), ("vTypes", "car long"),
                          ("passing-time", 1.8), ("linkMaxDur:0", 25), ("inactive-threshold", 40)))
        for options in ((), ("--tls.actuated.jam-threshold", "20", "--tls.actuated.detector-length", "2")):
            with self.subTest(options=options):
                self.lights(LOOPS + program("", params=params if not options else ""), *options)

    def test_signal_coordination(self):
        """phases with an earliest and a latest end in a common cycle"""
        phases = ('<phase duration="30" minDur="6" maxDur="60" earliestEnd="25" latestEnd="40" state="{main}"/><phase duration="4" state="{stop}"/>'
                  '<phase duration="20" minDur="5" maxDur="40" earliestEnd="62" latestEnd="70" state="{side}"/><phase duration="4" state="{halt}"/>')
        params = '<param key="coordinated" value="true"/><param key="cycleTime" value="80"/>'
        self.lights(program("", phases=phases, params=params))

    def test_signal_overrides(self):
        """phase limits that a condition computes"""
        phases = ('<phase duration="30" minDur="-1" maxDur="-1" state="{main}"/><phase duration="4" state="{stop}"/>'
                  '<phase duration="20" minDur="5" maxDur="30" state="{side}"/><phase duration="4" state="{halt}"/>')
        rules = '<condition id="minDur:0" value="5 + 3 * (z:side &gt; 10)"/><condition id="maxDur:0" value="20 + 15 * (z:side &gt; 10)"/>'
        self.lights(LOOPS + program(rules, phases=phases))

    def test_dark_signals(self):
        """switched off, the junction works by its own rules (all-way stop: one car after the other, because chance decides
        between cars that have waited equally long)"""
        ways = ["Wc cE", "Sc cN", "Ec cW", "Nc cS", "Wc cN", "Sc cE", "Ec cS", "Nc cW", "Wc cS", "Sc cW", "Ec cN"]
        single = f'<routes><vType id="car" {STILL}/>' + "".join(
            f'<vehicle id="v{i}" type="car" depart="{5 * i}" departLane="{"best" if i % 2 else "allowed"}" departSpeed="max"><route edges="{ways[i % 11]}"/></vehicle>'
            for i in range(80)) + "</routes>"
        for kind in ("", 'rightOfWay="allwayStop"', 'rightOfWay="edgePriority"'):
            with self.subTest(kind=kind):
                build = lambda f: cross(f, "--tls.default-type", "static", kind=f'type="traffic_light" {kind}')
                off = '<tlLogic id="c" type="static" programID="off"/>'
                self.compare(build, single if "allway" in kind else TRAFFIC, off, "--time-to-teleport", "-1")

    # ---------------------------------------------------------------- lanes and stops
    def test_custom_vehicle_classes(self):
        # Enter on the right. Only the left lane continues through the middle
        # road for each custom class, so both route planning and changing matter.
        def build(folder):
            road(folder, '<lane index="0" disallow="custom1 custom2"/>', lanes=2)

        for vehicle_class in ("custom1", "custom2"):
            with self.subTest(vclass=vehicle_class):
                route = (f'<routes><vType id="c" vClass="{vehicle_class}" {STILL}/>'
                         '<vehicle id="probe" type="c" depart="0" departLane="0" departSpeed="10">'
                         '<route edges="beg middle end"/></vehicle></routes>')
                self.compare(build, route, "", "--time-to-teleport", "5", at_least=40)

    def test_lane_change_permissions(self):
        """changeLeft and changeRight, with traffic on the right and on the left"""
        ban = '<lane index="0" changeLeft="truck"/><lane index="1" changeRight="truck" changeLeft="truck passenger"/>'
        cars = flows(("a", "beg middle end", 900, {"departLane": 0}), ("b", "beg middle end", 300, {"type": "slow"}),
                     ("c", "beg up down end", 200, {}))
        for lefthand in (False, True):
            with self.subTest(lefthand=lefthand):
                self.compare(lambda f: road(f, ban, lefthand), cars)

    def test_acceleration_lane_and_stop_offset(self):
        def ramp(folder):
            (folder / "a.nod.xml").write_text('<nodes><node id="a" x="0" y="0"/><node id="r" x="200" y="-120"/><node id="b" x="500" y="0"/>'
                                              '<node id="c" x="750" y="0"/><node id="d" x="1100" y="0" type="priority"/><node id="e" x="1400" y="0"/>'
                                              '<node id="s" x="1100" y="-300"/><node id="n" x="1100" y="300"/></nodes>')
            (folder / "a.edg.xml").write_text(
                '<edges><edge id="main" from="a" to="b" numLanes="2" speed="25" priority="3"/><edge id="ramp" from="r" to="b" speed="19" priority="1"/>'
                '<edge id="merge" from="b" to="c" numLanes="3" speed="25" priority="3"><lane index="0" acceleration="true"/></edge>'
                '<edge id="on" from="c" to="d" numLanes="2" speed="25" priority="1"><stopOffset value="6" exceptions="bus"/></edge>'
                '<edge id="out" from="d" to="e" numLanes="2" speed="25" priority="1"/>'
                '<edge id="up" from="s" to="d" speed="13.89" priority="5"/><edge id="on2" from="d" to="n" speed="13.89" priority="5"/></edges>')
            (folder / "a.con.xml").write_text(
                '<connections><connection from="ramp" to="merge" fromLane="0" toLane="0"/><connection from="main" to="merge" fromLane="0" toLane="1"/>'
                '<connection from="main" to="merge" fromLane="1" toLane="2"/><connection from="merge" to="on" fromLane="1" toLane="0"/>'
                '<connection from="merge" to="on" fromLane="2" toLane="1"/></connections>')
            convert(folder, "-n", "a.nod.xml", "-e", "a.edg.xml", "-x", "a.con.xml")
        cars = flows(("m", "main merge on out", 900, {}), ("t", "main merge on out", 120, {"type": "long"}),
                     ("r", "ramp merge on out", 350, {}), ("u", "up on2", 200, {}))
        self.compare(ramp, cars)

    def test_bus_stop_without_overtaking_on_the_right(self):
        stop = '<busStop id="stop" lane="middle_1" startPos="100" endPos="140">{}</busStop>'
        cars = flows(("b", "beg middle end", 90, {"type": "long", "departLane": 1}), ("a", "beg middle end", 900, {"type": "x"}),
                     types=f'<vType id="x" {STILL} lcOvertakeRight="1"/>')
        cars = cars.replace('<route edges="beg middle end"/></flow>', '<route edges="beg middle end"/><stop busStop="stop" duration="20"/></flow>', 1)
        for parameter in ("", '<param key="allowOvertakeRight" value="false"/>'):
            with self.subTest(parameter=parameter):
                self.compare(road, cars, stop.format(parameter))

    def test_lane_change_attributes(self):
        """no speed adjustment for others, zeal to get to the front, cars that must cross two lanes"""
        for value in ("-1", "0", "0.5"):
            with self.subTest(lcCooperativeSpeed=value):
                types = f'<vType id="k" {STILL} lcCooperativeSpeed="{value}"/><vType id="z" {STILL} lcAssertive="1.5" lcSpeedGain="2" maxSpeed="15"/>'
                cars = flows(("a", "beg middle end", 1200, {"type": "k", "departLane": "free"}), ("b", "beg middle end", 500, {"type": "z"}),
                             ("c", "beg up down end", 600, {"type": "k", "departLane": 2}), types=types)
                self.compare(road, cars)

    def test_junction_attributes(self):
        """more room to the cars on the junction, distance to the stop line, a limit of the waiting time for one type"""
        types = (f'<vType id="g" {STILL} jmExtraGap="4"/><vType id="p" {STILL} jmStoplineCrossingGap="5"/>'
                 f'<vType id="t" {STILL} timeToTeleport="15"/>')
        cars = flows(("w", "Wc cE", 900, {}), ("e", "Ec cW", 700, {"type": "p"}), ("s", "Sc cN", 200, {"type": "g"}),
                     ("l", "Wc cN", 150, {"type": "g"}), ("n", "Nc cS", 300, {"type": "t"}), types=types)
        self.compare(cross, cars, "", "--time-to-teleport", "100")

    # ---------------------------------------------------------------- closings
    CLOSED = {
        "one after the other": '<interval begin="40" end="160"><closingLaneReroute id="middle_0"/><closingLaneReroute id="middle_1"/></interval>',
        "for some": '<interval begin="40" end="200"><closingLaneReroute id="middle_1" allow="bus taxi"/>'
                    '<closingLaneReroute id="middle_2" disallow="passenger"/></interval>',
    }

    def test_temporary_closings(self):
        """closings that overlap: a lane opens when the last one ends"""
        cars = flows(("a", "beg middle end", 1100, {"departLane": "free"}),
                     ("b", "beg middle end", 150, {"type": "long", "departLane": "free"}))
        second = '<rerouter id="B" edges="beg"><interval begin="100" end="260"><closingLaneReroute id="middle_1"/></interval></rerouter>'
        for name, first in self.CLOSED.items():
            for more in ("", second):
                for options in ((), ("--begin", "70")):
                    with self.subTest(first=name, second=bool(more), options=options):
                        self.compare(road, cars, f'<rerouter id="A" edges="beg">{first}</rerouter>{more}', *options)

    # ---------------------------------------------------------------- slopes and rerouters
    def test_slope(self):
        """KraussPS: less acceleration and a lower top speed uphill"""
        def hill(folder):
            nodes = "".join(f'<node id="{k}" x="{x}" y="0" z="{z}"/>' for k, x, z in (("a", 0, 0), ("b", 400, 0), ("c", 800, 40), ("d", 1200, 0)))
            (folder / "a.nod.xml").write_text(f"<nodes>{nodes}</nodes>")
            (folder / "a.edg.xml").write_text("<edges>" + "".join(
                f'<edge id="{e}" from="{f}" to="{t}" numLanes="2" speed="30"/>' for e, f, t in (("beg", "a", "b"), ("up", "b", "c"), ("down", "c", "d"))) + "</edges>")
            convert(folder, "-n", "a.nod.xml", "-e", "a.edg.xml")
        # (the slow vehicles stay in one lane: behind two equally slow vehicles, rounding would decide about a lane change)
        cars = flows(("a", "beg up down", 900, {"type": "ps"}), ("b", "beg up down", 300, {"type": "heavy", "departLane": 0}),
                     types=f'<vType id="ps" {STILL} carFollowModel="KraussPS"/>'
                           f'<vType id="heavy" {STILL} carFollowModel="KraussPS" maxSpeed="14" accel="1" lcSpeedGain="0"/>')
        self.compare(hill, cars)

    def test_rerouters(self):
        """a new route with its own stops; a street that is passed within one second; cars that know the travel times"""
        around = ('<route id="around" edges="beg up down end"><stop lane="up_0" endPos="60" duration="12"/><stop lane="down_0" endPos="40" until="150" duration="3"/></route>')
        rerouter = '<rerouter id="A" edges="{}"><interval begin="{}" end="400">{}</interval></rerouter>'
        cars = flows(("a", "beg middle end", 500, {}), ("b", "beg middle end", 100, {"type": "long", "departLane": 0}))
        with self.subTest("stops"):
            self.compare(road, cars, around + rerouter.format("beg", 30, '<routeProbReroute id="around" probability="1"/>'))

        def short(folder):
            nodes = "".join(f'<node id="{k}" x="{x}" y="{y}"/>' for k, x, y in (("a", 0, 0), ("b", 400, 0), ("t", 406, 0), ("c", 800, 0), ("d", 1200, 0), ("e", 600, 200)))
            (folder / "a.nod.xml").write_text(f"<nodes>{nodes}</nodes>")
            (folder / "a.edg.xml").write_text("<edges>" + "".join(
                f'<edge id="{e}" from="{f}" to="{t}" numLanes="{n}" speed="{s}"/>' for e, f, t, n, s in
                (("beg", "a", "b", 2, 25), ("tiny", "b", "t", 2, 25), ("middle", "t", "c", 2, 20), ("up", "t", "e", 1, 14), ("down", "e", "c", 1, 14), ("end", "c", "d", 2, 20))) + "</edges>")
            (folder / "a.con.xml").write_text("<connections>" + "".join(
                f'<connection from="tiny" to="{to}" fromLane="{f}" toLane="{l}"/>' for to, f, l in (("middle", 0, 0), ("middle", 1, 1), ("up", 1, 0))) + "</connections>")
            convert(folder, "-n", "a.nod.xml", "-e", "a.edg.xml", "-x", "a.con.xml")
        for change in ('<routeProbReroute id="turn"/>', '<destProbReroute id="terminateRoute" probability="0.5"/><destProbReroute id="keepDestination" probability="0.5"/>'):
            with self.subTest(change):
                self.compare(short, flows(("a", "beg tiny middle end", 400, {}), ("b", "beg tiny up down end", 100, {"type": "long"})),
                             '<route id="turn" edges="tiny up down end"/>' + rerouter.format("tiny", 60, change), at_least=1000)
        with self.subTest("routing device"):
            types = f'<vType id="g" {STILL}><param key="has.rerouting.device" value="true"/></vType><vType id="snail" {STILL} maxSpeed="1.5"/>'
            self.compare(self.three_ways, flows(("x", "way1", 30, {"type": "snail"}), ("a", "beg way0 end", 300, {"type": "g"}), ("b", "beg way0 end", 300, {}), types=types),
                         rerouter.format("beg", 0, '<closingReroute id="way0" disallow="all"/>'), "--device.rerouting.pre-period", "0", "--ignore-route-errors")

    @staticmethod
    def three_ways(folder):
        """beg - way0, way1 or way2 - end; the second is the shortest"""
        nodes = "".join(f'<node id="{k}" x="{x}" y="{y}"/>' for k, x, y in
                        (("a", 0, 0), ("b", 400, 0), ("c", 800, 0), ("d", 1200, 0), ("m0", 600, 60), ("m1", 600, 0), ("m2", 600, -80)))
        (folder / "a.nod.xml").write_text(f"<nodes>{nodes}</nodes>")
        (folder / "a.edg.xml").write_text(
            '<edges><edge id="beg" from="a" to="b" numLanes="2" speed="14"/><edge id="end" from="c" to="d" numLanes="2" speed="14"/>'
            + "".join(f'<edge id="way{i}" from="b" to="c" speed="14" shape="400,0 600,{y} 800,0"/>' for i, y in enumerate((60, 0, -80))) + "</edges>")
        (folder / "a.con.xml").write_text("<connections>" + "".join(
            f'<connection from="beg" to="way{i}" fromLane="{lane}" toLane="0"/>' for i in range(3) for lane in range(2)) + "</connections>")
        convert(folder, "-n", "a.nod.xml", "-e", "a.edg.xml", "-x", "a.con.xml")

    # ---------------------------------------------------------------- the place inside the lane
    def test_slow_lane_changes(self):
        """changes that take seconds and end only just before the lane does"""
        cars = flows(("a", "beg middle end", 900, {"departLane": "free"}), ("b", "beg middle end", 200, {"type": "slow", "departLane": 1}),
                     ("c", "beg up down end", 500, {"type": "z", "departLane": 2, "departPos": 250, "departSpeed": 0}),
                     types=f'<vType id="z" {STILL} lcMaxSpeedLatStanding="0"/>')
        for duration in ("2", "5"):
            with self.subTest(duration=duration):
                self.compare(road, cars, "", "--lanechange.duration", duration)

    def test_fine_lateral_model(self):
        """alignment, pushing, late reactions, cars that are moved on after a jam; the direction of a car while it moves sideways"""
        types = (f'<vType id="k" {STILL} latAlignment="compact" lcPushy="0.5" minGapLat="0.3" lcCooperativeSpeed="-1"/>'
                 f'<vType id="z" {STILL} latAlignment="left" actionStepLength="2" lcSpeedGain="2"/>'
                 f'<vType id="m" vClass="motorcycle" {STILL} latAlignment="arbitrary" maxSpeed="18"/>')
        items = [("a", "beg middle end", 900, {"departLane": "free"}), ("k", "beg middle end", 400, {"type": "k", "departLane": "free"}),
                 ("m", "beg middle end", 250, {"type": "m", "departLane": 0}), ("z", "beg up down end", 400, {"type": "z", "departLane": 2})]
        self.compare(road, flows(*items, types=types), "", "--lateral-resolution", "0.8", "--time-to-teleport", "20")
        items = [("a", "Wc cE", 700, {}), ("b", "Ec cW", 500, {"type": "k"}), ("c", "Sc cW", 250, {"type": "m"}), ("d", "Nc cE", 200, {"type": "z"}), ("e", "Wc cN", 200, {})]
        for lefthand in ((), ("--lefthand",)):
            with self.subTest(lefthand=lefthand):
                self.compare(lambda f: cross(f, *lefthand), flows(*items, types=types), "", "--lateral-resolution", "0.6", "--time-to-teleport", "40")

    def test_drift_inside_the_lane(self):
        """lcSigma moves cars sideways, also when whole lanes are used"""
        cars = f'<routes><vType id="d" {STILL} lcSigma="0.5"/><vehicle id="v" type="d" depart="0"><route edges="beg middle end"/></vehicle></routes>'
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            road(folder)
            (folder / "cars.xml").write_text(cars.replace('depart="0"', 'depart="0" departSpeed="4"').replace('lcSigma', 'maxSpeed="4" lcSigma'))
            spread = {name: statistics.pstdev(float(a["y"]) for tag, a in rows(self.positions(folder, name, binary, [])) if tag == "vehicle")
                      for name, binary in (("sumo", SUMO), ("own", LAUNCHER))}
        self.assertGreater(spread["sumo"], 0.05)
        self.assertLess(abs(spread["own"] / spread["sumo"] - 1), 0.4, spread)

    # ---------------------------------------------------------------- pedestrians
    @staticmethod
    def people(*items):
        """(name, walk, seconds between two, further attributes)"""
        flow = "".join(f'<personFlow id="{name}" type="ped" begin="0" end="300" period="{period}" {more}><walk edges="{walk}"/></personFlow>'
                       for name, walk, period, more in items)
        return f'<vType id="ped" vClass="pedestrian" speedDev="0"/>{flow}</routes>'

    def test_pedestrians_at_crossings(self):
        """who waits at a crossing with and without priority"""
        people = self.people(("n", "Nc cS", 9, ""), ("s", "Sc cN", 11, 'departPos="250"'), ("e", "Ec cN", 13, 'departPos="280"'), ("w", "Wc cS", 17, 'departPos="270"'))
        for priority in ("true", "false"):
            with self.subTest(priority=priority):
                def build(folder):
                    (folder / "a.con.xml").write_text("<connections>" + "".join(
                        f'<crossing node="c" edges="{a}c c{a}" priority="{priority}"/>' for a in "NESW") + "</connections>")
                    cross(folder, "-x", "a.con.xml", "--sidewalks.guess", "--sidewalks.guess.min-speed", "1", "--walkingareas")
                self.compare(build, TRAFFIC.replace("</routes>", people), "", "--pedestrian.striping.dawdling", "0")

    def test_pedestrians_between_cars(self):
        """street and junction shared by all; cars at the side of their lane"""
        def shared(folder):
            cross(folder, "--walkingareas", "--default.lanewidth", "9", lanes=1)
        types = "".join(f'<vType id="{side}" {STILL} latAlignment="{side}"/>' for side in ("left", "right"))
        cars = flows(("a", "Wc cE", 250, {"type": "left", "departPosLat": "left"}), ("b", "Ec cW", 250, {"type": "right", "departPosLat": "right"}),
                     ("c", "Sc cE", 120, {"type": "left"}), ("d", "Nc cE", 120, {"type": "right"}), types=types)
        people = self.people(("n", "Nc cS", 9, 'departPos="200"'), ("s", "Sc cN", 11, 'departPos="200"'), ("e", "Ec cS", 13, 'departPos="220"'), ("w", "Wc cN", 17, 'departPos="220"'))
        self.compare(shared, cars.replace("</routes>", people), "", "--lateral-resolution", "0.8", "--pedestrian.striping.dawdling", "0")
        parked = ('<vehicle id="stop" type="car" depart="0" departPos="60" departPosLat="right"><route edges="beg"/><stop lane="beg_0" endPos="60" duration="200"/></vehicle>'
                  + self.people(("p", "beg middle end", 7, 'departPos="5"')))
        self.compare(road, flows().replace("</routes>", parked), "", "--pedestrian.striping.dawdling", "0")

    # ---------------------------------------------------------------- junctions and devices
    def test_advance_into_the_junction(self):
        for value in (0, 1):
            with self.subTest(jmAdvance=value):
                cars = TRAFFIC.replace('<vType id="car"', f'<vType id="car" jmAdvance="{value}"')
                self.compare(cross, cars, "", "--time-to-teleport", "-1")

    def test_vehicle_devices(self):
        """Devices that change traffic are refused, those that only write output are not."""
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            road(folder)
            for device, refused in (("bluelight", True), ("glosa", True), ("driverstate", True), ("toc", True), ("friction", True),
                                    ("tripinfo", False), ("example", False)):
                with self.subTest(device=device):
                    (folder / "cars.xml").write_text(f'<routes><vType id="t"><param key="has.{device}.device" value="true"/></vType>'
                                                     '<vehicle id="v" type="t" depart="0"><route edges="beg middle end"/></vehicle></routes>')
                    command = [LAUNCHER, "-n", "net.xml", "-r", "cars.xml", "--end", "2"]
                    run = subprocess.run(command, cwd=folder, capture_output=True, text=True, timeout=60)
                    self.assertEqual(run.returncode != 0, refused, run.stderr)
                    self.assertEqual(f"has.{device}.device" in run.stderr, refused, run.stderr)


if __name__ == "__main__":
    unittest.main()
