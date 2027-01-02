"""Exercise movement and reporting boundaries through the public SUMO entry point."""
from pathlib import Path
import subprocess
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_measurements import EXAMPLE, LAUNCHER, SUMO, compare, rows

NET = EXAMPLE.parent / "road.net.xml"
CAR = '<vType id="c" speedFactor="1" speedDev="0" sigma="0"/>'
AB = '<route edges="A1B1 B1C1"/>'
TRIPS = ["--tripinfo-output", "trips.xml"]
ROUTES = ["--vehroute-output", "routes.xml", "--vehroute-output.exit-times", "--vehroute-output.sorted"]


@unittest.skipUnless(SUMO, "SUMO 1.28 is required")
class TestEvents(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.d = Path(tmp.name).resolve()
        self.out = self.d / "four"

    def check(self, demand, flags, extra="", net=NET, end=120):
        path = self.d / "demand.xml"
        path.write_text("<routes>" + demand + "</routes>")
        return compare(self.d, ["-n", net, "-r", path, "-e", str(end)],
                       "<additional>" + extra + "</additional>", flags)

    def test_best_departure_after_source_and_next_edge_reopen(self):
        # A third edge exposes a stale continuation computed before reopening.
        route = '<route edges="A1B1 B1C1 C1C2"/>'
        demand = CAR + f'<vehicle id="v" type="c" depart="10" departLane="best">{route}</vehicle>'
        extra = """<rerouter id="r" edges="A1B1"><interval begin="0" end="20">
            <closingReroute id="A1B1" allow="authority"/>
            <closingReroute id="B1C1" allow="authority"/>
        </interval></rerouter>"""
        self.check(demand, [*TRIPS, "--device.rerouting.mode", "8", "--ignore-route-errors"], extra)
        self.assertEqual(rows(self.out / "trips.xml")[0][1]["depart"], "20.00")

    def test_all_riders_leave_at_the_parked_stop(self):
        # The service continues past the passengers' destination. A
        # one-step unload leaves people aboard until the wrong station.
        demand = ('<vType id="bus" vClass="bus" personCapacity="40" speedDev="0" sigma="0" boardingDuration=".5"/>'
                  '<vType id="p" vClass="pedestrian" speedDev="0"/>'
                  '<vehicle id="bus" type="bus" line="L" depart="0" departLane="0">'
                  '<route edges="A1B1 B1C1 C1C2"/><stop busStop="on" duration="12"/>'
                  '<stop busStop="off" duration="20" parking="true"/></vehicle>'
                  + ''.join(f'<person id="p{i}" type="p" depart="0" departPos="25">'
                            '<ride from="A1B1" busStop="off" lines="L"/></person>' for i in range(8)))
        stops = ('<busStop id="on" lane="A1B1_0" startPos="18" endPos="43"/>'
                 '<busStop id="off" lane="B1C1_0" startPos="28" endPos="55"/>')
        for step in ("1", "0.5", "0.2"):
            with self.subTest(step=step):
                folder = self.d / step
                folder.mkdir()
                source = folder / "routes.xml"
                source.write_text("<routes>" + demand + "</routes>")
                compare(folder, ["-n", NET, "-r", source, "-e", "200", "--step-length", step],
                        "<additional>" + stops + "</additional>", [*TRIPS, "--stop-output", "stops.xml"])
                a, b = ET.parse(folder / "four/stops.xml").iter("stopinfo")
                self.assertEqual((a.get("loadedPersons"), b.get("unloadedPersons")), ("8", "8"))
                passengers = list(ET.parse(folder / "four/trips.xml").iter("personinfo"))
                self.assertEqual({p.get("id") for p in passengers}, {f"p{i}" for i in range(8)})
                self.assertTrue(all(float(p.find("ride").get("arrival")) <= float(b.get("ended")) for p in passengers))

    def test_collision_removes_detector_occupant(self):
        vehicles = "".join(f'<vehicle id="{i}" depart="{t}" type="c">{AB}</vehicle>' for i, t in (("x", 0), ("y", 3)))
        extra = """<edgeData id="e" file="e.xml" period="10" excludeEmpty="true"/>
                   <laneData id="l" file="l.xml" excludeEmpty="true"/>
                   <inductionLoop id="q" lane="A1B1_0" pos="75" file="loop.xml"/>"""
        self.check(CAR + vehicles, [*ROUTES, "--collision.mingap-factor", "2.5", "--collision.action", "teleport"],
                   extra, end=90)
        self.assertIn("9.00 15.00", [v["exitTimes"] for tag, v in rows(self.out / "routes.xml") if tag == "route"])
        self.assertLess(float(rows(self.out / "loop.xml")[0][1]["occupancy"]), 5)
        self.assertTrue(any(v.get("teleported") == "1" for _, v in rows(self.out / "e.xml")))

    def test_teleport_records_both_exits(self):
        self.check(CAR + f'<vehicle id="x" depart="0" type="c">{AB}</vehicle>', [*ROUTES, "--time-to-teleport", "2"])
        self.assertEqual(ET.parse(self.out / "routes.xml").find(".//route").get("exitTimes"), "10.00 16.00")

    def test_fit_keeps_attributes_with_stop(self):
        stops = """<stop lane="B1C1_0" duration="7" endPos="40"/>
                   <stop lane="A1B1_0" duration="3" endPos="40" index="fit"/>"""
        self.check(CAR + f'<vehicle id="x" depart="0" type="c">{AB}{stops}</vehicle>', [*ROUTES, "--stop-output", "s.xml"])
        self.assertEqual([v["duration"] for tag, v in rows(self.out / "routes.xml") if tag == "stop"], ["3.00", "7.00"])

    def test_merge_after_leader_changes_lane(self):
        # Two approach lanes share one exit. Lane 1 has priority over lane 2.
        nodes = """<nodes>
            <node id="a" x="0" y="0"/><node id="b" x="120" y="0" type="priority"/>
            <node id="c" x="350" y="0" type="priority"/><node id="d" x="350" y="-240"/>
            <node id="e" x="600" y="0"/></nodes>"""
        edges = """<edges>
            <edge id="merge" from="a" to="b" numLanes="4" speed="36.11" length="120"/>
            <edge id="next" from="b" to="c" numLanes="3" speed="36.11" length="230"/>
            <edge id="exit" from="c" to="d" speed="30"/>
            <edge id="main" from="c" to="e" numLanes="2" speed="36.11"/></edges>"""
        links = ET.Element("connections")
        for source, target, pairs in (("merge", "next", enumerate([0, 1, 1, 2])),
                                      ("next", "exit", [(0, 0)]), ("next", "main", [(1, 0), (2, 1)])):
            for i, j in pairs:
                ET.SubElement(links, "connection", {"from": source, "to": target, "fromLane": str(i), "toLane": str(j)})
        (self.d / "nodes.xml").write_text(nodes)
        (self.d / "edges.xml").write_text(edges)
        ET.ElementTree(links).write(self.d / "links.xml")
        subprocess.run([Path(SUMO).with_name("netconvert"), "-n", "nodes.xml", "-e", "edges.xml",
                        "-x", "links.xml", "--no-turnarounds", "-o", "net.xml"],
                       cwd=self.d, capture_output=True, check=True, timeout=30)
        net = ET.parse(self.d / "net.xml")
        for i, state, response in [(1, "M", "0000"), (2, "m", "0010")]:
            net.find(f'connection[@from="merge"][@fromLane="{i}"]').set("state", state)
            net.find(f'junction[@id="b"]/request[@index="{i}"]').set("response", response)
        net.write(self.d / "net.xml")
        demand = """<vType id="c" sigma="0" speedDev="0" length="4.5" minGap="1" accel="2.8"/>
            <route id="turn" edges="merge next exit"/>
            <vehicle id="lead" type="c" route="turn" depart="0" departLane="1" departPos="35" departSpeed="30" speedFactor="1"/>
            <vehicle id="rear" type="c" route="turn" depart="0" departLane="3" departPos="15" departSpeed="30" speedFactor="1"/>"""
        self.check(demand, [*TRIPS, "--lanechange-output", "changes.xml", "--fcd-output", "f.xml",
                            "--statistic-output", "stat.xml"], net=self.d / "net.xml", end=50)
        changes = rows(self.out / "changes.xml")
        self.assertEqual([(a["id"], a["time"]) for _, a in changes[:2]], [("lead", "1.00"), ("rear", "1.00")])
        self.assertEqual(ET.parse(self.out / "stat.xml").find("safety").get("emergencyBraking"), "0")

    def test_tail_spans_many_short_lanes(self):
        # Retain every lane reminder until the rear of the truck has passed.
        self.check_short_lanes(18, 2, 32, 7)

    def test_many_lane_entries_in_one_step(self):
        # More than sixteen entries in one move must reach every device.
        self.check_short_lanes(25, 1, 5, 21)

    def check_short_lanes(self, count, length, vehicle_length, speed):
        lengths = [80] + [length] * count + [82]
        nodes = ET.Element("nodes")
        edges = ET.Element("edges")
        x = 0
        ids = []
        ET.SubElement(nodes, "node", id="n0", x="0", y="0", type="priority")
        for i, length in enumerate(lengths):
            x += length
            ids.append(f"e{i}")
            ET.SubElement(nodes, "node", id=f"n{i+1}", x=str(x), y="0", type="priority")
            ET.SubElement(edges, "edge", {"id": ids[-1], "from": f"n{i}", "to": f"n{i+1}",
                                         "numLanes": "1", "speed": str(speed)})
        ET.ElementTree(nodes).write(self.d / "nodes.xml")
        ET.ElementTree(edges).write(self.d / "edges.xml")
        subprocess.run([Path(SUMO).with_name("netconvert"), "-n", "nodes.xml", "-e", "edges.xml",
                        "--no-internal-links", "--no-turnarounds", "-o", "net.xml"],
                       cwd=self.d, capture_output=True, check=True, timeout=20)
        truck = CAR.replace('id="c"', f'id="c" length="{vehicle_length}" maxSpeed="{speed}"')
        truck += f'<vehicle id="t" type="c" depart="0" departSpeed="max"><route edges="{" ".join(ids)}"/></vehicle>'
        extra = '<edgeData id="all" period="2" excludeEmpty="true" file="edge.xml.gz"/>'
        extra += '<laneData id="lane" file="lane.xml"/>'
        extra += ''.join(f'<inductionLoop id="{e}" lane="{e}_0" pos="-0.1" file="loops.xml" period="4"/>'
                         for e in ids)
        self.check(truck, [*ROUTES, *TRIPS], extra, net=self.d / "net.xml", end=36)
        passed = sum(int(a["nVehContrib"]) for _, a in rows(self.out / "loops.xml") if a["id"] == "e0")
        self.assertEqual(passed, 1)
        contributing = {a["id"] for _, a in rows(self.out / "loops.xml") if int(a["nVehContrib"])}
        self.assertTrue(set(ids[:-1]).issubset(contributing))

    def test_two_stage_left_turn(self):
        # Green at the entrance, red at the second stop line inside the junction.
        net = ET.parse(NET)
        net.find("tlLogic").set("offset", "45")
        net.find('connection[@linkIndex="8"]').set("linkIndex2", "4")
        net.find('connection[@from=":B1_8"]').attrib.update(tl="B1", linkIndex="4")
        net.write(self.d / "two.net.xml")
        bike = CAR.replace('id="c"', 'id="c" vClass="bicycle"')
        self.check(bike + '<vehicle id="v" type="c" depart="0"><route edges="B0B1 B1A1"/></vehicle>',
                   TRIPS, net=self.d / "two.net.xml", end=110)
        self.assertEqual(rows(self.out / "trips.xml")[0][1]["arrival"], "109.00")

    def test_late_scaled_flow(self):
        self.check(CAR + f'<flow type="c" id="f" begin="0" end="42" number="6">{AB}</flow>',
                   [*TRIPS, "--scale", "2", "--begin", "15"], end=150)
        trips = rows(self.out / "trips.xml")
        self.assertEqual(len(trips), 7)
        self.assertEqual(trips[-1][1]["id"], "f.6")

    def test_interval_clock(self):
        data = """<additional>
          <edgeData id="unreachable" file="u.xml" begin="1.25" period="5"/>
          <edgeData id="relative" file="r.xml" speedThresholdRelative=".8" speedThreshold="0"/>
          <laneData id="shift" file="m.xml" period="2.25" trackVehicles="false"/>
        </additional>"""
        check = compare(self.d, ["-c", EXAMPLE, "-e", "18", "--step-length", ".5"], data)
        self.assertEqual(check["u.xml"][0], 0)
        self.assertGreater(check["m.xml"][0], 0)

    def test_precision_and_zero_speed(self):
        data = """<additional>
          <variableSpeedSign id="zero" lanes="A1B1_0"><step time="0" speed="0"/></variableSpeedSign>
          <edgeData id="m" file="m.xml" period=".05" edges="A1B1" excludeEmpty="defaults"/>
          <inductionLoop id="e" lane="A1B1_0" pos="6" file="e.xml" period=".05"/>
        </additional>"""
        compare(self.d, ["-c", EXAMPLE, "-e", ".5", "--step-length", ".005"], data)
        self.assertTrue(any(v.get("traveltime") == "inf" for _, v in rows(self.out / "m.xml")))
        self.assertEqual(rows(self.out / "e.xml")[0][1]["end"], "0.050")

    def test_subcentisecond_output(self):
        demand = CAR + """<vehicle id="car" type="c" depart="0" departSpeed="max" departPos="80">
                         <route edges="A1B1"/></vehicle>"""
        self.check(demand, [*TRIPS, *ROUTES, "--step-length", ".015", "--fcd-output", "f.xml",
                            "--summary-output", "s.xml", "--duration-log.disable"], end=2)
        self.assertEqual(rows(self.out / "trips.xml")[0][1]["arrival"], "0.405")
        self.assertEqual(rows(self.out / "routes.xml")[0][1]["departPos"], "80.000")

    def test_shared_bidirectional_lane(self):
        net = self.d / "shared.net.xml"
        net.write_text("""<net version="1.20">
          <edge id="in" from="l" to="r" bidi="out">
            <lane id="in_0" index="0" speed="13.89" width="4" length="100" shape="0,0 100,0"/>
          </edge>
          <edge id="out" from="r" to="l" bidi="in">
            <lane id="out_0" index="0" speed="13.89" width="4" length="100" shape="100,0 0,0"/>
          </edge>
          <junction id="l" type="dead_end" incLanes="out_0" intLanes="" x="0" y="0" shape="0,0"/>
          <junction id="r" type="dead_end" incLanes="in_0" intLanes="" x="100" y="0" shape="100,0"/>
        </net>""")
        demand = CAR.replace('id="c"', 'id="c" maxSpeed="5"') + """
          <vehicle id="first" type="c" depart="0" insertionChecks="none"><route edges="in"/></vehicle>
          <vehicle id="other" type="c" depart="0" insertionChecks="none"><route edges="out"/></vehicle>"""
        self.check(demand, [*TRIPS, "--lateral-resolution", "1", "--time-to-teleport.bidi", "3"], net=net, end=40)
        self.assertEqual([v["arrival"] for _, v in rows(self.out / "trips.xml")], ["13.00", "13.00"])

    def test_missing_sidewalk(self):
        # A missing origin removes the first walker. A missing later
        # sidewalk does not erase the walker who started on a valid lane.
        net = ET.parse(NET)
        net.find('edge[@id="B1C1"]/lane').set("disallow", "pedestrian")
        net.write(self.d / "walk.net.xml")
        demand = """<vType id="p" vClass="pedestrian" speedFactor="1" speedDev="0"/>
            <person id="origin" type="p" depart="0"><walk edges="B1C1"/></person>
            <person id="later" type="p" depart="0" departPos="82">
              <walk edges="A1B1 B1C1" arrivalPos="4"/>
            </person>"""
        self.check(demand, ["--ignore-route-errors", "--pedestrian.striping.dawdling", "0",
                            "--fcd-output", "f.xml"], net=self.d / "walk.net.xml", end=150)
        walkers = [v for tag, v in rows(self.out / "f.xml") if tag == "person"]
        self.assertEqual({v["id"] for v in walkers}, {"later"})
        self.assertIn("B1C1", {v["edge"] for v in walkers})

    def test_remove_gridlocked_keeps_distance_and_teleport(self):
        demand = CAR + f'<vehicle id="x" type="c" depart="0" departSpeed="max">{AB}</vehicle>'
        self.check(demand, [*TRIPS, "--time-to-teleport", "1", "--time-to-teleport.remove",
                            "--summary-output", "summary.xml", "--duration-log.disable"])
        self.assertEqual(rows(self.out / "trips.xml")[0][1]["routeLength"], "80.50")
        self.assertEqual(rows(self.out / "summary.xml")[-1][1]["teleports"], "1")

    def test_stop_inside_junction_does_not_move_departure(self):
        stop = '<stop lane=":B1_10_0" endPos="3" duration="4"/>'
        self.check(CAR + f'<vehicle id="x" type="c" depart="0">{AB}{stop}</vehicle>',
                   [*TRIPS, "--fcd-output", "f.xml"])
        self.assertEqual(ET.parse(self.out / "f.xml").find(".//vehicle").get("pos"), "5.10")

    def test_early_arrival_keeps_unvisited_route(self):
        self.check(CAR + f'<vehicle id="x" type="c" depart="0" arrivalEdge="0">{AB}</vehicle>',
                   [*ROUTES, "--vehroute-output.route-length"])
        route = ET.parse(self.out / "routes.xml").find(".//route")
        self.assertEqual(route.get("edges"), "A1B1 B1C1")
        self.assertEqual(route.get("exitTimes"), "6.00 -1")

    def test_repeated_stop_time_is_absolute(self):
        stop = '<stop lane="A1B1_0" endPos="45" duration="3" until="00:00:12"/>'
        flow = f'<flow id="f" type="c" begin="0" period="5" number="5">{AB}{stop}</flow>'
        self.check(CAR + flow, [*ROUTES, "-b", "5"])
        self.assertEqual([a["until"] for tag, a in rows(self.out / "routes.xml") if tag == "stop"],
                         ["17.00", "22.00", "27.00", "32.00"])

    def test_ballistic_stop_loss_and_step_output(self):
        self.check(CAR + f'<vehicle id="x" type="c" depart="0">{AB}</vehicle>',
                   [*TRIPS, "--step-length", ".5", "--step-method.ballistic"],
                   '<edgeData id="all" period="0" edges="A1B1" file="e.xml"/>', end=62)
        self.assertEqual(rows(self.out / "trips.xml")[0][1]["timeLoss"], "41.48")
        self.assertEqual(sum(tag == "interval" for tag, _ in rows(self.out / "e.xml")), 124)

    def test_first_parked_position(self):
        stop = '<stop lane="A1B1_0" endPos="42" duration="7" parking="true"/>'
        self.check(CAR + f'<vehicle id="x" type="c" depart="0">{AB}{stop}</vehicle>',
                   ["--fcd-output", "f.xml"], end=30)
        self.assertIn("95.20", {v["y"] for tag, v in rows(self.out / "f.xml") if tag == "vehicle"})

    def test_explicit_end_keeps_waiting_person(self):
        demand = CAR + f'''<vType id="p" vClass="pedestrian" speedDev="0" speedFactor="1"/>
            <vehicle id="x" type="c" line="L" depart="0">{AB}</vehicle>
            <person type="p" id="q" depart="1"><ride from="A1B1" to="B1C1" lines="other"/></person>'''
        self.check(demand, [*TRIPS, "--tripinfo-output.write-unfinished", "--person-summary-output", "people.xml",
                            "--duration-log.disable"],
                   end=101)
        self.assertEqual(rows(self.out / "people.xml")[-1][1]["waitingForRide"], "1")
        self.assertEqual(ET.parse(self.out / "trips.xml").find("personinfo").get("waitingTime"), "100.00")

    def test_unfinished_passenger_in_final_summary(self):
        demand = CAR + f'''<vType id="p" vClass="pedestrian" speedDev="0" speedFactor="1"/>
            <vehicle id="x" type="c" line="L" depart="0">{AB}</vehicle>
            <person id="q" type="p" depart="triggered"><ride from="A1B1" to="B1C1" lines="x"/></person>'''
        self.check(demand, [*TRIPS, "--vehroute-output", "routes.xml", "--vehroute-output.write-unfinished",
                            "--summary-output.period", "7", "--duration-log.disable",
                            "--person-summary-output", "p.xml"], end=51)
        final = rows(self.out / "p.xml")[-1][1]
        self.assertEqual((final["time"], final["riding"], final["ended"]), ("51.00", "0", "1"))
        self.assertEqual(ET.parse(self.out / "trips.xml").find("personinfo/ride").get("duration"), "51.00")

    def test_mixed_load_order_and_walk_destination(self):
        demand = CAR + f'''<vType id="p" vClass="pedestrian" speedFactor="1" speedDev="0"/>
            <vehicle id="v" type="c" depart="31">{AB}</vehicle>
            <person id="p" type="p" depart="40" departPos="-4">
              <walk edges="B0B1 B1B2" speed="1.5" arrivalPos="7"/>
            </person>'''
        self.check(demand, [*ROUTES, "--pedestrian.striping.dawdling", "0", "--duration-log.disable",
                            "--person-summary-output", "p.xml", "--summary-output", "s.xml"], end=135)
        steps = ET.parse(self.out / "p.xml").findall("step")
        self.assertEqual([steps[t].get("loaded") for t in (0, 30, 31, 40)], ["0", "0", "1", "1"])
        self.assertEqual(ET.parse(self.out / "routes.xml").find("person/walk").get("arrivalPos"), "7.00")

    def test_natural_end_closes_wait_after_final_step(self):
        demand = CAR + f'''<vType id="p" vClass="pedestrian" speedFactor="1" speedDev="0"/>
            <vehicle id="x" type="c" line="L" depart="0">{AB}</vehicle>
            <person type="p" id="q" depart="1"><ride from="A1B1" to="B1C1" lines="other"/></person>'''
        (self.d / "r.xml").write_text("<routes>" + demand + "</routes>")
        compare(self.d, ["-n", NET, "-r", self.d / "r.xml"], "<additional/>",
                [*TRIPS, "--duration-log.disable", "--person-summary-output", "p.xml"])
        last = rows(self.out / "p.xml")[-1][1]
        person = ET.parse(self.out / "trips.xml").find("personinfo")
        self.assertEqual(float(last["time"]), float(person.get("waitingTime")))

    def test_final_tripinfo_follows_person_route_closure(self):
        demand = CAR + f'''<vType id="p" vClass="pedestrian" speedFactor="1" speedDev="0"/>
            <vehicle id="x" type="c" line="L" depart="0">{AB}</vehicle>
            <person type="p" id="q" depart="1"><ride from="A1B1" to="B1C1" lines="other"/></person>'''
        self.check(demand, [*TRIPS, "--tripinfo-output.write-unfinished",
                            "--vehroute-output", "routes.xml", "--vehroute-output.write-unfinished"], end=32)
        self.assertEqual([k for k, _ in rows(self.out / "trips.xml")], ["personinfo", "ride", "tripinfo"])

    def test_rider_exits_before_vehicle_report(self):
        demand = CAR + f'''<vType id="p" vClass="pedestrian" speedFactor="1" speedDev="0"/>
            <vehicle id="x" type="c" line="L" depart="0">{AB}</vehicle>
            <person type="p" id="q" depart="triggered"><ride from="A1B1" to="B1C1" lines="x"/></person>'''
        self.check(demand, [*TRIPS, "--vehroute-output", "routes.xml"])
        self.assertEqual([r.tag for r in ET.parse(self.out / "routes.xml").getroot()], ["person", "vehicle"])

    def check_route_reading(self, horizon, leader, summary, tail="", count=3):
        first, second = self.d / "first.xml", self.d / "second.xml"
        first.write_text("<routes>" + CAR + f'''
            <vehicle id="other" type="c" depart="3"><route edges="C1B1 B1A1"/></vehicle>
            <vehicle id="local" type="c" depart="3" departPos="0">{AB}</vehicle>{tail}</routes>''')
        second.write_text(f'''<routes><vehicle id="through" type="c" depart="3"
                            departSpeed="10">{AB}</vehicle></routes>''')
        flags = ["--duration-log.disable", "--route-steps", horizon, *TRIPS, "--fcd-output", "f.xml"]
        if summary:
            flags.extend(["--summary-output", "s.xml", "--statistic-output", "stat.xml"])
        compare(self.d, ["-n", NET, "-r", f"{first},{second}", "-e", "90"], "<additional/>", flags)
        if summary:
            steps = ET.parse(self.out / "s.xml").findall("step")
            self.assertEqual(steps[0].get("loaded"), str(count) if horizon == "0" else "2")
            self.assertEqual(steps[3].get("loaded"), str(count))
            self.assertEqual(ET.parse(self.out / "stat.xml").find("vehicles").get("loaded"),
                             steps[-1].get("loaded"))
        in_lane = [v.get("id") for v in ET.parse(self.out / "f.xml").findall("./timestep[@time='3.00']/vehicle")
                   if v.get("lane") == "A1B1_0"]
        self.assertEqual(in_lane, [leader])

    def test_each_route_file_reads_one_past_the_initial_window(self):
        self.check_route_reading("200", "through", True)

    def test_route_order_does_not_require_summary_output(self):
        self.check_route_reading("1", "through", False)

    def test_load_all_preserves_file_order(self):
        self.check_route_reading("0", "local", True)

    def test_flow_beyond_cutoff_keeps_early_departure_order(self):
        self.check_route_reading("200", "through", True, f'<flow id="later" type="c" begin="96" end="106" period="5">{AB}</flow>')

    def test_flow_and_explicit_order_without_summary(self):
        self.check_route_reading("1", "through", False, f'<flow id="later" type="c" begin="70" number="1">{AB}</flow>')

    def test_read_ahead_counts_only_first_past_horizon(self):
        tail = "".join(f'<vehicle id="v{t}" type="c" depart="{t}">{AB}</vehicle>' for t in (93, 94))
        self.check_route_reading("1", "through", True, tail, 4)

    def test_read_all_counts_beyond_cutoff_without_departing(self):
        self.check_route_reading("0", "local", True, f'<vehicle id="late" type="c" depart="93">{AB}</vehicle>', 4)

    def test_simultaneous_arrivals_use_vehicle_order(self):
        a, b = self.d / "a.xml", self.d / "b.xml"
        a.write_text(f'<routes>{CAR}<vehicle id="x" type="c" depart="5">{AB}</vehicle></routes>')
        b.write_text('<routes><vehicle id="p" type="c" depart="5">'
                     '<route edges="C1B1 B1A1"/></vehicle></routes>')
        compare(self.d, ["-n", NET, "-r", f"{a},{b}", "-e", "90"], "<additional/>", TRIPS)
        trips = ET.parse(self.out / "trips.xml").findall("tripinfo")
        self.assertEqual([v.get("id") for v in trips], ["x", "p"])
        self.assertEqual(trips[0].get("arrival"), trips[1].get("arrival"))

    def test_probability_flow_precedes_fixed_flow_and_counts_only_when_due(self):
        # Probability one gives a deterministic runtime-generated vehicle.
        demand = CAR + f'''<flow id="a" type="c" begin="3" end="4" probability="1"
                       departSpeed="10">{AB}</flow>
            <flow id="b" type="c" begin="3" number="1" departPos="0">{AB}</flow>'''
        self.check(demand, [*TRIPS, "--summary-output", "s.xml", "--duration-log.disable"])
        steps = ET.parse(self.out / "s.xml").findall("step")
        self.assertEqual([steps[t].get("loaded") for t in (0, 2, 3)], ["0", "0", "2"])
        self.assertEqual(ET.parse(self.out / "trips.xml").find("tripinfo[@id='a.0']").get("depart"), "3.00")

    def test_flow_definition_order_and_due_repetitions(self):
        first, second = self.d / "a.xml", self.d / "b.xml"
        first.write_text("<routes>" + CAR + f'''
            <vehicle id="other" type="c" depart="3"><route edges="C1B1 B1A1"/></vehicle>
            <flow id="local" type="c" begin="3" period="20" number="2" departPos="0">{AB}</flow></routes>''')
        second.write_text(f'''<routes><flow id="through" type="c" begin="3" number="1"
                           departSpeed="10">{AB}</flow></routes>''')
        compare(self.d, ["-n", NET, "-r", f"{first},{second}", "-e", "90"], "<additional/>",
                ["--duration-log.disable", *TRIPS, "--summary-output", "s.xml", "--statistic-output", "stat.xml"])
        steps = ET.parse(self.out / "s.xml").findall("step")
        self.assertEqual([steps[t].get("loaded") for t in (0, 3, 22, 23)], ["1", "3", "3", "4"])
        self.assertEqual(ET.parse(self.out / "trips.xml").find("tripinfo[@id='through.0']").get("depart"), "3.00")

    def check_blocked_exit(self, threshold, memory, expected):
        demand = CAR.replace('id="c"', f'id="c" jmIgnoreKeepClearTime="{threshold}"') + f'''
            <vehicle id="lead" type="c" depart="0">
              <route edges="B1C1"/><stop lane="B1C1_0" endPos="8" duration="72"/>
            </vehicle>
            <vehicle id="follow" type="c" depart="38">{AB}</vehicle>'''
        path = self.d / "demand.xml"
        path.write_text("<routes>" + demand + "</routes>")
        run = subprocess.run([LAUNCHER, "--psim2.check", "-n", NET, "-r", path],
                             cwd=self.d, text=True, capture_output=True)
        self.assertEqual(run.returncode, 0, run.stderr + run.stdout)
        self.check(demand, [*TRIPS, "--waiting-time-memory", str(memory), "--fcd-output", "f.xml"], end=105)
        entry = next(t.get("time") for t in ET.parse(self.out / "f.xml").getroot() for v in t
                     if v.get("id") == "follow" and v.get("lane") != "A1B1_0")
        self.assertEqual(entry, expected)

    def test_keep_clear_disabled(self):
        self.check_blocked_exit(0, 100, "45.00")

    def test_keep_clear_until_accumulated_wait(self):
        self.check_blocked_exit(3, 100, "49.00")

    def test_keep_clear_with_one_step_memory(self):
        self.check_blocked_exit(3, 1, "75.00")
