"""Small paired observations with Eclipse SUMO 1.28.0. No downloaded city data."""
import json
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_city_context import intersection
from test_live_roads import fixture
from test_measurements import SUMO
from test_net_updates import LAUNCH, LIB, ROOT


def launch(command):
    proc = subprocess.run(list(map(str, command)), capture_output=True, text=True, timeout=90)
    if proc.returncode:
        raise RuntimeError(proc.stderr[-2200:])


def origin_queries(reference):
    """Run each engine in its own interpreter so their TraCI bindings cannot alias."""
    rows = json.loads(Path("jobs.json").read_text())
    if reference:
        import traci
        traci.start([str(SUMO), "-n", "roads.xml", "-r", "fleet.xml", "--no-step-log", "--seed", "77"])
        try:
            results = []
            for r in rows:
                stage = traci.simulation.findRoute(r["from"], r["to"], vType=r["type"],
                                                   departPos=r["departPos"], arrivalPos=r["arrivalPos"])
                results.append((stage.edges, stage.travelTime, stage.cost))
            Path("reference.json").write_text(json.dumps(results))
        finally:
            traci.close()
    else:
        import libsumo as api
        api.start(["sumo", "-n", "roads.xml", "-r", "fleet.xml", "--no-step-log", "--seed", "77", "--threads", "6"])
        try:
            result = api.publishNetwork("roads.xml", expectedRevision=0, live=True)
            if result["status"] != "published":
                raise RuntimeError(result)
            Path("batch.json").write_text(json.dumps(api.planRoutes(rows, expectedRevision=1)))
        finally:
            api.close()


def samples(path):
    result = {}
    for tick in ET.parse(path).iter("timestep"):
        ms = round(float(tick.get("time")) * 1000)
        for actor in tick:
            key = ms, actor.get("id")
            if key in result:
                raise ValueError(f"repeated actor at {key}")
            result[key] = tuple(float(actor.get(k)) for k in ("x", "y", "speed"))
    return result


def journeys(path):
    return {trip.get("id"): (trip.get("depart"), trip.get("arrival"), trip.get("duration"),
                             [(leg.tag, leg.get("vehicle"), leg.get("depart"), leg.get("arrival"))
                              for leg in trip]) for trip in ET.parse(path).getroot()}


def transport(check, rail, door=False):
    import libsumo as api
    import live_city
    from city import CityTraffic

    if rail:
        import live_rail
        live_rail.setup(Path.cwd())
        demand = (
            '<person id="rider" type="walker" depart="2"><stop trainStop="central" duration="0"/>'
            '<ride trainStop="terminal" lines="R"/></person>'
            '<vehicle id="service.1" type="unit" line="R" depart="3" departSpeed="5" departLane="best">'
            '<route edges="up.a up.b"/><stop trainStop="central" duration="5"/>'
            '<stop trainStop="terminal" duration="5"/></vehicle>')
    elif door:
        live_city.setup(Path.cwd(), sidewalk=True)
        demand = (
            '<person id="worker" type="walker" depart="0" departPos="8">'
            '<walk edges="local" busStop="residential"/><ride busStop="factory" lines="line-1"/>'
            '<walk edges="local" arrivalPos="280"/></person>'
            '<vehicle id="line-1.0" type="shuttle" line="line-1" depart="25" departLane="best">'
            '<route edges="local"/><stop busStop="residential" duration="6"/><stop busStop="factory" duration="6"/>'
            '</vehicle>')
    else:
        live_city.setup(Path.cwd())
        demand = (
            '<trip id="commute" type="car" depart="0" departPos="10" arrivalPos="160" departLane="best" '
            'from="approach" to="exit"/>'
            '<person id="visitor" type="walker" depart="0" departPos="6"><walk edges="path" arrivalPos="60"/></person>'
            '<person id="worker" type="walker" depart="0"><stop busStop="residential" duration="0"/>'
            '<ride busStop="factory" lines="line-1"/></person>'
            '<vehicle id="line-1.0" type="shuttle" line="line-1" depart="4" departLane="best">'
            '<route edges="local"/><stop busStop="residential" duration="6"/><stop busStop="factory" duration="6"/>'
            '</vehicle><trip id="delivery" type="freight" depart="9" departLane="best" from="approach" to="exit" '
            'arrivalPos="192"/>')
    Path("all.xml").write_text(Path("types.xml").read_text().replace("</routes>", demand + "</routes>"))
    reference = None
    for mode in ("sumo", "file", "runtime"):
        fcd, trips = mode + ".fcd.xml", mode + ".trips.xml"
        opts = ["-n", "rail.xml" if rail else "roads.xml", "-a", "stops.xml", "--step-length", "0.5",
                "--no-step-log", "--end", "150", "--pedestrian.striping.dawdling", "0",
                "--fcd-output", fcd, "--tripinfo-output", trips]
        workers = ["--psim2.ordered-parallel", "--psim2.reference-random", "--threads", "4"]
        if mode == "runtime":
            api.start(["sumo", *opts, "-r", "types.xml", *workers])
            try:
                if rail:
                    api.simulationStep(1)
                    rows = api.submitTrips(live_rail.requests(), expectedRevision=0)["rows"]
                else:
                    initial = api.publishNetwork("roads.xml", expectedRevision=0, live=True)
                    check.assertEqual(initial["status"], "published", initial)
                    with CityTraffic(api) as city:
                        if door:
                            live_city.commute(city)
                        else:
                            live_city.demand(city)
                        rows = city.flush()
                check.assertEqual([r["status"] for r in rows], ["accepted"] * (2 if rail or door else 5))
                api.simulationStep(125)
                check.assertEqual(api.simulation.getMinExpectedNumber(), 0)
            finally:
                api.close()
        else:
            launch([SUMO if mode == "sumo" else LAUNCH, *opts, "-r", "all.xml", *([] if mode == "sumo" else workers)])
        result = samples(fcd), journeys(trips)
        if mode == "sumo":
            if door:
                check.assertEqual([r[0] for r in result[1]["worker"][-1]], ["walk", "ride", "walk"])
                check.assertEqual(result[1]["worker"][-1][1][1], "line-1.0")
                check.assertGreater(len(result[0]), 150)
            else:
                check.assertEqual(len(result[0]), 275 if rail else 402)
            check.assertEqual(len(result[1]), 2 if rail or door else 5)
            reference = result
        else:
            check.assertEqual(result, reference, f"{mode} differs from the SUMO reference (rail={rail})")


def signals(check):
    import libsumo as api

    fixture(Path.cwd())
    graph = ET.parse("signal.xml")
    for node, x in zip(graph.iter("junction"), (0, 150, 250, 350), strict=True):
        node.attrib.update(x=str(x), y="0", shape=f"{x},0")
    graph.write("road.xml")
    Path("town.xml").write_text(intersection().compile())
    scenarios = []
    for edge in ("B", "C"):
        scenarios.append(("road.xml", "".join(
            f'<vehicle id="v{i}" type="car" depart="0" departPos="{pos}" departSpeed="5">'
            f'<route edges="A {edge} D"/></vehicle>' for i, pos in enumerate((98, 73)))))
    for target, lane in (("so", 1), ("no", 2), ("no", 1), ("eo", 2)):
        scenarios.append(("town.xml", f'<vehicle id="v" type="car" depart="0" departLane="{lane}">'
                          f'<route edges="wi {target}"/></vehicle>'))
    total = 0
    seen = 0
    for network, demand in scenarios:
        Path("vehicles.xml").write_text('<routes><vType id="car" maxSpeed="19" sigma="0" speedDev="0"/>' +
                                         demand + '</routes>')
        opts = ["-n", network, "-r", "vehicles.xml", "--step-length", "0.2", "--end", "160",
                "--time-to-teleport", "-1", "--no-step-log"]
        launch([SUMO, *opts, "--fcd-output", "ref.xml", "--fcd-output.signals", "--precision", "6"])
        expected = samples("ref.xml")
        # SUMO Signalling bits for right, left and brake. A frame is
        # returned at the end of a step, while FCD labels its beginning.
        lights = {(round(float(t.get("time")) * 1000), a.get("id")): int(a.get("signals")) & 11
                  for t in ET.parse("ref.xml").iter("timestep") for a in t}
        api.start(["sumo", *opts, "--psim2.ordered-parallel", "--threads", "4", "--psim2.reference-random"])
        try:
            for _ in range(800):
                api.simulationStep()
                obs = api.getMobilityFrame(includeContext=True)
                for car in obs["vehicles"]:
                    key = obs["timeMs"] - 200, car["id"]
                    hints = car["driving"]["lampHints"]
                    actual = hints["right"] + 2 * hints["left"] + 8 * hints["brake"]
                    check.assertEqual(actual, lights.pop(key), (key, demand))
                    seen |= actual
                    for name, value in zip(("x", "y", "speed"), expected.pop(key), strict=True):
                        check.assertAlmostEqual(car["pose"][name], value, delta=1.1e-6)
                    total += 1
                if not api.simulation.getMinExpectedNumber():
                    break
            check.assertFalse(expected)
        finally:
            api.close()
    check.assertEqual((total, seen), (1832, 11))


@unittest.skipUnless(SUMO and LIB.is_file() and (ROOT / "psim2/psim2").is_file(),
                     "requires Eclipse SUMO 1.28, the launcher and the in-process library")
class CityReference(unittest.TestCase):
    def paired(self, name):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.pathsep.join(str(ROOT / p) for p in ("experimental/inprocess", "examples"))
            env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=path, PSIM2_CACHE_DIR=str(Path(tmp) / "cache"))
            child = subprocess.run([sys.executable, str(Path(__file__).resolve()), "compare", name], env=env,
                                   cwd=tmp, capture_output=True, text=True, timeout=165)
            self.assertEqual(child.returncode, 0, child.stderr[-2500:])

    def test_bus_road_driver_walker_and_rider(self):
        self.paired("road")

    def test_fixed_rail_service_and_rider(self):
        self.paired("train")

    def test_walk_to_bus_and_walk_to_work(self):
        self.paired("door")

    def test_turn_and_brake_lights(self):
        self.paired("signals")

    def test_ordered_walk_costs(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            env = dict(os.environ, PSIM2_CACHE_DIR=str(d / "cache"))
            subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "6",
                            "--no-internal-links", "-o", "grid.xml"],
                           cwd=d, check=True, timeout=30, stdout=subprocess.DEVNULL)
            (d / "people.xml").write_text(
                '<routes><vType id="walker" vClass="pedestrian" speedDev="0"/>'
                '<personFlow type="walker" id="group" begin="0" end="20" period="1">'
                '<walk from="A0B0" to="E5F5"/></personFlow></routes>')

            def run(exe, *flags):
                r = subprocess.run([exe, "-n", "grid.xml", "-r", "people.xml", "--weights.random-factor", "2",
                                    "--pedestrian.striping.dawdling", "0", "--end", "60", "--seed", "42",
                                    "--no-step-log", "--fcd-output", "walk.xml", *flags],
                                   cwd=d, env=env, timeout=60, capture_output=True, text=True)
                self.assertEqual(r.returncode, 0, r.stderr[-900:])
                return samples(d / "walk.xml")

            expected = run(SUMO)
            self.assertEqual(len({key[1] for key in expected}), 20)
            self.assertEqual(run(LAUNCH, "--psim2.reference-random", "--psim2.sumo-order"), expected)
            self.assertEqual(run(LAUNCH, "--psim2.reference-random", "--psim2.ordered-parallel", "--threads", "6"),
                             expected)
            self.assertEqual(run(LAUNCH, "--threads", "1"), run(LAUNCH, "--threads", "6"))

    def test_coordinate_stop_diagnostic(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "3",
                            "--no-internal-links", "-o", "grid.xml"],
                           cwd=d, check=True, timeout=30, stdout=subprocess.DEVNULL)
            for tag, definition in (("person", '<walk edges="A0B0"/>'),
                                    ("vehicle", '<route edges="A0B0"/>')):
                (d / "bad.xml").write_text(
                    f'<routes><{tag} id="owner" depart="0">{definition}'
                    f'<stop x="900" y="-10" duration="5"/></{tag}></routes>')
                expected = subprocess.run([SUMO, "-n", "grid.xml", "-r", "bad.xml", "--mapmatch.distance", "1"],
                                          cwd=d, capture_output=True, text=True, timeout=30)
                actual = subprocess.run([sys.executable, str(ROOT / "tools/psim2scen.py"), "grid.xml",
                                         "bad.xml", "bad.psim2", "--mapmatch-distance", "1", "--full-net"],
                                        cwd=d, capture_output=True, text=True, timeout=30)
                self.assertGreater(expected.returncode, 0)
                self.assertGreater(actual.returncode, 0)
                diagnostic = next(line[7:] for line in expected.stderr.splitlines() if line.startswith("Error: "))
                self.assertIn("No edge found near position", diagnostic)
                self.assertEqual(actual.stderr.strip().splitlines()[-1], "ValueError: " + diagnostic)

    def test_common_origins_match_find_route(self):
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "6",
                            "--grid.length", "135", "--default.lanenumber", "2", "--tls.set", "B1,C2,D3,E4",
                            "--no-turnarounds", "--seed", "1441", "-o", "roads.xml"],
                           cwd=d, check=True, timeout=30, stdout=subprocess.DEVNULL)
            (d / "fleet.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>'
                                         '<vType id="slow" vClass="truck" maxSpeed="7" speedDev="0"/></routes>')
            edges = sorted(e.get("id") for e in ET.parse(d / "roads.xml").iter("edge")
                           if e.get("function", "normal") == "normal")
            jobs = []
            for kind in ("car", "slow"):
                for start in ("D0D1", "A1B1"):
                    for end in edges:
                        if end != start:
                            jobs.append({"id": f"q{len(jobs)}", "from": start, "to": end, "type": kind,
                                         "departPos": len(jobs) % 18, "arrivalPos": 25 + len(jobs) % 20})
            random.Random(9340).shuffle(jobs)
            self.assertEqual(len(jobs), 476)
            (d / "jobs.json").write_text(json.dumps(jobs))
            env = dict(os.environ, PSIM2_CACHE_DIR=str(d / "cache"))
            env.pop("LIBSUMO_AS_TRACI", None)
            env.pop("LIBTRACI_AS_TRACI", None)
            for mode in ("sumo", "batch"):
                if mode == "batch":
                    env.update(LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"))
                p = subprocess.run([sys.executable, str(Path(__file__).resolve()), "origins", mode],
                                   cwd=d, env=env, capture_output=True, text=True, timeout=120)
                self.assertEqual(p.returncode, 0, p.stderr[-1900:])
            expected = json.loads((d / "reference.json").read_text())
            batch = json.loads((d / "batch.json").read_text())
            self.assertEqual((batch["queries"], batch["sharedLegs"]), (476, 472))
            for request, row, (edges, seconds, cost) in zip(jobs, batch["rows"], expected, strict=True):
                self.assertEqual((row["id"], row["edges"]), (request["id"], edges))
                self.assertAlmostEqual(row["costSeconds"], seconds, places=9)
                self.assertAlmostEqual(row["costSeconds"], cost, places=9)

    def test_split_internal_turn_accumulation(self):
        # Two nearly equal paths first meet at B3B4. Grouping the
        # internal costs at D3 changes which of them reaches it first.
        with tempfile.TemporaryDirectory() as tmp:
            d = Path(tmp)
            env = dict(os.environ, PSIM2_CACHE_DIR=str(d / "cache"))
            subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "6",
                            "--grid.length", "135", "--default.lanenumber", "2", "--tls.set", "B1,C2,D3,E4",
                            "--no-turnarounds", "--seed", "1441", "-o", "grid.xml"],
                           cwd=d, check=True, timeout=30, stdout=subprocess.DEVNULL)
            (d / "one.xml").write_text('<routes><vType id="car" speedDev="0" sigma="0"/>'
                                       '<trip id="solo" type="car" depart="0" from="D0D1" to="B4B5" '
                                       'speedFactor="0.8039"/></routes>')

            def run(exe, *flags):
                r = subprocess.run([exe, "-n", "grid.xml", "-r", "one.xml", "--step-length", "0.5",
                                    "--end", "180", "--no-step-log", "--vehroute-output", "route.xml", *flags],
                                   cwd=d, env=env, timeout=60, capture_output=True, text=True)
                self.assertEqual(r.returncode, 0, r.stderr[-900:])
                v = ET.parse(d / "route.xml").find("vehicle")
                return v.find("route").get("edges").split(), float(v.get("arrival"))

            reference = run(SUMO)
            self.assertEqual(reference[0][:2], ["D0D1", "D1C1"])
            self.assertEqual(run(LAUNCH, "--threads", "1", "--psim2.sumo-order", "--psim2.reference-random"),
                             reference)
            self.assertEqual(run(LAUNCH, "--threads", "6", "--psim2.ordered-parallel", "--psim2.reference-random"),
                             reference)


if __name__ == "__main__":
    if sys.argv[1:2] == ["origins"]:
        origin_queries(sys.argv[2] == "sumo")
    elif sys.argv[1:2] == ["compare"]:
        if sys.argv[2] == "signals":
            signals(unittest.TestCase())
        else:
            transport(unittest.TestCase(), sys.argv[2] == "train", sys.argv[2] == "door")
    else:
        unittest.main()
