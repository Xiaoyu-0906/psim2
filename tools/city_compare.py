"""Create a small reproducible city, run SUMO and psim2, and compare independent seeds.

From the repository root run python3 -m tools.city_compare --out work/city-runs.
For a fast two-seed check add --pilot. Use --confirm for a separate fixed
sample of 160 independent seeds per engine. Add --scenario bridges for
six simultaneous-departure waves across two river crossings. Never
overwrites a run.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import random
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

if __package__:
    from .statcheck.__main__ import main as compare
    from .statcheck.energy import mean_differences
    from .statcheck.reader import extract
else:
    from statcheck.__main__ import main as compare
    from statcheck.energy import mean_differences
    from statcheck.reader import extract

COUNT = 480
END = 420
INTERVAL = 60
METRICS = {"completion": ("absolute", .01), "duration": ("relative", .03), "p95": ("relative", .05)}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def command(args, folder, log, timeout=120):
    with log.open("x") as stream:
        proc = subprocess.run(list(map(str, args)), cwd=folder, stdout=stream, stderr=subprocess.STDOUT,
                              timeout=timeout)
    if proc.returncode:
        raise RuntimeError(f"process returned {proc.returncode}, see {log}")


def grid_trips():
    rng = random.Random(73991)
    for i in range(COUNT):
        a, b = rng.randrange(1, 5), rng.randrange(1, 5)
        x, y = chr(65 + a), chr(65 + b)
        start, end = rng.choice(((f"A{a}B{a}", f"E{b}F{b}"), (f"F{a}E{a}", f"B{b}A{b}"),
                                 (f"{x}0{x}1", f"{y}4{y}5"), (f"{x}5{x}4", f"{y}1{y}0")))
        yield i * .5, start, end


def bridge_trips():
    # Eighty simultaneous route decisions trigger departure batching.
    # The insertion queue still controls the actual time on the road.
    rng = random.Random(20270102)
    for wave in range(6):
        for start in ("A2B2", "A4B4", "G2F2", "G4F4"):
            for _ in range(20):
                row = rng.randrange(7)
                destination = f"F{row}G{row}" if start.startswith("A") else f"B{row}A{row}"
                yield 40 * wave, start, destination


def seed_pairs(scenario, pilot, confirm):
    count = 160 if confirm else 2 if pilot else 20
    if scenario == "bridges":
        start_a, start_b = (21001, 31001) if confirm else (40001, 41001) if pilot else (11001, 13001)
    else:
        start_a, start_b = (5001, 7001) if confirm else (901, 1901)
    return [(start_a + i, start_b + i) for i in range(count)]


def inputs(out, home, scenario="grid"):
    bridges = scenario == "bridges"
    if bridges:
        signals = "B2,B4,D1,D5,F2,F4"
        detectors = ("D1E1", "E1D1", "D5E5", "E5D5")
        remove = [f"{a}{row}{b}{row}" for row in (0, 2, 3, 4, 6) for a, b in ("DE", "ED")]
        params = ["--grid.number", 7, "--grid.length", 120, "--seed", 2648, "--remove-edges.explicit",
                  ",".join(remove)]
    else:
        signals = "B1,C2,D3,E4"
        detectors = ("B2C2", "C2D2", "C3C2", "D3C3")
        params = ["--grid.number", 6, "--grid.length", 135, "--seed", 1441]
    command([home / "bin/netgenerate", "--grid", *params, "--default.lanenumber", 2,
             "--tls.set", signals, "--no-turnarounds", "-o", "grid.xml"], out, out / "generate.log")
    # Drop the converter's timestamp comment before hashing the fixture.
    graph = ET.parse(out / "grid.xml")
    graph.write(out / "grid.xml", encoding="utf-8")
    if bridges:
        across = {e.get("id") for e in graph.iter("edge") if e.get("from") and
                  {e.get("from")[0], e.get("to")[0]} == {"D", "E"}}
        if across != set(detectors) or {tl.get("id") for tl in graph.iter("tlLogic")} != set(signals.split(",")):
            raise ValueError("unexpected river crossing or signal layout")
    demand = ET.Element("routes")
    for label, vehicle in (("car", "passenger"), ("freight", "truck")):
        ET.SubElement(demand, "vType", id=label, vClass=vehicle, sigma="0.35", speedDev="0" if bridges else "0.06")
    for i, (depart, start, end) in enumerate(bridge_trips() if bridges else grid_trips()):
        ET.SubElement(demand, "trip", id=f"v{i:04d}", type="freight" if i % 12 == 0 else "car",
                      depart=str(depart), departLane="best", departSpeed="avg", to=end, attrib={"from": start})
    ET.ElementTree(demand).write(out / "demand.xml")
    sensors = ET.Element("additional")
    ET.SubElement(sensors, "edgeData", id="grid", file="edges.xml.gz", period=str(INTERVAL),
                  excludeEmpty="defaults")
    for road in detectors:
        for index in (0, 1):
            lane = f"{road}_{index}"
            ET.SubElement(sensors, "inductionLoop", id=lane, lane=lane, pos="-10", period=str(INTERVAL),
                          file="e1.xml.gz")
    ET.ElementTree(sensors).write(out / "sensors.xml")
    return {name: sha(out / name) for name in ("grid.xml", "demand.xml", "sensors.xml")}


def run(out, executable, mode, seed, threads):
    folder = out / mode / f"seed{seed}"
    folder.mkdir(parents=True)
    # SUMO resolves output names in an additional file relative to that file.
    (folder / "sensors.xml").write_bytes((out / "sensors.xml").read_bytes())
    extra = ["--threads", threads] if mode != "sumo" else []
    if mode == "ordered":
        extra += ["--psim2.ordered-parallel", "--psim2.reference-random"]
    args = [executable, "-n", out / "grid.xml", "-r", out / "demand.xml", "-a", "sensors.xml",
            "--begin", 0, "--end", END, "--step-length", .5, "--seed", seed, "--no-step-log",
            "--device.rerouting.period", 20, "--device.rerouting.adaptation-steps", 5,
            "--time-to-teleport", 90, "--tripinfo-output", "trips.xml.gz", "--tripinfo-output.write-unfinished",
            "--summary-output", "summary.xml.gz", "--statistic-output", "stat.xml", *extra]
    (folder / "command.json").write_text(json.dumps(list(map(str, args)), indent=1))
    command(args, folder, folder / "run.log")
    values, meta = extract(folder, every=INTERVAL, require_reasons=True)
    v = values["network"]
    accounted = sum(v["summary." + k] for k in ("arrived", "running", "waiting", "discarded"))
    if accounted != COUNT or meta["trip_minus_summary"] or meta["window"] != (0., END, .5):
        raise ValueError(f"unreconciled run {folder} with {accounted} vehicles and {meta}")
    result = {name: v[name] for name in ("duration", "waitingTime", "timeLoss", "arrived", "summary.teleports",
                                         "summary.collisions", "summary.running", "summary.waiting", "summary.discarded")}
    result.update(completion=v["arrived"] / COUNT, p95=values["duration"]["p95"], skipped=meta["skipped"],
                  seed=seed, mode=mode, views={k: len(x) for k, x in values.items()})
    return result, values


def primary(reference, ordinary):
    """Two one-sided Welch tests, each using the run as the observation.

    For relative margins compare Y against (1 +/- margin) * X, propagating
    the variance of X through both contrasts. Completion is a fraction.
    """
    output = {}
    for metric, (scale, margin) in METRICS.items():
        x, y = (np.array([[r[metric]] for r in rows]) for rows in (reference, ordinary))
        low, high = (x - margin, x + margin) if scale == "absolute" else (x * (1 - margin), x * (1 + margin))
        lower = mean_differences(low, y)[0]
        upper = mean_differences(high, y)[0]
        within = lower["lo90"] > 0 and upper["hi90"] < 0
        outside = lower["hi90"] < 0 or upper["lo90"] > 0
        output[metric] = dict(reference=float(x.mean()), ordinary=float(y.mean()), scale=scale, margin=margin,
                              lowerContrast90=[lower["lo90"], lower["hi90"]],
                              upperContrast90=[upper["lo90"], upper["hi90"]],
                              verdict="within" if within else "outside" if outside else "inconclusive")
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--threads", type=int, default=6)
    parser.add_argument("--scenario", choices=("grid", "bridges"), default="grid")
    phase = parser.add_mutually_exclusive_group()
    phase.add_argument("--pilot", action="store_true", help="two seeds to test the harness, no equivalence verdict")
    phase.add_argument("--confirm", action="store_true",
                       help="160 new independent runs per group, no matched-stream diagnostics")
    parser.add_argument("--launcher", type=Path, default=Path(__file__).with_name("psim2-sumo"))
    args = parser.parse_args()
    if args.threads < 1 or not args.launcher.is_file() or "SUMO_HOME" not in os.environ:
        parser.error("set SUMO_HOME and supply a launcher and positive thread count")
    out, home = args.out.resolve(), Path(os.environ["SUMO_HOME"]).resolve()
    out.mkdir(parents=True)
    app = args.launcher.resolve()
    version = subprocess.check_output([home / "bin/sumo", "--version"], text=True, timeout=10).splitlines()[0]
    if "1.28.0" not in version:
        raise RuntimeError("the paired reference is pinned to SUMO 1.28.0")
    schedule = seed_pairs(args.scenario, args.pilot, args.confirm)
    count = len(schedule)
    manifest = dict(version=version, orders=COUNT, threads=args.threads, end=END, pilot=args.pilot,
                    scenario=args.scenario, primary=METRICS, seeds=schedule, inputs=inputs(out, home, args.scenario),
                    launcher=sha(app),
                    reference=sha(home / "bin/sumo"), confirm=args.confirm)
    binary = app.parents[1] / "psim2/psim2"
    if binary.is_file():
        manifest["psim2"] = sha(binary)
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1))
    reference, ordinary = [], []
    paired = []
    for seed, separate in schedule:
        original, expected = run(out, home / "bin/sumo", "sumo", seed, 1)
        reference.append(original)
        fast, _ = run(out, app, "ordinary", separate, args.threads)
        ordinary.append(fast)
        changed = {}
        if not args.confirm:
            ordered, measured = run(out, app, "ordered", seed, args.threads)
            # Matched random streams are a diagnostic, not another independent group.
            if measured.keys() != expected.keys() or any(measured[k].keys() != v.keys() for k, v in expected.items()):
                raise ValueError(f"ordered output schema differs for seed {seed}")
            changed = {view: sum(measured[view][k] != v for k, v in rows.items()) for view, rows in expected.items()}
            paired.append(dict(ordered, changed=changed))
        print(seed, separate, original["arrived"], fast["arrived"], changed, flush=True)
        (out / "runs.json").write_text(json.dumps(dict(sumo=reference, ordinary=ordinary, paired=paired), indent=1))
    compare([str(out / "sumo"), str(out / "ordinary"), "--out", str(out / "report"), "--require-reasons",
             "--every", str(INTERVAL), "--min-seeds", str(count), "--permutations", "99" if args.pilot else "4999"])
    if not args.pilot:
        table = primary(reference, ordinary)
        (out / "primary.json").write_text(json.dumps(table, indent=1, allow_nan=False))
        for name, row in table.items():
            print(name, row["reference"], row["ordinary"], row["verdict"])


if __name__ == "__main__":
    main()
