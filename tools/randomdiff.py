"""Generate small routed grids with SUMO and compare every trip attribute.

Example: python3 tools/randomdiff.py --count 200 --out work/random
Requires SUMO_HOME. Each JSONL line is a reproducible seed, including failures.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import random
import shutil
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
HOME = Path(os.environ["SUMO_HOME"]).resolve()
BIN = Path(os.environ.get("PSIM2_SUMO_BIN", HOME / "bin")).resolve()


def run(folder, *args):
    result = subprocess.run(args, cwd=folder, text=True, capture_output=True, timeout=90)
    if result.returncode:
        raise RuntimeError(f"{args[0]}: {(result.stderr or result.stdout)[-800:]}")


def generate(d, seed):
    rng = random.Random(seed)
    junction = rng.choice(["traffic_light", "priority"])
    lanes = rng.choice([1, 2, 3])
    size, length = rng.choice([3, 4, 5]), rng.choice([90, 140, 220])
    period = rng.choice(["1.5", "2", "3", "4"])
    run(d, BIN/"netgenerate", "--grid", "--grid.number", str(size), "--grid.length", str(length),
        "--default.lanenumber", str(lanes), "--no-turnarounds", "--default-junction-type", junction,
        "--tls.default-type", "static", "--seed", str(seed), "-o", "net.xml")
    run(d, sys.executable, HOME/"tools/randomTrips.py", "-n", "net.xml", "--seed", str(seed),
        "-e", "90", "-p", period, "--min-distance", "120", "--fringe-factor", "4", "-o", "trips.xml")
    run(d, BIN/"duarouter", "-n", "net.xml", "-r", "trips.xml", "--seed", str(seed), "-o", "paths.xml")
    demand = ET.Element("routes")
    ET.SubElement(demand, "vType", id="fixed", speedFactor="1", speedDev="0", sigma="0")
    for vehicle in ET.parse(d/"paths.xml").iter("vehicle"):
        vehicle.attrib.update(type="fixed", departLane="best", departSpeed="max")
        demand.append(vehicle)
    if len(demand) < 2:
        raise RuntimeError("no vehicles generated")
    return demand, dict(seed=seed, junction=junction, lanes=lanes, size=size, length=length, period=period)


def compare(d, demand):
    ET.ElementTree(demand).write(d/"fixed.xml")
    args = ["-n", "net.xml", "-r", "fixed.xml", "--no-step-log", "--duration-log.disable",
            "--tripinfo-output.write-unfinished", "-e", "450"]
    reference = None
    failures = {}
    for tag, exe, extra in (("sumo", BIN/"sumo", []),
                            ("ordered", ROOT/"tools/psim2-sumo", ["--psim2.sumo-order"]),
                            ("one", ROOT/"tools/psim2-sumo", ["--threads", "1"]),
                            ("four", ROOT/"tools/psim2-sumo", ["--threads", "4"])):
        target = d/(tag+".xml")
        run(d, exe, *args, *extra, "--tripinfo-output", target)
        rows = ET.parse(target).findall("tripinfo")
        data = {row.get("id"): row.attrib for row in rows}
        if not data or len(data) != len(rows):
            raise RuntimeError("empty or duplicate trip IDs")
        if reference is None:
            reference = data
            continue
        bad = []
        for key in sorted(reference.keys() | data.keys()):
            a, b = reference.get(key, {}), data.get(key, {})
            if a != b:
                bad.append((key, {k: [a.get(k), b.get(k)] for k in sorted(a.keys() | b.keys()) if a.get(k) != b.get(k)}))
        if bad:
            failures[tag] = {"count": len(bad), "first": bad[0]}
    if (d/"one.xml").read_bytes() != (d/"four.xml").read_bytes():
        failures["thread_bytes"] = True
    return len(reference), failures


def minimize(d, demand, kind):
    # Delta debugging followed by single deletions. Preserve the failing backend.
    block = max(1, (len(demand)-1)//2)
    while block:
        i = 1
        while i < len(demand):
            subset = ET.Element("routes")
            subset.extend(list(demand[:i]) + list(demand[i+block:]))
            if len(subset) > 1 and kind in compare(d, subset)[1]:
                demand = subset
                i = 1
            else:
                i += block
        block //= 2
    compare(d, demand)
    return len(demand)-1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--start", type=int, default=1)
    parser.add_argument("--count", type=int, default=200)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--minimize", action="store_true")
    opt = parser.parse_args()
    if opt.count < 1:
        parser.error("count must be positive")
    dest = opt.out.resolve()
    dest.mkdir(parents=True, exist_ok=True)
    failed = 0
    with (dest/"results.jsonl").open("w") as log:
        for seed in range(opt.start, opt.start+opt.count):
            with tempfile.TemporaryDirectory() as tmp:
                d = Path(tmp).resolve()
                os.environ["PSIM2_CACHE_DIR"] = str(d/"cache")
                row = dict(seed=seed)
                try:
                    routes, row = generate(d, seed)
                    row["demand_sha256"] = hashlib.sha256(ET.tostring(routes)).hexdigest()
                    row["trips"], row["diff"] = compare(d, routes)
                    if row["diff"]:
                        failed += 1
                        if opt.minimize:
                            row["remaining"] = minimize(d, routes, next(iter(row["diff"])))
                        target = dest/str(seed)
                        target.mkdir(exist_ok=True)
                        for name in ("net", "fixed", "sumo", "ordered", "one", "four"):
                            shutil.copy(d/(name+".xml"), target)
                except (RuntimeError, OSError, ET.ParseError, subprocess.TimeoutExpired) as e:
                    failed += 1
                    row["error"] = str(e)
                print(json.dumps(row), file=log, flush=True)
    print(f"{opt.count-failed}/{opt.count} matched")
    return int(failed > 0)


if __name__ == "__main__":
    sys.exit(main())
