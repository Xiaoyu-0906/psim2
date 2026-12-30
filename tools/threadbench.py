"""Measure one or two native builds at equal demand, refusing unequal simulation output."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import resource
import statistics
import subprocess
import tempfile
import time

DEFAULT = Path(__file__).resolve().parents[1] / "psim2" / "psim2"
COUNTERS = ("steps", "simEnd", "vehicles", "inserted", "arrived", "running", "waiting",
            "teleported", "collisions", "vehSteps", "laneChanges")
PHASES = ("tTLS", "tPlan", "tApproach", "tExec", "tIntegrate", "tLC", "tInsert", "tOther")


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def integers(value):
    numbers = [int(v) for v in value.split(",")]
    if len(set(numbers)) != len(numbers) or min(numbers) < 0 or max(numbers) >= 2**31:
        raise argparse.ArgumentTypeError("expected distinct nonnegative 32-bit integers")
    return numbers


def region_times(lines, workers):
    """Keep the raw rows for older executables with no serial time."""
    result = {}
    for line in lines:
        phase, *tokens = line.split()
        fields = dict(item.split("=", 1) for item in tokens)
        if "serialWall" not in fields:
            return None
        times = {k: float(fields[k]) for k in ("wall", "serialWall", "busy", "wait")}
        counts = {k: int(fields[k]) for k in ("calls", "serial")}
        if (any(not math.isfinite(v) or v < 0 for v in times.values()) or min(counts.values()) < 0
                or times["serialWall"] > times["wall"] or times["serialWall"] > times["busy"]):
            raise ValueError(f"inconsistent thread-pool accounting in {phase}")
        # Each time is printed separately to the nearest microsecond.
        tolerance = (workers + 2) * 0.5e-6 + 1e-10
        if abs(workers * times["wall"] - times["busy"] - times["wait"]) > tolerance:
            raise ValueError(f"unbalanced worker time in {phase}")
        result[phase.removeprefix("pool.")] = {**counts, **times}
    return result or None


def pool_totals(group):
    if any(r["pool"] is None for r in group):
        return None
    result = {}
    for phase in sorted({p for r in group for p in r["pool"]}):
        rows = [r["pool"][phase] for r in group if phase in r["pool"]]
        totals = {k: sum(row[k] for row in rows) for k in rows[0]}
        capacity = totals["busy"] + totals["wait"]
        totals["occupiedFraction"] = totals["busy"] / capacity if capacity else None
        totals["serialFraction"] = totals["serialWall"] / totals["wall"] if totals["wall"] else None
        result[phase] = totals
    return result


def measure(exe, scene, workers, seed, options):
    args = [exe, scene, "--out", "./", "--threads", workers, "--seed", seed, "--sumo-seed", seed,
            "--end", options.end, "--time-to-teleport", options.teleport]
    if options.fcd:
        args.append("--fcd")
    if options.mode in ("ordered", "reference"):
        args.append("--sumo-order" if workers == 1 else "--ordered-parallel")
    if options.mode in ("grouped", "grouped-reference"):
        args.append("--grouped-parallel")
    if options.mode in ("reference", "grouped-reference"):
        args.append("--reference-random")
    if options.force_workers:
        args.extend(["--parallel-min-vehicles", 0])
    with tempfile.TemporaryDirectory(prefix="psim2-threads-") as folder:
        directory = Path(folder)
        before = resource.getrusage(resource.RUSAGE_CHILDREN)
        start = time.perf_counter()
        subprocess.run(list(map(str, args)), cwd=folder, timeout=options.timeout, check=True,
                       stdout=subprocess.DEVNULL)
        elapsed = time.perf_counter() - start
        after = resource.getrusage(resource.RUSAGE_CHILDREN)
        cpu = after.ru_utime + after.ru_stime - before.ru_utime - before.ru_stime
        summary = (directory / "summary.txt").read_text().splitlines()
        fields = dict(line.split() for line in summary if len(line.split()) == 2)
        wall = float(fields["wall"])
        if int(fields["threads"]) != workers or not math.isfinite(wall) or wall <= 0:
            raise ValueError("worker count or elapsed time unavailable, use a longer native scene")
        counters = {k: fields[k] for k in COUNTERS}
        if int(counters["vehSteps"]) <= 0:
            raise ValueError("no vehicle steps to compare")
        hashes = {p.name: digest(p) for p in sorted(directory.glob("*.csv"))}
        required = {"tripinfo.csv", "summary.csv", "collisions.csv", "lanechange.csv"}
        if options.fcd:
            required.add("fcd.csv")
        if not required <= hashes.keys():
            raise ValueError(f"missing outputs {sorted(required - hashes.keys())}")
        regions = [r for r in summary if r.startswith("pool.")]
        return dict(workers=workers, seed=seed, wall=wall, processWall=elapsed, processCPU=cpu,
                    phases={key: float(fields[key]) for key in PHASES},
                    regions=regions, pool=region_times(regions, workers),
                    counters=counters, sha256=hashes)


def compare(previous, row):
    changed = [k for table in ("counters", "sha256")
               for k in previous[table].keys() | row[table].keys()
               if previous[table].get(k) != row[table].get(k)]
    if changed:
        raise ValueError(f"unequal output for seed {row['seed']} at {row['workers']} workers: {sorted(changed)}")


def aggregate(rows, workers):
    # Pair by seed and repetition before combining. A long scenario
    # contributes its actual elapsed time to the total speedup.
    single = {(r["seed"], r["repeat"]): r["wall"] for r in rows if r["workers"] == 1}
    result = []
    for count in workers:
        group = [r for r in rows if r["workers"] == count]
        elapsed = sorted(r["wall"] for r in group)
        total = sum(elapsed)
        steps = sum(int(r["counters"]["vehSteps"]) for r in group)
        speedup = sum(single[r["seed"], r["repeat"]] for r in group) / total
        result.append(dict(workers=count, runs=len(group), wallTotal=total, pool=pool_totals(group),
                           wallP50=statistics.median(elapsed), wallP95=elapsed[math.ceil(.95 * len(group))-1],
                           wallP99=elapsed[math.ceil(.99 * len(group))-1], speedup=speedup,
                           efficiency=speedup/count, vehicleStepsPerSecond=steps/total,
                           processCPUTotal=sum(r["processCPU"] for r in group),
                           processWallTotal=sum(r["processWall"] for r in group)))
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("scene", type=Path)
    ap.add_argument("--binary", type=Path, default=DEFAULT)
    ap.add_argument("--compare", type=Path, help="additional compatible binary, subject to the same output check")
    ap.add_argument("--mode", choices=("default", "ordered", "reference", "grouped", "grouped-reference"),
                    default="default")
    ap.add_argument("--workers", type=integers, default="1,2,4,6,8")
    ap.add_argument("--seeds", type=integers, default="1,42,73")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--end", type=float, required=True, help="simulation horizon in seconds")
    ap.add_argument("--teleport", type=float, default=300)
    ap.add_argument("--timeout", type=float, default=600, help="per-process timeout in seconds")
    ap.add_argument("--force-workers", action="store_true", help="disable the small-step serial shortcut")
    ap.add_argument("--fcd", action="store_true", help="include trajectory writes and verify their bytes too")
    ap.add_argument("--json", type=Path, help="write a new report, refusing an existing destination")
    opt = ap.parse_args()
    if min(opt.workers) != 1 or max(opt.workers) > 1024:
        ap.error("include 1 and use worker counts between 1 and 1024")
    if opt.repeat < 1 or not (0 < opt.end < 9e12 and 0 < opt.timeout < math.inf and abs(opt.teleport) < 9e12):
        ap.error("invalid repeats, horizon, timeout or teleport time")
    if opt.json and (opt.json.exists() or opt.json.is_symlink() or not opt.json.parent.is_dir()):
        ap.error("--json requires a new file in an existing directory")
    binaries = {"current": opt.binary.resolve(strict=True)}
    if opt.compare:
        binaries["comparison"] = opt.compare.resolve(strict=True)
    scene = opt.scene.resolve(strict=True)
    inputs = {"scene": scene, **binaries}
    hashes = {name: digest(path) for name, path in inputs.items()}
    report = dict(version=1, inputs=hashes, system=platform.system(), machine=platform.machine(), cpus=os.cpu_count(),
                  mode=opt.mode, fcd=opt.fcd, forceWorkers=opt.force_workers, end=opt.end, teleport=opt.teleport,
                  workers=opt.workers, seeds=opt.seeds, repeats=opt.repeat, runs=[], totals={})
    schedule = [(name, n) for n in opt.workers for name in binaries]
    expected = {}
    for repeat in range(opt.repeat):
        for index, seed in enumerate(opt.seeds):
            # Reverse consecutive trials to vary which binary runs first.
            trials = schedule if (repeat + index) % 2 == 0 else reversed(schedule)
            for name, count in trials:
                row = measure(binaries[name], scene, count, seed, opt)
                compare(expected.setdefault(seed, row), row)
                report["runs"].append(dict(binary=name, repeat=repeat, **row))
    if hashes != {name: digest(path) for name, path in inputs.items()}:
        raise ValueError("binary or scene changed during the benchmark")
    for name in binaries:
        report["totals"][name] = aggregate([r for r in report["runs"] if r["binary"] == name], opt.workers)
    if opt.json:
        with opt.json.open("x", encoding="utf-8") as out:
            json.dump(report, out, indent=2, allow_nan=False)
            out.write("\n")
    print("build       threads  wall_total_s   cpu_total_s  speedup  efficiency  veh_steps/s")
    for name, totals in report["totals"].items():
        for r in totals:
            print(f"{name:11} {r['workers']:7d} {r['wallTotal']:13.5f} {r['processCPUTotal']:13.5f} "
                  f"{r['speedup']:7.3f}  {r['efficiency']:9.1%}  {r['vehicleStepsPerSecond']:11.0f}")


if __name__ == "__main__":
    main()
