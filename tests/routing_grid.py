"""Optional live grid regression. Run with Python, SUMO 1.28 and the in-process build."""
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import statistics
import struct
import subprocess
import sys
import tempfile
import time

from test_measurements import SUMO
from test_net_updates import LIB, ROOT, add_side_road


CHANGES = (2, 4, 8, 12, 16, 20, 24, 30, 40, 52, 60, 74)
HEADER = struct.Struct("!QQQI")  # time, revision, epoch, sample count (psim2.h)


def check(ok, message):
    if not ok:
        raise AssertionError(message)


def write_scene(folder):
    subprocess.run([Path(SUMO).with_name("netgenerate"), "--grid", "--grid.number", "22",
                    "--grid.length", "120", "--no-turnarounds", "-o", "base.xml"],
                   cwd=folder, stdout=subprocess.DEVNULL, check=True, timeout=45)
    (folder / "extra.xml").write_text(add_side_road((folder / "base.xml").read_text()))

    def edge(x, y, direction):
        if direction < 0:
            x = 21 - x
        return f"{chr(ord('A') + x)}{y}{chr(ord('A') + x + direction)}{y}"

    expected = set()
    with (folder / "trips.xml").open("w") as stream:
        print('<routes><vType id="car" speedDev="0.05" sigma="0.2"/>', file=stream)
        for depart in (0, 8, 16):
            for y in range(22):
                for direction in (1, -1):
                    for start in range(6):
                        name = f"car{len(expected):04d}"
                        expected.add(name)
                        a = edge(start, y, direction)
                        b = edge(start + 11, y, direction)
                        print(f'<trip id="{name}" type="car" from="{a}" to="{b}" depart="{depart}"/>', file=stream)
        print("</routes>", file=stream)
    return expected


def publish(api, path, version, raw):
    request = dict(expectedRevision=version, migrateOccupied=True, construction=False, includePhysicalDetails=False)
    start = time.perf_counter_ns()
    trial = api.publishNetwork(path, dryRun=True, **request)
    middle = time.perf_counter_ns()
    result = api.publishNetwork(path, **request)
    end = time.perf_counter_ns()
    check(trial["status"] == "preview" and trial.get("preloaded") and trial["revision"] == version, trial)
    check(result["status"] == "published" and result["revision"] == version + 1, result)
    check(not result["demandMigration"]["vehicles"], result)
    # Only the revision in the frame header may change at publication.
    new = api.getVehicleFrameBytes()
    check(HEADER.unpack_from(new)[1] == version + 1 and raw[:8] == new[:8] and raw[16:] == new[16:],
          f"frame discontinuity at revision {version + 1}")
    check(("side_0" in api.lane.getIDList()) == bool(version % 2), "wrong road set after publication")
    return [(middle - start) / 1e6, (end - middle) / 1e6, (end - start) / 1e6]


def simulate(api, folder, expected, threads, changes):
    api.start(["sumo", "-n", str(folder / "extra.xml"), "-r", str(folder / "trips.xml"),
               "--threads", str(threads), "--seed", "17", "--step-length", "1", "--no-step-log",
               "--device.rerouting.period", "4", "--device.rerouting.adaptation-steps", "5",
               "--time-to-teleport", "-1"])
    frames, costs = [], []
    arrived, departed = [], []
    clock = api.simulation
    try:
        epoch = api.getVehicleFrame().epoch
        with ThreadPoolExecutor(max_workers=1) as worker:
            for step in range(1, 541):
                version = len(costs)
                if step in changes:
                    path = folder / ("extra.xml" if version % 2 else "base.xml")
                    ready = api.precompileNetwork(path, executor=worker, native=True)
                api.simulationStep()
                arrived.extend(clock.getArrivedIDList())
                departed.extend(clock.getDepartedIDList())
                check(clock.getStartingTeleportNumber() == 0, f"teleport at step {step}")
                raw = api.getVehicleFrameBytes()
                stamp, revision, generation, n = HEADER.unpack_from(raw)
                check((stamp, revision, generation) == (1000 * step, version, epoch), f"frame header at step {step}")
                if step in changes:
                    ready.result(timeout=45)
                    costs.append(publish(api, path, version, raw))
                # Independently opened sessions have different epochs and
                # edit histories. Keep all sample bytes, including slot and segment.
                frames.append((n, hashlib.sha256(raw[HEADER.size:]).hexdigest()))
                if step >= CHANGES[-1] and len(arrived) == len(expected):
                    break
    finally:
        api.close()
    for events in (departed, arrived):
        check(len(events) == len(expected) and set(events) == expected, "missing or duplicated trip")
    check(len(costs) == len(changes), "incomplete edit sequence")
    report = dict(threads=threads, edits=len(costs), arrivals=len(arrived), steps=len(frames),
                  peak=max(n for n, _ in frames), samples=sum(n for n, _ in frames))
    if costs:
        # Excludes background compilation, the step and frame reads.
        report["medianMs"] = dict(zip(("preview", "commit", "combined"), map(statistics.median, zip(*costs))))
        report["samplesMs"] = costs
    return (frames, departed, arrived), report


def main():
    if not SUMO or not LIB.is_file():
        raise SystemExit("Build the in-process library and set SUMO_HOME to a SUMO installation with netgenerate.")
    sys.path.insert(0, str(ROOT / "experimental/inprocess"))
    os.environ["LIBSUMO_AS_TRACI"] = "quiet"
    import libsumo as api

    with tempfile.TemporaryDirectory() as work:
        folder = Path(work)
        os.environ["PSIM2_CACHE_DIR"] = str(folder / "cache")
        expected = write_scene(folder)
        baseline, report = simulate(api, folder, expected, 1, ())
        reports = [report]
        for threads in (4, 6):
            current, report = simulate(api, folder, expected, threads, CHANGES)
            check(current == baseline, f"vehicle samples or events changed with {threads} workers")
            reports.append(report)
    print(json.dumps(reports, indent=2))


if __name__ == "__main__":
    main()
