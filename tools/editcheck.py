"""Step-by-step comparison of runtime network edits (psim2 --edits vs SUMO TraCI).

Usage: editcheck.py NAME BASE [--end S] [--sumo-order]

Takes the network and routes of an earlier citycheck run (work/city/BASE),
picks the two most used multi-lane edges and, while the simulation runs,
lowers a speed limit, closes a lane to cars (bus only) and later reverts both.
SUMO receives the edits through TraCI between two steps, psim2 from an edits
file; all vehicle states are compared (sigma 0).
"""
import argparse
import collections
import os
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
CITY = os.environ.get("PSIM2_CITY_DIR", os.path.join(ROOT, "work", "city"))
BIN = os.environ.get("PSIM2_SUMO_BIN", "")
sys.path.insert(0, os.path.join(os.environ["SUMO_HOME"], "tools"))
import traci  # noqa: E402


def edit_lanes(net, routes):
    """Select actual lane IDs on two heavily used multi-lane through edges."""
    use = collections.Counter()
    for _, el in ET.iterparse(routes):
        if el.tag == "route" and el.get("edges"):
            use.update(el.get("edges").split()[1:-1])
        el.clear()
    choices = {}
    for _, edge in ET.iterparse(net):
        if edge.tag == "edge":
            lanes = [lane.get("id") for lane in edge.findall("lane")]
            if edge.get("id") in use and len(lanes) >= 2:
                choices[edge.get("id")] = lanes
            edge.clear()
    popular = [choices[edge] for edge, _ in use.most_common() if edge in choices]
    if len(popular) < 2:
        raise ValueError("The edit comparison needs two multi-lane through edges used by routes.")
    return popular[0][0], popular[1][1]


def edit_plan(lane, speed_id, access_id):
    speed = lane.getMaxSpeed(speed_id)
    allowed = lane.getAllowed(access_id)
    return [(200, "LANE_SPEED", speed_id, str(min(5., speed / 2))),
            (300, "LANE_PERMISSIONS", access_id, "bus"),
            (500, "LANE_SPEED", speed_id, str(speed)),
            (650, "LANE_PERMISSIONS", access_id, ",".join(allowed) or "none")]


def apply(lane, kind, target, value):
    """Apply one reference action and read it back before the next step."""
    if kind == "LANE_SPEED":
        expected = float(value)
        lane.setMaxSpeed(target, expected)
        observed = lane.getMaxSpeed(target)
    else:
        expected = () if value == "none" else tuple(value.split(","))
        lane.setAllowed(target, list(expected))
        observed = tuple(lane.getAllowed(target))
    if observed != expected:
        raise RuntimeError(f"{kind} on {target}: expected {expected}, observed {observed}")


def run(cmd):
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print(" ".join(cmd))
        print(r.stdout[-3000:], r.stderr[-3000:])
        raise SystemExit(1)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name")
    ap.add_argument("base")
    ap.add_argument("--end", type=float, default=1200)
    ap.add_argument("--sumo-order", action="store_true")
    ap.add_argument("--check", action="store_true", help="fail on empty or differing trajectories")
    a = ap.parse_args()
    base = os.path.join(CITY, a.base)
    d = os.path.join(CITY, a.name)
    for sub in ("S", "P"):
        os.makedirs(os.path.join(d, sub), exist_ok=True)
    net = os.path.join(d, "net.net.xml")
    rou = os.path.join(d, "routes.rou.xml")
    shutil.copy(os.path.join(base, "net.net.xml"), net)
    shutil.copy(os.path.join(base, "routes.rou.xml"), rou)
    try:
        targets = edit_lanes(net, rou)
    except ValueError as error:
        ap.error(str(error))
    traci.start([os.path.join(BIN, "sumo"), "-n", net, "-r", rou, "--step-length", "1", "--seed", "1",
                 "--time-to-teleport", "300", "--fcd-output", os.path.join(d, "S", "fcd.xml"), "--no-step-log", "true"])
    try:
        edits = edit_plan(traci.lane, *targets)
        with open(os.path.join(d, "edits.txt"), "w") as f:
            for edit in edits:
                f.write("%d %s %s %s\n" % edit)
        pending = collections.deque(edits)
        while traci.simulation.getTime() < a.end:
            # getTime() is the boundary before the next step.
            now = traci.simulation.getTime()
            while pending and pending[0][0] <= now:
                _, kind, target, value = pending.popleft()
                apply(traci.lane, kind, target, value)
            traci.simulationStep()
    finally:
        traci.close()
    scen = os.path.join(d, "scenario.psim2")
    run([sys.executable, os.path.join(HERE, "psim2scen.py"), net, rou, scen, "--full-net"])
    run([os.path.join(ROOT, "psim2", "psim2"), scen, "--fcd", "--out", os.path.join(d, "P", ""), "--end", str(a.end),
         "--time-to-teleport", "300", "--edits", os.path.join(d, "edits.txt")] + (["--sumo-order"] if a.sumo_order else []))
    print("edits:", edits)
    print(run([sys.executable, os.path.join(HERE, "fcddiff.py"), d, "3"] + (["--check"] if a.check else [])).stdout)


if __name__ == "__main__":
    main()
