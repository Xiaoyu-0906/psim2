"""Dispatch on fixed, signalled tracks. The host supplies the line, tracks and stops."""
import json
import os
from pathlib import Path
import tempfile

from city import CityTraffic, RoadPlan
import libsumo as api


def setup(folder, *, access=False):
    track = RoadPlan()
    track.junction("west", 0, 0).junction("block", 320, 0, kind="rail_signal").junction("east", 700, 0)
    track.road("up.a", "west", "block", speed=20, lanes=[{"allow": ["rail"]}])
    track.road("up.b", "block", "east", speed=20, lanes=[{"allow": ["rail"]}])
    if access:
        for name, x in (("entry", 0), ("exit", 400)):
            track.junction(name + ".a", x, 12).junction(name + ".b", x + 250, 12)
            track.road(name, name + ".a", name + ".b", speed=2, lanes=[{"allow": ["pedestrian"]}])
    (folder / "rail.xml").write_text(track.compile())
    (folder / "types.xml").write_text(
        '<routes><vType id="unit" vClass="rail" length="45" speedDev="0" sigma="0" maxSpeed="20" '
        'accel="1" decel="1.5" personCapacity="40"/>'
        '<vType id="walker" vClass="pedestrian" speedDev="0"/></routes>')
    entry = '<access lane="entry_0" pos="120" length="12"/>' if access else ""
    exit_path = '<access lane="exit_0" pos="127.5" length="12"/>' if access else ""
    (folder / "stops.xml").write_text(
        '<additional><trainStop id="central" lane="up.a_0" startPos="80" endPos="160">'
        f'{entry}</trainStop><trainStop id="terminal" lane="up.b_0" startPos="165" endPos="250">'
        f'{exit_path}</trainStop></additional>')


def requests():
    return [
        {"id": "service.1", "kind": "train", "type": "unit", "line": "R",
         "edges": ["up.a", "up.b"], "stops": ["central", "terminal"],
         "departMs": 3000, "dwellMs": 5000, "departSpeed": 5.0},
        {"id": "rider", "kind": "ride", "type": "walker", "line": "R",
         "stops": ["central", "terminal"], "departMs": 2000},
    ]


def main():
    if not getattr(api, "PSIM2_INPROCESS", False):
        raise RuntimeError("run with the psim2 in-process adapter")
    with tempfile.TemporaryDirectory() as tmp:
        d = Path(tmp)
        os.environ["PSIM2_CACHE_DIR"] = str(d / "cache")
        setup(d)
        try:
            api.start(["sumo", "-n", str(d / "rail.xml"), "-a", str(d / "stops.xml"), "-r", str(d / "types.xml"),
                       "--step-length", "0.5", "--no-step-log", "--threads", "4"])
            api.simulationStep(1)
            with CityTraffic(api) as host:
                host.enqueue(requests())
                replies = host.flush()
                if any(r["status"] != "accepted" for r in replies):
                    raise RuntimeError(replies)
                print(json.dumps(replies))
                for t in (2.5, 10, 30, 50, 120):
                    api.simulationStep(t)
                    print(json.dumps(api.getMobilityFrame(includePending=True, includeFinished=True,
                                                          includeRoutes=True, includeInfrastructure=True)))
                if api.simulation.getMinExpectedNumber():
                    raise RuntimeError("service did not clear the line")
        finally:
            if api.isLoaded():
                api.close()


if __name__ == "__main__":
    main()
