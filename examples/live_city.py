"""A small host supplies roads, entrances and tasks. psim2 returns activities, without a renderer."""
import json
import os
from pathlib import Path
import tempfile

import libsumo as api
from city import CityTraffic, RoadPlan


def streets(*, sidewalk=False):
    plan = RoadPlan()
    for name, x, y in [("west", 0, 0), ("fork", 180, 0), ("merge", 380, 0), ("east", 600, 0),
                       ("stopA", 0, 60), ("stopB", 300, 60), ("park", 0, 90), ("gate", 120, 90)]:
        plan.junction(name, x, y)
    plan.road("approach", "west", "fork", speed=14, lanes=2)
    plan.road("main", "fork", "merge", speed=22, priority=5)
    plan.road("bypass", "fork", "merge", speed=11, priority=2, shape=[(180, 0), (280, -70), (380, 0)])
    plan.road("exit", "merge", "east", speed=14)
    plan.connections("approach", [(0, "bypass", 0), (1, "main", 0)])
    local = [{"allow": ["bus"]}]
    if sidewalk:
        local.insert(0, {"allow": ["pedestrian"], "width": 2.8})
    plan.road("local", "stopA", "stopB", speed=10, lanes=local)
    plan.road("path", "park", "gate", speed=2, lanes=[{"allow": ["pedestrian"], "width": 3}])
    return plan


def setup(folder, *, sidewalk=False):
    plan = streets(sidewalk=sidewalk)
    (folder / "roads.xml").write_text(plan.compile())
    (folder / "types.xml").write_text(
        '<routes><vType id="car" speedDev="0" sigma="0"/>'
        '<vType id="freight" vClass="truck" speedDev="0" sigma="0"/>'
        '<vType id="shuttle" vClass="bus" personCapacity="30" speedDev="0" sigma="0"/>'
        '<vType id="walker" vClass="pedestrian" speedDev="0"/></routes>')
    lane = "local_1" if sidewalk else "local_0"
    (folder / "stops.xml").write_text(
        f'<additional><busStop id="residential" lane="{lane}" startPos="20" endPos="40"/>'
        f'<busStop id="factory" lane="{lane}" startPos="225" endPos="245"/></additional>')
    return plan


def start(folder, threads=4):
    api.start(["sumo", "-n", str(folder / "roads.xml"), "-r", str(folder / "types.xml"),
               "-a", str(folder / "stops.xml"), "--threads", str(threads),
               "--step-length", "0.5", "--no-step-log", "--time-to-teleport", "60"])
    row = api.publishNetwork(str(folder / "roads.xml"), expectedRevision=0, live=True)
    if row["status"] != "published":
        raise RuntimeError(row["reason"])


def demand(city):
    city.entrance("homes.drive", "approach", 10)
    city.entrance("factory.staff", "exit", 160)
    city.entrance("factory.dock", "exit", 192)
    city.entrance("homes.walk", "path", 6)
    city.entrance("park.walk", "path", 60)
    city.enqueue([
        {"id": "commute", "type": "car", "fromAccess": "homes.drive", "toAccess": "factory.staff"},
        {"id": "delivery", "type": "freight", "from": "approach", "toAccess": "factory.dock", "departMs": 9000},
        {"id": "visitor", "kind": "walk", "type": "walker", "fromAccess": "homes.walk", "toAccess": "park.walk"},
        {"id": "line-1.0", "kind": "bus", "type": "shuttle", "line": "line-1", "edges": ["local"],
         "stops": ["residential", "factory"], "dwellMs": 6000, "departMs": 4000},
        {"id": "worker", "kind": "ride", "type": "walker", "line": "line-1",
         "stops": ["residential", "factory"]},
    ])


def commute(city):
    """Use with setup(folder, sidewalk=True). Both walks belong to the same passenger."""
    city.entrance("front.door", "local", 8)
    city.entrance("office.door", "local", 280)
    city.enqueue([
        {"id": "worker", "kind": "ride", "type": "walker", "line": "line-1",
         "stops": ["residential", "factory"], "fromAccess": "front.door", "toAccess": "office.door"},
        {"id": "line-1.0", "kind": "bus", "type": "shuttle", "line": "line-1", "edges": ["local"],
         "stops": ["residential", "factory"], "dwellMs": 6000, "departMs": 25000},
    ])


def main():
    if not getattr(api, "PSIM2_INPROCESS", False):
        raise RuntimeError("run with the psim2 in-process adapter")
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        os.environ["PSIM2_CACHE_DIR"] = str(folder / "cache")
        plan = setup(folder)
        try:
            start(folder)
            with CityTraffic(api) as city:
                demand(city)
                while city.pending:
                    print(json.dumps(city.flush(3)))
                    api.simulationStep()
                plan.remove_road("main")
                city.prepare(plan, roam=True)
                api.simulationStep()
                # A real host polls publish() each frame. Block here to
                # make the example's effective edit time reproducible.
                change = city.publish(block=True)
                if change["status"] != "published":
                    raise RuntimeError(change["reason"])
                print(json.dumps(change))
                for t in (2, 12, 25, 55, 110):
                    api.simulationStep(t)
                    print(json.dumps(api.getMobilityFrame(includeRoutes=True, includePending=True,
                                                          includeFinished=True), ensure_ascii=False))
        finally:
            if api.isLoaded():
                api.close()


if __name__ == "__main__":
    main()
