"""Emit a small host event stream while a car's bridge is cut and replaced."""
from copy import deepcopy
import json
import os
from pathlib import Path
import tempfile

from city import CityTraffic
import libsumo as api
import live_city


def emit(event, **payload):
    clock = api.getMobilityClock()
    print(json.dumps(dict(event=event, timeMs=clock.timeMs, revision=clock.revision,
                          epoch=clock.epoch, **payload), ensure_ascii=False))


def run(root):
    original = live_city.setup(root, sidewalk=True)
    live_city.start(root)
    with CityTraffic(api) as host:
        host.entrance("homes.drive", "approach", 10)
        host.entrance("factory.staff", "exit", 160)
        trip = {"id": "commute", "type": "car", "fromAccess": "homes.drive", "toAccess": "factory.staff"}
        emit("route", result=host.routes([trip])["rows"][0])
        host.enqueue([trip])
        live_city.commute(host)
        replies = host.flush()
        if not all(r["status"] == "accepted" for r in replies):
            raise RuntimeError(replies)
        emit("accepted", rows=replies)
        cursor = api.getTransferEvents()

        def sample(label):
            nonlocal cursor
            observation = api.getMobilityFrame(includeRoutes=True, includePending=True, includeFinished=True,
                                               includeContext=True, includeInfrastructure=True)
            cursor = api.getTransferEvents(after=cursor["latest"], epoch=cursor["epoch"])
            if cursor["missed"]:
                raise RuntimeError("missed transfer events")
            emit(label, vehicles=observation["vehicles"], people=observation["people"],
                 stops=observation["stops"], transfers=cursor["events"])
            return observation

        def change(name, draft):
            host.prepare(draft)
            # Blocking here fixes the effective edit time in the example.
            # Interactive hosts can poll once per simulation boundary.
            result = host.publish(block=True)
            if result["status"] != "published":
                raise RuntimeError(result["reason"])
            emit(name, migration=result["demandMigration"], holds=api.getRoadWorkState()["holds"])

        for _ in range(100):
            api.simulationStep()
            vehicle = next((v for v in api.getVehicleFrame().vehicles if v.id == "commute"), None)
            if vehicle and vehicle.laneID == "main_0" and vehicle.lanePosition > 35:
                break
        else:
            raise RuntimeError("car never reached the bridge")
        before = sample("on-bridge")
        replacement = deepcopy(original).remove_road("main")
        closed = deepcopy(replacement).remove_road("bypass")
        change("cut", closed)
        held = sample("relocating")
        if held["vehicles"][0]["pose"] is not None:
            raise RuntimeError("visible car on removed road")
        emit("no-path", result=host.routes([trip])["rows"][0])
        api.simulationStep(api.simulation.getTime() + 10)
        sample("waiting")
        change("bypass-open", replacement)
        api.simulationStep()
        resumed = sample("resumed")
        old, new = before["vehicles"][0], resumed["vehicles"][0]
        if old["slot"] != new["slot"] or old["segment"] == new["segment"] or new.get("lane") != "bypass_0":
            raise RuntimeError("lost vehicle identity or continuity break")
        for target in (40, 70, 130):
            api.simulationStep(target)
            last = sample("activity")
        if any(row["state"] != "arrived" for row in last["vehicles"] + last["people"]):
            raise RuntimeError("incomplete itinerary")
        emit("complete", outcome=api.getRoadWorkState())


def main():
    if not getattr(api, "PSIM2_INPROCESS", False):
        raise RuntimeError("run with the psim2 in-process adapter")
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        os.environ["PSIM2_CACHE_DIR"] = str(root / "cache")
        try:
            run(root)
        finally:
            if api.isLoaded():
                api.close()


if __name__ == "__main__":
    main()
