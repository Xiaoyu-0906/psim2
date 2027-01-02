"""A car and a passenger respond to one live closure. Print only activity changes."""
import json
import os
from pathlib import Path
import tempfile

from city import CityTraffic
import libsumo as api
import live_city


def setup(folder):
    plan = live_city.setup(folder, sidewalk=True)
    plan.junction("house", -260, 60).junction("corner", -180, 60)
    footway = [{"allow": ["pedestrian"], "width": 3}]
    plan.road("walkIn", "house", "corner", speed=2, lanes=footway)
    plan.road("shortWalk", "corner", "stopA", speed=2, lanes=footway)
    plan.road("longWalk", "corner", "stopA", speed=2, lanes=footway,
              shape=[(-180, 60), (-90, 125), (0, 60)])
    (folder / "roads.xml").write_text(plan.compile())


def run(folder, threads=4):
    setup(folder)
    live_city.start(folder, threads)
    events = []
    with CityTraffic(api) as city:
        city.entrance("home.drive", "approach", 10).entrance("work.drive", "exit", 160)
        city.entrance("home.walk", "walkIn", 48).entrance("work.walk", "local", 280)
        driver = dict(id="driver", type="car", fromAccess="home.drive", toAccess="work.drive")
        tickets = city.queue_routes([driver, dict(driver, id="cancel")])
        city.cancel_route("cancel", tickets["cancel"])
        query = city.flush_routes(leg_budget=1)
        if query["rows"][0]["status"] != "routed" or not city.routes_current(query):
            raise RuntimeError(query)
        city.enqueue([driver,
                      dict(id="worker", kind="ride", type="walker", line="line-1",
                           fromAccess="home.walk", toAccess="work.walk", stops=["residential", "factory"]),
                      dict(id="bus", kind="bus", type="shuttle", line="line-1", edges=["local"],
                           stops=["residential", "factory"], departMs=225000, dwellMs=6000)])
        receipt = city.flush()
        if any(row["status"] != "accepted" for row in receipt):
            raise RuntimeError(receipt)

        def observe():
            frame = api.getMobilityFrame(includeFinished=True, includePending=True, includeRoutes=True)
            person, = frame["people"]
            if not events or person["state"] != events[-1]["person"]["state"]:
                events.append(dict(timeMs=frame["timeMs"], revision=frame["revision"],
                                   person=person, vehicles=frame["vehicles"]))
            return person

        api.simulationStep(2)
        before = observe()
        if "shortWalk" not in before["route"]:
            raise RuntimeError(before)
        # The car can detour. The passenger has no legal path to the
        # boarding stop until the longer sidewalk is reopened.
        result = api.setLanePermissions({"main_0": ["bus"], "shortWalk_0": [], "longWalk_0": []},
                                        expectedRevision=api.getNetworkRevision())
        if result["status"] != "published" or city.routes_current(query):
            raise RuntimeError(result)
        api.simulationStep()
        held = observe()
        if held["state"] != "waiting-path" or "bypass" not in events[-1]["vehicles"][0]["route"]:
            raise RuntimeError(events[-1])
        api.simulationStep(12)
        if observe() != held:
            raise RuntimeError("pedestrian moved while both sidewalks were closed")
        result = api.restoreLaneOverrides(["longWalk_0"], expectedRevision=api.getNetworkRevision())
        if result["status"] != "published":
            raise RuntimeError(result)
        resumed = observe()
        if "longWalk" not in resumed["route"] or resumed["pose"] != held["pose"]:
            raise RuntimeError(resumed)
        while api.simulation.getTime() < 360 and api.simulation.getMinExpectedNumber():
            api.simulationStep()
            observe()
        expected = ["walking", "waiting-path", "walking", "waiting-transit", "riding", "walking", "arrived"]
        if [row["person"]["state"] for row in events] != expected or api.simulation.getMinExpectedNumber():
            raise RuntimeError(events)
        if events[4]["person"]["vehicle"] != "bus" or any(v["state"] != "arrived" for v in events[-1]["vehicles"]):
            raise RuntimeError("passenger or vehicle accounting failed")
    return events


def main():
    if not getattr(api, "PSIM2_INPROCESS", False):
        raise RuntimeError("run with the psim2 in-process adapter")
    with tempfile.TemporaryDirectory() as tmp:
        try:
            os.environ["PSIM2_CACHE_DIR"] = str(Path(tmp) / "cache")
            for row in run(Path(tmp)):
                print(json.dumps(row))
        finally:
            if api.isLoaded():
                api.close()


if __name__ == "__main__":
    main()
