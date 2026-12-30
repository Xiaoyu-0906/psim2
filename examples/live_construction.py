"""Run with the psim2 in-process adapter. No game files or graphics required."""
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import libsumo as sim


def roads(height):
    """Two distinct roads. Moving the upper one to y=0 creates a deliberate overlap."""
    return f"""<net version="1.20">
        <edge id="base" from="a" to="b">
            <lane id="base_0" index="0" speed="10" length="200" shape="0,0 200,0"/>
        </edge>
        <edge id="work" from="p" to="q">
            <lane id="work_0" index="0" speed="10" length="200" shape="0,{height} 200,{height}"/>
        </edge>
        <junction id="a" type="dead_end" x="0" y="0" incLanes="" intLanes=""/>
        <junction id="b" type="dead_end" x="200" y="0" incLanes="base_0" intLanes=""/>
        <junction id="p" type="dead_end" x="0" y="{height}" incLanes="" intLanes=""/>
        <junction id="q" type="dead_end" x="200" y="{height}" incLanes="work_0" intLanes=""/>
    </net>"""


DEMAND = """<routes>
    <vType id="car" speedDev="0" sigma="0"/>
    <vehicle id="one" type="car" depart="0" departPos="10" departSpeed="4"><route edges="base"/></vehicle>
    <vehicle id="two" type="car" depart="0" departPos="10" departSpeed="4"><route edges="work"/></vehicle>
</routes>"""


def require(ok, error):
    if not ok:
        raise RuntimeError(error)


def sample(label):
    frame = sim.getVehicleFrame()
    print(json.dumps(dict(action=label, timeMs=frame.timeMs, revision=frame.revision, epoch=frame.epoch,
                          cars=[dict(id=v.id, lane=v.laneID, slot=v.slot, segment=v.segment,
                                     x=v.x, y=v.y, speed=v.speed) for v in frame.vehicles])))
    return frame


def edit(directory):
    sim.simulationStep(2)
    before = sample("before")
    require([v.id for v in before.vehicles] == ["one", "two"], "expected two active vehicles")
    proposal = dict(networkXML=roads(0), expectedRevision=before.revision,
                    maxDisplacement=5, migrateOccupied=True)
    strict = sim.publishNetwork(**proposal, dryRun=True)
    require(strict["status"] == "rejected" and "body overlap" in strict["reason"], strict)
    require(sample("strict-rejection") == before, "rejection changed the simulation")

    # The worker prepares only the road graph. The owner can keep
    # stepping until the editor chooses to inspect the proposal.
    with ThreadPoolExecutor(1) as worker:
        task = sim.precompileNetwork(roads(0), executor=worker, native=True)
        sim.simulationStep(3)
        task.result(timeout=30)
    live = sample("driving")
    preview = sim.publishNetwork(**proposal, construction=True, dryRun=True)
    require(preview["status"] == "preview" and preview.get("preloaded"), preview)
    require(preview["physicalMigration"]["bodyOverlapCount"] == 1, preview)
    require(sim.getVehicleFrame() == live, "preview changed the simulation")
    require(sim.getLaneGeometry(["work_0"]).lanes[0].points[0] == (0., 4.), "preview moved the map")
    commit = sim.publishNetwork(**proposal, construction=True)
    require(commit["status"] == "published" and commit["physicalMigration"] == preview["physicalMigration"], commit)
    require(commit.get("preloaded"), "map inspection invalidated the preview")
    contact = sample("construction")
    geometry = sim.getLaneGeometry(["work_0"])
    require(geometry[:3] == contact[:3] and geometry.lanes[0].points[0] == (0., 0.), "map and traffic disagree")
    one, two = contact.vehicles
    require(one.x == two.x and one.y == two.y, "expected overlap at publication")
    require(one == live.vehicles[0] and two.segment == live.vehicles[1].segment + 1, "unexpected track break")

    cut = str(directory / "work.xml.gz")
    sim.simulation.saveState(cut)
    sim.simulationStep(5)
    undo = sim.publishNetwork(roads(4), expectedRevision=contact.revision, migrateOccupied=True)
    require(undo["status"] == "published", undo)
    back = sample("restored-road")
    require([v.y for v in back.vehicles] == [0, 4], "could not restore original road")

    # Move only the centre of the road, then restore it exactly.
    bend = sim.setLaneShapes({"work_0": [(0, 4), (100, 6), (200, 4)]}, expectedRevision=back.revision)
    require(bend["status"] == "published", bend)
    bent = sample("bend")
    edits = sim.getLaneGeometry()
    require(edits[:3] == bent[:3] and edits.lanes[0].points[1] == (100., 6.), "missing bend")
    restored = sim.setLaneShapes({"work_0": None}, expectedRevision=bend["revision"])
    require(restored["status"] == "published", restored)
    require(not sim.getLaneGeometry().lanes, "undone bend stayed on the map")
    require([v[:-1] for v in sample("undo-bend").vehicles] == [v[:-1] for v in back.vehicles],
            "restoration changed vehicle state")

    sim.simulation.loadState(cut)
    rewind = sample("rewind")
    require(rewind.epoch != contact.epoch and rewind.revision == contact.revision, "stale observer epoch")
    require([v[:-1] for v in rewind.vehicles] == [v[:-1] for v in contact.vehicles], "lost vehicle state")
    sim.simulationStep(6)
    require(len(sample("continued").vehicles) == 2, "construction lost traffic")


def main():
    with TemporaryDirectory() as tmp:
        directory = Path(tmp)
        network, demand = directory / "road.net.xml", directory / "demand.rou.xml"
        network.write_text(roads(4), encoding="utf-8")
        demand.write_text(DEMAND, encoding="utf-8")
        sim.start(["sumo", "-n", network, "-r", demand, "--no-step-log", "--threads", 4])
        try:
            edit(directory)
        finally:
            sim.close()


if __name__ == "__main__":
    main()
