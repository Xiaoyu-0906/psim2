"""Roadside platforms keep their access geometry and waiting/boarding identities."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET

from test_net_updates import LIB, ROOT, add_side_road


def network():
    root = ET.Element("net", version="1.20")
    for road, y, role in (("local", 0, "bus"), ("entry", 12, "pedestrian"), ("exit", -12, "pedestrian")):
        edge = ET.SubElement(root, "edge", id=road, attrib={"from": road + "0", "to": road + "1"})
        ET.SubElement(edge, "lane", id=road + "_0", index="0", speed="10", length="300", width="3.2",
                      allow=role, shape=f"0,{y} 300,{y}")
    for road in ("local", "entry", "exit"):
        ET.SubElement(root, "junction", id=road + "0", type="dead_end", incLanes="", intLanes="")
        ET.SubElement(root, "junction", id=road + "1", type="dead_end", incLanes=road + "_0", intLanes="")
    return ET.tostring(root, encoding="unicode")


def run(api, check, edits, threads):
    basic = network()
    extended = add_side_road(basic)
    Path("roads.xml").write_text(extended)
    Path("fleet.xml").write_text('<routes><vType id="walker" vClass="pedestrian" speedDev="0"/>'
                                 '<vType id="bus" vClass="bus" personCapacity="5" speedDev="0" sigma="0"/></routes>')
    Path("stops.xml").write_text(
        '<additional><busStop id="homes" lane="local_0" startPos="20" endPos="40">'
        '<access lane="entry_0" pos="30" length="12"/></busStop>'
        '<busStop id="work" lane="local_0" startPos="225" endPos="245">'
        '<access lane="exit_0" pos="235" length="12"/></busStop></additional>')
    api.start(["sumo", "-n", "roads.xml", "-r", "fleet.xml", "-a", "stops.xml", "--threads", str(threads),
               "--step-length", "0.5", "--pedestrian.striping.dawdling", "0", "--no-step-log"])
    line = dict(line="L", stops=["homes", "work"])
    tasks = [dict(line, id="shuttle", type="bus", kind="bus", edges=["local"], departMs=25000, dwellMs=6000),
             dict(line, id="worker", type="walker", kind="ride", departPos=22, arrivalPos=267,
                  **{"from": "entry", "to": "exit"})]
    result = api.submitTrips(tasks, expectedRevision=0)
    check.assertEqual([row["status"] for row in result["rows"]], ["accepted", "accepted"], result)
    if edits:
        result = api.publishNetwork(extended, live=True, expectedRevision=0)
        check.assertEqual(result["status"], "published", result)

    def observe():
        data = api.getMobilityFrame(includeFinished=True, includePending=True, includeRoutes=True,
                                    includeInfrastructure=True)
        return data["timeMs"], data["people"], data["vehicles"], data["stops"]

    def edit(xml, status):
        rev, before = api.getNetworkRevision(), observe()
        reply = api.publishNetwork(xml, expectedRevision=rev, live=True, dryRun=True)
        check.assertEqual(reply["status"], "preview" if status == "published" else "rejected", reply)
        check.assertEqual(observe(), before)
        reply = api.publishNetwork(xml, expectedRevision=rev, live=True)
        check.assertEqual(reply["status"], status, reply)
        check.assertEqual(observe(), before)

    history, phases = [], []
    for _ in range(320):
        api.simulationStep()
        sample = observe()
        history.append(sample)
        person, = sample[1]
        if phases and phases[-1] == person["state"]:
            continue
        phases.append(person["state"])
        if person["state"] == "arrived":
            break
        if not edits:
            continue
        if phases == ["walking", "transferring"]:
            # Identity alone cannot move the platform entrance during access.
            current = ET.fromstring(basic)
            current.find("edge[@id='entry']/lane").set("shape", "0,24 300,24")
            edit(ET.tostring(current, encoding="unicode"), "rejected")
            bad = api.setLanePermissions({"entry_0": ["bus"]}, expectedRevision=api.getNetworkRevision())
            check.assertEqual(bad["status"], "rejected", bad)
            check.assertEqual(observe(), sample)
        edit(basic if len(phases) % 2 == 0 else extended, "published")
        if len(phases) == 2:
            api.simulation.saveState("access.xml")
            resume = len(history)
    check.assertEqual(phases, ["walking", "transferring", "waiting-transit", "riding",
                               "transferring", "walking", "arrived"])
    check.assertEqual(api.simulation.getMinExpectedNumber(), 0)
    if edits:
        api.simulation.loadState("access.xml")
        check.assertEqual(observe(), history[resume - 1])
        for expected in history[resume:]:
            api.simulationStep()
            check.assertEqual(observe(), expected)
    return history


@unittest.skipUnless(LIB.is_file(), "requires the psim2 in-process library")
class PlatformAccess(unittest.TestCase):
    def test_occupied_entrances_survive_reindexing(self):
        baseline = None
        for kind, threads in (("fixed", 1), ("edit", 1), ("edit", 6)):
            with self.subTest(kind=kind, threads=threads), tempfile.TemporaryDirectory() as folder:
                env = dict(os.environ, LIBSUMO_AS_TRACI="quiet", PYTHONPATH=str(ROOT / "experimental/inprocess"),
                           PSIM2_CACHE_DIR=str(Path(folder) / "cache"))
                p = subprocess.run([sys.executable, str(Path(__file__).resolve()), kind, str(threads)],
                                   cwd=folder, env=env, text=True, capture_output=True, timeout=90)
                self.assertEqual(p.returncode, 0, p.stderr[-1900:])
                trace = (Path(folder) / "history.json").read_bytes()
                if baseline is None:
                    baseline = trace
                self.assertEqual(trace, baseline)


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[2].isdigit():
        import libsumo
        try:
            trace = run(libsumo, unittest.TestCase(), sys.argv[1] == "edit", int(sys.argv[2]))
            Path("history.json").write_text(json.dumps(trace, sort_keys=True))
        finally:
            if libsumo.isLoaded():
                libsumo.close()
    else:
        unittest.main()
