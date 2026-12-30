"""An unrelated network replacement must keep the controller chosen by a client."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from test_net_updates import ROOT, LIB, add_side_road, car, signal


@unittest.skipUnless(LIB.is_file(), "build the in-process library")
class LiveProgram(unittest.TestCase):
    def test_retain_runtime_choice_and_verify_input_programs(self):
        with tempfile.TemporaryDirectory() as folder:
            d = Path(folder)
            base = signal()
            original = base[base.index("<tlLogic"):base.index("</tlLogic>") + len("</tlLogic>")]
            other = original.replace('programID="0"', 'programID="other"').replace('duration="10"', 'duration="6"')
            base = base.replace(original, other + original)
            (d / "initial.xml").write_text(add_side_road(base))
            (d / "plain.xml").write_text(base)
            (d / "changed.xml").write_text(base.replace('duration="10"', 'duration="9"', 1))
            (d / "changed-alt.xml").write_text(base.replace('duration="6"', 'duration="8"', 1))
            (d / "swapped.xml").write_text(base.replace(other + original, original + other))
            (d / "cars.xml").write_text('<routes><vType id="car" sigma="0" speedDev="0"/>'
                                         + car("go", "a b", 14, 2) + car("turn", "c b", 22, 3) + '</routes>')
            env = dict(os.environ, PYTHONPATH=str(ROOT / "experimental/inprocess"),
                       PSIM2_CACHE_DIR=str(d / "cache"), LIBSUMO_AS_TRACI="quiet")
            for choice in ("other", "online", "added", "0"):
                with self.subTest(choice=choice):
                    subprocess.run([sys.executable, "-c", CLIENT, choice], cwd=d, check=True, timeout=40, env=env)


CLIENT = """
import sys
import libsumo as sim
from traci.constants import TL_CURRENT_PHASE
choice = sys.argv[1]
tl = sim.trafficlight
def sample():
    v = sim.vehicle
    return [sim.simulation.getTime(), tl.getProgram("y"), tl.getRedYellowGreenState("y"),
            tl.getPhase("y"), tl.getSpentDuration("y"), tl.getNextSwitch("y"),
            [(k.programID, k.currentPhaseIndex, [(p.duration, p.state, p.name) for p in k.phases])
             for k in tl.getAllProgramLogics("y")],
            [(i,v.getLaneID(i),v.getLanePosition(i),v.getSpeed(i)) for i in v.getIDList()]]
def change(path, rev, status, dry=False):
    before = sample()
    row = sim.publishNetwork(path, expectedRevision=rev, migrateOccupied=True, dryRun=dry)
    assert row["status"] == status, (choice, path, row["reason"])
    assert before == sample() and sim.getNetworkRevision() == rev + (status=="published")
def run(edit):
    sim.start(["sumo","-n","initial.xml","-r","cars.xml","--step-length","0.2","--threads","4"])
    try:
        sim.simulationStep(2)
        assert tl.getProgram("y") == "0"
        if choice == "other":
            tl.setProgram("y", choice)
        elif choice == "online":
            tl.setRedYellowGreenState("y", "rr")
        else:
            tl.setProgramLogic("y", tl.Logic(choice, 0, 1, [tl.Phase(4, "Gr", name="go"), tl.Phase(2, "yr"),
                                                        tl.Phase(3, "rG", name="turn"), tl.Phase(2, "ry")]))
        sim.simulationStep(3)
        assert tl.getProgram("y") == choice
        if edit:
            for file in ("changed.xml", "changed-alt.xml", "swapped.xml"):
                change(file, 0, "rejected")
            change("plain.xml", 0, "preview", True)
            change("plain.xml", 0, "published")
        sim.simulation.saveState("cut.xml")
        def trace():
            tl.subscribe("y", [TL_CURRENT_PHASE])
            rows=[]
            for i in range(100):
                if i == 10 and edit:
                    change("initial.xml", 1, "published")
                if i == 19:
                    tl.setProgram("y", "0" if choice=="other" else "other")
                if i == 41:
                    tl.setProgram("y", choice)
                sim.simulationStep()
                assert tl.getSubscriptionResults("y")[TL_CURRENT_PHASE] == tl.getPhase("y")
                rows.append(sample())
            return rows
        ref = trace()
        sim.simulation.loadState("cut.xml")
        assert trace() == ref
        return ref
    finally:
        sim.close()
assert run(False) == run(True)
"""

if __name__ == "__main__":
    unittest.main()
