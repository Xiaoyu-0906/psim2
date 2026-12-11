"""Compare the official TraCI client step by step against SUMO 1.28 and psim2."""
import argparse
import contextlib
import gzip
import json
import math
import os
from pathlib import Path
import statistics
import sys
import tempfile
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
HOME = Path(os.environ["SUMO_HOME"])
sys.path.insert(0, str(HOME / "tools"))
import sumolib
import traci
from traci import constants as tc

VEHICLE = ("getSpeed getPosition getAngle getRoadID getLaneID getLaneIndex getLanePosition getTypeID getWaitingTime "
           "getAccumulatedWaitingTime getAllowedSpeed getTimeLoss getLength getMinGap").split()
LAST_STEP = ("getLastStepVehicleNumber getLastStepMeanSpeed getLastStepVehicleIDs getLastStepOccupancy "
             "getLastStepLength getLastStepHaltingNumber").split()
SIMULATION = ("getTime getDeltaT getMinExpectedNumber getDepartedNumber getDepartedIDList getArrivedNumber "
              "getArrivedIDList getPendingVehicles getStartingTeleportNumber getEndingTeleportNumber").split()
LIGHT = "getRedYellowGreenState getPhase getPhaseDuration getProgram getNextSwitch".split()


@contextlib.contextmanager
def session(binary, args):
    # Exercise the same discovery and startup path used by downstream scripts.
    os.environ["SUMO_BINARY"] = str(binary)
    traci.start([sumolib.checkBinary("sumo"), *map(str, args)], numRetries=5)
    try:
        yield traci
    finally:
        traci.close()


def fixed_demand(net, path):
    """Use two fixed movements on the supplied network for physical comparisons without random draws."""
    with (gzip.open if str(net).endswith(".gz") else open)(net, "rb") as f:
        root = ET.parse(f).getroot()
    connections = [c for c in root.findall("connection") if not c.get("from").startswith(":")
                   and c.get("dir") != "t"]
    lanes = {(e.get("id"), l.get("index")): l for e in root.findall("edge") for l in e.findall("lane")}
    def allowed(l, cls):
        return cls not in l.get("disallow", "").split() and ("allow" not in l.attrib or cls in l.get("allow").split())
    vehicle_class = "passenger"
    for cls in ("passenger", "rail", "bicycle"):
        eligible = [c for c in connections if all(allowed(lanes[c.get(side),c.get(side+"Lane")], cls) for side in ("from","to"))]
        if eligible:
            connections, vehicle_class = eligible, cls
            break
    if not connections:
        route = [next(e.get("id") for e in root.findall("edge") if not e.get("function"))]
        movements = [(route, "0")]
    else:
        signals = [c for c in connections if c.get("tl")]
        pool = [c for c in signals if c.get("tl") == signals[0].get("tl")] if signals else connections
        pool = sorted(pool, key=lambda c: c.get("dir") != "s")
        moves = {}
        for c in pool:
            moves.setdefault(c.get("from"), c)
        movements = [([c.get("from"), c.get("to")], c.get("fromLane")) for c in list(moves.values())[:2]]
    r = ET.Element("routes")
    ET.SubElement(r, "vType", id="car", vClass=vehicle_class, sigma="0", speedFactor="1", speedDev="0")
    for i in range(8):
        edges, lane = movements[i % len(movements)]
        v = ET.SubElement(r, "vehicle", id=f"v{i}", type="car", depart=str(3*i), departLane=lane,
                          departPos="base", departSpeed="0")
        ET.SubElement(v, "route", edges=" ".join(edges))
    ET.ElementTree(r).write(path, encoding="utf-8")
    return movements


def values(domain, methods, *args):
    return {name:getattr(domain, name)(*args) for name in methods}


def program(logic):
    return (logic.programID, logic.type, logic.currentPhaseIndex,
            [(p.duration,p.state,p.minDur,p.maxDur,p.next,p.name) for p in logic.phases], logic.subParameter)


def capture(c, steps):
    sim, tls, lane, veh = c.simulation, c.trafficlight, c.lane, c.vehicle
    lanes, edges, lights = lane.getIDList(), c.edge.getIDList(), tls.getIDList()
    light = lights[0] if lights else None
    controlled = tls.getControlledLanes(light) if light else ()
    sample = list(dict.fromkeys(controlled))[:3] or [next((l for l in lanes if not l.startswith(":")),lanes[0])]
    sample_edges = list(dict.fromkeys(lane.getEdgeID(l) for l in sample))
    info = dict(version=c.getVersion()[0], lanes=lanes, edges=edges, lights=lights,
                geometry={l:values(lane, ("getLength","getMaxSpeed","getShape","getEdgeID"), l) for l in sample},
                controlled=controlled, links=tls.getControlledLinks(light) if light else (),
                programs=[program(p) for p in tls.getAllProgramLogics(light)] if light else [])
    c.setOrder(1)
    sim.subscribe([tc.VAR_TIME,tc.VAR_DEPARTED_VEHICLES_IDS])
    lane.subscribe(sample[0], [tc.LAST_STEP_VEHICLE_NUMBER,tc.VAR_MAXSPEED])
    c.edge.subscribe(sample_edges[0], [tc.LAST_STEP_MEAN_SPEED])
    if light: tls.subscribe(light,[tc.TL_CURRENT_PHASE,tc.TL_RED_YELLOW_GREEN_STATE])
    result = [info]
    limit = lane.getMaxSpeed(sample[0])
    subscribed = set()
    for t in range(steps+1):
        if t: c.simulationStep()
        if t == 4: lane.setMaxSpeed(sample[0],limit*.75)
        if t == 11: lane.setMaxSpeed(sample[0],limit)
        if light and t == 2: tls.setPhase(light,0)
        if light and t == 3: tls.setPhaseDuration(light,9.)
        if light and t == 8:
            logic = tls.getAllProgramLogics(light)[0]
            logic.programID = "comparison"
            logic.type = 0
            logic.currentPhaseIndex = 0
            tls.setProgramLogic(light,logic)
        if light and t == 9: tls.setRedYellowGreenState(light,"r"*len(tls.getRedYellowGreenState(light)))
        if light and t == 18: tls.setProgram(light,"comparison")
        if light and t == 27: tls.setProgram(light,info["programs"][0][0])
        vehicles = veh.getIDList()
        for v in vehicles:
            if v not in subscribed:
                veh.subscribe(v, [tc.VAR_SPEED,tc.VAR_LANEPOSITION])
                subscribed.add(v)
        result.append(dict(simulation=values(sim,SIMULATION),vehicleIDs=vehicles,count=veh.getIDCount(),
                           vehicle={v:values(veh,VEHICLE,v) for v in vehicles},
                           lane={l:values(lane,[*LAST_STEP,"getMaxSpeed"],l) for l in sample},
                           edge={e:values(c.edge,LAST_STEP,e) for e in sample_edges},
                           signal=values(tls,LIGHT,light) if light else {},
                           subscriptions=[sim.getSubscriptionResults(),lane.getSubscriptionResults(sample[0]),
                                          c.edge.getSubscriptionResults(sample_edges[0]),
                                          tls.getSubscriptionResults(light) if light else {},
                                          veh.getAllSubscriptionResults()]))
    return result


def compare(a,b):
    counts = {}
    first = {}
    checked = 0
    def diff(x,y,key,frame):
        nonlocal checked
        if isinstance(x,dict) and isinstance(y,dict) and set(x)==set(y):
            for k in x: diff(x[k],y[k],key+"/"+str(k),frame)
        elif isinstance(x,(list,tuple)) and isinstance(y,(list,tuple)) and len(x)==len(y):
            for i,j in zip(x,y): diff(i,j,key,frame)
        else:
            checked += 1
            equal = (math.isclose(x,y,rel_tol=0,abs_tol=1e-9) if isinstance(x,float) and isinstance(y,float) else x==y)
            if not equal:
                counts[key]=counts.get(key,0)+1
                first.setdefault(key,[frame,str(x)[:180],str(y)[:180]])
    if len(a)!=len(b): raise AssertionError("trace length mismatch")
    for frame,(x,y) in enumerate(zip(a,b)): diff(x,y,"",frame-1)
    return dict(checked=checked,differences=sum(counts.values()),counts=counts,first=first)


def benchmark(c,steps):
    t=time.perf_counter()
    for _ in range(steps): c.simulationStep()
    step=(time.perf_counter()-t)/steps
    t=time.perf_counter()
    for _ in range(steps*4): c.simulation.getTime()
    return step,(time.perf_counter()-t)/(steps*4)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("net",type=Path)
    p.add_argument("--routes",type=Path)
    p.add_argument("--steps",type=int,default=60)
    p.add_argument("--output",type=Path,required=True)
    p.add_argument("--benchmark",action="store_true")
    p.add_argument("--rl",action="store_true")
    a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=a.output) as tmp:
        route=a.routes.resolve() if a.routes else Path(tmp).resolve()/"fixed.rou.xml"
        if not a.routes: fixed_demand(a.net,route)
        common=["-n",a.net.resolve(),"-r",route,"--seed","23423","--waiting-time-memory","15","--no-warnings","--no-step-log"]
        engines={"sumo":HOME/"bin/sumo","psim":ROOT/"tools/psim2-sumo"}
        if a.benchmark:
            times={k:[] for k in engines}
            for rep in range(5):
                for k in (list(engines) if rep%2==0 else list(reversed(engines))):
                    with session(engines[k],common) as c: times[k].append(benchmark(c,a.steps))
            summary={k:[statistics.median(col) for col in zip(*samples)] for k,samples in times.items()}
            (a.output/"timing.json").write_text(json.dumps(dict(median_seconds=summary,samples=times),indent=2))
            print(summary);return 0
        if a.rl:
            from signal_episode import episode
        traces={}
        times={}
        runs=3 if a.rl else 1
        for k,binary,extra in [("sumo",engines["sumo"],[]),("ordered",engines["psim"],["--psim2.sumo-order"]),
                               ("one",engines["psim"],["--threads","1"]),("four",engines["psim"],["--threads","4"])]:
            times[k]=[];traces[k]=[]
            for _ in range(runs):
                t=time.perf_counter()
                with session(binary,common+extra) as c: traces[k].extend(episode(c,a.steps) if a.rl else capture(c,a.steps))
                times[k].append(time.perf_counter()-t)
            (a.output/(k+".json")).write_text(json.dumps(traces[k],sort_keys=True,separators=(",",":")))
        res=compare(traces["sumo"],traces["ordered"])
        res["threads_identical"]=(a.output/"one.json").read_bytes()==(a.output/"four.json").read_bytes()
        res["elapsed_seconds"]=times
        (a.output/"comparison.json").write_text(json.dumps(res,indent=2))
        print(res["checked"],"values;",res["differences"],"differences; threads identical",res["threads_identical"])
        return int(res["differences"]!=0 or not res["threads_identical"])


if __name__ == "__main__":
    sys.exit(main())
