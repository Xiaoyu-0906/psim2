"""Default observation and differential waiting-time reward of sumo-rl, using only Python stdlib and TraCI.

Implements the equations in sumo_rl/environment/{observations,traffic_signal}.py (MIT).
One controller per signal, a deterministic action every five seconds, yellow for two seconds.
"""
import struct


def float32(x):
    return struct.unpack("f", struct.pack("f", x))[0]


class Signal:
    def __init__(self, c, light):
        self.c, self.id = c, light
        domain = c.trafficlight
        logic = domain.getAllProgramLogics(light)[0]
        states = [p.state for p in logic.phases if "y" not in p.state and any(ch not in "rs" for ch in p.state)]
        self.green = states
        self.phase = self.age = 0
        self.yellow = False
        self.previous_wait = 0.
        self.transitions = {}
        phases = [domain.Phase(60, state) for state in states]
        for i, a in enumerate(states):
            for j, b in enumerate(states):
                if i != j:
                    transition = "".join("y" if x in "Gg" and y in "rs" else x for x,y in zip(a,b))
                    self.transitions[i,j] = transition
                    phases.append(domain.Phase(2,transition))
        logic.phases, logic.type, logic.currentPhaseIndex = phases, 0, 0
        domain.setProgramLogic(light,logic)
        domain.setRedYellowGreenState(light,states[0])
        self.lanes = list(dict.fromkeys(domain.getControlledLanes(light)))
        outgoing = {links[0][1] for links in domain.getControlledLinks(light) if links}
        self.length = {l:c.lane.getLength(l) for l in sorted(set(self.lanes)|outgoing)}

    def action(self, choice):
        state = self.green[self.phase]
        if self.age >= 7 and choice != self.phase:
            state = self.transitions[self.phase,choice]
            self.phase, self.age, self.yellow = choice, 0, True
        self.c.trafficlight.setRedYellowGreenState(self.id,state)

    def update(self):
        self.age += 1
        if self.yellow and self.age == 2:
            self.c.trafficlight.setRedYellowGreenState(self.id,self.green[self.phase])
            self.yellow = False

    def read(self, ledger):
        lane, veh = self.c.lane, self.c.vehicle
        density, queue = [], []
        wait = 0.
        for l in self.lanes:
            capacity = self.length[l] / (2.5 + lane.getLastStepLength(l))
            density.append(min(1.,lane.getLastStepVehicleNumber(l)/capacity))
            queue.append(min(1.,lane.getLastStepHaltingNumber(l)/capacity))
            for v in lane.getLastStepVehicleIDs(l):
                here = veh.getLaneID(v)
                total = veh.getAccumulatedWaitingTime(v)
                by_lane = ledger.setdefault(v,{})
                by_lane[here] = total - sum(w for k,w in by_lane.items() if k != here)
                wait += by_lane[here]
        scaled = wait/100.
        reward, self.previous_wait = self.previous_wait-scaled, scaled
        observation = [float(i==self.phase) for i in range(len(self.green))]+[float(self.age>=7)]+density+queue
        return {"observation":[float32(x) for x in observation],"reward":reward}


def episode(c,steps):
    signals = [Signal(c,t) for t in c.trafficlight.getIDList()]
    if not signals: raise ValueError("The RL comparison requires a traffic light")
    records, ledger = [], {}
    for t in range(steps+1):
        if t: c.simulationStep()
        for s in signals:
            if t: s.update()
        if t % 5 == 0:
            records.append({s.id:s.read(ledger) for s in signals})
            for s in signals: s.action((t//5)%len(s.green))
    return records
