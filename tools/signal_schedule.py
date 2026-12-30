"""Fixed-time WAUT input shared by the converter and --psim2.check.

Times are resolved once to milliseconds, following Eclipse SUMO 1.28.0
NLHandler and MSTLLogicControl (DLR and contributors, EPL-2.0).
"""
import math

from psim2net import scene_token


def required(attrs, name, tag, identifier):
    if not attrs.get(name):
        subject = f"{tag} '{identifier}'" if identifier else f"a {tag}"
        raise ValueError(f"Attribute '{name}' is missing in definition of {subject}.")
    return attrs[name]


class Schedules:
    def __init__(self, parse_time, time2steps, sumo_bool):
        self.definitions = {}
        self.bindings = {}
        self.parse_time = parse_time
        self.time2steps = time2steps
        self.sumo_bool = sumo_bool

    def milliseconds(self, raw):
        value = self.parse_time(raw)
        if not math.isfinite(value) or not 0 <= value <= 9e12 or raw.count(":") > 3:
            raise ValueError(f"invalid WAUT time '{raw}'")
        return self.time2steps(value)

    def define(self, attrs, entries):
        name = required(attrs, "id", "WAUT", "")
        if name in self.definitions:
            raise ValueError(f"Waut '{name}' was already defined.")
        initial = required(attrs, "startProg", "WAUT", name)
        ref = self.milliseconds(attrs.get("refTime", "0"))
        period = self.milliseconds(attrs.get("period", "0"))
        switches = []
        for row in entries:
            when = ref + self.milliseconds(required(row, "time", "wautSwitch", name))
            target = required(row, "to", "wautSwitch", name)
            if period:
                when %= period
            if switches and switches[-1][0] >= when:
                raise ValueError(f"WAUT '{name}' needs increasing switch times after applying refTime and period")
            switches.append((when, target))
        self.definitions[name] = (initial, period, switches)

    def bind(self, attrs):
        name = required(attrs, "wautID", "wautJunction", "")
        if name not in self.definitions:
            raise ValueError(f"Waut '{name}' was not yet defined.")
        junction = required(attrs, "junctionID", "wautJunction", name)
        if junction in self.bindings:
            raise ValueError(f"Multiple WAUT bindings for TLS '{junction}'")
        procedure = attrs.get("procedure") or "JustSwitch"
        if procedure not in ("JustSwitch", "GSP"):
            raise ValueError(f"Unsupported WAUT procedure '{procedure}' for TLS '{junction}'")
        if self.sumo_bool(attrs.get("synchron", "false")) and procedure == "GSP":
            procedure = "GSP_SYNC"
        self.bindings[junction] = (name, procedure)

    def validate(self, programs):
        for tls, (name, procedure) in self.bindings.items():
            if tls not in programs:
                raise ValueError(f"TLS '{tls}' to switch in WAUT '{name}' was not yet defined.")
            initial, _, switches = self.definitions[name]
            for target in [initial] + [program for _, program in switches]:
                if target == "off":
                    continue
                if target not in programs[tls]:
                    raise ValueError(f"Can not switch tls '{tls}' to program '{target}';")
            if any(kind != "static" for kind in programs[tls].values()):
                raise ValueError(f"WAUT '{name}' requires static programs for TLS '{tls}'")

    def write(self, out):
        # A binding has its own pending switch and clock. The original road
        # programs remain available to validate replacement networks.
        for tls, (name, procedure) in self.bindings.items():
            initial, period, switches = self.definitions[name]
            fields = ["WAUT", scene_token(name), scene_token(tls), scene_token(initial), procedure, str(period)]
            for when, program in switches:
                fields.extend((str(when), scene_token(program)))
            out.write(" ".join(fields) + "\n")
