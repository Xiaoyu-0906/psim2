"""Regenerate the public SUMO compatibility table from the dispatch registry."""
import argparse
from pathlib import Path
from sumo_launcher import registry

ROOT = Path(__file__).resolve().parents[1]


def options_document():
    rows = ["# SUMO 1.28.0 command-line options", "",
            "An unknown name fails. Explicit nonempty template defaults for unsupported options are accepted silently. "
            "Other unsupported values fail unless explicitly allowed with "
            "`--psim2.allow-unsupported`. GUI-only options, options that only quiet or format the console "
            "log, and `--device.rerouting.threads` are accepted silently, as `sumo` accepts them. "
            "`--meso-lane-queue` has no effect on microscopic lanes. `--mesosim` remains unsupported. Options that "
            "request a log or report psim2 does not write are accepted with a warning unless `--no-warnings` "
            "is set. Additional files that request unsupported detector, probe or timed-event output, "
            "or that contain unsupported calibrators, unbound WAUTs or vaporizers, require "
            "`--psim2.allow-unsupported` to continue without them. "
            "See [time-of-day programs](ROAD_CONTROL.md#time-of-day-programs) for supported WAUT bindings. "
            "See [type calibration](ROAD_CONTROL.md#type-calibration) for supported entry rules. "
            "See [Static checks and XML outputs](SUMO_OUTPUTS.md) for restrictions including deterministic "
            "statistics, discrete lane changes and additional file includes. See [checkpoints](STATE.md) for state option limits.", "",
            "Discrete lane changes produce only a change event. As in SUMO, "
            "`--lanechange-output.started` and `--lanechange-output.ended` add no events in that mode. "
            "Lane change output with sublane or continuous motion remains unsupported.", "",
            "For a route whose next edge cannot be reached from any lane permitted to the vehicle, "
            "`--time-to-teleport.disconnected` replaces the ordinary waiting limit. A negative value "
            "keeps the ordinary rule. Zero means the first step with positive waiting time. "
            "This option does not allow disconnected input by itself.", "",
            "| Option | Aliases | Type | Handling |", "|---|---|---|---|"]
    for o in dict.fromkeys(registry().values()):
        status = {"convert": "Converter", "engine": "Engine", "engine-value": "Engine", "both": "Engine and converter",
                  "launcher": "Launcher", "unsupported": "Unsupported", "quiet": "Accepted, no effect",
                  "ignore": "Accepted with warning"}[o.mode]
        rows.append(f"| `--{o.name}` | {o.aliases} | {o.kind} | {status} |")
    return "\n".join(rows) + "\n"


def traci_methods():
    methods = {}
    for filename in ("traci.cpp", "traci_domains.cpp", "traci_vehicle.cpp", "traci_stops.cpp"):
        for line in (ROOT / "psim2" / filename).read_text().splitlines():
            if "// @traci " in line:
                domains, *names = line.split("// @traci ", 1)[1].split()
                for domain in domains.split(","):
                    methods.setdefault(domain, set()).update(names)
    return methods


def traci_document():
    lines = ["# TraCI API 22", "", "Python entry points for one local client. The limits below apply to both transports.", "",
             "| Domain | Methods |", "|---|---|"]
    for domain, names in sorted(traci_methods().items()):
        lines.append("| " + domain + " | " + ", ".join("`" + n + "`" for n in sorted(names)) + " |")
    lines.extend(["", "Subscriptions cover simple getters without extra arguments. Use direct queries for "
                  "leader, driving distance, stops with a limit and parameter lookups. Traffic light installation accepts fixed-time "
                  "programs. See [checkpoints](STATE.md) for saveState and loadState. Context subscriptions, multiple clients and traci.load are outside this interface.",
                  "",
                  "[Fixed-time schedules](ROAD_CONTROL.md#time-of-day-programs) and TraCI share the same signal clocks. "
                  "`getNextSwitch` reports the estimate from the step that processed a switch command. "
                  "For fractional times this can differ from the precise event time.",
                  "", "The TCP server also writes rejected commands to standard error with their command ID. The local adapter returns the client error without a separate server log.",
                  "", "Lane `getLinkNumber` and `getLinks` describe the lane's outgoing connections. Vehicle `getNextLinks` "
                  "returns upcoming movements on the current route while the vehicle is on the road. "
                  "The open and foe flags refer to the query time. Read them again after an edit or a signal change.",
                  "", "## Vehicle control", "",
                  "Changes apply between steps. TCP and the in-process adapter use the same command handlers. "
                  "Use instantaneous lane changes and ordinary road vehicles, except for the station edits below. "
                  "Commands with unsupported options "
                  "raise a TraCI error. The tests use fixed initial speed factors and zero driver noise.",
                  "", "Speed targets must be at most 10,000 m/s. Vehicle and lane maximum speeds range from 0.01 to "
                  "10,000 m/s. A lane can also have a limit of zero. Positive speed factors range from 0.01 to 1,000. "
                  "A running vehicle also accepts `setSpeedFactor(0)`. Restore a positive factor to resume driving. "
                  "A sudden reduction can trigger an emergency braking warning. Use `--no-warnings` to suppress it.",
                  "", "The vehicle parameters `setAccel`, `setDecel` and `setEmergencyDecel` take 0.001–10,000 m/s². "
                  "`setAccel` also accepts zero. The separate timed command `setAcceleration` bounds the resulting "
                  "speed target and allows negative acceleration. The headway must be positive and at most 10,000 s.",
                  "", "| Operation | Scope |", "|---|---|",
                  "| Speed | A nonnegative set point, -1 to release, or a timed ramp. The default speed mode is 31. "
                  "Bits 0–4 enable safe speed, acceleration, deceleration, priority and red light checks. "
                  "Bits 5–6 disable junction leader and speed-limit checks. As in SUMO, clearing bit 0 also lifts the speed limit. |",
                  "| Lanes | Absolute index or signed relative offset on a normal edge. The default mode is 1621. "
                  "Bit pairs 0–7 select strategic, cooperative, speed gain and keep-right behavior. Bits 8–9 set "
                  "priority and gap checks. A relative target below lane 0 issues a warning and leaves the current "
                  "request intact. No continuous or sublane requests. |",
                  "| Position | moveTo supports same-lane automatic moves preserving order and clearance, "
                  "with no overhangs, internal lanes, stops or induction loops. |",
                  "| Demand | Use a known road type and named route. Two disconnected endpoints request a trip. No TAZs, lines, "
                  "passengers, random origins or triggered departures. Removal uses REMOVE_VAPORIZED, including "
                  "during timed on-road stops. No removal with sublane traffic, active rail simulation or persons. |",
                  "| Routes | Start an explicit replacement on the current edge with no existing stops. "
                  "`add` and `setRouteID` inherit ordinary lane or edge stops with a duration, optional start/end "
                  "positions and departure-relative until. Other named stop schedules are rejected on use. "
                  "Dijkstra supports modes 0, 1, 4 and 8. A mode 1 query initializes aggregated weights. Mode 4 uses any existing weights without starting updates. Mode 8 ignores transient restrictions when routing. |",
                  "| Stops | Use setStop for the first stop. An omitted duration means an indefinite stop. Before arrival, "
                  "repeat the same location to update its duration or cancel it with zero and no until time. "
                  "Clearing speed mode bit 2 permits an immediate stop. Insert or replace timed stops "
                  "by index. Detours use the previous and next stops as routing boundaries. Remove a stop with "
                  "an empty edge ID and teleport=0. Timed stops accept ordinary lanes and bus stops (STOP_BUS_STOP). "
                  "With teleport=1 an off-route insertion can leave a disconnected route. Replacement adds a jump "
                  "waypoint. Running trains also accept these two teleport=1 operations for named stations. "
                  "Wait for the waypoint to clear before further edits. Custom jumps, other flags and "
                  "parking are unsupported. While stopped, edit only later stops by index. Query upcoming stops, "
                  "including station IDs. Before reaching one, read its edge, lane, station and positions, set a "
                  "lane stop's startPos, and read or set duration, until and arrival in seconds. Resume requires a "
                  "reached ordinary lane stop. |",
                  "| Types | Compatible geometry, class, model and action interval. A private speed or car-following override "
                  "does not modify other vehicles. Stateful car-following models restrict overrides. |",
                  "| Queries | Leader on the modeled continuation, driving distances to normal route edges, "
                  "upcoming lights along the best continuation then the first allowed connection. |",
                  "| Metadata | Color and generic parameter values set in the session. No device or model parameters. |",
                  "", "For example, after a vehicle has departed, request a speed for two steps, then release control.",
                  "", "```python", "car = traci.vehicle.getIDList()[0]", "traci.vehicle.setSpeed(car, 5.0)",
                  "traci.simulationStep()", "traci.simulationStep()", "traci.vehicle.setSpeed(car, -1)", "```",
                  "", "See `tests/test_traci_vehicle.py` for complete client runs against SUMO 1.28.0. "
                  "The method list identifies handlers. Support for a call does not imply every SUMO test using it will match."])
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    for name, content in (("SUMO_OPTIONS.md", options_document()), ("TRACI.md", traci_document())):
        path = ROOT / "docs" / name
        if args.check:
            if not path.is_file() or path.read_text() != content:
                raise SystemExit(f"Regenerate {path.name} with tools/gen_support.py")
        else:
            path.write_text(content)
