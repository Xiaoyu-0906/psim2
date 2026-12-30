"""Static SUMO 1.28 input checks. An allowlist makes new XML features visible by default."""
from collections import Counter
from contextlib import contextmanager
import json
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

import psim2scen as scene


DEMAND = set("person personFlow container containerFlow flow route routeDistribution trip vType vTypeDistribution vehicle".split())
ADDITIONAL = DEMAND | set("""
    busStop chargingStation containerStop deadlock parkingArea preference railSignalConstraints
    calibrator rerouter taz tlLogic tlLogics trainStop type variableSpeedSign edgeData laneData e1Detector inductionLoop
""".split())
PRESENTATION = {"location", "metadata", "poi", "poly"}
JUNCTIONS = set("""
    allway_stop dead_end district internal priority priority_stop rail_crossing rail_signal right_before_left
    traffic_light traffic_light_right_on_red traffic_light_unregulated unregulated zipper
""".split())
SIGNALS = {"static", "actuated", "delay_based", "rail_signal", "rail_crossing", "off"}
TYPE_ATTRIBUTES = set("""
    id vClass guiShape length maxSpeed desiredMaxSpeed minGap width accel decel sigma tau speedFactor speedDev
    emergencyDecel apparentDecel laneChangeModel carFollowModel impatience actionStepLength maxSpeedLat
    jmDriveAfterRedTime jmDriveRedSpeed jmDriveAfterYellowTime jmIgnoreFoeProb jmIgnoreFoeSpeed
    jmIgnoreJunctionFoeProb jmCrossingGap jmStoplineGap jmStoplineGapMinor jmStoplineCrossingGap jmTimegapMinor
    jmAllwayStopWait jmStopSignWait jmAdvance jmExtraGap timeToTeleport timeToTeleportBidi jmIgnoreKeepClearTime lcMaxSpeedLatStanding lcMaxSpeedLatFactor latAlignment speedFactorPremature
    personCapacity containerCapacity boardingDuration loadingDuration boardingFactor probability parkingBadges scale
    mass massFactor maxPower maxTraction resCoef_constant resCoef_linear resCoef_quadratic curveResistance
    curveIntegration roeckl_sharp_radius roeckl_numerator roeckl_numerator_sharp roeckl_offset roeckl_offset_sharp
    speedTable tractionTable resistanceTable trainType
""".split()) | set(scene.LC_ATTRS) | scene.CF_ATTRS
TYPE_ATTRIBUTES -= {"lcOpposite", "applyDriverState"}
ANNOTATIONS = {"color", "imgFile", "osgFile", "height", "emissionClass"}
STAGES = {"walk", "personTrip", "stop", "ride", "transport", "tranship", "param"}


def include_path(path, element, parents):
    href = element.get("href", "")
    if not href or "://" in href:
        raise ValueError(f"{path}: include requires a local href")
    child = (path.parent / href).resolve()
    if child in parents or len(parents) >= 64:
        raise ValueError(f"{path}: cyclic or excessively nested include of {child}")
    return child


def flatten(path, parents, inputs=None):
    # Preserve document order, and resolve file paths at the declaring document.
    with scene.open_xml(str(path)) as f:
        root = ET.parse(f).getroot()
    if root.tag not in ("additional", "add", "routes"):
        raise ValueError(f"{path}: unsupported include root <{root.tag}>")
    elements = []
    for el in root:
        if el.tag == "include":
            child = include_path(path, el, parents)
            if inputs is not None:
                inputs.append(child)
            elements.extend(flatten(child, (*parents, child), inputs))
            continue
        for item in el.iter():
            if item.tag == "include":
                raise ValueError(f"{path}: include must be a direct child of additional")
            for key in ("file", "dest"):
                if item.get(key) not in (None, "", "stdout", "stderr", "NUL", "nul", "/dev/null"):
                    item.set(key, str(path.parent / item.get(key)))
        elements.append(el)
    return elements


@contextmanager
def expanded_additional(files, inputs=None):
    """Only materialize additional files containing includes. The cache hashes expanded XML."""
    if not files:
        yield ""
        return
    with tempfile.TemporaryDirectory() as tmp:
        result = []
        for i, name in enumerate(files.split(",")):
            with scene.open_xml(name) as f:
                # Clear completed elements before scanning the next sibling, even for
                # large additional files containing only routes and no includes.
                parser = ET.iterparse(f, events=("start", "end"))
                has_include = False
                for event, el in parser:
                    if event == "end":
                        el.clear()
                    elif el.tag == "include":
                        has_include = True
                        break
            if has_include:
                source = Path(name).resolve()
                root = ET.Element("additional")
                root.extend(flatten(source, (source,), inputs))
                target = Path(tmp) / f"expanded-{i}.xml"
                ET.ElementTree(root).write(target, encoding="utf-8")
                name = str(target)
            result.append(name)
        yield ",".join(result)


class Report:
    def __init__(self):
        self.issues = Counter()
        self.inputs = set()
        self.edges = set()
        self.signals = {}
        self.programs = {}
        self.schedules = scene.Schedules(scene.parse_time, scene.time2steps, scene.sumo_bool)
        self.program_sources = []
        self.controlled = []
        self.detectors = {}
        self.lane_lengths = {}
        self.edge_lanes = Counter()
        self.calibration_types = {}
        self.calibration_edges = {}
        self.calibration_ids = set()
        self.measurements = []
        self.prefix = ""

    def add(self, kind, name, source, detail="", *, warning=False):
        self.issues[("warning" if warning else "error", kind, name, str(source), detail)] += 1

    def render(self, as_json):
        rows = [dict(level=level, category=kind, name=name, source=src, message=msg, count=n)
                for (level, kind, name, src, msg), n in sorted(self.issues.items())]
        ok = not any(row["level"] == "error" for row in rows)
        if as_json:
            print(json.dumps(dict(ok=ok, issues=rows), ensure_ascii=False))
        else:
            for level, kind, name, src, msg in sorted(self.issues):
                n = self.issues[level, kind, name, src, msg]
                print(f"{level}: {src}: {kind} {name} ({n}) {msg}".rstrip())
            print("Static checks passed." if ok else "Static checks failed.")
        return 0 if ok else 1

    def vehicle_type(self, el, path):
        attrs = el.attrib
        for name in sorted(set(attrs) - TYPE_ATTRIBUTES):
            self.add("vType attribute", name, path, warning=name in ANNOTATIONS)
        if "jmIgnoreKeepClearTime" in attrs:
            try:
                scene.keep_clear_time(attrs["jmIgnoreKeepClearTime"])
            except ValueError as exc:
                self.add("vType attribute", "jmIgnoreKeepClearTime", path, str(exc))
        model = attrs.get("carFollowModel", "Krauss")
        if model not in scene.CF_MODELS:
            self.add("car-following model", model, path)
        if attrs.get("laneChangeModel", "default") not in ("SL2015", "LC2013", "JE2013", "default"):
            self.add("lane-change model", attrs["laneChangeModel"], path)
        if attrs.get("vClass", "passenger") not in scene.CLASS_DEFAULTS:
            self.add("vehicle class", attrs["vClass"], path)

    def scan(self, name, role, launcher, parents=()):
        path = Path(name).resolve()
        self.inputs.add(path)
        chain = (*parents, path)
        stack = []
        switches = []
        logic = None
        try:
            with scene.open_xml(str(path)) as f:
                for event, el in ET.iterparse(f, events=("start", "end")):
                    if event == "end":
                        if len(stack) >= 2 and stack[-2].tag == "calibrator":
                            stack.pop()
                            continue
                        if role == "additional-files" and el.tag == "calibrator":
                            try:
                                rules = scene.type_calibrator(el)
                                if not rules:
                                    raise ValueError("expected an edge calibrator that changes vehicle types only")
                                scene.check_calibration_types(rules, self.calibration_types)
                                name, edge = el.get("id"), el.get("edge")
                                if name in self.calibration_ids or edge in self.calibration_edges:
                                    raise ValueError("duplicate type calibrator ID or edge")
                                self.calibration_edges[edge] = path
                                self.calibration_ids.add(name)
                            except (ValueError, TypeError) as exc:
                                self.add("additional element", "calibrator", path, str(exc))
                        if logic is not None:
                            if el is not logic:
                                stack.pop()
                                continue  # signal_program needs all nested rules and phases
                            try:
                                self.controlled.append((scene.psim2net.signal_program(el), path))
                            except (ValueError, TypeError) as exc:
                                self.add("signal program", el.get("id", ""), path, str(exc))
                            logic = None
                        if role == "additional-files" and el.tag == "WAUT":
                            try:
                                self.schedules.define(el.attrib, switches)
                            except ValueError as exc:
                                self.add("additional element", "WAUT", path, str(exc))
                        stack.pop()
                        el.clear()
                        if len(stack) == 1:
                            stack[0].clear()
                        continue
                    parent = stack[-1].tag if stack else None
                    stack.append(el)
                    if parent is None:
                        continue
                    tag = el.tag
                    device = scene.unsupported_device(el)
                    if device is not None:
                        self.add("vehicle device", f"has.{device}.device", path)
                    if role == "additional-files" and (tag in launcher.LOOP_TAGS or tag in scene.psim2net.AREA_TAGS):
                        self.detectors[el.get("id")] = dict(el.attrib, _tag=tag)
                    if role == "net-file":
                        if tag == "lane" and el.get("id"):
                            self.lane_lengths[el.get("id")] = el.get("length", "")
                            if parent == "edge" and stack[-2].get("function", "normal") == "normal":
                                self.edge_lanes[stack[-2].get("id")] += 1
                        if tag == "edge" and el.get("id"):
                            self.edges.add(el.get("id"))
                        if tag == "junction" and el.get("type") not in JUNCTIONS:
                            self.add("junction type", el.get("type", "<absent>"), path)
                        if tag != "tlLogic":
                            continue
                    if tag == "tlLogic":
                        if el.get("type") in ("actuated", "delay_based"):
                            logic = el
                        self.signals[el.get("id")] = el.get("type", "static")
                        self.programs.setdefault(el.get("id"), {})[el.get("programID", "0")] = el.get("type", "static")
                        if el.get("type", "static") not in SIGNALS:
                            self.add("signal type", el.get("type"), path)
                    if role == "net-file":
                        continue
                    if tag == "include" and role == "additional-files" and len(stack) == 2:
                        try:
                            child = include_path(path, el, chain)
                        except ValueError as exc:
                            self.add("include", el.get("href", ""), path, str(exc))
                        else:
                            self.scan(child, role, launcher, chain)
                        continue
                    if tag == "route" and self.edges:
                        for edge in set(el.get("edges", "").split()) - self.edges:
                            self.add("unknown route edge", edge, path)
                    if tag in ("personFlow", "containerFlow") and el.get("begin") == "triggered":
                        if el.get("number") is None or any(field in el.attrib for field in (
                                "period", "end", "probability", "personsPerHour", "containersPerHour", "perHour")):
                            self.add("triggered flow", tag, path, "expected a fixed number")
                    if tag == "vType":
                        self.vehicle_type(el, path)
                        if role == "additional-files" and parent != "vTypeDistribution":
                            self.calibration_types[el.get("id")] = dict(el.attrib)
                    elif parent == "vType" and tag != "param":
                        model = tag.removeprefix("carFollowing-")
                        if not tag.startswith("carFollowing-") or model not in scene.CF_MODELS:
                            self.add("car-following model", model, path)
                        for key in set(el.attrib) - TYPE_ATTRIBUTES:
                            self.add("vType attribute", key, path)
                    elif parent in ("person", "personFlow", "container", "containerFlow") and tag not in STAGES:
                        self.add("stage", tag, path)
                    elif parent in ("vehicle", "flow", "trip") and tag not in ("stop", "route", "routeDistribution", "param"):
                        self.add("vehicle element", tag, path)
                    if role == "route-files":
                        if len(stack) == 2 and tag not in DEMAND:
                            self.add("demand element", tag, path)
                    elif role == "additional-files":
                        if tag == "WAUT":
                            switches = []
                        elif tag == "wautSwitch" and parent == "WAUT":
                            switches.append(dict(el.attrib))
                        elif tag == "wautJunction":
                            try:
                                self.schedules.bind(el.attrib)
                            except ValueError as exc:
                                self.add("additional element", tag, path, str(exc))
                        elif tag in launcher.LOOP_TAGS or tag in ("edgeData", "laneData") or launcher.save_program(el):
                            target = el.get("dest" if tag == "timedEvent" else "file")
                            if tag not in launcher.LOOP_TAGS and target in ("NUL", "nul", "/dev/null"):
                                continue
                            try:
                                self.measurements.append(launcher.measurement(tag, el.attrib, path, self.prefix))
                                if launcher.save_program(el):
                                    self.program_sources.append((el.get("source", ""), path))
                            except ValueError as exc:
                                self.add("measurement", tag, path, str(exc))
                        elif tag in launcher.UNWRITTEN_OUTPUTS:
                            target = el.get("dest" if tag == "timedEvent" else "file")
                            if target not in ("NUL", "nul", "/dev/null"):
                                self.add("additional output", tag, path)
                        elif (len(stack) == 2 and tag not in ADDITIONAL) or tag == "include":
                            self.add("additional element", tag, path, warning=tag in PRESENTATION)
        except (OSError, ValueError, ET.ParseError, EOFError) as exc:
            self.add("input", role, path, str(exc))

    def check_observations(self):
        # Resolve references only after all included files have been read.
        # Generated actuator loops remain the engine's responsibility.
        net = scene.psim2net
        for edge, source in self.calibration_edges.items():
            if self.edge_lanes[edge] != 1:
                self.add("additional element", "calibrator", source, f"expected single-lane road '{edge}'")
        for program, source in self.controlled:
            try:
                used = net.signal_loops([program], self.detectors)
            except ValueError as exc:
                self.add("signal condition", program[0].get("id", ""), source, str(exc))
                continue
            for name, attrs in used.items():
                lane = attrs.get("lane", "")
                if lane not in self.lane_lengths:
                    self.add("signal detector", name, source, f"unknown detector lane '{lane}'")
                    continue
                encode = net.area_line if attrs["_tag"] in net.AREA_TAGS else net.loop_line
                try:
                    encode(name, attrs, {"length": self.lane_lengths[lane]}, {})
                except (KeyError, ValueError) as exc:
                    self.add("signal detector", name, source, str(exc))

    def inspect(self, args, launcher):
        table = launcher.registry()
        sources = {}
        try:
            v = launcher.parse(args, table, sources, report=self)
        except (OSError, ValueError, ET.ParseError) as exc:
            self.add("arguments", "parse", "command line", str(exc))
            return
        origin = v.get("configuration-file", "command line")
        for name, value in v.items():
            opt = table[name]
            if opt.mode == "unsupported" and not launcher.matches_template_default(opt, value):
                self.add("option", name, origin)
            elif opt.mode == "ignore":
                self.add("ignored option", name, origin, warning=True)
            elif name == "carfollow.model" and value not in scene.CF_MODELS:
                self.add("car-following model", value, origin)
        for problem in launcher.option_errors(v):
            self.add("value", "configuration", origin, problem)
        self.prefix = v.get("output-prefix", "")
        for role in ("net-file", "additional-files", "route-files", "weight-files"):
            for name, base in sources.get(role, []):
                if name:
                    self.scan(base / name, role, launcher)
        self.check_observations()
        if self.calibration_edges and (float(v.get("lateral-resolution", -1)) > 0 or
                                       scene.time2steps(float(v.get("lanechange.duration", 0))) > 0):
            self.add("additional element", "calibrator", origin, "type calibration requires discrete lane changes")
        for source, path in self.program_sources:
            for key in ([source] if source else self.signals):
                if key not in self.signals or self.signals[key].startswith("rail_"):
                    self.add("missing or unsupported road signal", key, path)
        bound = {name for name, _ in self.schedules.bindings.values()}
        for name in self.schedules.definitions.keys() - bound:
            self.add("additional element", "WAUT", origin, f"no junction bound to '{name}'")
        try:
            self.schedules.validate(self.programs)
        except ValueError as exc:
            self.add("signal schedule", "WAUT", origin, str(exc))
        try:
            launcher.apply_output_prefix(v, self.prefix)
            occupied = launcher.add_default_measurements(v, self.measurements)
            launcher.validate_measurements(self.measurements, occupied)
        except ValueError as exc:
            self.add("measurement", "outputs", origin, str(exc))
        if "psim2.net-updates" in v:
            try:
                launcher.network_schedule(v, self.measurements, self.inputs)
            except (ValueError, OSError) as exc:
                self.add("network schedule", "psim2.net-updates", origin, str(exc))
        else:
            try:
                launcher.validate_output_paths(v, self.measurements, self.inputs)
            except (ValueError, OSError) as exc:
                self.add("output", "paths", origin, str(exc))
