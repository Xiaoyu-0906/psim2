"""Translate the SUMO 1.28 command line and cache its converted input scene.

Port diagnostics follow SUMO 1.28.0 foreign/tcpip/socket.cpp and sumo_main.cpp.
"""
from contextlib import ExitStack, redirect_stderr
from collections import Counter
from datetime import datetime
import errno
import fcntl
import hashlib
import io
import json
import math
import os
from pathlib import Path
import secrets
import socket
import sys
import tempfile
import xml.etree.ElementTree as ET
from typing import NamedTuple
from urllib.parse import unquote

import psim2scen
import sumo_check

HERE = Path(__file__).resolve().parent
XML_OUTPUTS = ("tripinfo-output", "fcd-output", "summary-output", "edgedata-output", "lanedata-output",
               "vehroute-output", "stop-output", "lanechange-output", "person-summary-output", "statistic-output")
FILE_LISTS = ("route-files", "additional-files", "weight-files", "save-state.files")


class Option(NamedTuple):
    name: str
    kind: str
    aliases: str
    mode: str
    default: str
    group: str
    target: str = ""


def registry():
    options = []
    for line in (HERE / "sumo-options.tsv").read_text().splitlines():
        if line and not line.startswith("#"):
            options.append(Option(*line.split("\t")))
    options += [Option("psim2.allow-unsupported", "BOOL", "", "launcher", "false", "psim2"),
                Option("psim2.net-updates", "FILE", "", "launcher", "", "psim2"),
                Option("psim2.access-check", "STR", "", "engine", "auto", "psim2"),
                Option("psim2.lc-color", "BOOL", "", "engine", "false", "psim2", "lc-color"),
                Option("psim2.ordered-parallel", "BOOL", "", "engine", "false", "psim2", "ordered-parallel"),
                Option("psim2.grouped-parallel", "BOOL", "", "engine", "false", "psim2", "grouped-parallel"),
                Option("psim2.reference-random", "BOOL", "", "both", "false", "psim2", "reference-random"),
                Option("psim2.sumo-order", "BOOL", "", "engine", "false", "psim2", "sumo-order")]
    return {alias: opt for opt in options for alias in [opt.name] + opt.aliases.split()}


def scalar(kind, value):
    if kind == "BOOL":
        return "true" if psim2scen.sumo_bool(value) else "false"
    if kind == "INT":
        return str(int(value))
    if kind in ("TIME", "FLOAT"):
        number = psim2scen.parse_time(value) if kind == "TIME" else float(value)
        if not math.isfinite(number):
            raise ValueError("expected a finite number")
        return str(number)
    return value


def matches_template_default(opt, value):
    if not opt.default:
        return False
    expected = scalar(opt.kind, opt.default)
    if opt.kind in ("FLOAT", "TIME"):
        # The parser has normalized both strings. Positive and negative zero compare equal in SUMO.
        return float(value) == float(expected)
    return value == expected


def special_file(name, value):
    return ((name in XML_OUTPUTS and value in ("stdout", "stderr"))
            or (name == "save-configuration" and value in ("-", "stdout")))


def put(values, opt, value, base, file_sources):
    if opt.name in values:
        raise ValueError(f"A value for the option '{opt.name}' was already set.")
    try:
        value = scalar(opt.kind, value)
        if opt.kind == "FILE" and value and not special_file(opt.name, value):
            files = value.split(",") if opt.name in FILE_LISTS else [value]
            file_sources[opt.name] = [(f.strip(), base) for f in files]
            if opt.mode not in ("quiet", "ignore", "unsupported"):
                value = ",".join(os.path.abspath(base / f.strip()) for f in files)
    except ValueError as err:
        raise ValueError(f"invalid --{opt.name} value '{value}': {err}") from err
    values[opt.name] = value


def lookup(table, name):
    if name not in table:
        raise ValueError(f"No option with the name '{name}' exists.")
    return table[name]


def parse(argv, table, file_sources, report=None):
    cli = {}
    additions = {}
    extra_sources = {}
    i = 0
    while i < len(argv):
        arg = argv[i]
        i += 1
        append = arg.startswith("+")
        if append:
            name, sep, value = arg[1:].partition("=")
        elif arg.startswith("--"):
            name, sep, value = arg[2:].partition("=")
        elif arg.startswith("-") and len(arg) >= 2:
            name = arg[1]
            value = arg[2:].lstrip()
            sep = bool(value)
            if value.startswith("="):
                value = value[1:]
        elif len(argv) == 1:
            name, sep, value = "configuration-file", True, arg
        else:
            raise ValueError(f"Expected an option, got '{arg}'.")
        if report is not None and name not in table:
            report.add("unknown option", name, "command line")
            if not sep and i < len(argv) and not argv[i].startswith(("-", "+")):
                i += 1
            continue
        opt = lookup(table, name)
        if not sep:
            if opt.kind == "BOOL" and (i == len(argv) or argv[i].startswith(("-", "+")) and argv[i] != "-"):
                value = "true"
            elif i < len(argv):
                value = argv[i]
                i += 1
            else:
                raise ValueError(f"Missing value for option '{name}'.")
        if append and (opt.name in FILE_LISTS or opt.kind.endswith("[]")):
            one = {}
            sources = {}
            put(one, opt, value, Path.cwd(), sources)
            extra_sources.setdefault(opt.name, []).extend(sources.get(opt.name, []))
            additions.setdefault(opt.name, []).append(one[opt.name])
        else:
            if opt.name in additions:
                raise ValueError(f"A value for the option '{opt.name}' was already set.")
            put(cli, opt, value, Path.cwd(), file_sources)
    values = {}
    if "configuration-file" in cli:
        cfg = Path(cli["configuration-file"])
        try:
            for group in ET.parse(cfg).getroot():
                for el in group:
                    if "value" in el.attrib:
                        if report is not None and el.tag not in table:
                            report.add("unknown option", el.tag, cfg)
                            continue
                        opt = lookup(table, el.tag)
                        if opt.name not in cli:
                            value = el.attrib["value"]
                            try:
                                put(values, opt, unquote(value) if opt.kind == "FILE" else value, cfg.parent, file_sources)
                            except ValueError as err:
                                if report is None:
                                    raise
                                report.add("value", el.tag, cfg, str(err))
        except (OSError, ET.ParseError, ValueError) as err:
            raise ValueError(f"{cfg}: {err}") from err
    values.update(cli)
    for name, extra in additions.items():
        values[name] = ",".join(([values[name]] if values.get(name) else []) + extra)
        if extra_sources[name]:
            file_sources.setdefault(name, []).extend(extra_sources[name])
    return values


def save_configuration(values, table, sources):
    target = values["save-configuration"]
    stream = special_file("save-configuration", target)
    base = Path.cwd() if stream else Path(target).parent
    root = ET.Element("sumoConfiguration")
    groups = {}
    for opt in dict.fromkeys(table.values()):
        if opt.group == "configuration" or opt.name not in values:
            continue
        value = values[opt.name]
        if opt.name in sources and not (opt.mode == "unsupported" and matches_template_default(opt, value)):
            files = []
            for name, origin in sources[opt.name]:
                path = origin / name
                if not Path(name).is_absolute() or values.get("save-configuration.relative") == "true":
                    path = os.path.relpath(path, base)
                files.append(str(path).replace("%", "%25").replace(" ", "%20").replace(";", "%3B"))
            value = ",".join(files)
        if opt.group not in groups:
            groups[opt.group] = ET.SubElement(root, opt.group)
        ET.SubElement(groups[opt.group], opt.name, value=value)
    ET.indent(root, space="    ")
    data = ET.tostring(root, encoding="utf-8", xml_declaration=True) + b"\n"
    if stream:
        sys.stdout.buffer.write(data)
    else:
        with tempfile.TemporaryDirectory(dir=base) as tmp:
            staged = Path(tmp) / "config.xml"
            staged.write_bytes(data)
            os.replace(staged, target)


# SUMO additional elements that the converter skips. Each output element writes the file named by
# its "file" attribute ("dest" for timedEvent). Each input element changes traffic or loads input.
LOOP_TAGS = {"e1Detector", "inductionLoop"}
UNWRITTEN_OUTPUTS = {"e2Detector", "laneAreaDetector", "e3Detector",
                     "entryExitDetector", "instantInductionLoop", "routeProbe",
                     "vTypeProbe", "timedEvent"}
IGNORED_INPUTS = {"vaporizer", "include"}


MEAN_KEYS = set("id file period freq begin end excludeEmpty withInternal minSamples maxTraveltime vTypes "
                "writeAttributes edges speedThreshold speedThresholdRelative type".split())
MEAN_ATTRIBUTES = set("sampledSeconds traveltime overlapTraveltime density overlapDensity laneDensity occupancy "
                      "waitingTime timeLoss speed speedRelative departed arrived entered left laneChangedFrom "
                      "laneChangedTo vaporized teleported flow distance".split())


SIGNAL_OUTPUTS = {"SaveTLSProgram": "additional", "SaveTLSSwitchStates": "tlsStates"}


def save_program(element):
    return element.tag == "timedEvent" and element.get("type") in SIGNAL_OUTPUTS


def measurement(tag, attributes, path, prefix):
    fields = dict(attributes)
    if tag == "timedEvent":
        if not fields.get("dest") or fields.get("type") not in SIGNAL_OUTPUTS or set(fields) - {"type", "source", "dest"}:
            raise ValueError(f"{fields.get('type', tag)} expects dest and optional source")
        return measurement_definition(fields["type"], {"id": fields.get("source", ""), "file": fields["dest"]},
                                      path, prefix)
    if not fields.get("id") or not fields.get("file"):
        raise ValueError(f"{tag} needs id and file")
    loop = tag in LOOP_TAGS
    if not loop and "trackVehicles" in fields and scalar("BOOL", fields["trackVehicles"]) == "false":
        fields.pop("trackVehicles")
    unknown = set(fields) - (set("id lane pos period freq file vTypes friendlyPos length name".split()) if loop else MEAN_KEYS)
    if unknown or fields.get("type", "") not in ("", "traffic", "performance"):
        raise ValueError(f"unsupported {tag} type or attributes: {fields.get('type', '')} {' '.join(sorted(unknown))}")
    extra = set(fields.get("writeAttributes", "").split()) - MEAN_ATTRIBUTES
    if extra:
        raise ValueError(f"unsupported {tag} writeAttributes: {' '.join(sorted(extra))}")
    if loop:
        tag = "inductionLoop"
        if not fields.get("lane") or not fields.get("pos"):
            raise ValueError(f"{tag} needs lane and pos")
        fields["pos"] = scalar("FLOAT", fields["pos"])
        fields["friendlyPos"] = scalar("BOOL", fields.get("friendlyPos", "false"))
        fields.pop("name", None)
        if fields["file"] in ("nul", "/dev/null"):
            fields["file"] = "NUL"
    if "freq" in fields:
        if "period" in fields:
            raise ValueError(f"{tag} cannot specify both period and freq")
        fields["period"] = fields.pop("freq")
    for key in fields.keys() & {"period", "begin", "end", "minSamples", "maxTraveltime",
                                "speedThreshold", "speedThresholdRelative", "length"}:
        fields[key] = scalar("TIME" if key in ("period", "begin", "end") else "FLOAT", fields[key])
        if (key != "end" and float(fields[key]) < 0) or (key == "period" and float(fields[key]) < .001 and (loop or float(fields[key]) != 0)):
            raise ValueError(f"invalid {tag} {key}")
    if not loop and "begin" in fields and "end" in fields:
        begin, end = float(fields["begin"]), float(fields["end"])
        if end >= 0 and int(end * 1000 + .5) <= int(begin * 1000 + .5):
            raise ValueError(f"invalid interval for {fields['id']}")
    if "withInternal" in fields:
        fields["withInternal"] = scalar("BOOL", fields["withInternal"])
    if fields.get("excludeEmpty", "false") not in ("default", "defaults", "modified"):
        fields["excludeEmpty"] = scalar("BOOL", fields.get("excludeEmpty", "false"))
    return measurement_definition(tag, fields, path, prefix)


def measurement_definition(tag, fields, path, prefix):
    target = fields["file"]
    if target not in ("stdout", "stderr", "NUL", "nul", "/dev/null"):
        p = Path(path).parent / target
        fields["file"] = os.path.abspath(str(p.parent) + os.sep + prefix + p.name)
    if any(any(c in x for c in "\t\r\n") for x in fields.values()):
        raise ValueError("unexpected control character in measurement")
    return "\t".join([f"kind={tag}", *(f"{k}={v}" for k, v in fields.items())])


def check_additional_files(files, allow, quiet, prefix=""):
    definitions = []
    if not files:
        return definitions
    reports, bindings = [], set()
    for path in files.split(","):
        outputs, inputs = Counter(), Counter()
        declared = []
        with psim2scen.open_xml(path) as src:
            events = ET.iterparse(src, events=("start", "end"))
            _, root = next(events)
            calibrator = None
            for event, element in events:
                if event == "start" and element.tag == "calibrator":
                    calibrator = element
                if event == "end":
                    if calibrator is not None and element is not calibrator:
                        continue
                    target = element.get("dest" if element.tag == "timedEvent" else "file")
                    if element.tag in LOOP_TAGS or ((save_program(element) or element.tag in ("edgeData", "laneData"))
                                                    and target not in ("NUL", "nul", "/dev/null")):
                        try:
                            definitions.append(measurement(element.tag, element.attrib, path, prefix))
                        except ValueError as err:
                            if not allow:
                                raise ValueError(f"{path}: {err}") from err
                            if not quiet:
                                print(f"Warning: {path}: {err}", file=sys.stderr)
                    # SUMO discards output written to NUL.
                    elif element.tag in UNWRITTEN_OUTPUTS and target not in (None, "", "NUL", "nul", "/dev/null"):
                        outputs[element.tag] += 1
                    elif element.tag == "calibrator":
                        if not psim2scen.type_calibrator(element):
                            inputs[element.tag] += 1
                        calibrator = None
                    elif element.tag in IGNORED_INPUTS:
                        inputs[element.tag] += 1
                    elif element.tag == "WAUT":
                        declared.append(element.get("id"))
                    elif element.tag == "wautJunction":
                        bindings.add(element.get("wautID"))
                    element.clear()
                    root.clear()
        reports.append((path, outputs, inputs, declared))
    for path, outputs, inputs, declared in reports:
        # The junction binding can be in a later file. Retain the original
        # unsupported-input diagnostic when a declaration has no consumers.
        inputs.update("WAUT" for key in declared if key not in bindings)
        problems = [f"{problem}: " + ", ".join(f"{tag} ({n})" for tag, n in sorted(counts.items()))
                    for counts, problem in ((outputs, "requested additional outputs are not implemented"),
                                            (inputs, "additional elements are not implemented")) if counts]
        if problems:
            message = f"{path}: {'; '.join(problems)}."
            if not allow:
                raise ValueError(message)
            if not quiet:
                print(f"Warning: {message}", file=sys.stderr)
    return definitions


def digest(files, flags):
    h = hashlib.sha256(json.dumps(flags, separators=(",", ":")).encode())
    for role, path in files:
        block = hashlib.sha256()
        with path.open("rb") as src:
            for chunk in iter(lambda: src.read(1024 * 1024), b""):
                block.update(chunk)
        h.update(role.encode() + b"\0" + bytes([path.suffix == ".gz"]) + block.digest())
    return h.hexdigest()


def cache_directory():
    cache = Path(os.environ.get("PSIM2_CACHE_DIR") or Path.home() / ".cache" / "psim2")
    cache.mkdir(parents=True, exist_ok=True)
    return cache


def validate_measurements(definitions, occupied):
    # Devices may share an output only when their XML roots agree.
    roots = {}
    ids = set()
    for definition in definitions:
        fields = dict(item.split("=", 1) for item in definition.split("\t"))
        dest = fields["file"]
        root = "detector" if fields["kind"] == "inductionLoop" else SIGNAL_OUTPUTS.get(fields["kind"], "meandata")
        if dest in occupied or roots.setdefault(dest, root) != root:
            raise ValueError(f"Measurement conflicts with another XML output: {dest}")
        if root == "detector":
            if fields["id"] in ids:
                raise ValueError(f"Duplicate induction loop {fields['id']}")
            ids.add(fields["id"])


def measurement_args(definitions, occupied):
    validate_measurements(definitions, occupied)
    data = "\n".join(definitions).encode()
    if len(data) < 65536:
        return [arg for definition in definitions for arg in ("--measurement", definition)]
    # Thousands of LuST loops can exceed exec's argument limit. Keep the
    # destination paths out of the network cache and hash the exact bytes here.
    cache = cache_directory()
    path = cache / (hashlib.sha256(data).hexdigest() + ".measurements")
    if not path.is_file():
        with tempfile.TemporaryDirectory(dir=cache) as tmp:
            temp = Path(tmp) / "devices"
            temp.write_bytes(data)
            os.replace(temp, path)
    return ["--measurement-file", str(path.resolve())]


def cached_scene(net, routes, additional, flags, weights, network_context=None):
    files = [(name, HERE / name) for name in ("psim2scen.py", "psim2net.py", "mapmatch.py", "signal_schedule.py",
                                             "sumo_launcher.py", "sumo_check.py")]
    for role, group in (("network", net), ("route", routes), ("additional", additional), ("weight", weights)):
        names = ([group] if role == "network" else group.split(",")) if group else []
        files.extend((role, Path(path)) for path in names)
    # Include file roles, list order, compression and conversion flags. Paths alone are not cache identities.
    identity = [flags, "network-context"] if network_context is not None else flags
    key = digest(files, identity)
    cache = cache_directory()
    scene = cache / (key + ".psim2")
    context = cache / (key + ".context")
    messages = cache / (key + ".messages")  # what the conversion had to say is worth repeating with every run

    def available():
        if not scene.is_file():
            return False
        if network_context is not None:
            if not context.is_file():
                return False
            network_context.update(json.loads(context.read_text(encoding="utf-8")))
        sys.stderr.write(messages.read_text() if messages.is_file() else "")
        return True

    if available():
        return scene.resolve()
    with (cache / (key + ".lock")).open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not available():
            with tempfile.TemporaryDirectory(dir=cache) as tmp:
                target = Path(tmp) / "scene"
                args = [net, routes, str(target), "--full-net", *flags]
                if additional:
                    args += ["--additional", additional]
                if weights:
                    args += ["--weight-files", weights]
                said = io.StringIO()
                try:
                    with redirect_stderr(said):
                        psim2scen.main(args, quiet=True, network_context=network_context)
                except (ValueError, KeyError, IndexError, OSError, ET.ParseError) as err:
                    raise ValueError(f"Converting network '{net}', routes '{routes}', additional '{additional}': {err}") from err
                finally:
                    sys.stderr.write(said.getvalue())
                if key != digest(files, identity):
                    raise ValueError("An input changed during conversion. Retry with stable inputs.")
                (Path(tmp) / "messages").write_text(said.getvalue())
                os.replace(Path(tmp) / "messages", messages)
                if network_context is not None:
                    staged = Path(tmp) / "context"
                    staged.write_text(json.dumps(network_context, allow_nan=False), encoding="utf-8")
                    os.replace(staged, context)
                os.replace(target, scene)
    return scene.resolve()


def option_errors(v):
    if not v.get("net-file"):
        yield "No network file specified with -n or -c."
    if int(v.get("num-clients", 1)) != 1:
        yield "psim2 supports one TraCI client."
    if int(v.get("threads", "1")) < 1:
        yield "--threads must be positive."
    if float(v.get("collision.stoptime", "0")) < 0:
        yield "Negative --collision.stoptime."
    if float(v.get("step-length", "1")) < .001:
        yield "--step-length must be at least 0.001 seconds."
    if float(v.get("begin", "0")) < 0:
        yield "--begin must be non-negative."
    # Eclipse SUMO 1.28.0 MSFrame::checkOptions compares milliseconds.
    begin = psim2scen.time2steps(float(v.get("begin", 0)))
    end = psim2scen.time2steps(float(v.get("end", -1)))
    if end != -1000 and end < begin:
        yield "--end must be at least --begin or -1 for an open-ended run."
    if float(v.get("device.rerouting.adaptation-interval", 0)) < 0:
        yield "Negative value for device.rerouting.adaptation-interval!"
    if v.get("psim2.access-check", "auto") not in ("auto", "full", "indexed", "verify"):
        yield "--psim2.access-check expects auto, full, indexed or verify"
    schedules = ("psim2.lc-color", "psim2.sumo-order", "psim2.ordered-parallel", "psim2.grouped-parallel")
    if sum(v.get(name) == "true" for name in schedules) > 1:
        yield "conflicting lane change schedules: choose one of " + ", ".join("--" + name for name in schedules)
    if v.get("psim2.reference-random") == "true" and not any(v.get(name) == "true" for name in schedules[1:]):
        yield "--psim2.reference-random requires " + ", ".join("--" + name for name in schedules[1:])
    if not 0 <= int(v.get("remote-port", 0)) <= 65535:
        yield "--remote-port outside [0, 65535]"
    sublanes = float(v.get("lateral-resolution", -1)) > 0
    continuous = psim2scen.time2steps(float(v.get("lanechange.duration", 0))) > 0
    if sublanes and continuous:
        yield "Only one of --lanechange.duration and --lateral-resolution may be positive."
    if v.get("lanechange-output") and (sublanes or continuous):
        yield "--lanechange-output currently requires discrete lane changes."
    if v.get("fcd-output.acceleration") == "true" and (sublanes or continuous):
        yield "--fcd-output.acceleration currently requires discrete lane changes."
    emergency = v.get("default.emergencydecel", "default")
    if emergency not in ("decel", "default"):
        try:
            scalar("FLOAT", emergency)
        except ValueError:
            yield "--default.emergencydecel requires a number, default or decel."


def apply_output_prefix(v, prefix):
    for name in XML_OUTPUTS:
        if prefix and v.get(name) and not special_file(name, v[name]):
            path = Path(v[name])
            v[name] = os.path.normpath(str(path.parent) + os.sep + prefix + path.name)
    if prefix and ("save-state.period" in v or "save-state.times" in v):
        path = Path(v.get("save-state.prefix", "state"))
        v["save-state.prefix"] = os.path.normpath(str(path.parent) + os.sep + prefix + path.name)
        if v.get("save-state.files"):
            files = (Path(f) for f in v["save-state.files"].split(","))
            v["save-state.files"] = ",".join(os.path.normpath(str(p.parent) + os.sep + prefix + p.name)
                                             for p in files)
    outputs = [v[k] for k in XML_OUTPUTS if v.get(k)]
    if v.get("save-state.files"):
        outputs.extend(v["save-state.files"].split(","))
    if v.get("load-state") in outputs:
        raise ValueError("A state input must be separate from explicitly named outputs.")
    if len(set(outputs)) != len(outputs):
        raise ValueError("Each SUMO XML output must have its own filename.")


def candidate_network(path, *, no_internal=False, begin=0, network_context=None, cache=None):
    """Compile only the network section, never substitute the original demand."""
    files = [("converter", HERE / "psim2net.py"), ("network", Path(path))]
    flags = [no_internal, begin, network_context]
    key = digest(files, flags)
    output = (cache if cache is not None else cache_directory()) / (key + ".network")
    if output.is_file():
        return output.resolve()
    # A controller can be compiling this key in the background. Only
    # the winning writer converts. No lock is needed for a cache hit.
    with output.with_suffix(".network.lock").open("a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if output.is_file():
            if digest(files, flags) != key:
                raise ValueError("Candidate changed while waiting for conversion")
            return output.resolve()
        with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
            target = Path(tmp) / "network"
            try:
                psim2scen.psim2net.convert(str(path), str(target), no_internal=no_internal, begin=begin,
                                          **(network_context or {}))
            except (KeyError, IndexError, ET.ParseError) as err:
                raise ValueError(f"Converting candidate '{path}': {err}") from err
            if digest(files, flags) != key:
                raise ValueError("Candidate changed during conversion")
            os.replace(target, output)
    return output.resolve()


def _path_keys(paths):
    """Compare future filenames and existing file identities (including hard links)."""
    for path in dict.fromkeys(paths):
        if not path:
            continue
        p = Path(path)
        yield p.resolve()
        try:
            info = p.stat()
        except FileNotFoundError:
            continue
        yield info.st_dev, info.st_ino


def validate_output_paths(v, measurements, original_inputs=(), receipt=None):
    """Resolve aliases before conversion or opening any requested writer."""
    protected = list(original_inputs)
    for name in ("net-file", "route-files", "additional-files", "weight-files", "configuration-file"):
        protected.extend(v.get(name, "").split(",") if name in FILE_LISTS else [v.get(name)])
    outputs = [v[name] for name in XML_OUTPUTS if v.get(name) and not special_file(name, v[name])]
    for definition in measurements:
        dest = dict(item.split("=", 1) for item in definition.split("\t"))["file"]
        if dest not in ("stdout", "stderr", "NUL", "nul"):
            outputs.append(dest)
    outputs.extend(v.get("save-state.files", "").split(","))
    if receipt is not None:
        if receipt.is_symlink() or str(receipt) in outputs:
            raise ValueError(f"Network update receipt conflict for {receipt}")
        outputs.append(receipt)
    # Several measurements may intentionally use one destination. Two
    # different names for one inode would open it for writing twice.
    seen = set(_path_keys([*protected, v.get("load-state")]))
    for output in dict.fromkeys(outputs):
        keys = set(_path_keys([output]))
        if keys.intersection(seen):
            raise ValueError(f"Output conflict with input or another output: {output}")
        seen.update(keys)
    return tuple(dict.fromkeys(os.path.abspath(f) for f in protected if f))


def network_schedule(v, measurements, original_inputs=()):
    """Check the original paths before conversion replaces them with cache keys."""
    import shlex

    if int(v.get("remote-port", 0)):
        raise ValueError("Scheduled network updates require batch mode.")
    schedule = Path(v["psim2.net-updates"])
    receipt = Path(str(schedule) + ".jsonl")
    rows = []
    protected = [schedule, *original_inputs]
    for i, line in enumerate(schedule.read_text(encoding="utf-8").splitlines(), 1):
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        try:
            fields = shlex.split(line)
            if len(fields) < 3 or any(not f or "\0" in f or "\t" in f for f in fields):
                raise ValueError("expected TIME VERSION ACTION")
            at, base, action = fields[:3]
            if not 0 <= float(at) <= 9e15 or not base.isascii() or not base.isdigit() or int(base) >= 1 << 63:
                raise ValueError("invalid network update time or revision")
            if action in ("reshape", "dryReshape"):
                if len(fields) < 6 or len(fields) % 2:
                    raise ValueError("expected MAX_METRES and LANE SHAPE pairs")
                if not 0 < float(fields[3]) <= 100:
                    raise ValueError("maximum displacement must be in (0, 100] metres")
                for shape in fields[5::2]:
                    if shape == "-":
                        continue
                    points = [p.split(",") for p in shape.split(";")]
                    if len(points) < 2 or any(len(p) != 2 or any(not math.isfinite(float(c)) or
                            any(ch.isspace() for ch in c) for c in p) for p in points):
                        raise ValueError("invalid XY lane shape")
            elif action in ("dryOffsets", "offsets"):
                if len(fields) < 7 or (len(fields) - 4) % 3:
                    raise ValueError("expected MAX_METRES and LANE X Y triples")
                if not 0 < float(fields[3]) <= 100:
                    raise ValueError("maximum displacement must be in (0, 100] metres")
                if not all(math.isfinite(float(v)) for v in fields[5::3] + fields[6::3]):
                    raise ValueError("invalid lane offset")
            elif action in ("dryRules", "rules"):
                if len(fields) < 6 or len(fields) % 3 or any(
                        not item or any(c.isspace() for c in item)
                        for classes in fields[5::3] for item in classes.split(",")):
                    raise ValueError("expected LANE SPEED CLASSES triples")
                if not all(math.isfinite(float(speed)) for speed in fields[4::3]):
                    raise ValueError("invalid lane speed")
            elif action in ("dryLimits", "limits"):
                if len(fields) < 5 or len(fields) % 2 == 0:
                    raise ValueError("expected LANE SPEED pairs")
                if not all(math.isfinite(float(speed)) for speed in fields[4::2]):
                    raise ValueError("invalid lane speed")
            elif action in ("dryAccess", "access"):
                if len(fields) < 5 or len(fields) % 2 == 0 or any(
                        not item or any(c.isspace() for c in item)
                        for classes in fields[4::2] for item in classes.split(",")):
                    raise ValueError("expected LANE CLASSES pairs")
            elif action in ("dryRestore", "restore"):
                if len(fields) < 4:
                    raise ValueError("expected one or more lane IDs to restore")
            elif action in ("dryRun", "publish", "dryBuild", "build", "drain",
                            "dryLive", "live", "dryRoam", "roam"):
                if action == "drain":
                    if len(fields) < 7 or not float(at) < float(fields[-1]) <= 9e15:
                        raise ValueError("drain needs source edges and a later deadline")
                elif action in ("dryBuild", "build", "dryLive", "live", "dryRoam", "roam"):
                    if len(fields) not in (4, 5, 6):
                        raise ValueError("expected TIME VERSION ACTION NETWORK [LANES_OR_DASH [MAX_METRES]]")
                    if len(fields) == 6 and not 0 < float(fields[5]) <= 100:
                        raise ValueError("maximum displacement must be in (0, 100] metres")
                elif len(fields) not in (4, 5):
                    raise ValueError("expected TIME VERSION ACTION NETWORK [LANES]")
                network = schedule.parent / fields[3]
                if not network.is_file():
                    raise ValueError(f"missing candidate network {network}")
                protected.append(network)
                if len(fields) > 4 and fields[4] != "-":
                    protected.append(schedule.parent / fields[4])
            elif action != "cancel" or len(fields) != 3:
                raise ValueError("invalid network action or number of fields")
        except ValueError as exc:
            raise ValueError(f"{schedule}:{i}: {exc}") from exc
        rows.append(fields)
    inputs = validate_output_paths(v, measurements, protected, receipt)
    return schedule, receipt, rows, inputs


def candidate_schedule(schedule, rows, options):
    def quoted(s):
        return json.dumps(str(s), ensure_ascii=False)

    # A schedule is one snapshot. Resolve a repeated dryRun/publish input
    # once here, but re-hash the file on the next schedule or embedded call.
    networks = {}
    for fields in rows:
        action = fields[2]
        if action == "cancel":
            continue
        if action in ("reshape", "dryReshape"):
            fields[4::2] = map(quoted, fields[4::2])
            continue
        if action in ("offsets", "dryOffsets"):
            fields[4::3] = map(quoted, fields[4::3])
            continue
        if action in ("rules", "dryRules"):
            fields[3::3] = map(quoted, fields[3::3])
            continue
        if action in ("limits", "dryLimits", "access", "dryAccess"):
            fields[3::2] = map(quoted, fields[3::2])
            continue
        if action in ("restore", "dryRestore"):
            fields[3:] = map(quoted, fields[3:])
            continue
        source = schedule.parent / fields[3]
        if source not in networks:
            # The compiled schedule and all content-keyed networks live
            # together. Its fingerprint should not include the cache root.
            networks[source] = quoted(candidate_network(source, **options).name)
        fields[3] = networks[source]
        if len(fields) > 4 and fields[4] != "-":
            fields[4] = quoted((schedule.parent / fields[4]).absolute())
        if action == "drain":
            fields[5:-1] = map(quoted, fields[5:-1])
    data = "".join(" ".join(row) + "\n" for row in rows).encode()
    output = cache_directory() / (hashlib.sha256(data).hexdigest() + ".schedule")
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        path = Path(tmp) / "schedule"
        path.write_bytes(data)
        os.replace(path, output)
    return str(output)


def prepare(argv, resources=None, *, embedded=False, network_options=None):
    table = registry()
    file_sources = {}
    v = parse(argv, table, file_sources)
    if embedded and (int(v.get("remote-port", 0)) or v.get("save-configuration")):
        raise ValueError("Embedded sessions cannot listen on a port or save a configuration.")
    if not argv or v.get("help") == "true":
        print("Usage: psim2-sumo -c FILE | -n NET [-r ROUTES] [-a ADDITIONAL] [SUMO options]\n"
              "Check without running with --psim2.check or --psim2.check-json.\n"
              "Use --psim2.sumo-order for single-thread reference comparisons. See docs/SUMO_OPTIONS.md.")
        # sumolib.get_long_option_names (e.g. duaIterate) discovers one flag per line.
        for opt in dict.fromkeys(table.values()):
            if opt.mode not in ("ignore", "unsupported"):
                print(f"  --{opt.name} {opt.kind}")
        return None
    if v.get("version") == "true":
        print("psim2 (SUMO 1.28.0 compatibility)")
        return None
    if v.get("save-configuration"):
        if v.get("save-commented") == "true":
            raise ValueError("--save-commented is not implemented by psim2.")
        save_configuration(v, table, file_sources)
        return None
    prefix = v.get("output-prefix", "").replace("TIME", datetime.now().strftime("%Y-%m-%d-%H-%M-%S"))
    apply_output_prefix(v, prefix)
    engine = ["--sumo-mode"]
    if v.get("no-warnings") == "true":
        engine.append("--no-warnings")
    allow = v.get("psim2.allow-unsupported") == "true"
    flags = ["--unsupported-devices", ("skip" if v.get("no-warnings") == "true" else "warn") if allow else "reject"]
    for name, value in sorted(v.items()):
        opt = table[name]
        target = "--" + (opt.target or name)
        if opt.mode == "quiet":
            # In particular, NLBuilder and NLHandler only consult meso-lane-queue
            # in mesoscopic mode. Microscopic lane data is always per lane.
            continue
        if opt.mode in ("ignore", "unsupported"):
            if opt.mode == "unsupported" and matches_template_default(opt, value):
                continue
            if opt.mode == "unsupported" and v.get("psim2.allow-unsupported") != "true":
                raise ValueError(f"SUMO option --{name} is not implemented by psim2.")
            if v.get("no-warnings") != "true":
                print(f"Warning: psim2 ignores --{name}.", file=sys.stderr)
        elif opt.mode in ("engine", "engine-value", "convert", "both"):
            if name == "weight-files":
                continue
            if opt.kind == "BOOL" and opt.mode != "engine-value":
                args = [target] if value == "true" else []
            else:
                args = [target, value]
            if opt.mode in ("convert", "both"):
                flags.extend(args)
            if opt.mode in ("engine", "engine-value", "both"):
                engine.extend(args)
    if v.get("statistic-output") and v.get("duration-log.statistics") == "true":
        engine.append("--trip-statistics")
    if embedded or int(v.get("remote-port", 0)):
        flags.append("--interactive-demand")
    if v.get("vehroute-output"):
        flags.append("--record-routes")
    if any(v.get(k) for k in ("summary-output", "person-summary-output", "statistic-output")):
        flags.append("--report-loads")
    if "route-steps" in v:
        flags.extend(["--route-steps", v["route-steps"]])
    for error in option_errors(v):
        raise ValueError(error)
    conversion = dict(no_internal=v.get("no-internal-links") == "true", begin=float(v.get("begin", 0)))
    if embedded and "psim2.net-updates" in v:
        raise ValueError("Scheduled network updates require batch mode. Use publishNetwork in process.")
    originals = v.get("additional-files", "").split(",")
    with sumo_check.expanded_additional(v.get("additional-files"), originals) as files:
        v["additional-files"] = files
        result = prepare_scene(v, prefix, engine, flags, resources, conversion, originals, embedded=embedded)
    if network_options is not None:
        network_options.update(conversion)
    return result


def add_default_measurements(v, definitions):
    for kind in ("edgeData", "laneData"):
        name = kind.lower() + "-output"
        if v.get(name):
            definitions.append(measurement(kind, {"id": "DEFAULT_" + kind.upper(), "file": v[name],
                                                   "excludeEmpty": "true"}, ".", ""))
    return {v[name] for name in XML_OUTPUTS if v.get(name) and name not in ("edgedata-output", "lanedata-output")}


def prepare_scene(v, prefix, engine, flags, resources, conversion, originals, *, embedded=False):
    definitions = check_additional_files(v.get("additional-files"), v.get("psim2.allow-unsupported") == "true",
                                         v.get("no-warnings") == "true", prefix)
    occupied = add_default_measurements(v, definitions)
    if "psim2.net-updates" in v:
        schedule, receipt, rows, inputs = network_schedule(v, definitions, originals)
        plan = (schedule, receipt, rows)
    else:
        inputs = validate_output_paths(v, definitions, originals)
        plan = None
    # A periodic or client-requested filename is unknown during preflight.
    # The engine otherwise sees only the renamed conversion cache files.
    if embedded or int(v.get("remote-port", 0)) or "save-state.times" in v or "save-state.period" in v:
        for path in inputs:
            engine.extend(["--protect-state-input", path])
    engine.extend(measurement_args(definitions, occupied))
    for name in ("begin", "end"):
        if name in v:
            engine.extend(["--" + name, v[name]])
            if name == "begin" and "load-state" in v:
                continue  # The snapshot may contain vehicles that departed before begin.
            if float(v[name]) >= 0 and (name != "end" or not (embedded or int(v.get("remote-port", 0)))):
                flags.extend(["--" + name, v[name]])
    seed = str(secrets.randbits(31)) if v.get("random") == "true" else v.get("seed", "23423")
    engine.extend(["--seed", seed, "--sumo-seed", seed])
    port = int(v.get("remote-port", 0))
    if port and resources is not None:
        listener = resources.enter_context(socket.socket(socket.AF_INET, socket.SOCK_STREAM))
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            with ExitStack() as checking:
                if sys.platform == "darwin":
                    # Darwin permits a specific bind over a wildcard owner with SO_REUSEADDR.
                    # Hold an unlistened reservation until the loopback listener owns the port.
                    reserved = checking.enter_context(socket.socket(socket.AF_INET, socket.SOCK_STREAM))
                    reserved.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    reserved.bind(("", port))
                listener.bind(("127.0.0.1", port))
                listener.listen(1)
        except OSError as err:
            if err.errno == errno.EADDRINUSE:
                raise ValueError("tcpip::Socket::accept() Unable to create listening socket: "
                                 f"{err.strerror} (127.0.0.1:{port})\nQuitting (on error).") from err
            raise ValueError(f"TraCI listen on 127.0.0.1:{port}: {err}") from err
        listener.set_inheritable(True)
        engine += ["--listen-fd", str(listener.fileno())]
    context = {} if embedded or plan else None
    scene = cached_scene(v["net-file"], v.get("route-files", ""), v.get("additional-files", ""),
                         flags, v.get("weight-files", ""), context)
    if context:
        conversion["network_context"] = context
    if plan:
        schedule, receipt, rows = plan
        engine.extend(["--psim2.net-updates", candidate_schedule(schedule, rows, conversion),
                       "--psim2.net-receipts", str(receipt)])
    return [str(scene), *engine]


def main(argv):
    try:
        check_flags = {"--psim2.check", "--psim2.check-json"}
        if check_flags.intersection(argv):
            report = sumo_check.Report()
            report.inspect([arg for arg in argv if arg not in check_flags], sys.modules[__name__])
            return report.render("--psim2.check-json" in argv)
        with ExitStack() as resources:
            args = prepare(argv, resources)
            if args is None:
                return 0
            binary = HERE.parent / "psim2" / "psim2"
            if not binary.is_file():
                binary = HERE.parents[1] / "bin" / "psim2"
            os.execv(binary, [str(binary), *args])
    except (OSError, ValueError, ET.ParseError) as err:
        print(f"Error: {err}", file=sys.stderr)
        return 1
