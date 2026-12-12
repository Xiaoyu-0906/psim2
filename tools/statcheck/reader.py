"""Read one tripinfo/summary/edgeData/E1 set, validating the complete observation window."""

from pathlib import Path
from urllib.parse import quote
import gzip
import math
import xml.etree.ElementTree as ET

TRIP = ("duration", "departDelay", "waitingTime", "timeLoss", "routeLength")
VIEWS = ("network", "duration", "series", "edge", "e1")
SERIES = ("running", "halting", "stopped", "meanSpeed")


def read(path):
    if path.suffix == ".gz":
        with gzip.open(path, "rb") as src:
            return ET.parse(src).getroot()
    with open(path, "rb") as src:
        return ET.parse(src).getroot()


def number(elem, key):
    val = float(elem.attrib[key])
    if not math.isfinite(val):
        raise ValueError(f"invalid {key} on {elem.tag}")
    return val


def stamp(seconds):
    return f"{seconds:.3f}".rstrip("0").rstrip(".")


def one(d, pattern, optional=False):
    files = sorted(d.glob(pattern))
    if optional and not files:
        return None
    if len(files) != 1 or not files[0].is_file():
        raise ValueError(f"{d}: need exactly one {pattern}, got {len(files)}")
    return read(files[0])


def trips(root):
    found = set()
    data = []
    skipped = 0
    last = -math.inf
    for el in root.findall("tripinfo"):
        key = el.attrib["id"]
        if key in found:
            raise ValueError(f"duplicate trip {key}")
        found.add(key)
        arrival = number(el, "arrival")
        if arrival < 0 or el.get("vaporized", ""):
            skipped += 1
            continue
        data.append([number(el, k) for k in TRIP])
        last = max(last, arrival)
    if not data:
        raise ValueError("no completed vehicle trips")
    means = {k: math.fsum(col) / len(data) for k, col in zip(TRIP, zip(*data))}
    means.update(arrived=len(data), lastArrival=last)
    times = sorted(x[0] for x in data)
    # Zero-based order statistic at floor(q * n), with no interpolation.
    quantiles = {
        f"p{q}": times[min(len(data) - 1, q * len(data) // 100)] for q in [*range(10, 100, 10), 95, 99]
    }
    return means, quantiles, skipped


def summary(root, stats, every, means):
    rows = root.findall("step")
    if len(rows) < 2:
        raise ValueError("summary must contain at least two time steps")
    times = [round(1000 * number(row, "time")) for row in rows]
    dt = times[1] - times[0]
    if dt <= 0 or any(y - x != dt for x, y in zip(times, times[1:])):
        raise ValueError("missing or duplicate summary steps")
    if every <= 0 or every * 1000 % dt:
        raise ValueError("summary cadence must divide the reporting interval")
    series = {}
    for t, row in zip(times, rows):
        if (t - times[0] + dt) % (1000 * every) == 0:
            for key in SERIES:
                series[f"{stamp((t+dt)/1000)}/{key}"] = number(row, key)
    if not series:
        raise ValueError("insufficient steps for one reporting interval")
    end = rows[-1]
    for key in ("teleports", "collisions", "running", "waiting", "discarded", "arrived"):
        means["summary." + key] = number(end, key)
    if stats is not None:
        tele = stats.find("teleports")
        safety = stats.find("safety")
        if tele is None or safety is None:
            raise ValueError("missing teleports/safety in statistic-output")
        for key in ("jam", "yield", "wrongLane"):
            means["teleports." + key] = number(tele, key)
        if (
            number(tele, "total") != means["summary.teleports"]
            or number(safety, "collisions") != means["summary.collisions"]
        ):
            raise ValueError("summary/statistic event totals disagree")
    return series, (times[0] / 1000, (times[-1] + dt) / 1000, dt / 1000)


def meters(files, kind, window):
    """Closed set of sensor coordinates. Never impute a missing row or a missing speed."""
    result = {}
    empty = 0
    spans: dict[str, set[tuple[float, float]]] = {}
    members: dict[str, set[str]] = {}
    for file in files:
        for block in read(file).findall("interval"):
            t, u = number(block, "begin"), number(block, "end")
            if not window[0] <= t < u <= window[1]:
                raise ValueError(f"{file}: interval outside summary window")
            name = quote(block.attrib["id"], safe="")
            group = name if kind == "edge" else "loops"
            if kind == "edge":
                elements = list(block.findall("edge"))
                if not elements:
                    raise ValueError(f"{file}: no edge values")
            else:
                elements = [block]
            for el in elements:
                item = quote(el.attrib["id"], safe="")
                prefix = (name + "/" if kind == "edge" else "") + item
                label = f"{prefix}/{stamp(t)}-{stamp(u)}"
                if (t, u) in spans.setdefault(prefix, set()):
                    raise ValueError(f"{file}: duplicate sensor {label}")
                spans[prefix].add((t, u))
                members.setdefault(group, set()).add(item)
                if kind == "edge":
                    # With excludeEmpty=defaults SUMO writes a fallback speed and omits
                    # density only for no samples. A missing speed is never stationary traffic.
                    no_sample = el.get("sampledSeconds") is not None and number(el, "sampledSeconds") == 0
                    empty += int(no_sample)
                    result[label + "/entered"] = number(el, "entered")
                    result[label + "/speed"] = number(el, "speed")
                    result[label + "/density"] = (
                        0.0 if no_sample and "density" not in el.attrib else number(el, "density")
                    )
                else:
                    result[label + "/nVehContrib"] = number(el, "nVehContrib")
                    result[label + "/occupancy"] = number(el, "occupancy")
    if not result:
        raise ValueError(f"no {kind} rows")
    for name, series in spans.items():
        prev = window[0]
        for start, end in sorted(series):
            if start != prev:
                raise ValueError(f"{name} gap/overlap {prev}/{start}")
            prev = end
        if prev != window[1]:
            raise ValueError(f"{name} incomplete window {prev}/{window[1]}")
    return result, empty, sum(len(x) for x in members.values())


def extract(
    d,
    *,
    trip="trips.xml*",
    summary_file="summary.xml*",
    stat="stat.xml*",
    edge="edges.xml*",
    e1="e1*.xml*",
    every=300,
    require_reasons=False,
    traffic_only=False,
):
    d = Path(d)
    network, quantiles, skipped = trips(one(d, trip))
    stats = one(d, stat, optional=not require_reasons)
    series, window = summary(one(d, summary_file), stats, every, network)
    views = dict(network=network, duration=quantiles, series=series)
    meta = dict(
        window=window,
        skipped=skipped,
        trip_minus_summary=network["arrived"] - network["summary.arrived"],
        reasons=stats is not None,
    )
    if not traffic_only:
        views["edge"], meta["empty_samples"], meta["edges"] = meters(sorted(d.glob(edge)), "edge", window)
        views["e1"], _, meta["loops"] = meters(sorted(d.glob(e1)), "e1", window)
    return views, meta
