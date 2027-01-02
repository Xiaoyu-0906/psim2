"""Original city-builder adapter for psim2. Coordinates are metres, speeds m/s and times ms.

RoadPlan is independent of the running engine. Only the owning thread
uses CityTraffic to apply finished candidates or to admit queued trips.
"""
from collections import OrderedDict, deque
from concurrent.futures import ThreadPoolExecutor
from itertools import count, islice
import copy
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
from threading import current_thread
import xml.etree.ElementTree as ET


def _id(value):
    if not isinstance(value, str) or not value or value.startswith(":") or any(
            c.isspace() or ord(c) < 32 for c in value):
        raise ValueError("expected a nonempty public identifier")
    return value


def _number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError("expected a finite number")
    return str(value)


def _positive(value):
    text = _number(value)
    if value <= 0:
        raise ValueError("expected a positive value")
    return text


def _classes(values):
    if not isinstance(values, (list, tuple)) or not values:
        raise ValueError("expected a list of vehicle classes")
    return " ".join(_id(s) for s in values)


def _lane_attributes(attributes):
    if not isinstance(attributes, dict) or set(attributes) - {
            "allow", "disallow", "width", "speed", "endOffset", "acceleration", "changeLeft", "changeRight"}:
        raise ValueError("unknown lane attributes")
    if "allow" in attributes and "disallow" in attributes:
        raise ValueError("choose one access list per lane")
    row = {}
    for k, v in attributes.items():
        if k == "acceleration":
            if type(v) is not bool:
                raise ValueError("expected boolean acceleration lane")
            row[k] = "true" if v else "false"
        elif k == "endOffset":
            row[k] = _number(v)
            if v < 0:
                raise ValueError("negative stop-line offset")
        else:
            row[k] = _positive(v) if k in ("speed", "width") else _classes(v)
    return row


def _movement(attributes):
    if not isinstance(attributes, dict) or set(attributes) - {
            "visibility", "speed", "keepClear", "indirect", "contPos"}:
        raise ValueError("unknown connection attributes")
    row = {}
    for k, v in attributes.items():
        if k in ("keepClear", "indirect"):
            if type(v) is not bool:
                raise ValueError(f"expected boolean {k}")
            row[k] = "true" if v else "false"
        elif k == "contPos":
            row[k] = _number(v)
            if v < 0:
                raise ValueError("negative internal junction position")
        else:
            row[k] = _positive(v)
    return row


def _section(lanes):
    if type(lanes) is int and 1 <= lanes <= 8:
        lanes = [{} for _ in range(lanes)]
    if not isinstance(lanes, (tuple, list)) or not 1 <= len(lanes) <= 8:
        raise ValueError("expected 1 to 8 lanes per directed road")
    rows, keys = [], {}
    for i, lane in enumerate(lanes):
        if not isinstance(lane, dict):
            raise ValueError("expected a lane record")
        attrs = lane.copy()
        if "key" in attrs:
            key = _id(attrs.pop("key"))
            if key in keys:
                raise ValueError(f"duplicate lane key {key}")
            keys[key] = i
        rows.append(dict(index=str(i), **_lane_attributes(attrs)))
    return rows, keys


def _converter():
    home = os.environ.get("SUMO_HOME")
    path = Path(home) / "bin" / ("netconvert.exe" if os.name == "nt" else "netconvert") if home else None
    if path and path.is_file():
        return str(path)
    found = shutil.which("netconvert")
    if not found:
        raise RuntimeError("Set SUMO_HOME or add netconvert to PATH")
    return found


class RoadPlan:
    """Editable directed streets. Replace a record by reusing its public ID.

    Explicit turn rows are (incoming lane, outgoing road, outgoing lane).
    With no rows supplied for a road netconvert infers its connections.
    """

    def __init__(self, *, left_hand=False):
        if type(left_hand) is not bool:
            raise ValueError("expected a boolean driving side")
        self.left_hand = left_hand
        self.nodes = {}
        self.roads = {}
        self.lane_keys = {}
        self.turns = {}
        self.bans = set()
        self.crossings = {}
        self.programs = {}

    def junction(self, name, x, y, z=0, *, kind="priority"):
        if kind not in ("priority", "traffic_light", "right_before_left", "allway_stop", "zipper",
                        "rail_signal", "rail_crossing"):
            raise ValueError("unknown junction type")
        self.nodes[_id(name)] = dict(id=name, x=_number(x), y=_number(y), z=_number(z), type=kind)
        return self

    def road(self, name, start, end, *, speed, lanes=1, priority=1, shape=()):
        """Lanes are a count or a right-to-left list of lane attribute dictionaries."""
        if type(priority) is not int or priority < 0 or start == end:
            raise ValueError("invalid priority or coincident endpoint IDs")
        lane_rows, keys = _section(lanes)
        attrs = {"id": _id(name), "from": _id(start), "to": _id(end), "numLanes": str(len(lane_rows)),
                 "priority": str(priority), "speed": _positive(speed)}
        if shape:
            if len(shape) < 2 or any(len(p) not in (2, 3) for p in shape):
                raise ValueError("a road shape needs at least two XY or XYZ points")
            attrs["shape"] = " ".join(",".join(map(_number, point)) for point in shape)
        self.roads[name] = (attrs, lane_rows)
        self.lane_keys[name] = keys
        return self

    def section(self, name, lanes):
        """Replace an ordered cross section. Named arrows follow their lane keys."""
        road, _ = self.roads[name]
        rows, keys = _section(lanes)
        self.roads[name] = (dict(road, numLanes=str(len(rows))), rows)
        self.lane_keys[name] = keys
        return self

    def _index(self, road, ref):
        index = self.lane_keys[road].get(ref, -1) if isinstance(ref, str) else ref
        if type(index) is not int or not 0 <= index < len(self.roads[road][1]):
            raise ValueError(f"unknown lane {ref} on {road}")
        return index

    def lane(self, road, ref, **changes):
        """Change a single lane, retaining the remaining profile and arrow definitions."""
        index = self._index(road, ref)
        row = self.roads[road][1][index]
        attrs = _lane_attributes(changes)
        if "allow" in attrs:
            row.pop("disallow", None)
        if "disallow" in attrs:
            row.pop("allow", None)
        row.update(attrs)
        return self

    def lane_ids(self):
        """Map optional local names to the SUMO lane IDs of this draft."""
        return {edge: {name: f"{edge}_{index}" for name, index in keys.items()}
                for edge, keys in self.lane_keys.items() if keys}

    def _arrows(self, source):
        result = {}
        for i, target, j, attributes in self.turns[source]:
            if target not in self.roads or self.roads[target][0]["from"] != self.roads[source][0]["to"]:
                raise ValueError(f"invalid turn from {source} to {target}")
            arrow = self._index(source, i), target, self._index(target, j)
            if arrow in result:
                raise ValueError("duplicate lane connection")
            if (source, target) not in self.bans:
                result[arrow] = attributes
        return result

    def connections(self, incoming, rows):
        """Triples of lanes and road, optionally followed by movement attributes.

        A lane reference is a zero-based index or a key local to its road.
        An empty list closes the outgoing turns. None restores inference.
        """
        incoming = _id(incoming)
        if rows is None:
            self.turns.pop(incoming, None)
        else:
            links = []
            for entry in rows:
                if not isinstance(entry, (tuple, list)) or len(entry) not in (3, 4):
                    raise ValueError("invalid lane connection")
                source, target, lane = entry[:3]
                for ref in (source, lane):
                    if isinstance(ref, str):
                        _id(ref)
                    elif type(ref) is not int or ref < 0:
                        raise ValueError("expected a lane index or public key")
                links.append((source, _id(target), lane, _movement(entry[3]) if len(entry) == 4 else {}))
            if len({link[:3] for link in links}) != len(links):
                raise ValueError("duplicate lane connection")
            self.turns[incoming] = links
        return self

    def prohibit(self, incoming, outgoing, *, enabled=True):
        """Ban one directed turn (e.g. the left turn from west to north)."""
        if type(enabled) is not bool:
            raise ValueError("expected a boolean turn prohibition")
        pair = (_id(incoming), _id(outgoing))
        if enabled:
            self.bans.add(pair)
        else:
            self.bans.discard(pair)
        return self

    def crossing(self, name, junction, roads, *, width=4, priority=True):
        """Add a crosswalk across an ordered set of incident roads."""
        if type(priority) is not bool or not isinstance(roads, (list, tuple)) or not roads:
            raise ValueError("invalid crossing")
        edges = [_id(r) for r in roads]
        if len(set(edges)) != len(edges) or any(key != name and row["node"] == junction and
                                                set(row["edges"].split()) == set(edges)
                                                for key, row in self.crossings.items()):
            raise ValueError("duplicate crossing or road in crossing")
        self.crossings[_id(name)] = dict(node=_id(junction), edges=" ".join(edges),
                                         width=_positive(width), priority="true" if priority else "false")
        return self

    def remove_crossing(self, name):
        del self.crossings[name]
        return self

    @staticmethod
    def signal_groups(xml, name):
        """Get the exact binding for each character of a traffic-light state."""
        graph = ET.fromstring(xml) if isinstance(xml, str) else xml
        groups = {}
        for c in graph.findall("connection"):
            if c.get("tl") == name:
                index = int(c.get("linkIndex"))
                if index >= 0:
                    groups.setdefault(index, []).append((c.get("from"), int(c.get("fromLane")),
                                                        c.get("to"), int(c.get("toLane"))))
        if not groups:
            raise ValueError(f"unknown signal {name}")
        return tuple(tuple(sorted(groups.get(i, ()))) for i in range(max(groups) + 1))

    def signal_cycle(self, name, groups, phases, *, offset=0):
        """Configure a fixed cycle in seconds against a captured movement layout."""
        groups = tuple(tuple(tuple(c) for c in group) for group in groups)
        rows = []
        for duration, state in phases:
            if not state or len(state) != len(groups) or set(state) - set("ryYugG"):
                raise ValueError("phase must supply a supported state for every signal group")
            rows.append(dict(duration=_positive(duration), state=state))
        if not rows:
            raise ValueError("empty signal cycle")
        self.programs[_id(name)] = groups, rows, _number(offset), self._bound_lane_names(groups)
        return self

    def _bound_lane_names(self, groups):
        roads = {r for group in groups for src, _, dst, _ in group for r in (src, dst)}
        return {road: self.lane_keys[road].copy() for road in roads if self.lane_keys.get(road)}

    def reset_cycle(self, name):
        self.programs.pop(name, None)
        return self

    def remove_road(self, name):
        del self.roads[name]
        del self.lane_keys[name]
        self.turns.pop(name, None)
        self.bans = {pair for pair in self.bans if name not in pair}
        self.crossings = {k: row for k, row in self.crossings.items() if name not in row["edges"].split()}
        for source, links in self.turns.items():
            self.turns[source] = [r for r in links if r[1] != name]
        return self

    def remove_junction(self, name, *, cascade=False):
        adjacent = [key for key, (row, _) in self.roads.items() if name in (row["from"], row["to"])]
        if adjacent and not cascade:
            raise ValueError("junction still has attached roads")
        for key in adjacent:
            self.remove_road(key)
        del self.nodes[name]
        self.programs.pop(name, None)
        return self

    def _xml(self):
        nodes, edges, turns = ET.Element("nodes"), ET.Element("edges"), ET.Element("connections")
        for node in self.nodes.values():
            ET.SubElement(nodes, "node", node)
        outgoing = {}
        for name, (road, lanes) in self.roads.items():
            if road["from"] not in self.nodes or road["to"] not in self.nodes:
                raise ValueError(f"missing endpoint of {name}")
            outgoing.setdefault(road["from"], []).append(name)
            e = ET.SubElement(edges, "edge", road)
            for lane in lanes:
                ET.SubElement(e, "lane", lane)
        for source in self.turns:
            if source not in self.roads:
                raise ValueError(f"unknown incoming road {source}")
            road, _ = self.roads[source]
            targets = outgoing.get(road["to"], ())
            selected = self._arrows(source)
            for (i, target, j), attrs in selected.items():
                ET.SubElement(turns, "connection", {"from": source, "to": target,
                                                    "fromLane": str(i), "toLane": str(j), **attrs})
            if not selected:
                for target in targets:
                    ET.SubElement(turns, "delete", {"from": source, "to": target})
        for source, target in sorted(self.bans):
            if source not in self.roads or target not in outgoing.get(self.roads[source][0]["to"], ()):
                raise ValueError(f"invalid prohibited turn from {source} to {target}")
            if source not in self.turns:
                ET.SubElement(turns, "delete", {"from": source, "to": target})
        for name, row in self.crossings.items():
            for key in row["edges"].split():
                if key not in self.roads or row["node"] not in (self.roads[key][0]["from"], self.roads[key][0]["to"]):
                    raise ValueError(f"crossing {name} has a nonincident road")
            ET.SubElement(turns, "crossing", row)
        return nodes, edges, turns

    def compile(self, *, timeout=90):
        """Compile a self-contained SUMO XML string without touching the active session."""
        nodes, edges, turns = self._xml()
        with tempfile.TemporaryDirectory() as tmp:
            for tag, tree in (("nodes", nodes), ("edges", edges), ("turns", turns)):
                ET.ElementTree(tree).write(Path(tmp) / (tag + ".xml"), encoding="utf-8")
            args = [_converter(), "-n", "nodes.xml", "-e", "edges.xml", "--no-turnarounds",
                    "--offset.disable-normalization", "-o", "city.net.xml"]
            if self.left_hand:
                args.append("--lefthand")
            if len(turns):
                args.extend(["-x", "turns.xml"])
            result = subprocess.run(args, cwd=tmp, capture_output=True, text=True, timeout=timeout)
            if result.returncode:
                raise ValueError(result.stderr[-1600:] or "netconvert rejected the road plan")
            root = ET.parse(Path(tmp) / "city.net.xml").getroot()
        # The converter can infer or remove links. A changed explicit
        # lane arrow must be visible to the editor before publication.
        actual = {edge: set() for edge in self.turns}
        walking = {e.get("id") for e in root.findall("edge") if e.get("function") in ("walkingarea", "crossing")}
        generated = {e.get("id"): [l.get("id") for l in e.findall("lane")] for e in root.findall("edge")}
        for key, (_, lanes) in self.roads.items():
            if generated.get(key) != [f"{key}_{i}" for i in range(len(lanes))]:
                raise ValueError(f"compiled lanes differ from the requested cross section of {key}")
        for c in root.findall("connection"):
            if (c.get("from"), c.get("to")) in self.bans:
                raise ValueError("converter retained a prohibited turn")
            if c.get("from") in actual and c.get("to") not in walking:
                actual[c.get("from")].add((int(c.get("fromLane")), c.get("to"), int(c.get("toLane"))))
        for key in self.turns:
            if actual[key] != set(self._arrows(key)):
                raise ValueError(f"compiled connections differ from requested lanes at {key}")
        # The same two directed roads can have a crosswalk at either
        # end. A match on the other junction cannot satisfy this request.
        built = {(e.get("id")[1:].rsplit("_c", 1)[0], frozenset(e.get("crossingEdges", "").split()))
                 for e in root.findall("edge[@function='crossing']")}
        for name, row in self.crossings.items():
            if (row["node"], frozenset(row["edges"].split())) not in built:
                raise ValueError(f"converter could not build pedestrian crossing {name}")
        for name, (groups, phases, offset, lanes) in self.programs.items():
            if self.signal_groups(root, name) != groups or self._bound_lane_names(groups) != lanes:
                raise ValueError(f"signal movements changed at {name}, review the phase bindings")
            matches = [p for p in root.findall("tlLogic") if p.get("id") == name]
            if len(matches) != 1 or matches[0].get("type") != "static":
                raise ValueError("expected one fixed-time controller")
            program = matches[0]
            original = program.findall("phase")
            # Do not promote a conflicting pair to simultaneous protected
            # green unless the generated controller already protects both.
            for phase in phases:
                active = [i for i, state in enumerate(phase["state"]) if state == "G"]
                if len(active) > 1 and not any(all(p.get("state")[i] == "G" for i in active) for p in original):
                    raise ValueError("unverified simultaneous protected greens")
            program.set("offset", offset)
            for old in original:
                program.remove(old)
            for phase in phases:
                ET.SubElement(program, "phase", phase)
        return ET.tostring(root, encoding="unicode")


class CityTraffic:
    """Owner-thread queue for a running session. Host owns buildings and trip generation."""

    # A second adapter in this process may reuse the same public IDs,
    # even at the identical engine tick. Retire old tickets and bindings.
    _tickets = count(1)
    _bindings = count(1)

    def __init__(self, api, *, capacity=65536):
        if type(capacity) is not int or capacity < 1:
            raise ValueError("invalid capacity")
        self.api = api
        self.capacity = capacity
        self.access = {}
        self._owner = current_thread()
        self._access_revision = next(self._bindings)
        self._queries = OrderedDict()  # constant-time cancellation and access to the first pending query
        self._closed = False
        self.pending = deque()
        self.queued_ids = set()
        self.epoch = api.getMobilityClock().epoch
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.proposal = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def close(self):
        if self._closed:
            return
        self._check_owner()
        self.discard()
        self._queries.clear()
        self._closed = True
        self.worker.shutdown(wait=True, cancel_futures=True)

    def _check_owner(self):
        if current_thread() is not self._owner:
            raise RuntimeError("city traffic changes require the owner thread")
        if self._closed:
            raise RuntimeError("city traffic session closed")

    def _current(self):
        self._check_owner()
        clock = self.api.getMobilityClock()
        if clock.epoch != self.epoch:
            raise RuntimeError("session changed, restore the host queue for this checkpoint")
        return clock

    def entrance(self, name, edge, position=None):
        self._check_owner()
        if position is not None:
            _number(position)
            if position < 0:
                raise ValueError("invalid entrance position")
        entry = (_id(edge), position)
        if self.access.get(_id(name)) != entry:
            self.access[name] = entry
            self._access_revision = next(self._bindings)
        return self

    def remove_entrance(self, name):
        self._check_owner()
        del self.access[name]
        self._access_revision = next(self._bindings)

    def enqueue(self, rows):
        """Keep building references until admission, so a queued trip can follow a moved entrance."""
        self._current()
        if len(rows) > self.capacity - len(self.pending):
            raise OverflowError("traffic queue is full")
        ids = [_id(r["id"]) for r in rows]
        if len(set(ids)) != len(ids) or self.queued_ids.intersection(ids):
            raise ValueError("duplicate queued task ID")
        self.pending.extend(copy.deepcopy(list(rows)))
        self.queued_ids.update(ids)

    def cancel_pending(self, name):
        self._current()
        if name not in self.queued_ids:
            return False
        self.pending = deque(r for r in self.pending if r["id"] != name)
        self.queued_ids.remove(name)
        return True

    def _resolved(self, rows, limit, send):
        batch, results, indices = [], [], []
        for i, r in enumerate(rows):
            if i == limit:
                break
            row = r.copy()
            reason = None
            for alias, edge, pos in (("fromAccess", "from", "departPos"), ("toAccess", "to", "arrivalPos")):
                if alias not in row:
                    continue
                if edge in row or pos in row:
                    reason = "conflicting-entrance"
                    break
                key = row.pop(alias)
                if not isinstance(key, str) or key not in self.access:
                    reason = "unknown-entrance"
                    break
                name, at = self.access[key]
                row[edge] = name
                if at is not None:
                    row[pos] = at
            if reason:
                results.append({"id": r["id"], "status": "rejected", "reason": reason})
            else:
                results.append(None)
                indices.append(i)
                batch.append(row)
        if batch:
            receipt = send(batch, expectedRevision=self.api.getNetworkRevision())
            for index, reply in zip(indices, receipt["rows"], strict=True):
                results[index] = reply
            receipt["rows"] = results
            return receipt
        return dict(self.api.getMobilityClock()._asdict(), rows=results)

    def routes(self, rows):
        """Look up routes at current entrances without consuming the queue or creating actors."""
        self._current()
        if not isinstance(rows, (list, tuple)) or not 1 <= len(rows) <= 4096:
            raise ValueError("expected 1 to 4096 queries")
        for row in rows:
            if not isinstance(row, dict):
                raise ValueError("expected a route record")
            _id(row.get("id"))
        result = self._resolved(rows, len(rows), self.api.planRoutes)
        result["accessRevision"] = self._access_revision
        return result

    def routes_current(self, receipt):
        """Check a result against the current tick, graph, session and entrance bindings."""
        if self._closed or not isinstance(receipt, dict):
            return False
        now = self.api.getMobilityClock()
        return (now.epoch == self.epoch and receipt.get("accessRevision") == self._access_revision and
                all(receipt.get(k) == value for k, value in now._asdict().items()))

    @staticmethod
    def _route_request(row):
        # Reject malformed host records before admitting any part of a
        # batch. Semantic errors such as an unknown road are per-row replies.
        fields = {"id", "kind", "type", "from", "to", "fromAccess", "toAccess", "departPos", "arrivalPos", "stops"}
        if not isinstance(row, dict) or set(row) - fields or row.get("kind", "drive") not in ("drive", "bus"):
            raise ValueError("expected a road or bus query")
        _id(row.get("id"))
        for name in ("from", "to", "fromAccess", "toAccess", "type"):
            if name in row:
                _id(row[name])
        for name in ("departPos", "arrivalPos"):
            if name in row:
                _number(row[name])
        stops = row.get("stops", ())
        if not isinstance(stops, (list, tuple)) or len(stops) > 256:
            raise ValueError("expected up to 256 stops")
        for stop in stops:
            _id(stop)
        return copy.deepcopy(row), len(stops) + 1

    def queue_routes(self, rows, *, replace=False):
        """Add a batch atomically. Replacing a pending ID preserves its FIFO position."""
        self._current()
        if type(replace) is not bool or not isinstance(rows, (tuple, list)) or not rows:
            raise ValueError("expected a nonempty route batch and a boolean replace flag")
        if len(rows) > self.capacity:
            raise OverflowError("route queue is full")
        prepared = {}
        for row in rows:
            item = self._route_request(row)
            name = row["id"]
            if name in prepared or (name in self._queries and not replace):
                raise ValueError("duplicate queued route ID")
            prepared[name] = item
        if len(self._queries) + sum(name not in self._queries for name in prepared) > self.capacity:
            raise OverflowError("route queue is full")
        tickets = {}
        for name, (row, legs) in prepared.items():
            tickets[name] = next(self._tickets)
            self._queries[name] = (tickets[name], row, legs)
        return tickets

    def cancel_route(self, name, ticket):
        """A late cancellation cannot erase a newer request with the same ID."""
        self._current()
        if type(ticket) is not int or ticket < 1:
            raise ValueError("expected a positive integer route ticket")
        item = self._queries.get(_id(name))
        if item is None or item[0] != ticket:
            return False
        del self._queries[name]
        return True

    def flush_routes(self, limit=128, *, leg_budget=1024):
        """Run at most one native batch. Each stop adds one leg to the work budget.

        Neither a receipt nor a partial result is retained by the engine.
        A bus that cannot fit stays first. nextLegs tells the host what it needs.
        """
        self._current()
        if type(limit) is not int or not 1 <= limit <= 4096 or type(leg_budget) is not int or leg_budget < 1:
            raise ValueError("invalid route limit or leg budget")
        selected = []
        used = 0
        for ticket, row, legs in islice(self._queries.values(), limit):
            if used + legs > leg_budget:
                break
            selected.append((ticket, row))
            used += legs
        requests = [row for _, row in selected]
        result = self._resolved(requests, len(requests), self.api.planRoutes)
        # All requests remain pending on a failed call or a malformed receipt.
        for (ticket, row), reply in zip(selected, result["rows"], strict=True):
            if reply["id"] != row["id"]:
                raise RuntimeError("route result order changed")
            reply["ticket"] = ticket
        for row in requests:
            del self._queries[row["id"]]
        for name in ("queries", "legs", "sharedLegs"):
            result.setdefault(name, 0)
        result.update(accessRevision=self._access_revision, reservedLegs=used, pending=len(self._queries),
                      nextLegs=next(iter(self._queries.values()))[2] if self._queries else 0)
        return result

    def flush(self, limit=128):
        """Admit at most limit tasks. Never replay the accepted part of a batch."""
        self._current()
        if type(limit) is not int or not 1 <= limit <= 65536:
            raise ValueError("invalid admission limit")
        results = self._resolved(self.pending, limit, self.api.submitTrips)["rows"]
        for _ in results:
            self.queued_ids.remove(self.pending.popleft()["id"])
        return results

    def prepare(self, plan, *, roam=False):
        """Replace the unpublished draft, then compile a copy off the simulation thread."""
        self._current()
        if not isinstance(plan, RoadPlan) or type(roam) is not bool:
            raise ValueError("expected a RoadPlan and a boolean roaming policy")
        self.discard()
        draft = copy.deepcopy(plan)
        self.proposal = (self.api.getNetworkRevision(), roam, self.worker.submit(draft.compile), None, draft.lane_ids())

    def discard(self):
        self._check_owner()
        if self.proposal is not None:
            self.proposal[2].cancel()
            self.proposal = None
            if self.api.isLoaded() and self.api.getMobilityClock().epoch == self.epoch:
                self.api.discardNetworkPreparation()

    def publish(self, *, block=False, includeJourneys=False):
        """Poll once per frame. A nonblocking call returns None until preparation finishes."""
        self._current()
        if type(block) is not bool or type(includeJourneys) is not bool:
            raise ValueError("expected boolean publication options")
        while self.proposal is not None:
            base, roam, ready, xml, bindings = self.proposal
            if self.api.getNetworkRevision() != base:
                self.discard()
                return {"status": "rejected", "reason": "stale road draft", "revision": self.api.getNetworkRevision()}
            if not block and not ready.done():
                return None
            self.proposal = None
            data = ready.result()
            if xml is None:
                job = self.api.precompileNetwork(data, executor=self.worker, native=True)
                self.proposal = (base, roam, job, data, bindings)
                continue
            result = self.api.publishNetwork(xml, expectedRevision=base, live=True, roam=roam,
                                             includePhysicalDetails=False, includeJourneyDetails=includeJourneys)
            if result["status"] == "published":
                result["laneIDs"] = bindings
            return result
        return None
