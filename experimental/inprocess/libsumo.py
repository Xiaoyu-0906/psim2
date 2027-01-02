"""Opt-in psim2 backend for traci 1.28.0. See docs/INPROCESS.md.

Connection setup adapted from Eclipse SUMO tools/traci/connection.py
Copyright (C) 2008-2026 DLR and others. SPDX-License-Identifier: EPL-2.0
"""
import atexit
from bisect import bisect_left
from concurrent.futures import ThreadPoolExecutor
import copy
import ctypes as ct
import json
import math
import tempfile
import os
from pathlib import Path
import struct
import sys
import threading
from typing import NamedTuple

import traci
from traci import constants, main as _main
from traci.connection import Connection
from traci.exceptions import FatalTraCIError, TraCIException
from traci.step import StepListener, StepManager
from traci.storage import Storage

if traci.__version__ != "1.28.0" or "LIBSUMO_AS_TRACI" not in os.environ:
    raise RuntimeError("psim2 requires traci==1.28.0 and LIBSUMO_AS_TRACI=quiet")

_root = Path(__file__).resolve().parents[2]
_path = sys.path[:]
try:
    sys.path.insert(0, str(_root / "tools"))
    from sumo_launcher import cache_directory as _cache_directory, candidate_network as _candidate, prepare as _prepare
except ImportError as exc:
    raise RuntimeError("Cannot load the psim2 launcher") from exc
finally:
    sys.path[:] = _path

PSIM2_INPROCESS = True


class _Trip(ct.Structure):
    _fields_ = [("kind", ct.c_int), ("id", ct.c_char_p), ("type", ct.c_char_p), ("origin", ct.c_char_p),
                ("destination", ct.c_char_p), ("line", ct.c_char_p), ("depart_ms", ct.c_int64),
                ("dwell_ms", ct.c_int64), ("origin_pos", ct.c_double), ("destination_pos", ct.c_double),
                ("edge_count", ct.c_size_t), ("stop_count", ct.c_size_t),
                ("edges", ct.POINTER(ct.c_char_p)), ("stops", ct.POINTER(ct.c_char_p)),
                ("depart_lane", ct.c_char_p), ("depart_speed", ct.c_char_p)]


_lib = ct.CDLL(str(_root / "psim2/build" / ("libpsim2.dylib" if sys.platform == "darwin" else "libpsim2.so")))
_lib.psim2_submit_trips.argtypes = (ct.c_longlong, ct.c_size_t, ct.POINTER(_Trip), ct.POINTER(ct.c_char_p))
_lib.psim2_submit_trips.restype = ct.c_char_p
_lib.psim2_plan_routes.argtypes = _lib.psim2_submit_trips.argtypes
_lib.psim2_plan_routes.restype = ct.c_char_p
_lib.psim2_mobility_frame.argtypes = (ct.c_int, ct.POINTER(ct.c_char_p))
_lib.psim2_mobility_frame.restype = ct.c_char_p
_lib.psim2_mobility_details.argtypes = (
    ct.c_int64, ct.c_longlong, ct.c_uint64, ct.c_int,
    ct.c_size_t, ct.POINTER(ct.c_int), ct.c_size_t, ct.POINTER(ct.c_int), ct.POINTER(ct.c_char_p))
_lib.psim2_mobility_details.restype = ct.c_char_p
_lib.psim2_mobility_clock.argtypes = (ct.POINTER(ct.c_int64), ct.POINTER(ct.c_longlong), ct.POINTER(ct.c_uint64))
_lib.psim2_mobility_clock.restype = ct.c_char_p
_lib.psim2_transfer_events.argtypes = (ct.c_uint64, ct.c_uint64, ct.POINTER(ct.c_char_p))
_lib.psim2_transfer_events.restype = ct.c_char_p
_lib.psim2_start.argtypes = (ct.c_int, ct.POINTER(ct.c_char_p))
_lib.psim2_exchange.argtypes = (ct.c_void_p, ct.c_size_t, ct.POINTER(ct.c_void_p), ct.POINTER(ct.c_size_t))
_lib.psim2_finish.argtypes = ()
_lib.psim2_publish_network.argtypes = (ct.c_char_p, ct.c_char_p, ct.c_longlong, ct.c_int,
                                       ct.c_int, ct.c_double, ct.POINTER(ct.c_char_p))
_lib.psim2_publish_network.restype = ct.c_char_p
_lib.psim2_publish_network_ex.argtypes = _lib.psim2_publish_network.argtypes[:-1] + (ct.c_int, ct.POINTER(ct.c_char_p))
_lib.psim2_publish_network_ex.restype = ct.c_char_p
_lib.psim2_publish_network_policy.argtypes = _lib.psim2_publish_network_ex.argtypes[:-1] + (ct.c_int, ct.POINTER(ct.c_char_p))
_lib.psim2_publish_network_policy.restype = ct.c_char_p
_lib.psim2_publish_network_flags.argtypes = _lib.psim2_publish_network_policy.argtypes
_lib.psim2_publish_network_flags.restype = ct.c_char_p
_lib.psim2_road_work_state.argtypes = (ct.c_int, ct.POINTER(ct.c_char_p))
_lib.psim2_road_work_state.restype = ct.c_char_p
_lib.psim2_road_work_state_ex.argtypes = (ct.c_int, ct.POINTER(ct.c_char_p))
_lib.psim2_road_work_state_ex.restype = ct.c_char_p
_lib.psim2_vehicle_frame.argtypes = (ct.POINTER(ct.c_void_p), ct.POINTER(ct.c_size_t))
_lib.psim2_vehicle_frame.restype = ct.c_char_p
_lib.psim2_vehicle_frame_ex.argtypes = (ct.POINTER(ct.c_double), *_lib.psim2_vehicle_frame.argtypes)
_lib.psim2_vehicle_frame_ex.restype = ct.c_char_p
_lib.psim2_lane_geometry.argtypes = (ct.c_size_t, ct.POINTER(ct.c_char_p), *_lib.psim2_vehicle_frame.argtypes)
_lib.psim2_lane_geometry.restype = ct.c_char_p
_lib.psim2_network_revision.argtypes = (ct.POINTER(ct.c_longlong),)
_lib.psim2_network_revision.restype = ct.c_char_p
_lib.psim2_reserve_network.argtypes = (ct.POINTER(ct.c_uint64),)
_lib.psim2_build_network.argtypes = (ct.c_uint64, ct.c_char_p)
_lib.psim2_drop_network.argtypes = (ct.c_uint64,)
_lib.psim2_discard_network_preparation.argtypes = ()
_lib.psim2_discard_network_preparation.restype = ct.c_char_p
for _function in (_lib.psim2_reserve_network, _lib.psim2_build_network, _lib.psim2_drop_network):
    _function.restype = ct.c_char_p
_lib.psim2_lane_limits.argtypes = (ct.c_longlong, ct.c_int, ct.c_size_t, ct.POINTER(ct.c_char_p),
                                  ct.POINTER(ct.c_double), ct.POINTER(ct.c_char_p))
_lib.psim2_lane_limits.restype = ct.c_char_p
_lib.psim2_lane_permissions.argtypes = (ct.c_longlong, ct.c_int, ct.c_size_t, ct.POINTER(ct.c_char_p),
                                       ct.POINTER(ct.c_char_p), ct.POINTER(ct.c_char_p))
_lib.psim2_lane_permissions.restype = ct.c_char_p
_lib.psim2_lane_rules.argtypes = (*_lib.psim2_lane_limits.argtypes[:-1], ct.POINTER(ct.c_char_p),
                                 ct.POINTER(ct.c_char_p))
_lib.psim2_lane_rules.restype = ct.c_char_p
_lib.psim2_lane_offsets.argtypes = (*_lib.psim2_lane_limits.argtypes[:-1], ct.c_double, ct.POINTER(ct.c_char_p))
_lib.psim2_lane_offsets.restype = ct.c_char_p
_lib.psim2_lane_shapes.argtypes = (*_lib.psim2_lane_limits.argtypes[:4], ct.POINTER(ct.c_size_t), ct.c_size_t,
                                  ct.POINTER(ct.c_double), ct.c_double, ct.POINTER(ct.c_char_p))
_lib.psim2_lane_shapes.restype = ct.c_char_p
_lib.psim2_restore_lane_overrides.argtypes = (ct.c_longlong, ct.c_int, ct.c_size_t, ct.POINTER(ct.c_char_p),
                                              ct.POINTER(ct.c_char_p))
_lib.psim2_restore_lane_overrides.restype = ct.c_char_p
for _function in (_lib.psim2_start, _lib.psim2_exchange, _lib.psim2_finish):
    _function.restype = ct.c_char_p


def _check(error):
    if error is not None:
        raise FatalTraCIError(error.decode("utf-8", "replace"))


class _MemoryTransport:
    def __init__(self):
        self.pid = os.getpid()
        self.network_options = {}
        self.owner = threading.current_thread()
        self.reply = None

    def check_owner(self):
        if self.pid != os.getpid() or self.owner is not threading.current_thread():
            raise FatalTraCIError("psim2 requires its creating process and thread")

    def send(self, message):
        # Connection already encoded the length. Pass the body as a byte
        # string with explicit size, then copy the borrowed bytes immediately.
        data, size = ct.c_void_p(), ct.c_size_t()
        _check(_lib.psim2_exchange(message[4:], len(message) - 4, ct.byref(data), ct.byref(size)))
        self.reply = Storage(ct.string_at(data, size.value))

    def close(self):
        self.reply = None


class _Client(Connection):
    def __init__(self):
        StepManager.__init__(self)
        self._socket = self._process = self._label = None
        self._string = b""
        self._queue = []
        self._lock = threading.Lock()
        self._subscriptionMapping = {}
        for domain in _main.DOMAINS:
            domain._register(self, self._subscriptionMapping)

    def _recvExact(self):
        return self._socket.reply

    def _sendCmd(self, *args, **kwargs):
        if self._socket is None:
            raise FatalTraCIError("No active psim2 session")
        self._socket.check_owner()
        try:
            return super()._sendCmd(*args, **kwargs)
        finally:
            self._queue.clear()
            self._string = b""

    def close(self, wait=True):
        close(wait)


_client = _Client()
_lifecycle = threading.Lock()
for _domain in _main.DOMAINS:
    globals()[_domain._name] = getattr(_client, _domain._name)
getVersion = _client.getVersion
addStepListener = _client.addStepListener
removeStepListener = _client.removeStepListener


def isLibsumo():
    return False


def isLibtraci():
    return False


def hasGUI():
    return False


def isLoaded():
    return _client._socket is not None


def start(cmd, port=None, numRetries=0, label="default", **kwargs):
    if port is not None or label != "default" or kwargs or len(cmd) < 2:
        raise TraCIException("Use start([binary, ...]) with one unlabelled headless session")
    if isLoaded() or not _lifecycle.acquire(blocking=False):
        raise FatalTraCIError("A psim2 session is already active")
    try:
        command = list(map(str, cmd[1:]))
        if any("\0" in arg for arg in command):
            raise ValueError("Null byte in psim2 option")
        transport = _MemoryTransport()
        args = _prepare(command, embedded=True, network_options=transport.network_options)
        if not args:
            raise ValueError("Missing simulation options")
        argv = (ct.c_char_p * len(args))(*map(os.fsencode, args))
        _check(_lib.psim2_start(len(args), argv))
        _client._socket = transport
    finally:
        _lifecycle.release()
    return getVersion()


class VehicleSample(NamedTuple):
    id: str
    laneID: str
    typeID: str
    x: float
    y: float
    angle: float
    speed: float
    lanePosition: float
    slot: int
    segment: int


class VehicleFrame(NamedTuple):
    timeMs: int
    revision: int
    epoch: int
    vehicles: tuple[VehicleSample, ...]


_FRAME = struct.Struct("!QQQI")
_SAMPLE = struct.Struct("!IQ5dIII")


def _decode_frame(raw):
    time_ms, revision, epoch, count = _FRAME.unpack_from(raw)
    pos = _FRAME.size
    rows = []
    for _ in range(count):
        slot, segment, x, y, angle, speed, distance, ni, nl, nt = _SAMPLE.unpack_from(raw, pos)
        pos += _SAMPLE.size
        lane = pos + ni
        kind = lane + nl
        end = kind + nt
        if end > len(raw):
            raise FatalTraCIError("Incomplete psim2 vehicle labels")
        rows.append(VehicleSample(raw[pos:lane].decode(), raw[lane:kind].decode(), raw[kind:end].decode(),
                                  x, y, angle, speed, distance, slot, segment))
        pos = end
    if pos != len(raw):
        raise FatalTraCIError("Unexpected trailing psim2 frame bytes")
    return VehicleFrame(time_ms, revision, epoch, tuple(rows))


def getVehicleFrameBytes(*, bounds=None):
    """Return an immutable copy of the native psim2.h frame without building Python rows."""
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    window = None
    if bounds is not None:
        if not isinstance(bounds, (list, tuple)) or len(bounds) != 4 or any(
                type(x) not in (int, float) for x in bounds):
            raise ValueError("Expected bounds (xmin, ymin, xmax, ymax)")
        try:
            window = (ct.c_double * 4)(*bounds)
        except OverflowError as exc:
            raise ValueError("Bounds outside the coordinate range") from exc
        if not all(math.isfinite(x) for x in window) or window[0] > window[2] or window[1] > window[3]:
            raise ValueError("Expected ordered finite bounds")
    data, size = ct.c_void_p(), ct.c_size_t()
    _check(_lib.psim2_vehicle_frame_ex(window, ct.byref(data), ct.byref(size)))
    return ct.string_at(data, size.value)


def getVehicleFrame(*, bounds=None):
    """Snapshot visible vehicles, optionally within inclusive (xmin, ymin, xmax, ymax) metre bounds."""
    raw = getVehicleFrameBytes(bounds=bounds)
    try:
        return _decode_frame(raw)
    except (struct.error, UnicodeError) as err:
        raise FatalTraCIError("Invalid psim2 vehicle frame") from err


def getNetworkRevision():
    """Revision to use for the next publication, including after a rewind."""
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    result = ct.c_longlong()
    _check(_lib.psim2_network_revision(ct.byref(result)))
    return result.value


def _validate_update(expectedRevision, dryRun):
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    if type(expectedRevision) is not int or not 0 <= expectedRevision < (1 << 63):
        raise ValueError("Expected non-negative int64 expectedRevision")
    if type(dryRun) is not bool:
        raise ValueError("dryRun must be a boolean")


def _lane_ids(lanes):
    if any(not isinstance(lane, str) or not lane or "\0" in lane for lane in lanes):
        raise ValueError("Invalid lane ID")
    return (ct.c_char_p * len(lanes))(*(lane.encode("utf-8") for lane in lanes))


class LaneGeometry(NamedTuple):
    laneID: str
    length: float
    width: float
    points: tuple[tuple[float, float], ...]


class GeometryFrame(NamedTuple):
    timeMs: int
    revision: int
    epoch: int
    publishedRevision: int
    lanes: tuple[LaneGeometry, ...]


_GEOMETRY = struct.Struct("!QQQQI")
_ID_SIZE = struct.Struct("!I")
_LANE = struct.Struct("!ddI")
_POINT = struct.Struct("!dd")


def _decode_geometry(raw):
    time_ms, revision, epoch, published, count = _GEOMETRY.unpack_from(raw)
    pos = _GEOMETRY.size
    rows = []
    view = memoryview(raw)
    for _ in range(count):
        size, = _ID_SIZE.unpack_from(raw, pos)
        pos += _ID_SIZE.size
        end = pos + size
        length, width, points = _LANE.unpack_from(raw, end)
        start = end + _LANE.size
        stop = start + _POINT.size * points
        if not size or stop > len(raw):
            raise FatalTraCIError("Incomplete psim2 lane geometry")
        rows.append(LaneGeometry(raw[pos:end].decode(), length, width, tuple(_POINT.iter_unpack(view[start:stop]))))
        pos = stop
    if pos != len(raw):
        raise FatalTraCIError("Unexpected trailing psim2 geometry bytes")
    return GeometryFrame(time_ms, revision, epoch, published, tuple(rows))


def getLaneGeometryBytes(lanes=None):
    """Copy selected live lane shapes as one network-order buffer. None selects active local edits."""
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    ids = None
    if lanes is not None:
        if not isinstance(lanes, (tuple, list)) or not lanes:
            raise ValueError("Expected a nonempty list or tuple of unique lane IDs")
        ids = _lane_ids(lanes)
        if len(set(lanes)) != len(lanes):
            raise ValueError("Duplicate lane ID")
    data, size = ct.c_void_p(), ct.c_size_t()
    _check(_lib.psim2_lane_geometry(0 if ids is None else len(ids), ids, ct.byref(data), ct.byref(size)))
    return ct.string_at(data, size.value)


def getLaneGeometry(lanes=None):
    """Read committed XY geometry. Match epoch and revision with the vehicle frame before drawing."""
    raw = getLaneGeometryBytes(lanes)
    try:
        return _decode_geometry(raw)
    except (struct.error, UnicodeError) as err:
        raise FatalTraCIError("Invalid psim2 lane geometry") from err


def _lane_speeds(limits):
    if not isinstance(limits, dict) or not limits:
        raise ValueError("limits must be a nonempty lane speed dictionary")
    lanes, values = zip(*limits.items())
    try:
        if any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in values):
            raise ValueError("Expected a finite, non-negative speed in m/s")
    except OverflowError as exc:
        raise ValueError("Speed outside the numeric range") from exc
    return lanes, (ct.c_double * len(lanes))(*values)


def setLaneSpeeds(limits, *, expectedRevision, dryRun=False):
    """Validate and apply a nonempty {lane ID: m/s} batch in one native call."""
    _validate_update(expectedRevision, dryRun)
    lanes, values = _lane_speeds(limits)
    result = ct.c_char_p()
    _check(_lib.psim2_lane_limits(expectedRevision, dryRun, len(lanes), _lane_ids(lanes), values, ct.byref(result)))
    return json.loads(result.value)


def _lane_permissions(allowed, lanes=None):
    if not isinstance(allowed, dict) or not allowed:
        raise ValueError("allowed must be a nonempty lane permission dictionary")
    if lanes is None:
        lanes = tuple(allowed)
    elif len(lanes) != len(allowed) or any(lane not in allowed for lane in lanes):
        raise ValueError("limits and allowed must name the same lanes")
    masks = []
    # Many lanes share the same classes. Cache only within this call.
    # A caller can mutate a list and reuse it for a later transaction.
    encoded = {}
    for lane in lanes:
        classes = allowed[lane]
        if not isinstance(classes, (list, tuple)) or not all(isinstance(item, str) for item in classes):
            raise ValueError("Expected a list of vehicle class names")
        names = tuple(classes)
        if names not in encoded:
            if any(not item or "," in item or "\0" in item or any(c.isspace() for c in item) for item in names):
                raise ValueError("Expected a list of vehicle class names")
            encoded[names] = (",".join(names) or "none").encode("utf-8")
        masks.append(encoded[names])
    return _lane_ids(lanes), (ct.c_char_p * len(lanes))(*masks)


def setLanePermissions(allowed, *, expectedRevision, dryRun=False):
    """Replace lane allow-lists together. An empty list closes a lane, ["all"] opens it."""
    _validate_update(expectedRevision, dryRun)
    ids, masks = _lane_permissions(allowed)
    result = ct.c_char_p()
    _check(_lib.psim2_lane_permissions(expectedRevision, dryRun, len(ids), ids, masks, ct.byref(result)))
    return json.loads(result.value)


def setLaneRules(limits, allowed, *, expectedRevision, dryRun=False):
    """Atomically change speeds and allow-lists for the same nonempty set of lanes."""
    _validate_update(expectedRevision, dryRun)
    lanes, values = _lane_speeds(limits)
    ids, masks = _lane_permissions(allowed, lanes)
    result = ct.c_char_p()
    _check(_lib.psim2_lane_rules(expectedRevision, dryRun, len(ids), ids, values, masks, ct.byref(result)))
    return json.loads(result.value)


def _displacement(value):
    try:
        valid = not isinstance(value, bool) and math.isfinite(value) and 0 < value <= 100
    except (TypeError, OverflowError) as exc:
        raise ValueError("maxDisplacement must be a finite number") from exc
    if not valid:
        raise ValueError("maxDisplacement must be in (0, 100] metres")
    return float(value)


def _coordinates(pairs):
    if any(not isinstance(p, (tuple, list)) or len(p) != 2 for p in pairs):
        raise ValueError("Expected XY pairs in metres")
    try:
        values = [x for p in pairs for x in p]
        if any(isinstance(x, bool) or not math.isfinite(x) for x in values):
            raise ValueError("Expected finite lane coordinates")
        return (ct.c_double * len(values))(*values)
    except (TypeError, OverflowError) as exc:
        raise ValueError("Lane coordinate outside the numeric range") from exc


def setLaneOffsets(offsets, *, expectedRevision, dryRun=False, maxDisplacement=10.):
    """Move discrete lane shapes by absolute XY offsets from their original points.

    Construction permits geometric overlap. Zero offsets restore the original
    shape. No longitudinal following or polygon checks run for translations.
    """
    _validate_update(expectedRevision, dryRun)
    limit = _displacement(maxDisplacement)
    if not isinstance(offsets, dict) or not offsets:
        raise ValueError("offsets must be a nonempty dictionary of lane ID to (x, y) metres")
    lanes, pairs = zip(*offsets.items())
    ids = _lane_ids(lanes)
    xy = _coordinates(pairs)
    result = ct.c_char_p()
    _check(_lib.psim2_lane_offsets(expectedRevision, dryRun, len(ids), ids, xy, limit, ct.byref(result)))
    return json.loads(result.value)


def setLaneShapes(shapes, *, expectedRevision, dryRun=False, maxDisplacement=10.):
    """Set absolute XY polylines on flat road lanes, or use None to restore.

    The endpoints, declared lane length and turn connections stay fixed.
    This construction operation permits geometric overlap.
    """
    _validate_update(expectedRevision, dryRun)
    limit = _displacement(maxDisplacement)
    if not isinstance(shapes, dict) or not shapes:
        raise ValueError("shapes must map lane IDs to polylines or None")
    ids = _lane_ids(shapes)
    points, counts = [], []
    for curve in shapes.values():
        if curve is None:
            counts.append(0)
            continue
        if not isinstance(curve, (tuple, list)) or len(curve) < 2:
            raise ValueError("A lane shape needs at least two points")
        points.extend(curve)
        counts.append(len(curve))
    sizes = (ct.c_size_t * len(ids))(*counts)
    result = ct.c_char_p()
    _check(_lib.psim2_lane_shapes(expectedRevision, dryRun, len(ids), ids, sizes, len(points),
                                  _coordinates(points), limit, ct.byref(result)))
    return json.loads(result.value)


def restoreLaneOverrides(lanes, *, expectedRevision, dryRun=False):
    """Restore each selected lane's speed and permissions from before its first tracked edits."""
    _validate_update(expectedRevision, dryRun)
    if not isinstance(lanes, (list, tuple)) or not lanes:
        raise ValueError("lanes must be a nonempty list or tuple of lane IDs")
    ids = _lane_ids(lanes)
    result = ct.c_char_p()
    _check(_lib.psim2_restore_lane_overrides(expectedRevision, dryRun, len(ids), ids, ct.byref(result)))
    return json.loads(result.value)


def _inline_xml(source):
    return isinstance(source, str) and source.lstrip().startswith("<")


def _convert_network(source, options, cache=None):
    # Also runs on a worker. No connection, native calls or live state.
    if not _inline_xml(source):
        return _candidate(source, cache=cache, **options)
    with tempfile.TemporaryDirectory() as tmp:
        xml = Path(tmp) / "candidate.net.xml"
        xml.write_text(source, encoding="utf-8")
        return _candidate(xml, cache=cache, **options)


def _preload(source, options, cache, ticket):
    try:
        compiled = _convert_network(source, options, cache)
        _check(_lib.psim2_build_network(ticket, os.fsencode(compiled)))
        return compiled
    except BaseException:
        _check(_lib.psim2_drop_network(ticket))
        raise


def precompileNetwork(networkXML, *, executor, native=False):
    """Convert XML off-thread and optionally prepare one native graph for the next edit.

    A later native request supersedes this preload. The future always returns
    the converted path on success. Publish the original source on the owner.
    """
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    if not isinstance(executor, ThreadPoolExecutor):
        raise TypeError("Use a ThreadPoolExecutor without forking the active simulation")
    if type(native) is not bool:
        raise ValueError("native must be a boolean")
    source = networkXML if _inline_xml(networkXML) else Path(networkXML).absolute()
    options = copy.deepcopy(_client._socket.network_options)
    cache = _cache_directory().resolve()
    if not native:
        return executor.submit(_convert_network, source, options, cache)
    token = ct.c_uint64()
    _check(_lib.psim2_reserve_network(ct.byref(token)))
    try:
        job = executor.submit(_preload, source, options, cache, token.value)
    except BaseException:
        _check(_lib.psim2_drop_network(token.value))
        raise

    def cancelled(result):
        if result.cancelled():
            _check(_lib.psim2_drop_network(token.value))
    job.add_done_callback(cancelled)
    return job


def discardNetworkPreparation():
    """Abandon the native preload and preview. Running XML conversion may still finish."""
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    _check(_lib.psim2_discard_network_preparation())


def _trip_row(row):
    if not isinstance(row, dict):
        raise ValueError("a trip must be a dictionary")
    extra = set(row) - {"kind", "id", "type", "from", "to", "line", "departMs", "dwellMs",
                        "departPos", "arrivalPos", "edges", "stops", "departLane", "departSpeed"}
    if extra:
        raise ValueError(f"unknown trip fields {extra}")
    modes = {"drive": 1, "walk": 2, "ride": 3, "bus": 4, "train": 5}
    kind = row.get("kind", "drive")
    if not isinstance(kind, str) or kind not in modes:
        raise ValueError("expected drive, walk, ride, bus or train")

    def name(value):
        if value is None:
            return None
        if not isinstance(value, str) or "\0" in value:
            raise ValueError("expected a text identifier")
        return value.encode("utf-8")

    def names(k):
        items = row.get(k, ())
        if not isinstance(items, (tuple, list)) or len(items) > 65536:
            raise ValueError(f"invalid {k}")
        return (ct.c_char_p * len(items))(*(name(value) for value in items))

    def milliseconds(k, default):
        value = row.get(k, default)
        if type(value) is not int or not -1 <= value < 2**63:
            raise ValueError(f"invalid {k}")
        return value

    def offset(k):
        value = row.get(k, -1.)
        if type(value) not in (float, int) or not math.isfinite(value):
            raise ValueError(f"invalid {k}")
        return value

    def departure(key):
        value = row.get(key)
        if type(value) is int or (key == "departSpeed" and type(value) is float and math.isfinite(value)):
            return str(value).encode("ascii")
        return name(value)

    profile = "DEFAULT_PEDTYPE" if kind in ("walk", "ride") else "DEFAULT_VEHTYPE"
    edges, stops = names("edges"), names("stops")
    return _Trip(modes[kind], name(row.get("id")), name(row.get("type", profile)), name(row.get("from")),
                 name(row.get("to")), name(row.get("line")), milliseconds("departMs", -1),
                 milliseconds("dwellMs", 10000), offset("departPos"), offset("arrivalPos"),
                 len(edges), len(stops), edges, stops, departure("departLane"), departure("departSpeed"))


def submitTrips(rows, *, expectedRevision):
    """Submit up to 65536 drive, walk, ride, bus or train requests. Check each returned row."""
    _validate_update(expectedRevision, False)
    if not isinstance(rows, (tuple, list)) or not 1 <= len(rows) <= 65536:
        raise ValueError("expected 1 to 65536 trips")
    batch = (_Trip * len(rows))(*(_trip_row(row) for row in rows))
    result = ct.c_char_p()
    _check(_lib.psim2_submit_trips(expectedRevision, len(batch), batch, ct.byref(result)))
    return json.loads(result.value)


def planRoutes(rows, *, expectedRevision):
    """Cost drive or bus itineraries now, without spawning actors or reserving capacity."""
    _validate_update(expectedRevision, False)
    if not isinstance(rows, (tuple, list)) or not 1 <= len(rows) <= 4096:
        raise ValueError("expected 1 to 4096 route queries")
    if any(not isinstance(r, dict) or set(r) - {"id", "kind", "type", "from", "to",
                                               "departPos", "arrivalPos", "stops"} for r in rows):
        raise ValueError("route queries accept endpoints, vehicle type and bus stops")
    batch = (_Trip * len(rows))(*(_trip_row(row) for row in rows))
    result = ct.c_char_p()
    _check(_lib.psim2_plan_routes(expectedRevision, len(batch), batch, ct.byref(result)))
    return json.loads(result.value)


class MobilityClock(NamedTuple):
    timeMs: int
    revision: int
    epoch: int


def getMobilityClock():
    """Read the three frame identifiers without enumerating agents or roads."""
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    stamp, revision, epoch = ct.c_int64(), ct.c_longlong(), ct.c_uint64()
    _check(_lib.psim2_mobility_clock(ct.byref(stamp), ct.byref(revision), ct.byref(epoch)))
    return MobilityClock(stamp.value, revision.value, epoch.value)


def getTransferEvents(*, after=0, epoch=0):
    """Read recent transfers, including same-step reentries. Continue with latest and epoch."""
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    if any(type(x) is not int or not 0 <= x < 2**64 for x in (after, epoch)):
        raise ValueError("expected unsigned event cursor and epoch")
    result = ct.c_char_p()
    _check(_lib.psim2_transfer_events(after, epoch, ct.byref(result)))
    return json.loads(result.value)


def getMobilityFrame(*, includeRoutes=False, includePending=False, includeFinished=False,
                     includeContext=False, includeInfrastructure=False):
    """Read vehicle and person activities at a single time, revision and epoch."""
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    choices = (includeRoutes, includePending, includeFinished, includeContext, includeInfrastructure)
    if any(type(value) is not bool for value in choices):
        raise ValueError("frame flags must be booleans")
    flags = sum(int(enabled) << i for i, enabled in enumerate(choices))
    result = ct.c_char_p()
    _check(_lib.psim2_mobility_frame(flags, ct.byref(result)))
    return json.loads(result.value)


def getMobilityDetails(snapshot, *, vehicleSlots=(), personSlots=(), includeRoutes=False,
                       includeContext=True, includeInfrastructure=False):
    """Read current details at the given time, road revision and session epoch.

    VehicleFrame also checks selected visible vehicles for movement breaks.
    Read before issuing commands. A clock alone cannot detect same-step writes.
    """
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    if not isinstance(snapshot, (MobilityClock, VehicleFrame)):
        raise ValueError("expected a vehicle frame or mobility clock")
    for value, bits in ((snapshot.timeMs, 63), (snapshot.revision, 63), (snapshot.epoch, 64)):
        if type(value) is not int or not 0 <= value < 1 << bits:
            raise ValueError("invalid frame identifier")
    if any(type(k) is not bool for k in (includeRoutes, includeContext, includeInfrastructure)):
        raise ValueError("selection flags must be booleans")
    if (not isinstance(vehicleSlots, (tuple, list)) or not isinstance(personSlots, (tuple, list))
            or len(vehicleSlots) + len(personSlots) > 65536):
        raise ValueError("expected at most 65536 activity slots")

    def slots(seq):
        if any(type(i) is not int or not 0 <= i < 2**31 for i in seq) or len(set(seq)) != len(seq):
            raise ValueError("expected distinct nonnegative slot numbers in each list")
        return (ct.c_int * len(seq))(*seq)

    flags = int(includeRoutes) | (8 if includeContext else 0) | (16 if includeInfrastructure else 0)
    result = ct.c_char_p()
    _check(_lib.psim2_mobility_details(snapshot.timeMs, snapshot.revision, snapshot.epoch, flags,
                                       len(vehicleSlots), slots(vehicleSlots), len(personSlots), slots(personSlots),
                                       ct.byref(result)))
    current = json.loads(result.value)
    if isinstance(snapshot, VehicleFrame) and vehicleSlots:
        # The native frame is sorted by ID, even for a clipped view.
        # A same-step removal or moveTo need not change any clock field.
        # Avoid re-reading the city or building an index for a few picks.
        samples = snapshot.vehicles
        for car in current["vehicles"]:
            at = bisect_left(samples, (car["id"],))
            if at == len(samples) or samples[at].id != car["id"]:
                continue  # a request may explicitly include off-camera or pending actors
            old = samples[at]
            pose = car["pose"]
            if (pose is None or old.slot != car["slot"] or old.segment != car["segment"] or
                    old.typeID != car["type"] or old.lanePosition != pose["position"] or
                    old.x != pose["x"] or old.y != pose["y"] or old.speed != pose["speed"]):
                raise FatalTraCIError("stale vehicle sample in activity selection")
    return current


def getRoadWorkState(*, includeRoads=False, includeAccess=False):
    """Read holds and reentry totals, with optional road keys and non-persistent scan counters."""
    if not isLoaded():
        raise FatalTraCIError("No active psim2 session")
    _client._socket.check_owner()
    if type(includeRoads) is not bool:
        raise ValueError("includeRoads must be a boolean")
    if type(includeAccess) is not bool:
        raise ValueError("includeAccess must be a boolean")
    result = ct.c_char_p()
    _check(_lib.psim2_road_work_state_ex(int(includeRoads) | (int(includeAccess) << 1), ct.byref(result)))
    return json.loads(result.value)


def publishNetwork(networkXML, *, expectedRevision, dryRun=False, migrateOccupied=False,
                   maxDisplacement=10., laneReplacements=None, includePhysicalDetails=True,
                   construction=False, live=False, roam=False, includeJourneyDetails=True):
    """Use live for safe relocation. Optional roam permits a legal circuit while blocked.

    The separate construction policy permits overlaps. Set includePhysicalDetails=False for totals only.
    """
    _validate_update(expectedRevision, dryRun)
    if type(construction) is not bool:
        raise ValueError("construction must be a boolean")
    if type(live) is not bool or type(roam) is not bool:
        raise ValueError("live and roam must be booleans")
    if live and construction:
        raise ValueError("choose either live relocation or overlap-permitting construction")
    if roam and not live:
        raise ValueError("roam requires live=True")
    policy = 3 if roam else 2 if live else int(construction)
    if type(includeJourneyDetails) is not bool or (not live and not includeJourneyDetails):
        raise ValueError("journey summaries require live=True and a boolean includeJourneyDetails")
    if type(includePhysicalDetails) is not bool:
        raise ValueError("includePhysicalDetails must be a boolean")
    if type(migrateOccupied) is not bool:
        raise ValueError("dryRun and migrateOccupied must be booleans")
    maxDisplacement = _displacement(maxDisplacement)

    def submit(path, lanes):
        result = ct.c_char_p()
        details = int(includePhysicalDetails) | (2 if includeJourneyDetails else 0)
        _check(_lib.psim2_publish_network_flags(path, lanes, expectedRevision, dryRun, migrateOccupied,
                                                maxDisplacement, details, policy, ct.byref(result)))
        return json.loads(result.value)

    # Single owner: there is no step between the query and submission. Let
    # the native revision guard issue its normal receipt before opening stale
    # files. The same guard still runs after a successful conversion.
    if expectedRevision != getNetworkRevision():
        return submit(b"", b"")
    path = os.fsencode(_convert_network(networkXML, _client._socket.network_options))
    if b"\0" in path:
        raise ValueError("Null byte in network path")
    if isinstance(laneReplacements, dict):
        if not laneReplacements:
            return submit(path, b"")
        with tempfile.TemporaryDirectory() as tmp:
            mapping = Path(tmp) / "lanes"
            with mapping.open("w", encoding="utf-8") as out:
                for source, target in laneReplacements.items():
                    if any(not isinstance(x, str) or x.split() != [x] or "\0" in x or x.startswith("#")
                           for x in (source, target)):
                        raise ValueError("Invalid lane ID")
                    out.write(f"{source} {target}\n")
            return submit(path, os.fsencode(mapping))
    lanes = os.fsencode(laneReplacements) if laneReplacements is not None else b""
    if b"\0" in lanes:
        raise ValueError("Null byte in network path")
    return submit(path, lanes)


def simulationStep(step=0.):
    _client.simulationStep(step)


def close(wait=True):
    if not isLoaded():
        return
    _client._socket.check_owner()
    if not _lifecycle.acquire(blocking=False):
        raise FatalTraCIError("Recursive psim2 close")
    try:
        try:
            for key in list(_client._stepListeners):
                _client.removeStepListener(key)
        finally:
            _client._socket.close()
            _client._socket = None
            StepManager.__init__(_client)
            for result in _client._subscriptionMapping.values():
                result.reset()
            _check(_lib.psim2_finish())
    finally:
        _lifecycle.release()


@atexit.register
def _shutdown():
    transport = _client._socket
    if transport and transport.pid == os.getpid() and transport.owner is threading.current_thread():
        close()


__all__ = [d._name for d in _main.DOMAINS] + [
    "PSIM2_INPROCESS", "constants", "TraCIException", "FatalTraCIError",
    "StepListener", "start", "simulationStep", "getVersion", "close",
    "isLibsumo", "isLibtraci", "isLoaded", "hasGUI", "addStepListener", "removeStepListener",
]
