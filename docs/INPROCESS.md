# Experimental in-process TraCI

This optional target runs the psim2 engine in a single Python process. It uses
the same parser, command dispatcher, simulation and XML writers as the socket
server. The Python adapter uses the installed TraCI 1.28.0 command encoder,
domain registration and response parser. These are version-specific internal
interfaces. The ordinary executable has no dependency on Python headers.

The owner thread can [publish a network](NET_UPDATES.md#in-process-publication),
change speed and permission rules, [translate lanes](NET_UPDATES.md#translating-lanes-in-place)
and [reshape a lane](NET_UPDATES.md#reshaping-a-lane-between-fixed-endpoints) between steps. The
adapter exposes these extensions through `import libsumo`. Standard TraCI
lane and edge setters work through either transport. The revision check
also applies after a checkpoint rewind.

Use [restoreLaneOverrides](NET_UPDATES.md#release-temporary-lane-edits)
to release both attributes on selected lanes. A preview leaves the graph
and the recorded original values unchanged.

[precompileNetwork](NET_UPDATES.md#preparing-xml-while-the-simulation-runs)
can move XML conversion off the owner thread. Add `native=True` to build
the static graph there too. Each worker uses an isolated copy of the
conversion settings and edge order. The owner checks live traffic, handles
subscriptions and makes the publication decision.
With native preloading enabled, the episode can hold one old graph during
background cleanup. Close the session on the owner thread to join cleanup.

The controller checks the current revision before reading a candidate file.
An already stale request returns a rejection even if its temporary XML is
gone. A current request still validates its source, and the engine checks
the revision again at publication. A consecutive preview and publication
may [reuse the validated plan](NET_UPDATES.md#consecutive-requests)
when the input bytes, settings and simulated state still agree.
[Variable subscriptions](NET_UPDATES.md#keeping-observations-across-a-publication)
continue to sample surviving objects on the next step. For aggregate
vehicle and gap checks pass `includePhysicalDetails=False` to
`publishNetwork`. This avoids constructing and decoding the per-vehicle
rows and leaves all validation in place.

Build and run the [Python example](../README.md#control-the-simulation-from-python)
from the checkout. Test the shared library with `python tests/test_inprocess.py`.

Use `traci==1.28.0` and `sumolib==1.28.0`. For an existing **sumo-rl 1.4.5**
script, use the same two environment variables and the usual `SUMO_HOME`. For
example, if the script is named train.py, run the following from this checkout:

```sh
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 train.py
```

Keep these environment variables local to the command. The opt-in path selects
a module named `libsumo` through TraCI's backend import hook. This module runs
psim2. `traci.isLibsumo()` returns false. Check `traci.PSIM2_INPROCESS` before a
benchmark to catch a different package earlier on the Python search path.
Keep the ordinary Python client for tests of the TCP path. Do not set
`LIBTRACI_AS_TRACI` at the same time.

## City demand and activities

The [city example](../examples/live_city.py) submits live road trips,
walks, scheduled buses and riders after startup. The optional [host
adapter](../experimental/inprocess/city.py) also compiles road plans in
the background and resolves building entrances when admitting requests.
The [rail example](../examples/live_rail.py) uses the same demand API
on fixed track. See [CITY_TRAFFIC](CITY_TRAFFIC.md) and the
[operation catalogue](CITY_OPERATIONS.md) for the fields and lifecycle.

- `planRoutes(rows, expectedRevision=...)` sends 1 to 4096 road or bus
  queries. Activate `live=True` first. A route uses the specified type's
  mean driver, current weights and an ID-derived cost seed if needed.
  A bus query uses ordered stops, optionally with start and end depots.
  Results give edges and a weighted cost in seconds, or an explicit
  failure. No driver is created, boarding position taken or reservation
  made. Keep a proposed route paired with its clock, revision and epoch.
- `submitTrips(rows, expectedRevision=...)` checks the graph generation
  and returns ordered per-request results for up to 65536 rows. Use
  `drive`, `walk`, `bus`, `ride` or `train` with predeclared types and
  stops. Vehicles accept `departLane` and `departSpeed`. The defaults
  are `best` and `avg`. A stale batch has no effect.
  The host decides which rejected requests to correct and resubmit.
  A `ride` may include start and end roads and positions for walking
  to and from the service. Check `finalDestination` separately from the
  destination of the person's current stage.
- `getMobilityClock()` returns the simulation time in milliseconds, road
  revision and session epoch without visiting any agents.
- `getMobilityFrame(includeRoutes=False, includePending=False, includeFinished=False, includeContext=False, includeInfrastructure=False)`
  returns vehicle and person activities, carrier names, stops, and poses
  where available. Context gives previous speed, acceleration, the closest
  primary-lane neighbours, raw and jam waiting times, turn/brake cues and
  the driver's next connection and approach, when defined. Infrastructure
  includes signal groups, platforms, rail signals and occupied rail routes.
  The resulting JSON can be large. These views are sampled observations.
- `getMobilityDetails(frame, vehicleSlots=[...], personSlots=[...])`
  reads only selected activity rows in the requested order. Pass a
  `VehicleFrame` or `MobilityClock`. The engine checks epoch, revision
  and time before dereferencing any slots. Stale requests fail without
  changing traffic. Each list must be unique, with at most 65536 total
  entries. Context is on by default. Routes and infrastructure are off
  by default. The two namespaces may both contain slot zero. Explicit
  selections can include pending or finished actors. Python also checks
  selected vehicles present in the supplied frame against their current
  identity, segment, position, speed and type. A same-step removal or
  displacement can invalidate these observations. A clock alone cannot
  detect same-step commands. Finish the read sequence before changing
  actors, routes, stops or signals. The API does not store past details.
- `getRoadWorkState(includeRoads=False, includeAccess=False)` reports vehicle
  holds, cumulative work-site reentries and optional stable road keys.
  `includeAccess=True` adds [scan counters](NET_UPDATES.md#checking-live-permissions).
  The original C function still takes a boolean. The new
  `psim2_road_work_state_ex` accepts flags 1 for keys and 2 for counters.
  Read pedestrian holds in the person activity rows.
- `getTransferEvents()` reads recent events, including transfers completed
  within one step. Continue with `after=prior["latest"], epoch=prior["epoch"]`.
  A positive `missed` means earlier events rolled out of the 4096-entry
  buffer. Refresh the display and persist events separately if required.
  Restart the cursor on load. Road-work events use `reason="road-work"`,
  ordinary gridlocks have traffic causes, and scheduled jumps set `jump`.

```python
visible = api.getVehicleFrame(bounds=(0., -20., 400., 100.))
detail = api.getMobilityDetails(visible, vehicleSlots=[v.slot for v in visible.vehicles],
                                includeRoutes=True)
signals = api.getMobilityDetails(visible, includeInfrastructure=True)
```

The first request still accounts for off-camera neighbours on those
lanes. The second reads infrastructure without formatting vehicle or
person rows. Reading a slot never gives permission to reuse it after
loading a different checkpoint. The C equivalents are `psim2_plan_routes`, `psim2_submit_trips`,
`psim2_mobility_clock`, `psim2_mobility_frame`, `psim2_mobility_details`, `psim2_road_work_state`
and `psim2_transfer_events`. All share the owner and borrowed-buffer rules
in [psim2.h](../experimental/inprocess/psim2.h). For a default trip use
a zero-initialized record, set ID, type, kind and endpoints, set
`depart_ms`, `origin_pos` and `destination_pos` to `-1` and provide
positive `dwell_ms` for a scheduled service. Times are milliseconds,
distance is in metres and speed is in metres per second.

## City query queue

`CityTraffic` has separate queues for dispatch and route queries. The
constructor's `capacity` bounds each queue independently. Queries stay on
the owner thread. A call to `flush_routes` runs at most one synchronous
native batch. The engine can parallelize independent searches within it.
The budget bounds the number of admitted requests and requested legs.
Search duration still depends on the size and connectivity of the graph.

```python
# host is a CityTraffic instance. The two entrances have already been set.
job = dict(id="commute", type="car", fromAccess="home.drive", toAccess="work.drive")
first = host.queue_routes([job])
second = host.queue_routes([dict(job, type="freight")], replace=True)
assert not host.cancel_route("commute", first["commute"])
reply = host.flush_routes(limit=64, leg_budget=128)
if host.routes_current(reply):
    for row in reply["rows"]:
        if row["ticket"] == second[row["id"]] and row["status"] == "routed":
            print(row["edges"], row["costSeconds"])
```

Queue admission validates the entire batch, snapshots the records and
leaves entrance aliases unresolved. Replacing a pending ID preserves its
place and issues a fresh ticket. Cancellation affects only a matching
pending ticket. Register aliases through `entrance` and `remove_entrance`.
The queue uses the bindings and graph at flush time. `routes_current`
checks the original host's time, epoch, revision and entrance generation.
Recreate the host queue on load. Discard unused results when any of those
values change. An empty or blocked flush still returns a stamped receipt.

Keep queue and entrance changes on the engine owner's thread. Tickets
and `accessRevision` are process-local identifiers. Compare them for
equality only, including when two hosts observe the same engine clock.

`limit` is between 1 and 4096. A drive reserves one leg, a stop list of
length N reserves N + 1. A service stays together and keeps its FIFO
position. If the next request exceeds the remaining budget, `nextLegs`
gives its full requirement. `reservedLegs` includes subsequently rejected
requests. `queries` counts accepted distinct cost queries, `legs` counts
requested legs actually evaluated after duplicate removal, and `sharedLegs`
counts additional simple legs answered by a common search tree. A query
does not dispatch an actor or reserve a boarding slot.

## Reading a vehicle frame

For a local visualization or controller, `sim.getVehicleFrame()` returns
one immutable snapshot in a single native call. The caller copies the
bytes before decoding them. A later step, rewind or close leaves an older
frame valid. Take the snapshot on the same thread as `simulationStep`.
The first frame of an epoch initializes continuity counters. Full and
clipped reads both preserve a pending road preview, even on the first
read. If a new vehicle slot needs a counter, the engine also records
its projected movement in the staged graph. See [which view queries
can share a preview](#reading-the-live-map).

```python
import libsumo as sim

sim.start(["sumo", "-c", "examples/signal/scene.sumocfg"])
try:
    previous = sim.getVehicleFrame()
    for _ in range(20):
        sim.simulationStep()
        current = sim.getVehicleFrame()
        old = {v.slot: v for v in previous.vehicles}
        for v in current.vehicles:
            prior = old.get(v.slot)
            connected = (previous.epoch == current.epoch
                         and previous.timeMs < current.timeMs
                         and prior is not None and prior.segment == v.segment)
            print(current.timeMs, v.id, v.x, v.y, v.angle, connected)
        previous = current
finally:
    sim.close()
```

The frame carries `timeMs`, `revision`, `epoch` and a tuple of `vehicles`
ordered by vehicle ID. Time is the current client clock in milliseconds.
In a regular forward step, sampled FCD labels the same movement with the
step's start time. The frame uses the clock after that step.

| Vehicle field | Meaning |
|---|---|
| `id`, `laneID`, `typeID` | Vehicle, visible lane and type IDs. Parked vehicles have an empty lane ID. |
| `x`, `y` | Position in the simulation's Cartesian coordinate system in metres, as in `vehicle.getPosition`. |
| `angle` | Clockwise degrees from north, as in `vehicle.getAngle`. |
| `speed`, `lanePosition` | Speed in metres per second and longitudinal position in metres. |
| `slot`, `segment` | Identity within this epoch and the current uninterrupted part of its motion. |

For a local view, pass `bounds=(xmin, ymin, xmax, ymax)` in simulation
metres. For example, `sim.getVehicleFrame(bounds=(0, 0, 150, 100))`
selects vehicles whose reported point is inside that closed rectangle.
Extend the bounds if a long vehicle with its front outside the view should
still be drawn. The operation scans current positions and filters before
sorting and serializing. It does not change subscriptions or mark a
boundary crossing as a transfer. Omit `bounds` for the full scene.

Vehicles off the road in a transfer are omitted. Teleports and explicit
jumps break the previous segment even if a vehicle reappears before the
next read. Entering or leaving parking and a structural edit that moves
the vehicle or changes its occupied lane geometry also break it. An
ordinary driving turn, speed edit or an unrelated new road can preserve
continuity. A new episode or a successful state load starts a new epoch,
even at the same clock and graph revision.

Use the three values `epoch`, `slot` and `segment` together in one process.
They identify possible continuity, without supplying an intermediate path
around corners. The segment counter is observation state. It is not a trip
statistic or a count of all earlier teleports. An application can drop old
frames to limit memory use. No extra TraCI socket command is required.

### Reading the binary frame

For a renderer with its own decoder, `sim.getVehicleFrameBytes(bounds=...)`
returns an immutable Python `bytes` copy. It accepts the same optional
rectangle and skips Python vehicle objects. In an active session, the
header and fixed row prefix can be read with `struct`.

```python
import struct
raw = sim.getVehicleFrameBytes(bounds=(0, 0, 150, 100))
header = struct.Struct("!QQQI")
row = struct.Struct("!IQ5dIII")
time_ms, revision, epoch, count = header.unpack_from(raw)
cursor = header.size
for _ in range(count):
    slot, segment, x, y, angle, speed, pos, n_id, n_lane, n_type = row.unpack_from(raw, cursor)
    cursor += row.size
    for size in (n_id, n_lane, n_type):
        if size > len(raw) - cursor:
            raise ValueError("truncated frame label")
        label = raw[cursor:cursor + size].decode("utf-8")
        cursor += size
if cursor != len(raw):
    raise ValueError("unexpected frame data")
```

The header occupies 28 bytes. Each row prefix occupies 64 bytes,
followed by the UTF-8 vehicle, lane and type IDs, without terminators.
The native adapter retains a single encoded reply for immediate repeated
reads. A different window, clock, epoch or network revision requires
a new reply. TraCI commands outside the view queries below, including
a same-time vehicle edit, invalidate the reply. Large filters and encodings
can use the simulation workers. They join before the owner receives the bytes.

For large views the adapter keeps one XY point per visible vehicle
between commands. It still tests each point against the requested
rectangle. Panning can reuse those points. After a lane translation,
only changed segments need new coordinates. Other TraCI commands and
any full network publication clear the position cache.

## Reading the live map

In an active session, `getLaneGeometry(["A1B1_0", "B1C1_0"])` returns
the committed shapes in request order. Supply a nonempty list or tuple
of distinct current lane IDs. Calling `getLaneGeometry()` without IDs
returns all active local translations and reshapes, sorted by ID. This
is a complete replacement for the previous set of local edits. If a
lane returns to its original shape it disappears from that set, even
when an application skipped an intermediate edit. A preview never
changes the returned points.

Each frame has `timeMs`, `revision`, `epoch`, `publishedRevision` and
`lanes`. Each lane has `laneID`, declared `length`, `width` and a tuple
of XY `points`, all distances in metres. The points match
`lane.getShape`. The declared length can differ from the sum of the
polyline segment lengths. Elevation, mesh construction and junction
outlines are outside this interface.

Read both snapshots on the owning thread. Keep the current base map
separate from the local edits. In a session on the signal example,
the following reads return a consistent pair at the current boundary.

```python
vehicles = sim.getVehicleFrame()
roads = sim.getLaneGeometry()
assert (roads.timeMs, roads.epoch, roads.revision) == (
    vehicles.timeMs, vehicles.epoch, vehicles.revision)
local_shapes = {lane.laneID: lane.points for lane in roads.lanes}
```

Within one epoch, the same revision can reuse road geometry across
time steps. A new epoch invalidates old map identities, even when
time and revision repeat. `publishedRevision` is zero initially and
records the latest accepted full publication, including a full
proposal that changed only speed limits. When this value changes,
refresh the base map from the committed proposal or explicitly query
the required lane IDs again. If the proposal already includes an active
local edit, query that lane again on restoration to recover its original
points. The local set alone cannot describe a structural replacement.
A map query never advances the simulation.

Map queries preserve a prepared preview, the vehicle reply and cached
positions. A rewind discards the old preview. A new preview created
after the rewind survives the first vehicle observation, including
when the view excludes a vehicle affected by the proposal.

An embedded TraCI packet keeps the preview and frame caches when
**every** command is a view query below, without extra arguments.

| Domain | View queries |
|---|---|
| Simulation | Time, time step in milliseconds and step length |
| Lane | IDs, count, shape, length, max speed, edge ID, allowed and disallowed classes, number of outgoing links |
| Vehicle | IDs, count, speed, position, angle, road ID, lane ID, lane index, lane position, type ID and length |
| Traffic light | IDs, count, state, phase index, program ID, phase duration, next switch, spent duration and phase name |

All other packets invalidate before dispatch. Use
`discardNetworkPreparation()` to explicitly abandon a draft.

`getLaneGeometryBytes(lanes=None)` returns an owned byte string.
The C entry point `psim2_lane_geometry` returns the same bytes in
borrowed storage. In network byte order the header is `!QQQQI`
(the four values above and the lane count). Each row starts with
a `!I` byte length and the UTF-8 lane ID, then `!ddI` for length,
width and vertex count, followed by that many `!dd` XY pairs.

## Native callers

The [experimental C header](../experimental/inprocess/psim2.h) declares
the same shared-library entry points used by the adapter. Build the
library and run the [standalone example](../tests/inprocess_abi.cpp) from
the repository root with `make -C psim2 -j4 check-inprocess`. It starts
six independent episodes on the small grid, checks thread ownership,
previews and applies an edit, changes lane attributes and reloads a cut.
It then checks a separate 1,280-vehicle scene with six workers,
repeated translations, moving windows, empty selections and a rewind.
It compares serial and parallel migration of 64 queues, including two
out-of-bounds moves in different parts of the graph.
The native check also queries 1100 routes, tests a 4400-event overrun
and compares the resulting poses and transfer order with one and six
workers. The selection checks guard the slot arrays and version.

Pass a compiled scene with `--sumo-mode` to `psim2_start`. Use TraCI
command bodies with `psim2_exchange`. The outer socket length is omitted.
Copy the response before calling the library again. For road edits pass
a compiled network and check both the transport error and JSON status.
The library owns every returned buffer and diagnostic. Call
`psim2_finish` on the original thread, including after a failed exchange.

Use `psim2_lane_rules` to set speed and permission arrays in one call.
`psim2_lane_offsets` takes an array of XY pairs in the same order as
the lane IDs. See [translating lanes in place](NET_UPDATES.md#translating-lanes-in-place)
for absolute offsets, clipping, displacement bounds and restoration.
`psim2_lane_shapes` takes one vertex count per lane and the total count
of XY pairs in one flat buffer. Use a count of zero for a lane to
restore it. The total must equal the sum of the per-lane counts.
See [reshaping a lane](NET_UPDATES.md#reshaping-a-lane-between-fixed-endpoints).
`psim2_publish_network_policy` accepts a construction flag. Older entry
points always use the strict policy. For optional preloading, call
`psim2_reserve_network` on the owner and pass the ticket and the compiled
file path to `psim2_build_network` on a worker. `psim2_drop_network`
discards a cancelled request. Those last two functions can run off the
owner thread. The owner may use `psim2_discard_network_preparation`
to release the preview and cancel the current preload together. No
other simulation entry point gains worker access.

`psim2_vehicle_frame` returns network-order integers and IEEE binary64
values as specified in the header. Check sizes before decoding. A slot
belongs only to its epoch. Build and distribute the header and library
from the same revision.

## Scope

- One active headless session per process. Use a single owner thread, close
  before another start, and use independently spawned interpreters for
  parallel environments. Do not fork a process with a live simulation.
- Supply a command list as in the example. The first item is a placeholder.
  Conversion, caching and option checks use the same launcher as TCP.
  Labels, reload, GUI, remote ports, trace files and multiple clients are
  outside the supported interface. Start again to reset.
- Client methods are limited to [psim2's supported TraCI commands](TRACI.md).
  A domain appearing in the Python client does not imply engine support.
  A failed native exchange requires closing and discarding the episode.
  Close also flushes outputs. Keep a separate output directory per worker.
- The adapter still encodes TraCI messages and copies replies. Many individual
  queries can dominate small simulations. Native failures share the Python
  process. Use the socket server if process isolation is required.
- The executable and library share a worker pool policy. At step boundaries
  with fewer than 256 running vehicles and fewer than 256 running people,
  the submitting thread normally executes the step alone. Large batches
  of route requests, departures and construction reentries can reactivate
  workers for that batch only. The thread count
  still controls chunk layout. The native option `--parallel-min-vehicles 0`
  disables this shortcut for profiling and sanitizer runs.
- Independent of this threshold, the engine runs a lane-change stage
  serially if one vehicle occupies two edges in that stage. Other stages
  can still run in parallel. All lanes under the vehicle are kept. Spanning
  more than 12 upstream lanes with the vehicle or its shadow selects
  serial lane-change stages for the affected step. The cumulative native
  `furtherOverflow` diagnostic survives a checkpoint. The scheduler
  reevaluates the current footprint at each step.
- For batches of small independent scenarios, start separate single-thread
  processes and limit concurrency to the available CPU and memory.
