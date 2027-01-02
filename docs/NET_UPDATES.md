# Experimental road network updates

psim2 applies road changes on the simulation owner thread between steps.
Choose the operation that matches the change.

| Use case | Interface | Cost and ordering |
|---|---|---|
| One lane or edge under a standard SUMO client | TraCI `lane.setMaxSpeed`, `edge.setMaxSpeed`, `setAllowed`, `setDisallowed` | Each command applies once. Read back `lane.getAllowed` and `lane.getDisallowed`. |
| Several ordinary lane speed limits together | Scheduled `limits` or in-process `setLaneSpeeds` | One revision check and one batch. Only the requested lanes and their braking bounds change. |
| Multiple lane allow-lists | Scheduled `access` or in-process `setLanePermissions` | Check one revision. Refresh the affected edges and their predecessors together. |
| Speeds and allow-lists on the same lanes | Scheduled `rules` or in-process `setLaneRules` | Validate the entire batch, then publish both attributes in a single revision. |
| Release tracked limits and permissions | Scheduled `restore` or in-process `restoreLaneOverrides` | Restore all named lanes in one revision or reject the entire request. |
| Rigid XY shift with clipping | Scheduled `offsets` or in-process `setLaneOffsets` | Stage just the selected shapes. Zero restores the exact original points. |
| Move the interior of a flat lane with clipping | Scheduled `reshape` or in-process `setLaneShapes` | Keep the endpoints fixed. Check displacement along both the old and the new curve. |
| Geometry, lanes or road connectivity | Scheduled `publish` or in-process `publishNetwork` | Convert a complete candidate. Stage and validate it while stepping is paused. |
| Construction with vehicle overlap | Scheduled `build` or `publishNetwork(..., construction=True)` | Project live traffic onto the new geometry and retain the vehicles. Report any conflicts at the boundary. |

The native [edits file](ENVIRONMENT.md) also accepts timed lane speeds and
permissions. All changes queued at the start of one step share a revision.
An edge setter updates every lane before refreshing the affected edges.
In SUMO 1.28 an empty allow-list blocks all regular vehicle classes and
an empty deny-list opens the lane to all. An invalid class gives a TraCI
error without applying a partial list. Existing vehicle routes still
follow the simulation's normal permission and rerouting rules.

For ordinary road traffic an access edit refreshes routing permissions on
the affected edges and their predecessors. This also applies after a client
has queried a route without installing a periodic rerouting device.
Reopening a road makes it available to the next route search. To change
an existing trip immediately, request `vehicle.rerouteTraveltime`. A
versioned permission batch has [additional restrictions](#combined-lane-rules).

A vehicle assigned a specific departure lane must be permitted on that
lane when it tries to start. A closed lane gives a route-start error even
if a different lane is open. With `--ignore-route-errors` the vehicle is
discarded with a warning. For automatic placement, routing mode 8 can
plan through a temporary closure using the original permissions. The
vehicle still needs an open lane before entering. Candidate checks
distinguish invalid access from a temporarily full lane. These rules also
apply when the routing device would normally run before insertion.

Keep the original graph and each candidate in the same coordinate frame
and use the same internal-link settings. Supply a finite end time when
an edit could disconnect a journey. The batch plan, revision API and graph
transactions are psim2 extensions. They add no TraCI wire commands.

## Batch example

Run these commands from the checkout. The example changes one speed
limit to demonstrate the replacement path on a fixed-time signal network.
For a topology change, supply the full new `.net.xml` from netconvert.

```sh
make -C psim2 -j2
mkdir -p work/update
python3 - <<'PY'
import xml.etree.ElementTree as ET
tree = ET.parse("examples/signal/road.net.xml")
tree.find("edge[@id='A1B1']/lane").set("speed", "6")
tree.write("work/update/new.net.xml")
PY
printf '3 0 dryRun new.net.xml\n3 0 publish new.net.xml\n' > work/update/plan
tools/psim2-sumo -c examples/signal/scene.sumocfg --end 120 \
    --psim2.net-updates work/update/plan --tripinfo-output work/update/trips.xml
cat work/update/plan.jsonl
```

The launcher compiles each distinct candidate XML path once while preparing
a run. A preview and a later publication naming the same file use the same
version. New launches and separate in-process calls check content again,
even if the file size and modification time did not change.

Both launcher schedules and in-process replacements use the initial
episode's additional signal programs, signal detector bindings,
vehicle type groups and road type speed restrictions. The conversion
cache includes those rules. This applies even if an include was expanded
into a temporary file or an additional file later changed on disk.
Supply a replacement of the **base** network. Do not duplicate a program
already defined by an additional file. Start a new episode to change
these external definitions.

The native executable takes a network-only file from `psim2net.py`.
When preparing native inputs directly, supply the matching external
rules during conversion.
For the native equivalent, use the candidate above with these commands.

```sh
python3 tools/psim2scen.py examples/signal/road.net.xml examples/signal/demand.rou.xml \
    work/update/base.psim2 --full-net
python3 tools/psim2net.py work/update/new.net.xml work/update/new.network
printf '3 0 dryRun new.network\n3 0 publish new.network\n' > work/update/native
./psim2/psim2 work/update/base.psim2 --psim2.net-updates work/update/native \
    --threads 4 --end 120 --out work/update/
cat work/update/native.jsonl
```

Use one request per line. Paths are relative to the schedule. Use double
quotes around paths with spaces. Blank lines and whole-line comments
starting with `#` are allowed.

Keep the schedule, candidates and mapping files separate from all output
paths. The launcher and `--psim2.check-json` validate the original names
before conversion. This includes existing hard links, the receipt, named
state files and additional measurement outputs. The static check catches
invalid plan structure and missing candidate networks without converting
them or creating the cache. Use a preview to check the live traffic,
revision, lane mappings and the proposed geometry.

```text
SECONDS EXPECTED_REVISION dryLimits LANE SPEED [LANE SPEED ...]
SECONDS EXPECTED_REVISION limits LANE SPEED [LANE SPEED ...]
SECONDS EXPECTED_REVISION dryAccess LANE CLASSES [LANE CLASSES ...]
SECONDS EXPECTED_REVISION access LANE CLASSES [LANE CLASSES ...]
SECONDS EXPECTED_REVISION dryRules LANE SPEED CLASSES [LANE SPEED CLASSES ...]
SECONDS EXPECTED_REVISION rules LANE SPEED CLASSES [LANE SPEED CLASSES ...]
SECONDS EXPECTED_REVISION dryOffsets MAX_METRES LANE DX DY [LANE DX DY ...]
SECONDS EXPECTED_REVISION offsets MAX_METRES LANE DX DY [LANE DX DY ...]
SECONDS EXPECTED_REVISION dryReshape MAX_METRES LANE POINTS [LANE POINTS ...]
SECONDS EXPECTED_REVISION reshape MAX_METRES LANE POINTS [LANE POINTS ...]
SECONDS EXPECTED_REVISION dryRestore LANE [LANE ...]
SECONDS EXPECTED_REVISION restore LANE [LANE ...]
SECONDS EXPECTED_REVISION dryRun NETWORK [LANE_MAP]
SECONDS EXPECTED_REVISION publish NETWORK [LANE_MAP]
SECONDS EXPECTED_REVISION dryBuild NETWORK [LANE_MAP_OR_DASH [MAX_METRES]]
SECONDS EXPECTED_REVISION build NETWORK [LANE_MAP_OR_DASH [MAX_METRES]]
SECONDS EXPECTED_REVISION dryLive NETWORK
SECONDS EXPECTED_REVISION live NETWORK
SECONDS EXPECTED_REVISION dryRoam NETWORK
SECONDS EXPECTED_REVISION roam NETWORK
SECONDS EXPECTED_REVISION drain NETWORK LANE_MAP_OR_DASH SOURCE_EDGE [SOURCE_EDGE ...] DEADLINE_SECONDS
SECONDS EXPECTED_REVISION cancel
```

The engine runs requests in time order at the first step boundary at or
after the stated time. Ties retain file order. Revision starts at zero.
Each successful publication advances it once, including an equivalent
network. An equivalent live graph can activate a new policy. Previews and
rejections leave the revision unchanged. A preview reserves nothing.
A new run replaces the schedule's `.jsonl` sidecar. Give each concurrent
run a separate schedule. The native option `--psim2.net-receipts FILE`
can redirect the sidecar. Use a dedicated output path.

For example, this plan first previews a limit of 6 m/s on the approach
and 8 m/s downstream. At time 3 it applies both limits together. The
following request still expects revision zero and receives a rejection.

```text
3 0 dryLimits A1B1_0 6 B1C1_0 8
3 0 limits A1B1_0 6 B1C1_0 8
4 0 limits A1B1_0 10
```

Limits must be finite and nonnegative. Duplicate IDs, a missing lane,
an internal lane or a negative limit reject the batch. Invalid syntax
can abort the schedule at load. Existing variable speed signs prevent
a sparse limit batch. A preview does not reserve the revision or lane.

For a change to the classes that may use a lane, give one comma-separated
list per ordinary lane. Use `none` to disallow every regular class and
`all` to allow every class. Save the earlier allow-list if the original
lane was already restricted. For example, a single batch on two lanes of
the example network can be previewed, applied, then reopened.

```text
2 0 dryAccess A1B1_0 passenger,bus B1C1_0 bus
2 0 access A1B1_0 passenger,bus B1C1_0 bus
7 1 access A1B1_0 all B1C1_0 all
```

In process, the same operation uses a dictionary of lane IDs and lists or
tuples of class names. An empty list closes the lane. The dictionary must
contain at least one lane.

```python
classes = {"A1B1_0": ["passenger", "bus"], "B1C1_0": ["bus"]}
revision = sim.getNetworkRevision()
trial = sim.setLanePermissions(classes, expectedRevision=revision, dryRun=True)
if trial["status"] == "preview":
    result = sim.setLanePermissions(classes, expectedRevision=revision)
```

The receipt reports `lanePermissionCount`. A duplicate or missing target,
an unknown class, a pending edit, an active construction hold or a stale
revision rejects the entire batch. The controller stages the new lane
tables and vehicle choices at a step boundary. It restores the original
view before reporting or committing. A failed receipt write cannot publish
the change. A successful batch advances the revision once. The update
keeps existing vehicle positions and preserves previously granted turns.
As with the TraCI setters, permission changes do not forcibly evacuate
vehicles or guarantee a new route.

Individual TraCI setters take effect one at a time. On nearby roads a
vehicle may refresh its lane choice while a downstream restriction is
still in force. Changing the order of the setters can change the next
step, even with no step between commands. Use one batch when all lanes
must become effective together. There is no speed guarantee for a small
batch.

Batches support permanent lane permissions in discrete road traffic.
They reject rail traffic, sublanes, continuous lane changes, variable
speed signs and rerouter closures. Routing devices and adaptive weights
require the [live policy](#live-road-work) for permission batches.
Use the existing TraCI commands or the ordinary edits file when those
controls must operate with their own devices.

### Release temporary lane edits

An edited lane cannot disappear during publication. To retire a temporary
road, release its tracked overrides first. The lane keeps its original
speed and allowed classes even when the road was restricted to begin with.
This also clears the dynamic speed flag used by class-specific limits.

```text
1 0 publish with-detour.net.xml
2 1 limits detour_0 4
2 2 access detour_0 bus
4 3 dryRestore detour_0
4 3 restore detour_0
4 4 publish original.net.xml
```

In process, call `restoreLaneOverrides(["detour_0"], expectedRevision=3)`.
The C entry point is `psim2_restore_lane_overrides`. A preview with
`dryRun=True` checks the same conditions and leaves the version unchanged.
The receipt's `laneRestoreCount` counts requested lanes. A successful
batch consumes one revision and releases *all* tracked speed and access
changes on the selected lanes. Each value returns to its setting before
the first still-tracked edit of that attribute. Repeating a change to the
same lane does not replace its stored original.

Every ID must appear once and have an override. A missing ID, an unedited
lane, an outdated revision or a conflicting controller rejects the batch
before any change. Permission restorations have the same limits as access
batches. Restoring and replacing are two separate transactions. A failed
replacement keeps the restored values. Vehicles, stops and later scheduled
edits are still subject to the regular migration checks.

### Lane correspondence

Stable edge and lane IDs are the default correspondence. To merge lanes
on an edge, list every old lane on that edge, one old/new pair per line.
Use `-` for no map. A two-to-one merge might use this map.

```text
in0_0 in0_0
in0_1 in0_0
```

A single `drain` holds departures on one or more distinct source edges
with no incoming traffic. All entrances are held together until their
lanes, tails and downstream movements clear. The engine then checks the
candidate once. The last field gives an absolute simulation deadline.
A cancellation, timeout or failed attempt releases all holds. Elapsed
simulation time remains elapsed. Use batch mode without departure expiry,
unresolved attribute edits, active transfers, pedestrians or rail.
Only one construction request can be active. There is no general-purpose
closure of an arbitrary region.

## Combined lane rules

Use `dryRules` and `rules` for a sequence of lane IDs, speeds in m/s
and comma-separated class names. `none` closes the lane and `all`
reopens it. The two dictionaries in `setLaneRules` must name exactly
the same lanes. Their iteration orders can differ. The receipt carries
`laneLimitCount` and `lanePermissionCount`. Invalid classes, bad speeds,
unknown targets and conflicts with other authorities leave both attributes
untouched. `restoreLaneOverrides` can release one lane or the whole batch.

```python
revision = sim.getNetworkRevision()
limits = {"A1B1_0": 4.0, "B1C1_0": 7.5}
access = {"B1C1_0": ["all"], "A1B1_0": ["passenger", "bus"]}
trial = sim.setLaneRules(limits, access, expectedRevision=revision, dryRun=True)
if trial["status"] == "preview":
    result = sim.setLaneRules(limits, access, expectedRevision=revision)
    print(result["revision"], result["status"])
```

## Construction with traffic

### Run a construction example

Use the [Python environment](../README.md#run-a-sumo-configuration)
from the repository root and build the shared library.

```sh
make -C psim2 -j2 inprocess
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 examples/live_construction.py
```

The [example](../examples/live_construction.py) places two cars on
separate roads. It checks that an overlapping proposal fails under
strict publication, preloads the candidate while traffic moves, then
previews and commits it under construction policy. It also demonstrates
undo, a local bend and a rewind to the instant of overlap. Read one
JSON object per observation. At `construction` the two vehicle IDs and
slots are distinct even though their coordinates agree. At `rewind`
both vehicles return with a new observer epoch.

### Choosing the publication policy

Ordinary `publish` and `dryRun` keep the strict policy. To let a game
rebuild an occupied road, use `dryBuild` and `build`, or opt in for each
embedded call. With no lane map, use `-` before an explicit head
displacement bound. The same limit applies to every affected vehicle.
For example, `3 0 dryBuild new.net.xml - 6` previews a six-metre limit.

```python
request = dict(networkXML="work/update/new.net.xml",
               expectedRevision=sim.getNetworkRevision(),
               construction=True, maxDisplacement=6.0,
               includePhysicalDetails=False)
preview = sim.publishNetwork(**request, dryRun=True)
if preview["status"] == "preview":
    result = sim.publishNetwork(**request)
    print(result["status"], result["physicalMigration"])
```

Construction implies occupied migration. Vehicles keep the same slots,
speed and acceleration, with their front positions scaled by relative lane
length. The policy allows width excesses, overhanging tails, short gaps
and body overlaps without pushing the queue upstream to make it fit.
It can also move the rear of a vehicle whose front has passed onto a
different road. Affected vehicle frames begin a new continuous segment.
For native applications that record trajectories instead of reading
frames, [`--fcd-edit-events`](ENVIRONMENT.md#recording-trajectories)
marks affected vehicle IDs even when an edit falls between samples.
For example, a two-lane merge into `b_0` uses a complete map
`{"b_0": "b_0", "b_1": "b_0"}`.

In `physicalMigration` inspect `bodyOverlapCount`, `followingDeficitCount`,
`newWidthExcessCount`, `upstreamOverhangCount`, `changedHeadCount`,
`changedTailOnlyCount` and `constructionContactCount`. Geometric pair
checks include changed tails and use the existing two-dimensional
outlines. Counts describe the boundary and may overlap. Only affected
pairs receive temporary contact exceptions. Each pair returns to normal
collision handling on separation. Other traffic keeps its configured
collision policy. Construction can produce nonphysical poses and is
unsuitable for measuring safety or calibrating collision rates.
Version checks, signal commitments, subscriptions, supported road
types and the displacement bound still apply. A stale or invalid request
does not replace the live graph.

An ongoing teleport can have a virtual detector lane and a distinct
last attempted insertion lane. A vehicle back on the road may also
retain a reminder for that virtual lane until it leaves the edge.
Construction accepts a rigid translation of such a lane without
changing the transfer clock. Its ID, index, width, length, elevations,
speed, permissions and junctions must survive. The lane must have no
attached loop. All vertices must agree on the XY shift within
`1e-6` metres and the displacement limit still applies. The counts
`translatedTransferCount` and `translatedAliasCount` distinguish
vehicles still in transit from those already driving again. Strict
publication requires the original geometry in both cases.

### Translating lanes in place

Use this construction operation to move one or more ordinary road
lanes without compiling another network. It translates each selected
polyline in simulation XY metres. Longitudinal coordinates, vehicle
speed, vehicle routes, signals, permission masks and turn connections
keep their current values. Vehicles whose head or tail occupies an edited
lane start a new frame segment. A short gap at the endpoint of a moved
lane can be visible. Use a complete graph for a connected redesign, a
length change, a merge or a new turn.

The plan syntax is `TIME REV offsets MAX_METRES LANE DX DY [LANE DX DY ...]`.
Use `dryOffsets` for preview. This plan uses the signal example.

```text
3 0 dryOffsets 4 A1B1_0 1 0.5
3 0 offsets 4 A1B1_0 1 0.5
8 1 offsets 4 A1B1_0 0 0
```

The equivalent in-process calls fit inside the session below.

```python
offsets = {"A1B1_0": (1.0, 0.5)}
revision = sim.getNetworkRevision()
args = dict(expectedRevision=revision, maxDisplacement=4)
trial = sim.setLaneOffsets(offsets, **args, dryRun=True)
if trial["status"] == "preview":
    result = sim.setLaneOffsets(offsets, **args)
    if result["status"] == "published":
        sim.simulationStep(8)
        restored = sim.setLaneOffsets({"A1B1_0": (0, 0)},
                                      expectedRevision=result["revision"], maxDisplacement=4)
```

Offsets are absolute from the first unshifted shape. The displacement
bound applies to the move from the current shift to the requested one,
including restoration. Choose a positive limit up to 100 metres. The
Python default is 10 metres. The whole batch shares one revision check.
A stale revision, duplicate lane, unsupported target or move beyond
the bound leaves all lanes in place. Publishing an identical target
advances the revision with `unchanged=true` and keeps vehicle segments.
`restoreLaneOverrides` covers speed and permissions only. Publish a zero
offset to release a lane's geometry before mapping it to a different
lane. An unrelated graph publication can include either its original
shape or its exact translated shape.

The receipt reports `laneOffsetCount` and the physical summary fields
`changedLaneCount`, `changedHeadCount`, `changedTailOnlyCount` and
`largestLaneShift` in metres. Translation permits clipping and skips
polygon sweeps. `bodyOverlapCount` is `null`. Use `dryBuild` with a
complete candidate when the overlap count matters.

This interface requires discrete road traffic without pedestrians,
active rail, parking areas, rerouters, routing updates, native edge
output or junction collision checks. Internal, bidirectional, railway,
platform and monitored lanes cannot be translated here. A live drain
or pending attribute edits block publication.

### Reshaping a lane between fixed endpoints

For a bend, give `setLaneShapes` the entire new polyline of each
selected lane in absolute XY map coordinates. A value of `None` restores
the points saved at the first change. The two endpoints must equal
the current endpoints, in order. Interior points can be added, moved
and removed. Repeated adjacent vertices, nonfinite coordinates, curves
shorter than 0.1 metres and lanes with elevation data are rejected.
The same traffic and device restrictions as for a translation apply.

This example runs inside the signal example session. It bends one
lane by two metres, steps the live traffic, and restores the lane.

```python
lane = "A1B1_0"
original = sim.lane.getShape(lane)
first, last = original[0], original[-1]
midpoint = ((first[0] + last[0]) / 2, first[1] + 2)
target = {lane: [first, midpoint, last]}
args = dict(expectedRevision=sim.getNetworkRevision(), maxDisplacement=3)
trial = sim.setLaneShapes(target, **args, dryRun=True)
if trial["status"] == "preview":
    result = sim.setLaneShapes(target, **args)
    if result["status"] == "published":
        sim.simulationStep(8)
        restored = sim.setLaneShapes({lane: None}, expectedRevision=result["revision"],
                                     maxDisplacement=3)
```

In a plan, `POINTS` is one token with semicolon-separated `x,y` pairs.
Use `-` for restoration. The same example can run as a plan.

```text
3 0 dryReshape 3 A1B1_0 7.2,98.4;50,100.4;92.8,98.4
3 0 reshape 3 A1B1_0 7.2,98.4;50,100.4;92.8,98.4
8 1 reshape 3 A1B1_0 -
```

The declared lane length and each vehicle's longitudinal position
stay fixed. A position is projected to the same fraction of the new
polyline's arc length. To bound motion even on an empty lane, psim2
tests all breakpoints of both polylines at corresponding fractions.
It also checks actual vehicle fronts with a lateral offset. The limit
applies to each edit, including restoration. The receipt carries
`laneShapeCount` and the same movement counts as a translation.

An offset and a reshape may coexist on different lanes. On the same
lane, restore the current operation before switching to the other one.
An unrelated full publication can retain the original or effective
shape. Conflicting geometry, a remap onto the edited lane or removal
of that lane blocks publication. The two local operations leave
connectivity and turning rules intact and allow clipping. They do not
verify road design, eliminate self-intersections or recompute junctions.

### Replacing or removing roads

In construction mode a complete lane map can bind a removed road to
one newly added road with the same directed endpoints. All old lanes
of that road must map to the same new edge. For example,
`{"old_0": "new_0", "old_1": "new_0"}` replaces a two-lane road with
a new single-lane road. The receipt lists the old and new edge IDs
under `demandMigration.replacedEdges`. Live and scheduled vehicles
keep their journey slots. Completed departures retain their recorded
lane names. A subscription to the removed edge or lane blocks the edit.

An optional intermediate edge ahead of a vehicle may also disappear
without a map. This requires a private route with one owner. The engine
finds a connected path between each successive pair of surviving roads
before committing, including for future departures. A missing path,
shared or named route, current road, visited road, destination, stop or
required via blocks implicit removal. Each affected journey reports
`removedAhead` and its revised `edges`. Closing a connection while
retaining the road still uses the existing wait-and-retry behavior.

A far upstream pass request can be recomputed only for a surviving
unsignalized turn from the current approach. Both the old and projected
positions must leave more than the braking distance plus one step of
travel at current speed and the standstill gap. The receipt reports
`physicalMigration.replannedApproachCount`. Occupied changed internal
movements and close commitments still block the edit. Multiple edits at
one boundary retire an exception as soon as the pair separates, including
when the second edit undoes the first.

## In-process publication

Build `make -C psim2 -j2 inprocess` and use the [local adapter](INPROCESS.md).
With the candidate from the batch example, run the following Python in
that environment. Call on the episode's owner thread, between steps.

```python
import libsumo as sim

sim.start(["sumo", "-c", "examples/signal/scene.sumocfg"])
try:
    sim.simulationStep(3)
    revision = sim.getNetworkRevision()
    request = dict(networkXML="work/update/new.net.xml", expectedRevision=revision,
                   migrateOccupied=True, maxDisplacement=10.0)
    preview = sim.publishNetwork(**request, dryRun=True)
    if preview["status"] == "preview":
        receipt = sim.publishNetwork(**request)
        print(receipt["status"], receipt["revision"], receipt["reason"])
    limits = {"A1B1_0": 5.0, "B1C1_0": 7.5}
    revision = sim.getNetworkRevision()
    trial = sim.setLaneSpeeds(limits, expectedRevision=revision, dryRun=True)
    if trial["status"] == "preview":
        print(sim.setLaneSpeeds(limits, expectedRevision=revision))
finally:
    sim.close()
```

`networkXML` accepts XML text or a file path. Optional `laneReplacements`
accepts a dictionary or a map file. `migrateOccupied` defaults to false
here and must be true for a strict replacement with traffic. A batch
request opts in to migration. The displacement bound defaults to 10 m
and must be positive and at most 100 m. There is no editor, socket
extension, automatic construction fallback or partial graph API.

For a controller that needs aggregate checks only, pass
`includePhysicalDetails=False` to `publishNetwork`. For example, the same
`request` can be used in place of the two calls above.

```python
preview = sim.publishNetwork(**request, dryRun=True, includePhysicalDetails=False)
if preview["status"] == "preview":
    receipt = sim.publishNetwork(**request, includePhysicalDetails=False)
    print(receipt["status"], receipt["physicalMigration"])
```

The simulator still computes the queue projection, displacement, following
gaps and body checks. In `physicalMigration` the `vehicles` and
`followingChecks` arrays are replaced by `vehicleCount`,
`followingCheckCount`, `largestDisplacement` (metres) and
`existingWidthExcessCount`. Counts cover the rows reached before a
rejection. Route repairs, retired routes and reasons remain available.
The default and scheduled receipts still include the two arrays.

With workers enabled the owner can validate vehicles in batches on
the staged graph. Workers check private vehicle slots and remaining
turns against read-only route arrays. The owner restores cross-lane
tails, processes detours and appends shared route records in vehicle
order. A summary request without edit events can also project separate
lane queues in parallel. Leader order within each lane is unchanged.
On rejection only the counts up to the first failing lane are reported.
These phases still wait for current traffic at the publication boundary.

### Preparing XML while the simulation runs

To reduce the pause at a planned change, the owner can submit XML
conversion to an existing Python `ThreadPoolExecutor`. For example, insert
this code after `sim.start` in the preceding example, in place of the
original step and publication. Keep the candidate available through
publication.

```python
from concurrent.futures import ThreadPoolExecutor

candidate = "work/update/new.net.xml"
revision = sim.getNetworkRevision()
with ThreadPoolExecutor(max_workers=1) as workers:
    job = sim.precompileNetwork(candidate, executor=workers, native=True)
    sim.simulationStep(3)
    job.result()  # Propagate conversion errors before publishing.
    receipt = sim.publishNetwork(candidate, expectedRevision=revision,
                                 migrateOccupied=True, includePhysicalDetails=False)
    print(receipt["status"], receipt["revision"], receipt["reason"])
```

The returned future resolves to the path in the conversion cache. Give
`publishNetwork` the **original XML input**. The publisher reads the input
again, so editing it after conversion can require another conversion.
The worker uses the absolute input path or inline XML and a copy of the
episode's additional rules. It can finish after a rewind or a close.
The caller owns the pool and can cancel a queued job or wait for a running
one. No worker can step, validate traffic, reserve a revision or publish.
Do not fork a live episode.

The default job only converts XML. `native=True` additionally parses
the compiled file and builds the static graph and lane-change schedule
in a detached instance. The owner refreshes permission-dependent checks
after applying any overlays.
If a deletion interrupts the original edge order, the reader queues
surviving records by their old slots and sorts only new IDs. Duplicate
IDs are rejected in both groups. During conflict construction, unresolved
directed pairs are kept in link order. Resolving a pair excludes it from
the final pass without scanning the unresolved movements of other junctions.
The [native regression](../tests/network_approaches.cpp) reverses the
surviving edge blocks and compares their conflict indices and geometry.

The owner records the original edge order and class set. On reuse it
checks those values, the graph revision, the path and the compiled
bytes. The receipt includes `preloaded: true` on a hit. A single native
slot holds the latest request for this episode. A superseded or cancelled
ticket cannot overwrite a later one. A miss falls back to normal parsing.
Use `job.done()` to decide when to inspect the result in a render loop.
Waiting for `job.result()` immediately can give up the overlap with
simulation. A cold conversion of the same input in another worker is
serialized using a per-key file lock.

When the editor closes without publishing, the owner can call
`sim.discardNetworkPreparation()`. This abandons the current native
preload and any retained preview together. Repeating the call is safe.
The simulation clock, revision and published traffic are unchanged.
An accepted edit to a different revision also expires the native draft.

Only one native worker reads a candidate at a time. Replacing or
dropping a ticket can stop the old reader between groups of records
and at the boundaries of graph preparation. A file read or a build
phase already in progress can take time to return. This does not stop
an XML conversion already running, delete its cache entry or turn a
completed conversion into a published edit. Inspect the receipt after
publication. A queued future can still be cancelled via `job.cancel()`.

Migration, safety checks and the final decision always use current live
state between steps. Independent leader queries, body outlines and
replacement lane choices can use the existing worker pool. Reports and
validation order stay deterministic.

The first native preload enables one cleanup thread for the episode.
It can free one retired graph, abandoned draft or retained preview
while the owner continues. When the slot is busy, disposal runs synchronously.
Closing joins the thread. No cleanup task can touch the client or
advance a simulation. The background work trades extra memory and CPU
contention for a shorter pause on the owner thread. The application must
retain both the original input and the published network cache for
checkpoint recovery.

## Consecutive requests

A preview leaves the live simulation unchanged. The controller can retain
one validated plan for another preview or a publication at the same step.
This saves a second full graph build and vehicle migration. It temporarily
keeps the staged graph, the parsed vehicles, the diagnostics and a copy of
the candidate bytes in memory. The engine compares the underlying network
file byte for byte, checks the revision and requires the same migration
settings. A lane map also has to match the bytes originally parsed,
including when two dictionary calls use different temporary paths.
A full preview can serve a summary request. Requesting details after a
summary preview requires another validation.

In batch mode the plan lives only inside that step's command loop. In
process, querying the revision, reading vehicle frames or inspecting the
[committed map](INPROCESS.md#reading-the-live-map) preserves a plan.
The first vehicle frame also initializes continuity for any new slots
on the staged graph. Only packets made up entirely of the
[listed view queries](INPROCESS.md#reading-the-live-map) keep the preview.
Any other TraCI exchange, a local edit batch or closing the session
discards the plan. This includes advancing
time or loading state in the same packet as a shape query. A different
request goes through normal validation. Checkpoints omit previews.

## What a receipt means

Inspect each result, even if the simulator exits successfully. A request
can be rejected while traffic continues. An in-process call returns a
dictionary. Batch mode writes one JSON object per attempt or construction
event. Invalid launch arguments, schedule syntax, XML conversion and I/O
errors may fail before a request reaches the engine.

- `version` is the receipt format. `before`, `expectedRevision` and
  `revision` are graph revisions. `timeMs` is simulation time in ms.
- `status` is `preview`, `published`, `rejected`, `draining`, `cancelled`,
  `timeout` or `skipped`. Read `reason` for a refusal. A scheduled request
  that the run never reaches, because it ends first or runs out of traffic,
  is reported as `skipped` at the end. `unchanged` marks equivalent graphs.
- `physicalMigration.vehicles` records live vehicle slots, lanes, positions,
  coordinates, speeds, accelerations, upstream queue adjustments, head
  displacement and tail lanes. `followingChecks` uses net gaps in metres
  after subtracting the follower's minimum gap. A pair that already stood
  closer than the safe distance in strict mode, such as a queue at a stop line, may stay
  that close but not get closer. A rejected plan may have partial
  diagnostics. Equivalent graphs and pure speed changes leave the physical
  arrays in place and have no migration rows. `laneLimitCount` counts
  submitted sparse limits or the limits in a speed-only graph change.
- `demandMigration.vehicles` lists repaired, waiting and deferred journeys
  at that boundary. Later retries are visible through the resulting trips.
  Publication keeps speed and acceleration. New speed limits take effect
  during subsequent simulation steps. `retiredRoutes` records the old edge
  IDs for discarded private routes of finished vehicles.

## Live road work

This opt-in policy applies to discrete road traffic. Send a complete
candidate when changing junctions, lane counts, road identities or
connectivity. Use the original IDs on surviving roads. A split or merger
uses new IDs for its new directed edges. Do not reuse an ID for different
endpoints. A deleted road has no active lane slot. Its stable routing key
is reserved for a later return.

```python
request = dict(expectedRevision=api.getNetworkRevision(), live=True)
trial = api.publishNetwork("changed.net.xml", dryRun=True, **request)
if trial["status"] == "preview":
    result = api.publishNetwork("changed.net.xml", **request)
    if result["status"] == "published":
        holds = api.getRoadWorkState(includeRoads=True)
```

Use `live=True` on subsequent structural changes in that episode.
The policy implies occupied migration. `construction=True` remains a
separate option that explicitly permits overlaps. The live policy never
creates a construction overlap exception. The ordinary projection limit
is separate from relocation via a checked off-road transfer.

| Situation | Live behavior |
|---|---|
| A turn or a future leg disappears | Keep the driven prefix and search for a legal suffix. Preserved service stops stay in order. |
| A later road disappears after a driver has committed to a turn | Keep a surviving exit when the driver is crossing a different junction or is already inside its braking distance. Route from the exit or clear the junction and wait on the exit road. |
| No connection | Keep a pending vehicle at its origin or let an active vehicle wait at the broken route. Restore connectivity or a permission to wake the request. |
| `roam=True` and a legal circuit exists | An active car may take a circuit of at most 32 edges back to the same road. The original destination stays pending. Vehicles with stop obligations do not take a discretionary circuit. |
| The head, tail or occupied internal movement loses its road | Remove the vehicle from the candidate lane queues and reservations. Preserve the slot and original departure. Prefer the same road or a valid continuation from the lost road's upstream junction. When that junction was removed, look back along the driven prefix. |
| A replacement exists but is full | Use the normal insertion checks and a vehicle-body intersection test. Retry in deterministic slot order after ordinary transfers. The car stays invisible until a real gap opens. |
| A scheduled origin or destination disappears | Retain the endpoint ID. The task can resume when the road is restored, or the client can remove the task. Missing named routes reserve their names and are restored when all referenced roads return. |

`getRoadWorkState()` distinguishes disconnected journeys, missing
endpoints, a blocked lane, circulation and waiting for space. The
`displaced`, `reinserted` and `cancelled` counts refer to construction
transfers. The ordinary SUMO congestion teleport counters are separate.
`relocationMeters` tracks XY jumps independently from driving distance.
Read raw positions only on a visible segment and never interpolate across
an epoch or segment change.

When an occupied road is split, a compatible planar replacement spanning
the same upstream and downstream junctions can retain the old position
on a later segment. The projected world point and longitudinal distance
must agree within half a lane width. The engine still checks the body
and the ordinary insertion rules. A mandatory stop is never skipped.
Post-reconnection jam timing starts afresh. The driver's actual stop
duration, impatience and journey statistics are preserved.
A vehicle may already have requested passage at a second junction.
If the approach to that junction survives and has sufficient braking
space in both graphs, a downstream edit need not displace the vehicle.
The [turn regression](../tests/test_live_turn.py) also covers a shortened
road that really does remove the position occupied by a waiting car.
Removing a road behind the vehicle preserves an intact suffix, including
a last turn onto the destination and its mandatory stops. An unsuccessful
retry must not duplicate the approach or shift a stop to another edge.
For a trip such as `F A E F A` that has already committed to entering A,
both live permissions and graph publication check for the return trip
from A. If E is the only way back and it closes, the first visit to A
cannot finish the trip.
For a live endpoint trip to a position behind its starting position on
the same directed road, keep waiting until a real return path exists.
The ordinary loader retains SUMO's same-edge fallback. A numeric departure
speed in live mode is capped by the actual departure lane, including a
lower speed imposed after the request was accepted.

Set `includeJourneyDetails=False` on live calls to omit the serialized
repair rows. The default for `publishNetwork` keeps them. The
`demandMigration` receipt includes `journeyDetails`, `journeyCount`,
`searches`, `waiting`, `circulating` and `displaced`. A search job can
serve equivalent requests or try several valid entrances. `sharedSearches`
counts extra jobs served by a common forward tree. It excludes jobs
eliminated by a reachability check. The optional `lastAccess` counters
describe the last permission scan, separate from full graph receipts. A compact
preview cannot supply missing details at publication. A full preview
can also serve a compact publication while its input and state match.
`includePhysicalDetails=False` remains independent. The C entry point
`psim2_publish_network_flags` uses bit 0 for physical rows and bit 1
for journey rows. The original entry points retain their behavior.

The owner stages all route assignments on a private candidate. Searches
read one weight snapshot. Results are applied in vehicle order. A preview
or rejection does not move traffic. Successful lane permission commands
in live mode trigger a route check at the next step boundary. A full
deletion also lists any no-longer-applicable tracked lane overrides in
`demandMigration.retiredOverrides`. Other existing overrides still require
compatible geometry and attributes.

Ordinary fixed-time traffic lights can be added, changed or removed when
there are no competing programs, external controls, detectors, schedules
or signal output bindings. Matching controllers retain their clocks by ID.

Independent actuated lights with automatically generated detectors can
be added or removed in live mode. An existing controller can serve a
different set of turns while retaining its ID and phase definitions.
Moving an unrelated light to a new array slot does not change its priority
or displace cars approaching it. The candidate keeps its own detector
indices and phase bindings.
An unchanged detector inherits history by controller, approach lane and
physical placement. A new detector samples vehicles already covering it.
An evacuated car leaves its old loop and activates a new one only after a
successful insertion. This includes a vehicle placed inside a long detector.
Temporary limits and permissions retain the original layout. If the physical
loop moves, the last time its approach received green survives when its
served phases still match. See the [two-controller test](../tests/test_live_actuated.py).
This requires a network of independent static or actuated programs without
custom actuation parameters, alternate programs, external detector bindings,
switching rules, schedules or signal output streams. The stricter binding
rules still apply when these dependencies are present.

Surviving stop locations and walking paths must be compatible.
For a live walking area the approach, exit, lane and path geometry are
rebound together. Changing the active crossing or the walking model can
reject the candidate. A bus may take a detour between surviving stops
while its riders retain their vehicle and the next stop occurrence.
An in-service bus between intact platforms may also lose the road
under its body. Ordinary timed stops remain mandatory. The rider stays
on board with a null pose while the carrier is off the road. Cancelling
that vehicle alone is rejected. An occupied stop, join, split, on-demand
call, jump or triggered stop can still veto the edit.
Unsupported cases include a missing mandatory stop, changing an occupied
platform, arbitrary pedestrian crossing reconstruction, dynamic zones,
external weight tables, separate turn or bicycle statistics, network-wide
priority weights, rail and parking. The engine may return a rejection to
protect these dependencies. A regular traffic jam can still trigger the
configured SUMO timeout.

An ordinary road vehicle in a gridlock transfer retains a virtual route
edge. A due routing device may therefore choose a different downstream
turn before insertion. The regular lane-choice and gap checks decide
whether the vehicle can return. Do not restart the route clock at the
timeout. Parking, prescribed jumps, trains and construction transfers
with no current lane keep their separate handling. See the
[paired transfer and checkpoint regression](../tests/test_transfer_routing.py).

A live permission change also checks cars in transit and cars still waiting
for construction reentry. If the virtual road loses both its exits, the
ordinary transfer pauses. It cannot advance or finish the trip across the
closure. Its clock for virtual travel restarts when the route becomes usable.
A full replacement may reroute downstream of an intact virtual lane. Moving
that lane or invalidating its detector reminders can still reject the edit.
An occupied road newly restricted to another class can drain. Crossing out
of it triggers a check of the remaining route even without a second command.

For a displaced car, the chosen replacement can change again before its
first real insertion. The next search uses the stored construction entrance.
Entrances without a usable lane of sufficient width and length are excluded
when choosing between replacements. An occupied gap still requires a real
insertion check. See [consecutive edits](../tests/test_live_reentry.py).

File-driven runs with a permanent cut should set an explicit `--end`.
Waiting is intentionally open-ended if connectivity never returns.
An explicit `--max-depart-delay` continues to measure delay from the
requested departure time. Expiry and arrival are separate outcomes.

The native `--edits` queue survives a complete publication. Future targets
follow lane IDs through reindexing. Scheduled attributes are applied before
network requests for that step. The final permission per lane must respect
occupied walks and remaining mandatory platform stops. A failed live
preflight consumes the due batch, reports the time and cause to stderr
and leaves its revision unchanged. Malformed files still fail at load.
Use `--psim2.net-updates` for individual JSON receipts.

### Checking live permissions

Use `restoreLaneOverrides` to restore the previous masks. In the
[live SUMO comparison](../tests/test_live_reference.py), the lane
initially serves all classes. Explicit `["all"]` restores that access
on the reference side. An empty allow-list left passenger cars excluded
in the tested SUMO 1.28.0 session. Verify the resulting permissions
instead of inferring them from an empty list. A scan of active vehicle
IDs alone can also miss a computed trip waiting to enter the network.

The first live publication establishes the policy even on identical XML.
Subsequent equivalent graphs and certain static speed-only replacements
can retain the arrays in place. The owner still compares the candidate,
checks active lanes, records widths and following gaps, and advances the
revision. Outstanding holds, transfers, overrides, passengers, changed
policies and speed changes with active routing weights take the complete
migration path. Use the sparse limit API for frequent small speed changes.

Permanent lane permissions are installed at the owner boundary. The
next step checks routes against the final masks from that batch. The
launcher and native engine accept `--psim2.access-check MODE`.

| Mode | Work |
|---|---|
| `auto` | Default. For at least 256 vehicle slots, build an edge-to-route-to-vehicle index on the first wakeup. |
| `full` | Inspect all slots and recount ownership. Use for baseline timings. |
| `indexed` | Also use the index for small fleets. |
| `verify` | Compute both results before applying repairs. Fail on any difference in slot order, private-copy decisions, restricted vehicles or deferred junction movements. |

The first index build and a check after a rewind, a structural swap or a
change in the number of named routes inspect all slots. Later checks
include changed paths, new actors, vehicles that have to leave a junction
and **all** pending holds. A new bypass may be absent from every old route.
Repeated edge occurrences have separate reverse entries. The owner applies
repairs in vehicle slot order after workers finish. When more than half
the slots need inspection the scan becomes exhaustive. The default and
indexed modes fall back to a full scan beyond 2,097,152 edges, routes or
vehicle slots, or 8,388,608 indexed route occurrences. Verification reports
this limit instead of silently skipping the comparison.

`getRoadWorkState(includeAccess=True)["lastAccess"]` is null before a
check and after a full graph swap or restore. It reports `timeMs`, `slots`,
`inspected`, `repairs`, `deferred`, `indexed` and `verified`. A repair is an
attempt and may result in a hold. `inspected` counts the primary scan and
excludes the second pass in verification mode. Both counters and the
index are discarded on load. No phase depends on their previous values.

When a closed street cuts the only entrance to a small group of roads,
simple repair requests can share a reverse reachability check per
destination and vehicle permission mask. It walks incoming turns of the
current graph. An origin outside the fully explored set cannot reach that
destination. A nonzero `lastAccess.separated` counts these independent
search jobs, after requests with identical costs have been grouped. It
does not count vehicles. Each vehicle still receives its own hold.
The check retains at most 64 edges per group, including any internal
predecessors, and 256 groups per batch. A larger set uses the full
weighted search. Reopening the street creates a fresh batch, so cached
negatives cannot delay reconnection.

On reopening a road, many drivers may be able to reach the same destination
again. Different speed factors and caps can still make their best routes
different. For a large group of simple static searches, a reverse traversal
provides a lower bound on remaining cost and one feasible continuation.
Each driver prices that continuation independently to obtain an upper bound.
The forward search skips a branch only if its cost so far plus the lower
bound exceeds that upper bound. It retains the original numerical tie order
and the original per-edge costs. A failed bounded search retries without
the bound.

This applies to at most one shared destination and vehicle class per repair
batch, with at least 64 independent single-target searches. It excludes
active routing devices, nondefault modes, extra weights, zones, rail, loop
fallbacks, replacement entrances and mandatory stops. `lastAccess.bounded`
is present when the batch used this optimization and reports the number
of eligible searches it bounded. Neither coverage counter represents
saved travel time.

### Walking during an edit

For `live=True`, a vehicle turn ban can leave a pedestrian crossing
intact. Bind its actual approach, via and outgoing lanes and preserve
the occupied geometry, walking-area path and priority registration.
An unchanged internal ID alone cannot authorize moving a person. On an
ordinary sidewalk the router checks the directed remainder of the walk.
It retains a usable itinerary even if another path has become shorter.
It can replace a damaged suffix without dropping the original destination,
an intact platform or the preceding part of the walk.

If no legal connection remains, `waiting-path` keeps the walk stationary
on its surviving sidewalk. Its route ends at the hold and `destination`
still names the intended endpoint. The next applicable topology or
footway access change retries the walk. No per-tick search or automatic
arrival occurs. A later pedestrian leg can be held before it starts.
An initial submission without a path still returns `no-walking-route`.
When full publication performs foot searches, `demandMigration.walks`
reports counts of `searches`, `detours`, `waiting` and `resumed` legs. At
16 or more affected legs, weakly disconnected endpoint pairs can skip
Dijkstra (`separated`). The test uses the router's own arcs. A positive
connectivity test never substitutes for checking directed reachability.
Identical endpoint roads, offsets and walking speeds may share a search (`shared`).
Workers read the staged network. The owner installs legs in person and
stage order after the batch has joined. A removed final road with no
mandatory stop needs no search until it returns.
The frame keeps its name in `finalDestination`, with `reason` set to
`missing-destination` during that leg. A restored name must refer to the
same directed endpoints. A reused numerical slot never resumes a walk. Lane
permission transactions can also update the walking graph immediately.
Inspect `getMobilityFrame` after an edit for the current person states.

An occupied crossing cannot be erased or moved. Changes to occupied
walking-area geometry, a missing origin, mandatory stop or traversed road, a global
change of walking model during a walk, and repairs of timed or
non-interacting walks can still reject the transaction. Keep the old
network in use on rejection. The [checkpoint guide](STATE.md) describes
payload 17. [The mixed closure example](../examples/walk_closure.py)
follows a passenger through the wait, walk, ride and arrival.

For a roadside stop with explicit pedestrian access, live publication
also maps each access lane and its transfer geometry. The station and
access points must remain on their original, geometrically equivalent
lanes. Moving a platform or closing its declared pedestrian entrance
is rejected. A separate restriction farther along the walking itinerary
can still trigger a detour or wait. The [platform regression](../tests/test_platform_access.py)
compares replanning during access, waiting and riding with a fixed graph.

## Scope of ordinary publication

A full candidate always passes through the network converter or the native
network reader. When only ordinary speed limits differ and there is no
lane map, the engine keeps the live arrays, signal timers and detector
positions and updates the limits directly. This works during measurements
and vehicle transfers. Prefer a sparse limit batch when the rest of the
graph is already known to be identical. It avoids conversion, graph
construction and the scan over the whole vehicle population.

For structural changes the engine builds a separate graph in memory.
The following physical refusal rules describe the strict mode. See
[construction with traffic](#construction-with-traffic) for the opt-in exceptions.
A changed junction must have no committed vehicle, occupied internal
movement or approaching vehicle that cannot stop in time. A direct request
is rejected on conflict. The optional `drain` operation waits for its entry
roads to clear. The engine projects each vehicle's head by relative lane
length and checks the displacement limit, tail continuity, queue order and
following gaps. A vehicle already wider than the lane in the discrete
model can remain only on the same lane with identical geometry, longitudinal
and lateral position and no head displacement. Its receipt reports the
pre-existing excess in metres as `existingWidthExcess`. Narrowing the lane
or moving such a vehicle still fails. The engine filters distant pairs by the bounding rectangles of their
actual outlines before testing body overlap in two dimensions. A bridge can
therefore lead to a conservative refusal.

A vehicle approaching a merge can be committed to cross or known to
be waiting. Both registrations survive at an unchanged junction. The
first plan after publication reads them before it computes the next set.
Removing a vehicle at that boundary also removes its registrations.
A changed junction drops obsolete waiting requests after the commitment
and stopping-distance checks.

The engine preserves the current lane choice when the rest of the route,
its junctions and all the stored continuations survive unchanged. This
includes which of two equally good lanes a driver previously selected.
It rebinds lane references by ID even if the internal indices have changed.
A rebuilt route or an affected road triggers a new choice using the
occupancy of the staged queues. An unrelated change must leave later
trajectories intact, even when no car moved at the instant of publication.

Each fixed, actuated or delay-based signal must retain its ID, program, alternatives,
rules and controlled movements. Each signal index must still control the
same approach, target and turn. For actuated signals the candidate must
reproduce detector positions, served phases and bindings. The live phase,
clock, current lights, detection history and controller variables survive.
A delay-based controller retains its accumulated loss by vehicle only when
the entire detection area and binding are unchanged. Moving a loop or
changing a program rejects the replacement. A custom single-lane E2
must retain its physical interval, thresholds, vehicle types and lane.
A change to only the detector still goes through this check. Occupancy,
queue timers and recent E1 arrival-delay entries survive a compatible
replacement.

An embedded client can switch to a secondary fixed-time program, set
the lights manually or install a static program with a new or existing
ID before a replacement. Keep the original signal definitions in the
candidate. The simulator checks the original active and alternate
definitions, their order and the controlled movements, then carries the
client's active program and its current clock forward. A rewind reloads
the program in the checkpoint without changing which input definitions
are accepted. This does not extend to inactive actuated controllers.

A [fixed-time WAUT](ROAD_CONTROL.md#time-of-day-programs) remains part
of the episode when a compatible graph is published. The current program,
its inactive variants, pending GSP transitions and repeat clock remain
on their previous timeline. An automatic switch scheduled for the same
step runs after publication and the ordinary signal phase changes.

The engine can bridge a broken connection while retaining the route prefix,
destination, mandatory stops and via edges. An unreachable journey retries
after one simulation second. Future departures defer their retry until due.
An active timed stop must retain its lane and geometry.
A roadside bus stop with no passengers, pedestrian accesses or parking
can retain its occupied intervals and free position. The lane ID, edge,
index, geometry and permissions must agree. The station itself is defined
by the original additional file, so editing the road graph cannot move
the platform. A vehicle off the
road during a teleport must retain its virtual detector lane, the lane of
the last attempted reinsertion and a connected route. The two lanes can
differ on the same edge after a failed attempt. An expired implicit route named `!vehicleID` can be
retired when its owner has finished and no active or pending vehicle needs
it. Named routes, active histories and scheduled vehicles protect the edges
they reference under strict publication. See the
[construction rules](#replacing-or-removing-roads) for explicit replacements
and private detours.

A client can still assign a named route containing ordinary timed lane
or edge stops after unrelated road changes. Preserve the whole route,
including the order and permissions of the available lanes. An edge
stop uses the first lane that permits the new vehicle's class. A route
can protect a stop before its first assignment. Templates marked as
unsupported by the converter still block a structural update.

The structural path rejects networks or live states that require unsupported
migration, including persons, rail, parking, complex stops, active collision stops, triggered
departures, explicit jumps, continuous lane changes, long action steps,
active vehicle control, inactive actuated programs, [unsupported routing
configurations](#automatic-routing-and-disconnected-roads),
unsupported stop templates, the native `edgedata.csv` reporter and traffic
on bidirectional lanes. The checks are conservative and may reject an
edit far from the affected feature.

### Automatic routing and disconnected roads

Without `live=True` the complete-network API accepts a limited structural change during
ordinary road routing. Add or remove a disconnected component while
retaining the identities, geometry, attributes, lane order and junctions
of all surviving roads. For example, a trip from `A` to `D` via `B` can
keep running while a separate street `X` is introduced. Connecting `X`
to the existing junction at `B` changes that junction and fails this check.
Equivalent candidates and pure speed-limit updates retain their separate
fast paths. All existing occupancy, stop, map and subscription checks apply.

- File trips and the two-endpoint [TraCI demand case](TRACI.md#vehicle-control)
  can have pending and active vehicles at publication. A private route
  with otherwise default client control fields is supported. A forced
  speed or lane request still blocks structural publication.
- The candidate rebuilds the static router. It carries smoothed speeds
  and the entire sample history by edge ID, including after renumbering.
  New roads use the normal initial speed. Before the first observation
  the table remains uninitialized. A full candidate still requires memory
  for the new graph, the vehicles and any initialized speed history.
- Route definitions, earlier alternatives in vehicle route output and
  current choices retain their edge occurrences. The existing sample
  cursor, device clocks, vehicle slots, event queues and retry deadlines
  remain in effect. A detached publication never advances an insertion
  search or triggers an unrelated detour.
- Active routing still excludes changes to surviving roads, including a
  removed turn, an extra lane or a split. The construction overlap option
  leaves these routing restrictions in place. External weight tables,
  routing preferences, zones, variable signs and rerouters also block
  structural migration. With active routing or private client routes,
  separate turn or bicycle weights, random cost multipliers and
  priority-based weights are excluded. Even a single static query can use
  the numeric edge index or the network-wide priority range to price a road.

One reference difference affects mode 8. On a two-branch network with a
permanent `lane.setAllowed` restriction, SUMO 1.28.0 kept the restricted
branch in its plan and stopped at the entrance. psim2 used the open branch.
Both respected the actual access restriction. Modes 0 and 1 used the open
branch in both engines in that example.

## Keeping observations across a publication

The in-process client can keep its supported variable subscriptions.
The next simulation step resolves the subscriptions by ID in the new
network. Until that step the client still holds the previous sample.
A missing subscribed edge, lane or route rejects the edit, even for a
subscription whose start time is in the future. A lane subscription
cannot be redirected by a merge. Internal movements must also keep
their junction and road properties. Unsubscribe from an object before
removing it. Loading a state still clears the client subscriptions.

E1 loop passages, `SaveTLSProgram` and `SaveTLSSwitchStates` logs can cross an update without
a new reporting interval. Signals keep their controlled links and program.
The loop must remain on an unchanged lane, road and junction pair.
Vehicles already crossing it retain their entry times. The simulator
rebinds the loop by lane ID even if other roads changed its numeric index.
Keep the same detector definitions when loading a checkpoint.

XML `edgeData` and `laneData` reports keep the original interval start,
accumulated samples, counts, file and selection order. A repeated edge
in a selection stays repeated. The default selection covers all matching
roads **when the episode opens**. Added roads do not join that selection.
An explicit `edges` list lets you remove unrelated roads. The selected
roads, their lanes and both junctions must remain compatible. Deleting an
observed road, changing its geometry or merging its lanes rejects the edit.
A speed-only update still works. The native `edgedata.csv` output uses a
different accumulator and continues to block structural replacements.

## Attribute edits across graph changes

A permanent limit or permission edit is reapplied by lane ID. Keep the
owner edge, index and geometry fixed and supply either the original or
the effective attribute. A third value is a conflict. Strict publication
rejects a lane map in the presence of tracked overrides. Construction
can carry them across an unrelated merge. It still rejects a mapping
that redirects an edited lane or merges traffic onto it. Restore the
affected overrides first. Future file edits are rebound by ID
when the lane remains available. Pending work that cannot be mapped stops
publication. Sign controls and transient permissions have separate owners.

## Checkpoint after a publication

Use [checkpoints](STATE.md) with the same initial scene and the same
schedule on restart. The network-history record includes the graph,
last source and CRC32, published revision, overrides, historical departure
lane names, waiting vehicles, construction holds and pending requests.
The engine checks the scene, header, schedule and candidate contents
before installing any decoded state.

The launcher writes candidate names relative to the compiled plan's
directory. With the same converter, inputs and flags, a new
`PSIM2_CACHE_DIR` can regenerate the same content keys. A scheduled
restart resolves the published graph, the candidate held by a drain and
future networks against those keys, and verifies their stored checksums.
This does not embed the external source files in the checkpoint. A
different converter or changed rules can invalidate a plan.

Keep explicit lane maps at their original paths. Hand-written native plans,
older plans with absolute paths and in-process updates without a schedule
still need their referenced files. A missing or altered source is an error
when the same compiled input is unavailable.

Save previous receipt files under another name if you need the whole
history. A successful batch restart opens a new receipt log beginning
with the next event. Failed restore checks leave the previous log intact.
Graph updates cannot be combined with a time offset or reconstructed from
a plain SUMO snapshot. An in-process controller can save, publish, load
and query the restored revision. Re-read it after each rewind.

## Verification

Build both targets and run from the checkout with the pinned client installed.

```sh
make -C psim2 -j4 all inprocess
make -C psim2 check-network
python3 tests/test_live_roads.py -v
python3 tests/test_live_batches.py -v
python3 tests/test_city_traffic.py -v
python3 tests/test_sumo_launcher.py Launcher.test_routing_initial_weights_without_a_weight_file -v
python3 -m unittest discover -s tests -p 'test_net*.py' -v
python3 -m unittest discover -s tests -p 'test_speed_state.py' -v
python3 -m unittest discover -s tests -p 'test_preview_reuse.py' -v
python3 -m unittest discover -s tests -p 'test_physical_summary.py' -v
python3 -m unittest discover -s tests -p 'test_runtime_edits.py' -v
```

For just the routing cases run `python3 tests/test_network_routing.py -v`.
With SUMO 1.28.0 and `netgenerate` installed, the optional
`python3 tests/routing_grid.py` runs 792 trips on a generated grid.
It compares a one-thread control with four and six threads, each with
12 disconnected road changes. It checks every vehicle frame and the
departure and arrival sequences. The JSON includes the time spent in
the preview and publication calls. Background preparation, simulation
steps, frame transfer and rendering are outside that timing.
