# Checkpoints and SUMO 1.28 snapshots

From the repository root after building, use a different output directory or new
file names for each segment. Both commands below use the same input configuration.

```sh
tools/psim2-sumo -c examples/signal/scene.sumocfg --save-state.times 6,15 --save-state.files six.xml,fifteen.xml.gz --fcd-output full.xml
tools/psim2-sumo -c examples/signal/scene.sumocfg --load-state six.xml --threads 4 --fcd-output tail.xml
```

The native binary accepts the same checkpoint options after a converted scene.
With an open TCP or in-process session, call
`traci.simulation.saveState("episode.xml.gz")` and
`traci.simulation.loadState("episode.xml.gz")` between steps. Loading clears
subscriptions and last-step notifications. Subscribe again after resetting.
A failed decode leaves the current episode in place. A reset keeps open streams.
It cannot undo output already written to a file.

The launcher passes the original scenario input paths to the native
checkpoint writer for interactive and scheduled saves. This also protects
included additional files and the XML and lane maps referenced by a batch
plan. The check runs when a destination becomes known, including for
periodic filenames. Different paths to the same existing file can
conflict. Do not reuse a live application's unscheduled draft files as
save destinations. The engine only sees their compiled replacements.

## Opening a batch checkpoint in a client

A native checkpoint can be read from an embedded or TCP session using
the same compiled scene and compatible settings. The reader rebuilds
the vehicle ID index from the saved demand cursors. It distinguishes
future file departures from loaded vehicles waiting for insertion, and
counts a future flow until its final vehicle is built. Restoring does
not generate another load notification. A named route and its stop plan
must already be present in the original input scene.

The launcher may retain more named demand for an interactive session
than for a batch run. Different scene fingerprints still fail. New
scheduled batch saves retain the waiting intervals used for client
queries. When an older batch image only contains per-vehicle interval
ages, the reader uses those ages at the saved clock.

## Network updates

Ordinary runs use native format 3. Recording [network updates](NET_UPDATES.md)
without extended signal or collision state uses format 4. This includes an embedded session that has changed a permanent
lane attribute. Keep the original scene and schedule for a restart.
[Rebuilding a launcher cache](NET_UPDATES.md#checkpoint-after-a-publication)
requires the same candidate inputs and converter. Explicit lane maps and
in-process source files must remain available. The older experimental network prototype used a different
layout under the number 3. Its network images cannot be loaded here.

After a [disconnected road change](NET_UPDATES.md#automatic-routing-and-disconnected-roads),
the existing checkpoint fields preserve the current router, edge speed
history, adaptation cursor, pending departures and periodic route events.
Restore checks table sizes, the history cursor and routing event vehicle
indices before installing the decoded simulation. The checkpoint format
number is unchanged by this feature.

The engine selects an extended record for [additional controller state](ROAD_CONTROL.md)
or pending permissions in the road update plan. Each extended record carries
its own network-history flag.

| Format | Extra state |
|---|---|
| 5 | Collision duration, stop markers and immunity clocks |
| 6 | Delay detectors, their range, current occupants and accumulated loss |
| 7 | Both sets of data |
| 8 | Custom E2 signal observations or E1 arrival-delay history, with flags for optional collision and delay clocks |
| 9 | Pending `access` or `dryAccess` requests with per-lane class lists, together with any active signal and collision state |
| 10 | WAUT clocks and pending GSP transitions, a reported switch time that differs from the event clock, previous `SaveTLSSwitchStates` values or future `restore` and `dryRestore` requests, together with earlier controller and road state |
| 11 | Reference random stream state and lane assignments |
| 12 | Construction contacts and pending construction or combined lane rules |
| 13 | Lane translations and their original shapes, or pending translations |
| 14 | Fixed-endpoint road curves and their original points, or pending reshapes |
| 15 | Grouped lane-change schedule, followed by the compatible payload revision and its state |
| 16 | Active or scheduled live road work, stable routing keys, dormant templates, waits, reconnection times, interrupted itineraries, relocation counts, prior signal definitions and lane random streams |
| 17 | Payload 16 plus held pedestrian stages, directions and any retired final walking destination ID. Only used when an active or future walk is disconnected. |

The grouped wrapper can carry payload 16 or 17. v0.2 only understands
the former. A held leg keeps a connected prefix and a separate destination.
The native decoder checks ownership, direction, pose and stage before
installing the candidate. The public SUMO transportable writer rejects a
held walk. Save the native state without `--save-state.transportables`.
The route incidence index and performance counters are derived data. If an
access check was due when saving, the first check after restore is exhaustive.

A reader predating live road work cannot resume such a checkpoint. The ordinary formats
remain available without this policy. Restore rebinds the walking router
and its scratch storage to the decoded network. Use the native checkpoint
for interrupted trips. A plain SUMO snapshot cannot express the work-site
holds. Save the host's entrance table and unsent tasks separately, and
recreate the host queue after the session epoch changes.

An embedded transfer cursor is part of an observation session. The recent
event buffer and frame continuity counters start over on load. The vehicle
and person state, committed route and remaining stops are saved. Capture
any required event history outside the simulator before a rewind. A
reconnected car retains its true waiting time and the point from which
the new congestion timeout runs.

After the last permission request has run, the permanent changes fit the
existing network ledger. Later saves use the format required by the remaining
state. Use the same scene and detector definitions for format 10.
Rewinding the signal recorder preserves the last emitted colors and program,
so the first resumed step only writes a row if there is a change. A WAUT
schedule requires native checkpoints without a time offset. Older readers
reject formats above the maximum they implement.

Reopening a checkpoint uses the saved collision duration and detector range.
If either setting was active, an explicitly conflicting value fails.
Timing data belongs to the native image and is not exchanged through the
public SUMO snapshot.

A native `--edits` file supplied on restart resolves lane names against
the restored graph. Earlier events are skipped. The engine compares ordered
same-time batches with the saved queue. Re-reading an existing batch leaves
it in place. A new batch runs after the saved commands at that time, including
repeated assignments such as 2, 8, 2 m/s.

## Scheduling and restart

- A named time is the start of the step before its events. Use comma-separated
  `--save-state.times` and optionally an equal number of `--save-state.files`.
  The end boundary is excluded. Times must fall on actual steps.
- `--save-state.period` writes on multiples of a positive period including
  zero. `--save-state.period.keep N` retains the last N periodic files
  created by this process for N positive. Use a dedicated prefix to avoid
  collisions. Defaults for `--save-state.prefix` and `--save-state.suffix`
  produce names such as `state_0.00.xml.gz`. A .gz suffix selects gzip.
- `--load-state` restores the clock. For ordinary road traffic
  `--load-state.remove-vehicles id1,id2` removes pending or moving vehicles.
  Removing a held ordinary vehicle also removes its outstanding road-work
  request. On a seed change, an unbuilt flow whose destination was removed
  waits for that destination to return before resolving the arrival position.
  `--load-state.offset S` subtracts seconds from supported event times. With an
  explicit offset, set `--begin` to choose the new origin. These are edits to
  the initial load. They are outside the exact replay guarantee. Avoid offsets
  with devices, rail, persons, controls, transfers and adaptive signals.
- Keep the converted scene, integration settings, measurements and enabled
  outputs the same. Pending demand, controls, model state, road and signal
  state, detector windows and cumulative metrics are restored.
- Settings given to the loading run hold, as in SUMO: the seed, the teleport
  and jam times, impatience, collision handling and the insertion limits.
  Settings that are not given come from the saved run, so the same command
  continues it exactly. Another `--seed` starts a different future at the
  loaded moment: driving behavior is drawn anew, and vehicles that are not
  built yet draw a new speed factor and arrival place. The demand itself
  (types, routes, departure times, pedestrians) stays as the saved run drew
  it. A state saved with `--save-state.rng` keeps its random numbers.
  Other settings that differ, such as the lateral resolution, the
  lane-change schedule or the rerouting device, stop the run with a message.
- Loading the same state again within one session repeats the same future.
  SUMO continues its generators from load to load unless `--save-state.rng`
  is set, so its episodes differ. Start runs with different seeds to vary them.
  File paths, end time, process, threads, locks and stream handles belong
  to the receiving run. A new file has its own header and closing tags.
  Compare streamed rows from the checkpoint forward, including the next
  completed interval. Compare tables buffered until shutdown as a whole.
  Wall time, worker counters and log messages are diagnostic.
- Use trusted local files from the same build and scalar ABI. The XML holds
  processing instructions with a checked header and a compressed typed
  record. Do not strip these or edit the XML projection to change native
  state. CRC32 detects mismatched inputs but provides no authentication.
  The uncompressed record and the XML may each take up to 2047 MiB.
  Saving needs temporary memory and a writable directory for atomic rename.
  Extend state_fields.inc and bump the archive revision when changing the
  persisted schema. Include a cross-process cut in the regression tests.

## Construction and combined rules

Revision 14 adds pending `reshape` and `dryReshape` operations and the
original curves of reshaped lanes. Both shapes must have the same
endpoints and the restored projection must agree with the current
curve. The same lane cannot also have an active translation. Once
all such edits and pending operations are gone, older formats are
selected according to the remaining state.

Revision 13 stores pending `offsets` and `dryOffsets` requests and the
original points and XY shifts for each translated lane. Restore checks
the saved shape against those points and shifts. Once all shifts are
zero and no more translations are queued, the next checkpoint uses
the earliest compatible format selected for the remaining features.

Revision 12 supports pending `build`, `dryBuild`, `rules` and `dryRules`
requests and temporary vehicle pairs touching after construction. It
also records whether the reference random streams are present. Once
those requests and contacts are gone, a new cut can use an older
compatible schema. Background graph drafts and preview results are
transient. A rewind creates a fresh vehicle-frame epoch.

## Grouped lane changes

Only `--psim2.grouped-parallel` writes revision 15. Supply the same
schedule when reopening it. The payload can contain any combination
of vehicle, road, signal and random state already supported by an
earlier revision. A grouped session rejects a checkpoint made with
another schedule and vice versa. Worker count can change at restart.

## Reference random streams

With `--psim2.reference-random`, native checkpoints store the parsing,
departure and 64 driving generators plus the lane-to-stream assignments.
The extension starts at archive revision 11. Use the same reference
random setting, seed and converted demand when loading. The ordered
worker schedules can resume a cut with a different worker count. A plain SUMO
state lacks the native stream assignments and cannot initialize this mode.

Replay includes the global draws for BKerner creation and EIDM error
updates. BKerner flow members receive their initial draws when they are
built. Reference runs from older builds can reach different trajectories
after a model changes which generator it consumes. Keep the engine
revision with the checkpoint for exact comparisons.

## SUMO interchange

SUMO can read the public micro snapshot in the same file. For the reverse
direction load a SUMO snapshot with its matching network and ordinary road
types. The supported subset is explicit routes, lane occupancy, positions,
speeds, pending vehicles already in the snapshot and fixed-time signals.
Supply future demand separately when it is absent from a SUMO snapshot.
When continuing a psim2 snapshot in SUMO, supply the same network and demand
for departures outside the route loader horizon. Request `--tripinfo-output`
on both runs to carry the trip device history across the cut.

The XML includes concrete type definitions, including redefined defaults.
A type's speed-factor distribution governs later draws. A vehicle's sampled
speed factor governs that vehicle. Both are needed. The converter retains
type options and explicit vehicle attribute bits in TYPE and VOPT records.
Reconvert old inputs to pick these up. Keep the original scene when opening
an existing native checkpoint, since converting again can change its CRC.
Older scenes and client-created vehicles cannot always distinguish an
omitted attribute from an explicit default. Partition scratch lists are
rebuilt locally and are excluded from new native records.

An explicit `--save-state.precision` (0 to 17) rounds motion fields, with
at least four decimal places for the sampled speed factor. Otherwise the
writer keeps 17 decimal places for positions, speeds and cumulative motion
values. Two places, the default for other formatted quantities, can change
a later step or the rounded trip total. Type settings and trip device data
use separate precision. The native record keeps binary precision.
`--save-state.rng` exposes the
counter seed. SUMO random generator streams are not interchangeable.

Two SUMO 1.28 type options need special handling. Its lane-change reader
accepts `lcExperimental1` even though the bundled schema omits it. Files
using that attribute do not reference the schema and require a reader
that accepts such documents. Its junction model parser ignores
`jmStoplineCrossingGap`. The value is preserved as a generic parameter,
but SUMO uses its 1 m default. The exporter warns for a different gap.

The public projection cannot reproduce all model-specific fields, route
history, controls, flows, transfers, arbitrary stops, distribution or device
state, actuated programs, people or trains. In particular, do not infer
equivalent stochastic trajectories from matching vehicle IDs. Native records
include persons and rail state. Use `--save-state.transportables` for
simple walking and waiting plans. Explicit XML export rejects containers,
rides, access, unresolved trips and station plans. Use `--save-state.constraints` for rail
precedence rules. Occupied driveways, approaches at rail signals and passed-train tracker records do not require the flag.
These optional fields do not imply complete public rail or pedestrian
recovery. Omit both flags for native recovery.

## Export checks

Run `python3 tests/test_state_export.py -v` after building with SUMO 1.28 on
PATH. For the external 6 by 6 regression, run
`python3 tests/state_grid.py /path/to/repro -v` with `grid6.net.xml`,
`det.rou.xml` and `car.rou.xml` in that directory. The tests compare every
trip attribute and each time, vehicle ID, lane, position and speed from the
cut, using the same deterministic driving parameters and update order.
