# Changelog

## 0.3-experimental

This release keeps trips and traffic signals consistent when occupied streets change. Read the [Berlin measurements](docs/BERLIN_BEST_V2.md) for the timings and the [upgrade guide](README.md#versions-and-checkpoints) before resuming a saved session. The [previous main](https://github.com/Xiaoyu-0906/psim2/tree/snapshot-before-v0.3) and [v0.2 release](https://github.com/Xiaoyu-0906/psim2/releases/tag/v0.2-experimental) remain available.

### Road and junction edits

- Keep the exit of a committed turn during a downstream edit. Preserve stop occurrences after a retry and keep vehicles on their final turn when a road behind them disappears.
- Preserve a required return to the destination after a lane closure. The current turn can already lead onto that road without completing the trip.
- Add and remove independent actuated lights in live mode. Match surviving signals by ID and carry generated loop observations by approach and physical location. Recheck detector occupancy across construction transfers.
- Reduce network preparation work when a junction has many conflicts or the editor deletes an early road. Keep reciprocal conflict indices, surviving road order, the ordering of new roads and duplicate checks.
- Retain eligible live traffic in place for equivalent publications and simple static speed changes. Keep physical receipts, revision checks and the first activation of live road work.

### Routing and recovery

- Share a shortest-path tree among eligible trips with the same start and cost profile. Preserve individual endpoint corrections, ordered stops and random costs. Bound and cancel pending city queries independently from dispatch.
- Avoid repeated city-wide searches when a closure isolates a destination. On reopening, bound eligible forward searches using the shared destination and each driver's own feasible cost. Keep that driver's route choice and arrival accounting.
- Use an optional reverse index for live permission edits. `--psim2.access-check verify` compares the affected slots, route sharing and deferrals with an exhaustive scan. `getRoadWorkState(includeAccess=True)` reports the last check separately from checkpoint state.
- Recheck permission changes during both ordinary gridlock transfers and construction reentry. Hold disconnected trips until a legal continuation exists. Retain future lane edits across graph replacement and preserve original route slots when a shared itinerary forks.
- Keep ordinary road routing devices on their periodic clock during a congestion teleport. A legal new continuation can permit reentry on a different lane. Keep planned jumps, parking and construction holds separate.
- Schedule each routing device once per weight snapshot, including sub-step periods. Preserve the next deadline, private route ownership and event ordering.
- Restore disconnected future trips under a new seed, clear removed holds, and protect short-track railway reversals and departure indices.

### Walking, public transport and display

- Repair a severed walking leg from a surviving sidewalk. Hold an active or upcoming walk until a later road or permission edit restores a route. Protect occupied crossings and preserve the boarding destination. Native payload 17 adds a sparse list of waiting stages, directions and missing terminal road names. Other live saves still use payload 16.
- Rebind intact pedestrian access lanes at roadside stops, including a passenger already transferring between the footway and platform. Preserve mandatory stops and reject moving their entrances.
- Keep boarding and alighting active during off-road stops. Validate fixed service lanes and platform access before publication. Align pedestrian departure and waiting clocks with nonzero starts, preserve implicit crossing paths and check positions after sidewalk shortening.
- Keep passenger and pedestrian interactions ordered while allowing independent vehicle ranges to run on workers.
- Use the actual sidewalk for elevated walk positions. Split the motion segment after a manual move and reject stale selected vehicle samples in the Python adapter.

### Comparisons and diagnostics

- Prepare matching Berlin BeST v2 morning or afternoon inputs with [bestwindow.py](tools/bestwindow.py). Keep the original bus services and stop locations and select cars by departure time.
- Mark incomplete seed comparisons as inconclusive, distinguish process and simulation timings, and count each waiting vehicle once in the native final report.

## 0.2-experimental

The [city interface](docs/CITY_TRAFFIC.md) and [live road policy](docs/NET_UPDATES.md#live-road-work) are opt-in.
The [previous main snapshot](https://github.com/Xiaoyu-0906/psim2/tree/snapshot-before-v0.2)
and the original [v0.1 release](https://github.com/Xiaoyu-0906/psim2/releases/tag/v0.1-experimental)
remain available. Keep a copy of old checkpoints before using payload 16.

### Parallel phases and reference comparisons

- Parallelize ordinary routing-device traffic in eligible ordered movement ranges. Keep withdrawal, conflict, inline routing, passenger, parking and railway barriers.
- Accumulate individual internal-lane costs in SUMO order. Grouping the costs of a split turn could change the chosen route on a symmetric grid.
- Add paired driver, bus, walker, passenger, rail and lamp checks and a reproducible 20-seed city comparison with separate reference-stream diagnostics.

- Preserve the order of roads with registrations at the same upcoming junction in grouped mode. A vehicle on another approach could otherwise merge before seeing a priority vehicle's new turn.

- Preserve active order across short upstream approaches in the grouped schedule. Reading a distant follower after it changed lane early could change both reported gaps and the time of the next maneuver.
- Batch newly active lane changers in reverse order before merging them into SUMO's active list. Keep the retained lane order through a road replacement and process each lane's detector buffer without a second copy.
- Add an opt-in grouped lane-change schedule with ordered movement, cross-worker restarts and a schedule check in checkpoint format 15. Count shared edges under oversized vehicles without enumerating all conflict pairs.
- Count only the caller in serial regions. Publish elapsed worker spans before completion and report serial time, occupied capacity and worker-count speedup separately.
- Reject simultaneous schedule selectors before opening outputs. Combining a single-stage and an ordered or level sweep could process the same lane twice.
- Use the current lane's reference stream for additional car-following draws. Follow BKerner creation order and preserve the global EIDM error sequence across movement ranges.
- Keep independent lane-change stages parallel when a shared vehicle requires another stage to run serially.
- Sample continuation ties on the current lane's reference stream. Preserve the draw sequence across discarded previews, rejected updates and parallel reroutes.
- Match creation-order routing equipment, rerouter choices and selected parking draws in the reference mode. Preserve the original departure order and private route slots.
- Add `tools/threadbench.py` for repeated worker scaling tests with output and workload comparisons.
- Execute independent movement ranges in the ordered worker mode, with serial barriers for priority conflicts and withdrawals. Keep shared random streams in lane order.
- Collect partial lane occupants in worker-private buffers and merge in running order for deterministic checkpoints. Reenable parallel lane changes when an oversized footprint clears. Narrow collision scans after independent discrete lane changes.
- Prepare eligible departure routes and best-lane choices on workers, with ordered admission and error reporting. Reuse lane scan buffers and check the lanes affected by new arrivals after a clean road collision scan.
- Add `--psim2.ordered-parallel` and optional `--psim2.reference-random`. Preserve lane stream assignments across graph edits and checkpoints. Add stepwise signal comparisons to `tools/sumotest.py`.

### Fixed demand

- Count tab-separated and indented vehicle records in both plain and gzip scenes before indexing ordered demand draws. Allocate the main network tables in that same sizing pass. Avoid temporary point lists and deep copies when loading static or replacement networks.
- Read `probabilities` on vehicle type distributions, combine repeated members and validate weights. Keep the earlier `probs` spelling as a fallback.
- Replay type draws in the SUMO loader's order for supported fixed demand under `--psim2.sumo-order`. Keep the existing sampler in ordinary parallel runs.

### Runtime road edits and trajectory output

- Add opt-in live road work and bounded circulation, stable routing keys, safe construction transfers, fixed signal replacement, blocked-trip recovery and native format 16.
- Batch simple departure and detour searches with identical inputs. Keep private route decisions for randomized costs and individual stop sequences. Refresh ordinary lane permissions on the next live step.
- Add an in-process city adapter for road plans, building entrances, bounded demand batches and activity snapshots of vehicles, walkers and public transport passengers. Keep active walks and stops protected when the graph changes.
- Name lanes independently of their profile index. Edit turn bindings, visibility, crosswalks and fixed signals. Reject stale signal layouts and unsupported active walking-area changes.
- Query road and bus itineraries without generating traffic. Dispatch fixed-path train services, query signal groups, rail occupancy and neighbouring vehicles, and read recent transfer events with an epoch and cursor.
- Use the ordinary average departure speed and a real waiting stage for runtime riders. Preserve the observed wait when resetting the congestion timer on reconnection.
- Keep a one-way return trip pending when its destination is behind the start and the circuit has been cut. Recheck the speed of a scheduled live departure after a limit changes.
- Return compiled lane key bindings only on a successful draft publication. Support summary-only journey repairs without changing the full receipt defaults of the direct API.
- Keep the two walking legs and the designated ride under one passenger ID. Use explicit platform accesses or walks on the station road.
- Initialize temporary routing buffers on the worker that uses them. Verify cleanup on exit in the parallel departure checks.
- Follow the reference generator for randomized intermodal costs and striping in ordered replay. Distinguish coordinate stops from route endpoints in map-matching diagnostics.
- Request selected vehicle and person activity at a particular frame boundary. Preserve off-camera neighbours and reject stale selections.
- Share reroutes from the same retired approach where driver profiles agree. Reuse the nearest follower check for a stationary homogeneous line inserted from an initially empty lane in position order.

- Keep ordinary routing devices, pending trips, private client routes and travel-time histories across full publications that add or remove disconnected roads. Preserve the original event order and validate routing tables on restart.
- Refresh affected routing permissions when a lane reopens, including routers created by a client query. Avoid rebuilding the road graph for each ordinary permission edit.
- Fall back to free-flow travel time when `--device.rerouting.init-with-loaded-weights` is set without any loaded weights. The first trip could previously crash during insertion.

- Check independent vehicle projections and remaining turns in bounded batches. Restore tails, apply repairs and report failures in demand order. Summary-only clients can also project independent lane queues concurrently.
- Keep a staged publication through the first vehicle frame and read-only map, pose, clock and signal queries. Read current lane polylines, or all active translations and reshapes, with a versioned in-process geometry snapshot.
- Include committed road displacements and tail-only changes in the optional native `--fcd-edit-events` stream. Keep the original CSV and transfer-only mode compatible.
- Stop superseded native reads between record batches. Allow an editor to abandon unpublished work via `discardNetworkPreparation`. Keep current conversion errors visible and retire drafts on revision changes.
- Allow bounded fixed-endpoint edits to flat lane polylines with `reshape`, `dryReshape` and `setLaneShapes`. Preserve longitudinal traffic and checkpoint original shapes in native revision 14.
- Support atomic `offsets` and `dryOffsets` batches and `setLaneOffsets` in a live session. Restore translated geometry and pending operations from native revision 13.
- Filter and encode large embedded frames on workers in ID order. Add `getVehicleFrameBytes` and reuse identical consecutive frame replies within one observation.
- Allow a bounded rigid translation of a compatible lane during construction even if a vehicle still references it after a teleport. Preserve separate detector and insertion lanes.
- Carry unrelated speed and access overrides through a construction lane map. Protect both the source and target of a remapping.
- Preload lane-change schedules, parallelize independent migration queries and release one retired graph in the background after opting into native preloading.
- Add explicit `build` and `dryBuild` construction policies. Track physical overlap by vehicle pair and retain observation breaks for moved tails.
- Support `precompileNetwork(..., native=True)` for detached native graph preparation. Validate source bytes, edge order, demand classes, revision and current traffic on the owner.
- Apply speed and access in one revision using `rules` or `setLaneRules`. Retain queued commands and construction contacts in native checkpoint revision 12.
- Allow a complete lane map for a newly named replacement road under construction. Find a detour before removing an optional future road on a private route, including for a pending departure. Recheck temporary contacts after each publication.

- Run fixed-time [WAUT schedules](docs/ROAD_CONTROL.md#time-of-day-programs) across live graph changes. Record actual color and program transitions with `SaveTLSSwitchStates`. Preserve these clocks and pending lane restorations in native checkpoint format 10.
- Preview and release tracked lane speed and permission changes with `dryRestore`, `restore` or `restoreLaneOverrides`. A subsequent graph update can remove a released lane subject to the existing migration checks.
- Reuse the signal detector checks in static preflight. Reject unknown native measurement kinds and incompatible XML roots before opening destinations.
- Parse clock-form start and end times in native runs. A value such as `15:0:0:0` previously stopped a run after 15 seconds.

- Add [network update plans](docs/NET_UPDATES.md) and the in-process calls `getNetworkRevision`, `setLaneSpeeds` and `publishNetwork`. Stage replacements before committing. Preserve compatible actuated signals, ongoing transfers and timed stops. Checkpoint pending updates, including holds at multiple entry roads, separately from ordinary format-3 saves.
- Add versioned batches for permanent road lane allow-lists, with preview, error rollback and scheduled restart. Use `setLanePermissions` or a plan containing `dryAccess` and `access`.
- Keep all 33 vehicle-class bits when planning continuations and checking lane changes. The previous 32-bit local variables caused `custom1` and `custom2` to miss a required lane change.
- Keep an existing width deficit only for an unchanged vehicle pose and lane. Report it in the migration receipt. Flush transfer events before a sampled FCD frame reaches a FIFO reader.
- Retain waiting as well as passing registrations at unchanged merges. Rebind the vehicle's link references so an immediate removal can release them.
- Preserve lane choices, queue lengths and blocked-vehicle state on untouched roads. An unrelated network edit could redraw an earlier choice or forget a queue inside an intersection.
- Add TraCI lane permission queries, lane and edge permission setters and edge speed changes. Refresh affected road permissions and predecessor lane choices without rebuilding the parallel schedule. Recompute braking bounds only on lanes whose speed changes.
- Make `tools/editcheck.py` restore the actual lane speed and full permission list reported by SUMO, and verify each command by reading it back.
- Resolve edits after restoring the graph. Preserve repeated values in a same-time batch and keep variable speed sign ownership after the input is expanded.
- Reject malformed native edit records with a line number, including nonfinite speeds, trailing junk and missing permissions. A zero speed remains valid.
- Provide the local C declarations and a C++ example that checks owner access, edits and frame continuity through the shared library.
- Allow a local vehicle frame to select a rectangle before sorting and serializing its rows.
- Add a one-call embedded vehicle frame. Preserve local continuity across ordinary steps and signal breaks across transfers, parking, displaced vehicles and rewinds.
- Support `--device.fcd.begin` and `--device.fcd.period` for trajectory sampling. Batch native FCD writes and reuse the vehicle ID order on dense frames. The opt-in native `--fcd-events` sidecar reports transfers without changing the CSV layout.
- Reject invalid controller periods while staging, before switching or using the cycle clock. Protect plans, network files and lane maps from conflicting output paths. Reuse candidate conversion within a schedule.
- Keep ordinary named route stop templates available to later client assignments when their roads survive unchanged.
- Check signal inputs against the initial episode while retaining a client’s current static program, phase and clock across compatible road changes.
- Preserve an occupied roadside bus stop on an unchanged road. Keep both the detector lane and the lane of a failed re-entry attempt during a transfer.
- Add `vehicle.getNextLinks`, `lane.getLinkNumber` and `lane.getLinks`. Honor explicit runner paths in a relocated SUMO test suite. Use `--expect-count` to detect missing tests.
- Guard thread pool chunk sizes and avoid signed overflow on a final claim near the integer limit. Keep the existing scheduling and worker-completion strategy.
- Keep original input paths available to client and periodic saves. Reject separate native writers that resolve to a single file.
- Protect original XML inputs and checkpoints from aliased outputs. Check native close errors and mark interrupted XML reports as partial.
- Track actual header dependencies in the native, shared and ThreadSanitizer builds.
- Size replacement tables from the current graph and build validation messages only when a check fails.
- Read road blocks in live order and buffer only out-of-order or new entries. Stop obsolete in-process requests before converting candidate XML.
- Let an embedded client precompile a road file in its own thread pool. Only the owner thread can preview or publish a change. Recheck the input at publication.
- Reuse a successful preview at the same simulation boundary after comparing the source bytes and settings. A checkpoint load, a step or a TraCI command outside the [view query list](docs/INPROCESS.md#reading-the-live-map) discards the plan.
- Preserve the open XML reporting interval for selected unchanged lanes and edges across renumbering and checkpoint restore.
- Retain variable subscriptions to surviving objects, E1 passages on unchanged roads and signal program recordings. Reject the removal of a subscribed target and validate the loop index when restoring a checkpoint.
- Count visible vehicle IDs without sorting the loaded population. Filter by current state before sorting the ID list.
- Build the lane-change dependency levels iteratively and reuse the neighborhood workspace. Keep the depth-first cycle rule and first-discovery order, even on long connected corridors.
- Rebuild client vehicle visibility and future flow counts when loading a compatible batch image. Keep route names, waiting history and inactive traffic programs available.
- Resume scheduled road updates after regenerating the launcher cache in a different directory. Rebind only known input keys from a matching plan and check the published and pending file contents again.
- Carry the initial episode's additional traffic light programs, detectors and class-specific limits into candidate conversion. Distinguish identical network XML loaded under different rules in the cache.
- Offer `includePhysicalDetails=False` on in-process publications. Keep the migration checks and demand diagnostics while returning physical counts and peak displacement.
- Format the detailed vehicle and gap rows without per-field locale conversion. Preserve full double precision and escaped identifiers.
- Stream native vehicle CSV through `--fcd-stdout`. Opt into a bounded I/O queue with `--fcd-buffered`. A failed write stops the run.
- Keep fractional event times and long identifiers in native reports. Reject positive reporting periods that round to zero and honor a disabled summary when resuming.
- Serialize native and XML vehicle positions in bounded batches, preserving the order of vehicles and their riders.

### Additional signal and collision state

- Apply compatible single-lane, type-only calibrators at the entry clock used by SUMO. Keep calibrated vehicles across checkpoints and protect controlled edges during construction.
- Add built-in [delay-based controllers and timed collision stops](docs/ROAD_CONTROL.md). Preserve the extra timing records in native checkpoints while keeping ordinary archives compatible.
- Read single-lane E2 observations for actuated and delay-based signals. Support arrival-delay conditions on E1 and E2 detectors and preserve their history in format-8 checkpoints.
- Check departure permissions before invoking the routing device. A specified closed lane must not silently defer a trip until reopening. Preserve automatic placement with transient routing permissions.
- Register the rear of an inserted vehicle before the next departure in the same step. On a very short road the rear can still obstruct a conflicting movement in the previous junction. This correction can change departure speeds and subsequent trip times.

### Model corrections

Native rail profiles require finite numeric values, at least two
distinct speed points per table and a complete power/traction pair
when either parameter is given. Errors identify the missing field
and include the train type for missing custom curves.

Vehicle positions were compared with SUMO 1.28.0 second by second while both programs drew the same random numbers. The comparison led to the following corrections. Most of them concern particular road layouts, settings or car-following models.

- Junctions: use SUMO's order of turning directions when vehicles from the same street meet, and look at the roundabout a vehicle is in instead of the street before it. Consider oncoming vehicles on lanes that both directions use. Order vehicles at all-way stops whose lights are off, and allow the lane changes that SUMO allows there. Apply `jmExtraGap`, `jmAdvance` and the stop line offsets of lanes and edges.
- Insertion: check the arrival speed, an unsafe junction behind the end of the route and slower lanes ahead. Restore the lateral state of a vehicle that returns after a teleport and keep its gap to the vehicle behind.
- Lane changes: apply the acceleration lane rule, `lcContRight`, `lcSigma` and negative `lcCooperativeSpeed`. Show a vehicle whose rear is still inside a junction to its new neighbors at once. Pass on the space that a blocked vehicle needs in the same step. Order vehicles that enter a lane in the same second by their rear ends. Mirror lane permissions and turning radii in left-hand networks. Let a vehicle finish a continuous change before the neighboring lane ends.
- Sublane model: reserve the target lane when drivers react less often than the time step. Ignore negative advised speeds. Use the heading of vehicles that move sideways.
- Car-following: correct the slope in KraussPS and the behavior of Daniel1, KraussOrig1, SmartSK, BKerner, EIDM, ACC and CACC when vehicles overlap, stand still or have a changing leader.
- Rerouting: take the stops of the new route, use the latest travel times at the first rerouting and notice rerouters on edges that a vehicle passes within one step. Keep a lane closed until the last of several overlapping closings ends, and replan the vehicles that a closing affects.
- Pedestrians: judge vehicles by their lateral position and cross without priority only when vehicles leave enough time. Vehicles yield to pedestrians according to their own lateral position.
- Rail: reverse a train at the end of the line in the same step as SUMO.
- Bus stops: respect stops that vehicles may not pass on the right.
- Inputs that had been skipped without a message: `routeDistribution`, and `timeToTeleport` and `timeToTeleportBidi` of a vehicle type.

### Traffic lights

- Run the complete actuated logic of SUMO: conditions, assignments and functions, `earlyTarget` and `finalTarget`, several possible next phases, coordination, minimum and maximum green times of single links, detectors of additional files and the jam threshold. Lane-area detectors and arrival delays in conditions are reported as errors.
- Let the program that a client replaced run on in the background, so that `setProgram` returns to its current phase. Add `getSpentDuration` and `getPhaseName`.

### Messages

- Stop with SUMO's message when the route of a departing vehicle is not connected or uses an edge closed to it. Previously the vehicle waited at the gap until it was teleported. `--ignore-route-errors` keeps that behavior.
- Report vehicle devices that psim2 lacks instead of ignoring them. Warn about roads that both directions share, overtaking on the opposite side and rerouters for walking persons. Repeat the messages of the conversion at every run, also when the converted scene comes from the cache.
- Write persons and containers in the FCD output in SUMO's order.

### Compatibility checks

- Report an occupied TraCI port with the SUMO error description, the operating system's error text and the local address and port.
- Report failed TraCI commands on the TCP server's standard error stream, including the command ID and client diagnostic. Match the distinct unknown vehicle messages for reads and writes.
- Report the unavailable CC car-following model during configuration checks and conversion. Previously the check succeeded and the engine rejected the model at startup.

### Checkpoints

- Apply the settings of the run that loads a state, including `--seed` and `--edits`. Report settings that cannot change at that point. Raise the size limit from 512 to 2047 MiB, which is enough for the whole of Berlin.
- Preserve redefined defaults, speed distributions, model settings, waiting and lane-change history, trip measurements and route flags in SUMO snapshots. Keep motion values at high precision unless rounding was requested. Exclude per-worker scratch lists from native saves.

- Save and load microscopic state on the command line and through the simulation domain in both TraCI transports. See [checkpoints](docs/STATE.md) for the SUMO snapshot subset, required input identity and output boundaries.
- Select ballistic integration for a declared long action interval even if that type has no vehicle yet. Respect an explicit false setting through the launcher.

### Running SUMO scenarios

- Write the stop index for TraCI stops scheduled after departure when a route skips earlier visits to the same edge.
- Support disconnected insertion and replacement of timed TraCI stops. Report both ends of a scheduled jump to TraCI.
- Use the separate waiting limit for disconnected successors and report gridlock and teleport completion warnings in SUMO mode.
- Start measuring routing weights on an aggregated route query. TraCI mode 4 uses available weights without initializing them. Allow mode 8 for routing with original edge permissions.
- Honor the TraCI speed mode priority override when approaching minor links inside a junction. Previously vehicles could still slow down at the visibility threshold.
- Route to and from inserted or replacement stops. Reject unreachable stops before modifying the schedule or a shared route.
- Accept timed on-route bus stops in TraCI, validate indexed stops and include dynamic lane and bus stops in vehicle route output.
- Run `.sumocfg` files or network and demand files with `psim2-sumo`. The launcher handles configuration-relative paths, command-line overrides, additive lists, additional-file includes and a shared conversion cache.
- Check a scenario before running it, or scan a directory of configurations. Diagnostics identify unsupported devices, output conflicts, duplicate loops, missing inputs and incompatible options. Time windows and conflicting lane-change settings are checked before conversion. Strict mode rejects taxi dispatch and demand controls that would change traffic if omitted.
- Connect one local TraCI API 22 client. Read traffic and E1 loop variables, subscribe to changes and control fixed-time signals. An optional in-process Python adapter shares the same engine and command handlers.
- Preserve whitespace and literal percent signs in signal and program identifiers and signal parameters, including in rail constraints. Previously generated scenes retain their original token interpretation.
- Control ordinary road vehicles from either TraCI transport. Set speeds, accelerations, lane requests, routes, stops, compatible types and metadata. Add named routes and vehicles, remove vehicles, and query leaders, distances and upcoming signals. See [supported combinations and numeric limits](docs/TRACI.md).
- Allow a zero speed factor for running vehicles and report emergency braking in TraCI sessions. Preserve ordinary timed stops when adding a vehicle or assigning a named route. Omit unused types with unavailable models while reporting invalid parameters on supported types.
- Reject reroutes whose combined travel and waiting time exceeds the millisecond clock. Preserve the previous route and stops on failure.
- Use `make install PREFIX=...` to install the executable, converter and launcher. The signal example demonstrates both the client and the file interface.

### Measurements and comparisons

- Write SUMO XML and gzip tripinfo, FCD, summaries, vehicle routes, completed stops, discrete lane changes, person summaries and simulation statistics. Keep native CSV output available.
- Include vehicle acceleration in XML FCD with `--fcd-output.acceleration` for discrete lane changes.
- Collect E1 vehicle intervals, edgeData and laneData, including travel times for `duaIterate.py`. Account for short lanes, long vehicles and releases after collisions and teleports.
- Record displayed signal programs with `SaveTLSProgram`. Accept zero-duration TraCI phases and reject cycles that cannot advance time.
- Compare fixed-demand trips on generated grids with `randomdiff.py`. Compare repeated stochastic runs, confidence intervals, network measures and local observations with `statcheck`.

### Changes that can affect results

- Apply TraCI lane requests between driver action steps in discrete mode. Short commands could previously expire without taking effect.
- Make a lane change visible to following vehicles on the same edge during merge checks. This can change individual lane choices, braking and trip times.
- Track read-ahead separately for each route file, including files with flows. A later flow no longer changes the priority of earlier explicit departures. Count vehicles read beyond the simulation horizon in summary `loaded` and count flow vehicles when due. Report simultaneous ordinary arrivals in internal vehicle order in SUMO mode.
- Retain absolute departures and signal offsets after a late start. Correct scaled flow counts, equal-time bursts, triggered riders and the final state of waiting passengers. Preserve stop metadata, route exit times and millisecond timestamps.
- Apply vehicle impatience, junction clearance and rerouter waiting thresholds over the configured window. Honor red and yellow crossing exceptions, class-specific speed limits, emergency braking rates and bidirectional teleport timeouts.
- Refresh lane choices after road closures, preserve legacy lane indices and handle internal junctions with internal links disabled. Correct indirect turns, opposing sublane leaders, missing sidewalks and braking losses at ballistic stops.
- Order neighboring lane changers by active-lane priority in SUMO mode. Keep native scheduling available. Serialize overlapping lane changes and small steps, and propagate worker exceptions to the caller.

## 0.1-experimental

- Introduced the native C++17 simulator, scene converter and CSV output for road traffic, pedestrians, public transport and rail.
- Added per-step parallel scheduling, scheduled lane edits and comparison tools for SUMO networks.
