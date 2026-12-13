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
  `--load-state.offset S` subtracts seconds from supported event times. With an
  explicit offset, set `--begin` to choose the new origin. These are edits to
  the initial load. They are outside the exact replay guarantee. Avoid offsets
  with devices, rail, persons, controls, transfers and adaptive signals.
- Keep the converted scene, integration settings, measurements and enabled
  outputs the same. The seed, pending demand, controls, model state, road
  and signal state, detector windows and cumulative metrics are restored.
  File paths, end time, process, threads, locks and stream handles belong
  to the receiving run. A new file has its own header and closing tags.
  Compare streamed rows from the checkpoint forward, including the next
  completed interval. Compare tables buffered until shutdown as a whole.
  Wall time, worker counters and log messages are diagnostic.
- Use trusted local files from the same build and scalar ABI. The XML holds
  processing instructions with a checked header and a compressed typed
  record. Do not strip these or edit the XML projection to change native
  state. CRC32 detects mismatched inputs but provides no authentication.
  The uncompressed record limit is 512 MiB and the XML limit is 768 MiB.
  Saving needs temporary memory and a writable directory for atomic rename.
  Extend state_fields.inc and bump the archive revision when changing the
  persisted schema. Include a cross-process cut in the regression tests.

## SUMO interchange

SUMO can read the public micro snapshot in the same file. For the reverse
direction load a SUMO snapshot with its matching network and ordinary road
types. The supported subset is explicit routes, lane occupancy, positions,
speeds, pending vehicles already in the snapshot and fixed-time signals.
Supply future demand separately when it is absent from a SUMO snapshot.
Use `--save-state.precision` (0 to 17, default 2) for XML numeric fields.
The native record keeps binary precision. `--save-state.rng` exposes the
counter seed. SUMO random generator streams are not interchangeable.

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
