# Native scenes and diagnostics

Run a native scene with `./psim2/psim2 scene.psim2 --threads 4 --seed 1 --out results/`
after creating the output directory. Use `python3 tools/psim2scen.py net.net.xml routes.rou.xml scene.psim2 --full-net`
to convert a SUMO network and routes directly. Omitting `--full-net` trims the network to the routes.
For a SUMO configuration and XML outputs use [the launcher](../README.md#run-a-sumo-configuration).

The native `--begin` and `--end` options take seconds. Use `--fcd` for per-step vehicle
and pedestrian positions and `--gzip` to compress them. Native tripinfo and summary
use CSV. The SUMO launcher uses a different lane-change schedule and XML writers.
For ordered comparisons use `--sumo-order` in the native engine or `--psim2.sumo-order`
in the launcher. See [option parsing](../psim2/options.cpp) for the complete native list.

Use `--edits FILE` to apply lane changes in speed or permissions between steps.
Each line contains time in seconds, operation, lane ID and new value.

```text
120 LANE_SPEED A0A1_0 8.33
300 LANE_PERMISSIONS A1A0_0 passenger,bicycle
```

## Diagnostic variables

The native engine reads these optional environment variables. Leave them unset for reproducible production runs. Presence enables a trace even when its value is empty, except where a value is specified.

| Variable | Effect | Implementation |
|---|---|---|
| PSIM2_DEBUG_TRIPS | Writes intermodal candidate costs to stderr | trips.cpp |
| PSIM2_FCD_PRECISION | Number of fractional digits for native CSV positions and speeds (default 2) | sim.cpp |
| PSIM2_TRACE_LC_ORDER | Writes the order of sublane manoeuvre candidates | sublane.cpp |
| PSIM_TRACE_BUILD | Writes loaded vehicle IDs and intended departure times | insert.cpp |
| PSIM_TRACE_DEADLOCK | Traces deadlock resolution during movement | move.cpp |
| PSIM_TRACE_RAIL | Traces railway departures blocked by a conflicting driveway | rail.cpp |
| PSIM_TRACE_RC | Traces rail-crossing signal logic | tls.cpp |
| PSIM_TRACE_RS | Selects a rail signal by ID and disables speculative evaluation for all rail signals | rail.cpp |
| PSIM_RS_SPEC | Allows speculative evaluation even with one thread or one active signal, subject to the normal exclusions | rail.cpp |

The last two variables change the evaluation path. Ordinary runs use the default scheduling and do not enable these diagnostics.


## Signal tokens in converted scenes

The converter marks the NETVERSION record with `TLS_ESCAPES`. In these files,
signal and program identifiers, signal parameter keys and values and signal
references use percent escapes for spaces, tabs, CR, LF and percent signs.
`%00` denotes an empty field and `%2D` a literal single hyphen. An unescaped
hyphen can still denote a missing signal on a connection. Scenes without the
marker keep literal percent signs. Regenerate converted files when exchanging
them with an older engine.
