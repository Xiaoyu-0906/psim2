# Engine development environment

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
