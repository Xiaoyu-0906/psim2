# Lane changes and lateral motion

For a conventional lane-based network, use the default discrete LC2013
changes. The [lane-change XML output](SUMO_OUTPUTS.md) covers this mode.

| Setting | What changes |
|---|---|
| `--lanechange.duration` above zero | LC2013 moves a vehicle across the boundary over several steps. The body can occupy both lanes while the primary lane changes. |
| `--lateral-resolution` above zero | The SL2015 model uses lateral positions and several leader and follower slots across the lane. Vehicle width, lateral gaps and alignment affect each decision. |

Choose one of these alternatives. An explicit LC2013 vehicle type is
incompatible with positive lateral resolution. For lateral position traces
use FCD. Continuous and sublane maneuvers cannot be exported with
`--lanechange-output`.

Both modes track the portion of a vehicle that overlaps the next lane
and the lanes under its tail. A long vehicle can span several short edges.
If two lane changers in the same parallel stage could both move it, the
engine processes that step's lane changes serially. This keeps the same
ordering for different thread counts within one schedule.

## Comparison with SUMO

SL2015 support is partial. Maneuver reservations, merges near a lane end
and transitions between different lane widths can change both the timing
of a lane change and the number of vehicles that finish. At a merge, a
follower on the same edge sees the leader's updated junction registration.
Other edges in the same stage see the previous registrations until the
stage completes. Check local throughput and queues before
using these modes for capacity estimates. Passing in an opposing lane and
two-way left-turn lanes are unsupported.

The main implementations are `psim2/lc.cpp` and `lc.hpp` for LC2013,
`sublane.cpp` for SL2015, `lateral.cpp` for overlapping lanes and
`leaderinfo.cpp` for lateral leader searches. They follow the corresponding
Eclipse SUMO 1.28.0 models listed in [NOTICE](../NOTICE).
