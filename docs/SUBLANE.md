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
engine runs that stage serially. Other stages keep their worker schedule
and wait for publication of the preceding stage. The whole step uses
serial lane changes when the vehicle or its shadow extends across more
than 12 upstream lanes. Both paths keep the ordering within one schedule.

## Comparison with SUMO

Both models were checked against SUMO's own test cases with the same random
numbers and the same order of lane changes. Vehicle positions agreed, apart
from cases that need an unsupported feature: passing in an opposing lane,
road lanes that both directions share (such as two-way left-turn lanes) and
`--collision.stoptime`. In one further case a rounding difference in the last
digit decided a lane change.

An ordinary run draws other random numbers and changes lanes on several edges
at a time. At a merge, a follower on the same edge sees the leader's updated
junction registration. Other edges in the same stage see the previous
registrations until the stage completes. Check local throughput and queues
before using these modes for capacity estimates.

The main implementations are `psim2/lc.cpp` and `lc.hpp` for LC2013,
`sublane.cpp` for SL2015, `lateral.cpp` for overlapping lanes and
`leaderinfo.cpp` for lateral leader searches. They follow the corresponding
Eclipse SUMO 1.28.0 models listed in [NOTICE](../NOTICE).
