# TraCI API 22

Python entry points for one local client. The limits below apply to both transports.

| Domain | Methods |
|---|---|
| control | `close`, `getVersion`, `setOrder`, `simulationStep` |
| edge | `getAllSubscriptionResults`, `getIDCount`, `getIDList`, `getLastStepHaltingNumber`, `getLastStepLength`, `getLastStepMeanSpeed`, `getLastStepOccupancy`, `getLastStepVehicleIDs`, `getLastStepVehicleNumber`, `getSubscriptionResults`, `setAllowed`, `setDisallowed`, `setMaxSpeed`, `subscribe`, `unsubscribe` |
| inductionloop | `getAllSubscriptionResults`, `getIDCount`, `getIDList`, `getLaneID`, `getLastStepMeanLength`, `getLastStepMeanSpeed`, `getLastStepOccupancy`, `getLastStepVehicleIDs`, `getLastStepVehicleNumber`, `getPosition`, `getSubscriptionResults`, `getTimeSinceDetection`, `subscribe`, `unsubscribe` |
| lane | `getAllSubscriptionResults`, `getAllowed`, `getDisallowed`, `getEdgeID`, `getIDCount`, `getIDList`, `getLastStepHaltingNumber`, `getLastStepLength`, `getLastStepMeanSpeed`, `getLastStepOccupancy`, `getLastStepVehicleIDs`, `getLastStepVehicleNumber`, `getLength`, `getLinkNumber`, `getLinks`, `getMaxSpeed`, `getShape`, `getSubscriptionResults`, `setAllowed`, `setDisallowed`, `setMaxSpeed`, `subscribe`, `unsubscribe` |
| route | `add`, `getEdges`, `getIDCount`, `getIDList` |
| simulation | `getAllSubscriptionResults`, `getArrivedIDList`, `getArrivedNumber`, `getCurrentTime`, `getDeltaT`, `getDepartedIDList`, `getDepartedNumber`, `getEndingTeleportNumber`, `getLoadedIDList`, `getLoadedNumber`, `getMinExpectedNumber`, `getPendingVehicles`, `getStartingTeleportNumber`, `getSubscriptionResults`, `getTime`, `loadState`, `saveState`, `subscribe`, `unsubscribe` |
| trafficlight | `getAllProgramLogics`, `getAllSubscriptionResults`, `getControlledLanes`, `getControlledLinks`, `getIDCount`, `getIDList`, `getNextSwitch`, `getPhase`, `getPhaseDuration`, `getPhaseName`, `getProgram`, `getRedYellowGreenState`, `getSpentDuration`, `getSubscriptionResults`, `setPhase`, `setPhaseDuration`, `setProgram`, `setProgramLogic`, `setRedYellowGreenState`, `subscribe`, `unsubscribe` |
| vehicle | `add`, `addFull`, `addLegacy`, `changeLane`, `changeLaneRelative`, `changeTarget`, `getAccel`, `getAcceleration`, `getAccumulatedWaitingTime`, `getAllSubscriptionResults`, `getAllowedSpeed`, `getAngle`, `getColor`, `getDecel`, `getDistance`, `getDrivingDistance`, `getEmergencyDecel`, `getIDCount`, `getIDList`, `getLaneChangeMode`, `getLaneID`, `getLaneIndex`, `getLanePosition`, `getLeader`, `getLength`, `getMaxSpeed`, `getMinGap`, `getNextLinks`, `getNextStops`, `getNextTLS`, `getParameter`, `getParameterWithKey`, `getPosition`, `getRoadID`, `getRoute`, `getRouteID`, `getRouteIndex`, `getRoutingMode`, `getSpeed`, `getSpeedFactor`, `getSpeedMode`, `getStopParameter`, `getStopState`, `getStops`, `getSubscriptionResults`, `getTau`, `getTimeLoss`, `getTypeID`, `getWaitingTime`, `getWidth`, `insertStop`, `isStopped`, `moveTo`, `remove`, `replaceStop`, `rerouteTraveltime`, `resume`, `setAccel`, `setAcceleration`, `setColor`, `setDecel`, `setEmergencyDecel`, `setLaneChangeMode`, `setMaxSpeed`, `setParameter`, `setRoute`, `setRouteID`, `setRoutingMode`, `setSpeed`, `setSpeedFactor`, `setSpeedMode`, `setStop`, `setStopParameter`, `setTau`, `setType`, `slowDown`, `subscribe`, `unsubscribe` |

Subscriptions cover simple getters without extra arguments. Use direct queries for leader, driving distance, stops with a limit and parameter lookups. Traffic light installation accepts fixed-time programs. See [checkpoints](STATE.md) for saveState and loadState. Context subscriptions, multiple clients and traci.load are outside this interface.

[Fixed-time schedules](ROAD_CONTROL.md#time-of-day-programs) and TraCI share the same signal clocks. `getNextSwitch` reports the estimate from the step that processed a switch command. For fractional times this can differ from the precise event time.

The TCP server also writes rejected commands to standard error with their command ID. The local adapter returns the client error without a separate server log.

Lane `getLinkNumber` and `getLinks` describe the lane's outgoing connections. Vehicle `getNextLinks` returns upcoming movements on the current route while the vehicle is on the road. The open and foe flags refer to the query time. Read them again after an edit or a signal change.

## Vehicle control

Changes apply between steps. TCP and the in-process adapter use the same command handlers. Use instantaneous lane changes and ordinary road vehicles, except for the station edits below. Commands with unsupported options raise a TraCI error. The tests use fixed initial speed factors and zero driver noise.

Speed targets must be at most 10,000 m/s. Vehicle and lane maximum speeds range from 0.01 to 10,000 m/s. A lane can also have a limit of zero. Positive speed factors range from 0.01 to 1,000. A running vehicle also accepts `setSpeedFactor(0)`. Restore a positive factor to resume driving. A sudden reduction can trigger an emergency braking warning. Use `--no-warnings` to suppress it.

The vehicle parameters `setAccel`, `setDecel` and `setEmergencyDecel` take 0.001–10,000 m/s². `setAccel` also accepts zero. The separate timed command `setAcceleration` bounds the resulting speed target and allows negative acceleration. The headway must be positive and at most 10,000 s.

| Operation | Scope |
|---|---|
| Speed | A nonnegative set point, -1 to release, or a timed ramp. The default speed mode is 31. Bits 0–4 enable safe speed, acceleration, deceleration, priority and red light checks. Bits 5–6 disable junction leader and speed-limit checks. As in SUMO, clearing bit 0 also lifts the speed limit. |
| Lanes | Absolute index or signed relative offset on a normal edge. The default mode is 1621. Bit pairs 0–7 select strategic, cooperative, speed gain and keep-right behavior. Bits 8–9 set priority and gap checks. A relative target below lane 0 issues a warning and leaves the current request intact. No continuous or sublane requests. |
| Position | moveTo supports same-lane automatic moves preserving order and clearance, with no overhangs, internal lanes, stops or induction loops. |
| Demand | Use a known road type and named route. Two disconnected endpoints request a trip. No TAZs, lines, passengers, random origins or triggered departures. Removal uses REMOVE_VAPORIZED, including during timed on-road stops. No removal with sublane traffic, active rail simulation or persons. |
| Routes | Start an explicit replacement on the current edge with no existing stops. `add` and `setRouteID` inherit ordinary lane or edge stops with a duration, optional start/end positions and departure-relative until. Other named stop schedules are rejected on use. Dijkstra supports modes 0, 1, 4 and 8. A mode 1 query initializes aggregated weights. Mode 4 uses any existing weights without starting updates. Mode 8 ignores transient restrictions when routing. |
| Stops | Use setStop for the first stop. An omitted duration means an indefinite stop. Before arrival, repeat the same location to update its duration or cancel it with zero and no until time. Clearing speed mode bit 2 permits an immediate stop. Insert or replace timed stops by index. Detours use the previous and next stops as routing boundaries. Remove a stop with an empty edge ID and teleport=0. Timed stops accept ordinary lanes and bus stops (STOP_BUS_STOP). With teleport=1 an off-route insertion can leave a disconnected route. Replacement adds a jump waypoint. Running trains also accept these two teleport=1 operations for named stations. Wait for the waypoint to clear before further edits. Custom jumps, other flags and parking are unsupported. While stopped, edit only later stops by index. Query upcoming stops, including station IDs. Before reaching one, read its edge, lane, station and positions, set a lane stop's startPos, and read or set duration, until and arrival in seconds. Resume requires a reached ordinary lane stop. |
| Types | Compatible geometry, class, model and action interval. A private speed or car-following override does not modify other vehicles. Stateful car-following models restrict overrides. |
| Queries | Leader on the modeled continuation, driving distances to normal route edges, upcoming lights along the best continuation then the first allowed connection. |
| Metadata | Color and generic parameter values set in the session. No device or model parameters. |

For example, after a vehicle has departed, request a speed for two steps, then release control.

```python
car = traci.vehicle.getIDList()[0]
traci.vehicle.setSpeed(car, 5.0)
traci.simulationStep()
traci.simulationStep()
traci.vehicle.setSpeed(car, -1)
```

See `tests/test_traci_vehicle.py` for complete client runs against SUMO 1.28.0. The method list identifies handlers. Support for a call does not imply every SUMO test using it will match.
