# TraCI API 22

Python entry points for one local client. The limits below apply to both transports.

| Domain | Methods |
|---|---|
| control | `close`, `getVersion`, `setOrder`, `simulationStep` |
| edge | `getAllSubscriptionResults`, `getIDCount`, `getIDList`, `getLastStepHaltingNumber`, `getLastStepLength`, `getLastStepMeanSpeed`, `getLastStepOccupancy`, `getLastStepVehicleIDs`, `getLastStepVehicleNumber`, `getSubscriptionResults`, `subscribe`, `unsubscribe` |
| inductionloop | `getAllSubscriptionResults`, `getIDCount`, `getIDList`, `getLaneID`, `getLastStepMeanLength`, `getLastStepMeanSpeed`, `getLastStepOccupancy`, `getLastStepVehicleIDs`, `getLastStepVehicleNumber`, `getPosition`, `getSubscriptionResults`, `getTimeSinceDetection`, `subscribe`, `unsubscribe` |
| lane | `getAllSubscriptionResults`, `getEdgeID`, `getIDCount`, `getIDList`, `getLastStepHaltingNumber`, `getLastStepLength`, `getLastStepMeanSpeed`, `getLastStepOccupancy`, `getLastStepVehicleIDs`, `getLastStepVehicleNumber`, `getLength`, `getMaxSpeed`, `getShape`, `getSubscriptionResults`, `setMaxSpeed`, `subscribe`, `unsubscribe` |
| route | `add`, `getEdges`, `getIDCount`, `getIDList` |
| simulation | `getAllSubscriptionResults`, `getArrivedIDList`, `getArrivedNumber`, `getCurrentTime`, `getDeltaT`, `getDepartedIDList`, `getDepartedNumber`, `getEndingTeleportNumber`, `getLoadedIDList`, `getLoadedNumber`, `getMinExpectedNumber`, `getPendingVehicles`, `getStartingTeleportNumber`, `getSubscriptionResults`, `getTime`, `subscribe`, `unsubscribe` |
| trafficlight | `getAllProgramLogics`, `getAllSubscriptionResults`, `getControlledLanes`, `getControlledLinks`, `getIDCount`, `getIDList`, `getNextSwitch`, `getPhase`, `getPhaseDuration`, `getProgram`, `getRedYellowGreenState`, `getSubscriptionResults`, `setPhase`, `setPhaseDuration`, `setProgram`, `setProgramLogic`, `setRedYellowGreenState`, `subscribe`, `unsubscribe` |
| vehicle | `add`, `addFull`, `addLegacy`, `changeLane`, `changeLaneRelative`, `changeTarget`, `getAccel`, `getAcceleration`, `getAccumulatedWaitingTime`, `getAllSubscriptionResults`, `getAllowedSpeed`, `getAngle`, `getColor`, `getDecel`, `getDistance`, `getDrivingDistance`, `getEmergencyDecel`, `getIDCount`, `getIDList`, `getLaneChangeMode`, `getLaneID`, `getLaneIndex`, `getLanePosition`, `getLeader`, `getLength`, `getMaxSpeed`, `getMinGap`, `getNextStops`, `getNextTLS`, `getParameter`, `getParameterWithKey`, `getPosition`, `getRoadID`, `getRoute`, `getRouteID`, `getRouteIndex`, `getRoutingMode`, `getSpeed`, `getSpeedFactor`, `getSpeedMode`, `getStopParameter`, `getStopState`, `getStops`, `getSubscriptionResults`, `getTau`, `getTimeLoss`, `getTypeID`, `getWaitingTime`, `getWidth`, `insertStop`, `isStopped`, `moveTo`, `remove`, `replaceStop`, `rerouteTraveltime`, `resume`, `setAccel`, `setAcceleration`, `setColor`, `setDecel`, `setEmergencyDecel`, `setLaneChangeMode`, `setMaxSpeed`, `setParameter`, `setRoute`, `setRouteID`, `setRoutingMode`, `setSpeed`, `setSpeedFactor`, `setSpeedMode`, `setStop`, `setStopParameter`, `setTau`, `setType`, `slowDown`, `subscribe`, `unsubscribe` |

Subscriptions cover simple getters without extra arguments. Use direct queries for leader, driving distance, stops with a limit and parameter lookups. Traffic light installation accepts fixed-time programs. Context subscriptions, multiple clients and reload are outside this interface.

## Vehicle control

Changes apply between steps. TCP and the in-process adapter use the same command handlers. Use instantaneous lane changes and ordinary road vehicles. Commands with unsupported options raise a TraCI error. So do values without physical meaning: speeds above 10,000 m/s, maximum and lane speeds below 0.01 m/s (a lane speed of 0 is allowed), accelerations and decelerations below 0.001 or above 10,000 m/s² (an acceleration of 0 is allowed), headways above 10,000 s and speed factors outside 0.01–1,000. The tested cases use fixed speed factors and zero driver noise.

| Operation | Scope |
|---|---|
| Speed | A nonnegative set point, -1 to release, or a timed ramp. The default speed mode is 31. Bits 0–4 enable safe speed, acceleration, deceleration, priority and red light checks. Bits 5–6 disable junction leader and speed-limit checks. |
| Lanes | Absolute index or signed relative offset on a normal edge. The default mode is 1621. Bit pairs 0–7 select strategic, cooperative, speed gain and keep-right behavior. Bits 8–9 set priority and gap checks. No continuous or sublane requests. |
| Position | moveTo supports same-lane automatic moves preserving order and clearance, with no overhangs, internal lanes, stops or induction loops. |
| Demand | Use a known road type and named route. Two disconnected endpoints request a trip. No TAZs, lines, passengers, random origins or triggered departures. Removal uses REMOVE_VAPORIZED. |
| Routes | For explicit replacement start on the current edge and omit stops. Dijkstra uses the default or aggregated weights (modes 0, 1 and 4). The route domain lists named definitions. |
| Stops | Use setStop for the first stop with an explicit duration. Insert additional timed stops in route order, replace a stop on its edge or remove it with an empty edge ID. No flags, detours, jumps or parking. Query upcoming stops. Before reaching one, read its edge and lane, and read or set duration, until and arrival in seconds. Resume requires a reached stop. |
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
