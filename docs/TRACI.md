# TraCI API 22

Supported Python calls for a single loopback client.

| Domain | Methods |
|---|---|
| control | `close`, `getVersion`, `setOrder`, `simulationStep` |
| edge | `getAllSubscriptionResults`, `getIDCount`, `getIDList`, `getLastStepHaltingNumber`, `getLastStepLength`, `getLastStepMeanSpeed`, `getLastStepOccupancy`, `getLastStepVehicleIDs`, `getLastStepVehicleNumber`, `getSubscriptionResults`, `subscribe`, `unsubscribe` |
| inductionloop | `getAllSubscriptionResults`, `getIDCount`, `getIDList`, `getLaneID`, `getLastStepMeanLength`, `getLastStepMeanSpeed`, `getLastStepOccupancy`, `getLastStepVehicleIDs`, `getLastStepVehicleNumber`, `getPosition`, `getSubscriptionResults`, `getTimeSinceDetection`, `subscribe`, `unsubscribe` |
| lane | `getAllSubscriptionResults`, `getEdgeID`, `getIDCount`, `getIDList`, `getLastStepHaltingNumber`, `getLastStepLength`, `getLastStepMeanSpeed`, `getLastStepOccupancy`, `getLastStepVehicleIDs`, `getLastStepVehicleNumber`, `getLength`, `getMaxSpeed`, `getShape`, `getSubscriptionResults`, `setMaxSpeed`, `subscribe`, `unsubscribe` |
| simulation | `getAllSubscriptionResults`, `getArrivedIDList`, `getArrivedNumber`, `getCurrentTime`, `getDeltaT`, `getDepartedIDList`, `getDepartedNumber`, `getEndingTeleportNumber`, `getLoadedIDList`, `getLoadedNumber`, `getMinExpectedNumber`, `getPendingVehicles`, `getStartingTeleportNumber`, `getSubscriptionResults`, `getTime`, `subscribe`, `unsubscribe` |
| trafficlight | `getAllProgramLogics`, `getAllSubscriptionResults`, `getControlledLanes`, `getControlledLinks`, `getIDCount`, `getIDList`, `getNextSwitch`, `getPhase`, `getPhaseDuration`, `getProgram`, `getRedYellowGreenState`, `getSubscriptionResults`, `setPhase`, `setPhaseDuration`, `setProgram`, `setProgramLogic`, `setRedYellowGreenState`, `subscribe`, `unsubscribe` |
| vehicle | `getAccumulatedWaitingTime`, `getAllSubscriptionResults`, `getAllowedSpeed`, `getAngle`, `getIDCount`, `getIDList`, `getLaneID`, `getLaneIndex`, `getLanePosition`, `getLength`, `getMinGap`, `getPosition`, `getRoadID`, `getSpeed`, `getSubscriptionResults`, `getTimeLoss`, `getTypeID`, `getWaitingTime`, `subscribe`, `unsubscribe` |

Variable subscriptions support the listed getters. Traffic light program installation supports fixed-time programs. Context subscriptions, multiple clients, and reload are outside this interface.
