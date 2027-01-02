// The order of these named fields defines the exact-state format. Bump the
// revision for any change. Skip process resources, immutable router graphs,
// reconstructed permission tables and temporary worker buffers. Restore
// whole member values only after successful decoding into an isolated Sim.

inline void fields(Codec& a, RailCF& x) {
    a(x.weight, x.mf, x.decl, x.vmax, x.traction, x.resistance, x.maxPower, x.maxTraction, x.resCoefConstant);
    a(x.resCoefLinear, x.resCoefQuadratic, x.curveResistance, x.curveIntegration, x.roecklSharpRadius);
    a(x.roecklNumerator, x.roecklNumeratorSharp, x.roecklOffset, x.roecklOffsetSharp);
}
inline void fields(Codec& a, VType& x) {
    a(x.id, x.cfm, x.cfAttrs, x.cfp, x.startupDelay, x.actionStepLength, x.speedFactorPremature);
    a(x.maxAccelProfile, x.desAccelProfile, x.collisionMinGapFactor, x.vclass, x.speedFactorMean);
    a(x.speedFactorDev, x.speedFactorMin, x.speedFactorMax, x.accel, x.decel, x.emergencyDecel);
    a(x.apparentDecel, x.tau, x.sigma, x.length, x.minGap, x.maxSpeed, x.desiredMaxSpeed, x.width);
    a(x.locomotiveLength, x.shapeKind, x.personCapacity, x.containerCapacity, x.boardingDuration);
    a(x.loadingDuration, x.boardingFactor, x.jmIgnoreKeepClearTime, x.impatience, x.jmDriveAfterRedTime);
    a(x.jmDriveAfterYellowTime, x.jmDriveRedSpeed, x.timegapCrossing, x.jmIgnoreFoeProb, x.jmIgnoreFoeSpeed);
    a(x.jmIgnoreJunctionFoeProb, x.jmCrossingGap, x.jmStoplineGap, x.jmStoplineGapMinor);
    a(x.jmExtraGap, x.lcContRight, x.timeToTeleport, x.timeToTeleportBidi);
    a(x.jmStoplineCrossingGap, x.jmTimegapMinor, x.jmAllwayStopWait, x.jmStopSignWait, x.jmAdvance, x.lcStrategic);
    a(x.lcCooperative, x.lcSpeedGain, x.lcKeepRight, x.lcLookaheadLeft, x.lcSpeedGainRight);
    a(x.lcSpeedGainLookahead, x.lcSpeedGainRemainTime, x.lcSpeedGainUrgency, x.lcCooperativeSpeed);
    a(x.lcKeepRightAcceptanceTime, x.lcOvertakeDeltaSpeedFactor, x.lcAssertive, x.lcCooperativeHelpTime);
    a(x.lcCooperativeHelpThreshold, x.lcCooperativeMinSpeed, x.lcStrategicLookahead, x.lcExperimental1);
    a(x.lcCooperativeRoundabout, x.lcOvertakeRight, x.maxSpeedLat, x.maxSpeedLatSet, x.lcMaxSpeedLatStanding);
    a(x.lcMaxSpeedLatFactor, x.lcModel, x.lcSpeedGainLookaheadSet, x.lcSublane, x.lcPushy, x.lcPushyGap);
    a(x.lcImpatience, x.lcTimeToImpatience, x.lcAccelLat, x.lcTurnAlignmentDistance, x.lcLaneDiscipline);
    a(x.lcSigma, x.lcOpposite, x.lcMaxDistLatStanding, x.minGapLat, x.latAlignment, x.latAlignmentOffset);
    a(x.changeProbThresholdRight, x.changeProbThresholdLeft, x.rail);
}
inline void fields(Codec& a, VehicleControl& x) {
    a(x.speedMode, x.laneMode, x.speedBegin, x.speedEnd, x.laneEnd, x.speedFrom, x.speedTo, x.targetLane);
    a(x.color, x.parameters, x.privateType, x.privateRoute, x.privateStopFields);
}
inline void fields(Codec& a, Pos& x) {
    a(x.x, x.y);
}
inline void fields(Codec& a, ConflictInfo& x) {
    a(x.foeConflictIndex, x.lengthBehindCrossing, x.conflictSize, x.flag);
}
inline void fields(Codec& a, Link& x) {
    a(x.laneBefore, x.lane, x.via, x.dir, x.state, x.offState, x.lastGreenState, x.lastStateChange, x.tls);
    a(x.tlIndex, x.visibility, x.length, x.keepClear, x.indirect, x.permissions, x.index, x.hasFoes, x.amCont);
    a(x.amContOff, x.internalLaneBefore, x.junction, x.foeLinks, x.foeLanes, x.allwayStopOff, x.offFoeLinks, x.conflicts, x.radius);
    a(x.parallelRight, x.parallelLeft, x.lateralShift, x.sublaneFoeLinks, x.sublaneFoeLinks2);
    a(x.sublaneFoeLanes, x.walkingAreaFoe, x.walkingAreaFoeExit, x.havePedestrianCrossingFoe);
    a(x.distToFoePedCrossing);
}
inline void fields(Codec& a, IncomingLane& x) {
    a(x.lane, x.link, x.length);
}
inline void fields(Codec& a, Lane& x) {
    a(x.id, x.edge, x.index, x.speed, x.length, x.width, x.rightSideOnEdge, x.speedLimits, x.rightmostSublane);
    a(x.permissions, x.origPermissions, x.changeLeft, x.changeRight, x.internal, x.crossing, x.walkingArea);
    a(x.speedModified, x.accel, x.stopOffset, x.stopOffsetClasses, x.dead, x.shape, x.z, x.lengthGeometryFactor, x.links, x.incoming);
    a(x.approaching, x.logicalPred, x.canonicalPred, x.canonicalSucc, x.maxBrakeDist, x.bidi);
}
inline void fields(Codec& a, Edge& x) {
    a(x.id, x.func, x.internal, x.from, x.to, x.fromJ, x.toJ, x.priority, x.routingType, x.lanes, x.length);
    a(x.successors, x.predecessors, x.hasLaneChanger, x.roundabout, x.fringe, x.allowsChanging, x.width);
    a(x.sublaneSides, x.bidi);
}
inline void fields(Codec& a, Junction& x) {
    a(x.id, x.type, x.incLanes, x.intLanes, x.response, x.foes, x.cont, x.hasFoes, x.nIncoming, x.nOutgoing);
    a(x.logic, x.internalJ);
}
inline void fields(Codec& a, Phase& x) {
    a(x.duration, x.minDur, x.maxDur, x.state, x.next, x.name, x.earliestEnd, x.latestEnd, x.earlyTarget, x.finalTarget);
}
inline void fields(Codec& a, SignalAssignment& x) {
    a(x.id, x.check, x.value);
}
inline void fields(Codec& a, SignalFunction& x) {
    a(x.nArgs, x.assignments);
}
inline void fields(Codec& a, SignalLoop& x) {
    a(x.lane, x.pos, x.length, x.vTypes);
}
inline void fields(Codec& a, SignalProgram& x) {
    a(x.type, x.programID, x.offset, x.phases, x.params, x.conditions, x.assignments, x.functions);
}
inline void fields(Codec& a, TLSDef& x) {
    a(static_cast<SignalProgram&>(x));
    a(x.id, x.alternatives, x.links, x.lanes, x.railLinks);
}
inline void fields(Codec& a, Network& x) {
    a(x.lanes, x.speedLimits, x.edges, x.links, x.junctions, x.tls, x.signalLoops, x.laneIdx, x.edgeIdx, x.junctionIdx);
    a(x.tlsIdx, x.version, x.escapedTLS, x.netVersion, x.allEdgesChangeLanes, x.lateralResolution, x.lefthand);
    a(x.usingInternalLanes, x.usedClasses, x.usedIgnoring, x.edgeVersionPermissions);
    a(x.haveTransientPermissions, x.permissionChanges, x.haveElevation, x.routingTypes, x.routingTypeIdx);
}
inline void fields(Codec& a, SensorMove& x) {
    a(x.veh, x.lane, x.offset, x.entered, x.left);
}
inline void fields(Codec& a, MeanValues& x) {
    a(x.sample, x.front, x.dist, x.frontDist, x.occupied, x.length, x.wait, x.loss, x.shortest, x.count);
}
inline void fields(Codec& a, MeanOutput& x) {
    a(x.id, x.lanes, x.exclude, x.defaults, x.modified, x.start, x.end, x.period, x.threshold, x.relative);
    a(x.cap, x.minimum, x.attributes, x.types, x.edges, x.sums);
}
inline void fields(Codec& a, InductionLoop& x) {
    a(x.id, x.lane, x.start, x.period, x.pos, x.end, x.lastLeave, x.types, x.present, x.recent, x.entered);
    a(x.passed, x.occupied, x.speed, x.inverse, x.length);
}
inline void fields(Codec& a, InductionLoop::Passage& x) {
    a(x.veh, x.entry, x.exit, x.speed, x.early);
}
inline void fields(Codec& a, SignalRecord& x) {
    a(x.signal, x.program, x.runs);
}
inline void fields(Codec& a, SignalRecord::Run& x) {
    a(x.state, x.name, x.duration);
}
inline void fields(Codec& a, SwitchRecord& x) {
    a(x.signal, x.program, x.state);
}
inline void fields(Codec& a, StripingParams& x) {
    a(x.stripeWidth, x.dawdling, x.minGapToVehicle, x.walkingAreaDetail, x.jamTime, x.jamTimeCrossing);
    a(x.jamTimeNarrow, x.jamFactor, x.legacyPosLat, x.reserveOncoming, x.reserveOncomingJunctions);
    a(x.reserveOncomingMax, x.useNetSpeeds);
}
inline void fields(Codec& a, WalkingAreaPath& x) {
    a(x.from, x.to, x.lane, x.shape, x.dir, x.angleOverride, x.length);
}
inline void fields(Codec& a, PedNextLane& x) {
    a(x.lane, x.link, x.dir);
}
inline void fields(Codec& a, PStage& x) {
    // heldDirection is a sparse v17 extension in state_archive.cpp.
    a(x.kind, x.destination, x.destinationStop, x.arrivalPos, x.arrivalPosUnspecified, x.route, x.speed);
    a(x.walkingTime, x.departPos, x.departPosLat, x.departLane, x.tripFrom, x.tripModes, x.tripVTypes);
    a(x.walkFactor, x.hasArrivalPos, x.duration, x.until, x.actType, x.departed, x.arrived, x.exitTimes);
    a(x.routeStep, x.currentInternalEdge, x.internalDistance, x.pstate, x.walkCounted, x.lastEdgeEntryTime);
    a(x.stopEndTime, x.niBeginPos, x.niEndPos, x.niDuration, x.niLastEntry, x.lines, x.intendedVeh, x.origin);
    a(x.destinationParking, x.vehicle, x.rideClass, x.rideLine, x.waitingEdge, x.waitingPos, x.waitingSince);
    a(x.originStop, x.vehicleDistance, x.rideTimeLoss, x.vehicleId, x.accessDist, x.accessExit, x.accessFrom);
    a(x.accessTo, x.accessArrival);
}
inline void fields(Codec& a, PersonApproach& x) {
    a(x.person, x.arrivalTime, x.leavingTime);
}
inline void fields(Codec& a, Person& x) {
    a(x.id, x.type, x.depart, x.speedFactor, x.plan, x.step, x.departed, x.terminated, x.arrived);
    a(x.arrivalTime, x.atStop, x.stopSpot, x.onEdge, x.triggered, x.container, x.arrivalPos, x.arrivalPosSet);
}
inline void fields(Codec& a, PState& x) {
    a(x.person, x.vehicle, x.xWidth, x.yWidth, x.lane, x.edgePos, x.posLat, x.dir, x.speed, x.speedLat);
    a(x.waitingToEnter, x.waitingTime, x.totalWaitingTime, x.jammed, x.nli, x.wap, x.angle, x.dead);
}
inline void fields(Codec& a, LaneQ& x) {
    a(x.lane, x.length, x.currentLength, x.occupation, x.nextOccupation, x.bestLaneOffset);
    a(x.allowsContinuation, x.bestContinuations);
}
inline void fields(Codec& a, DriveItem& x) {
    a(x.link, x.vLinkPass, x.vLinkWait, x.setRequest, x.arrivalTime, x.arrivalSpeed, x.arrivalSpeedBraking);
    a(x.distance, x.accelV, x.hadStoppedVehicle, x.availableSpace);
}
inline void fields(Codec& a, Approach& x) {
    a(x.veh, x.arrivalTime, x.leavingTime, x.arrivalSpeed, x.leaveSpeed, x.willPass, x.arrivalSpeedBraking);
    a(x.waitingTime, x.dist, x.speed, x.lane, x.latOffset);
}
inline void fields(Codec& a, Kin& x) {
    a(x.pos, x.speed, x.accel, x.backPos, x.lane, x.type, x.further, x.posLat, x.shadowLane, x.shadowFurther);
}
inline void fields(Codec& a, LatPos& x) {
    a(x.furtherPosLat, x.shadowFurtherPosLat);
}
inline void fields(Codec& a, LatState& x) {
    a(static_cast<LatPos&>(x));
    a(x.noShadow, x.previousAngleOffset);
}
inline void fields(Codec& a, LCAdvice& x) {
    a(x.accel, x.flag);
}
inline void fields(Codec& a, LCState& x) {
    a(x.ownState, x.previousState, x.canceled, x.dontBrake, x.changed, x.strategicBlocked, x.savedStateRight);
    a(x.savedStateLeft, x.speedGainProbRight, x.speedGainProbLeft, x.keepRightProb, x.leadingBlockerLength);
    a(x.leftSpace, x.lookAheadSpeed, x.advices, x.completion, x.lcDirection, x.maneuverDist, x.speedLat);
}
inline void fields(Codec& a, SLState& x) {
    a(x.speedGainProbRight, x.speedGainProbLeft, x.keepRightProb, x.lastEdge, x.canChangeFully);
    a(x.safeLatDistRight, x.safeLatDistLeft, x.impatience, x.sigmaState, x.committedSpeed);
    a(x.previousManeuverDist, x.lastLateralGapLeft, x.lastLateralGapRight, x.accelerationLat);
    a(x.cfRelatedReady, x.cfRelated, x.expectedSublaneSpeeds, x.nextTurnDist, x.nextTurnLink);
}
inline void fields(Codec& a, StopLoads& x) {
    a(x.blockedAt, x.persons, x.containers, x.unloaded, x.unloadedContainers);
}
inline void fields(Codec& a, Stop& x) {
    a(x.loads, x.sourceIndex, x.lane, x.routeIdx, x.startPos, x.endPos, x.duration, x.until, x.parking);
    a(x.endGiven, x.jumpWaypoint, x.busStop, x.parkingArea, x.speed, x.jump, x.jumpUntil, x.triggered);
    a(x.containerTriggered, x.extension, x.onDemand, x.skipOnDemand, x.awaitedPersons, x.permitted);
    a(x.awaitedContainers, x.numExpectedPerson, x.numExpectedContainer, x.timeToBoardNextPerson);
    a(x.timeToLoadNextContainer, x.reached, x.endBoarding, x.started, x.tripId, x.arrival, x.split, x.join);
    a(x.splitVeh, x.joinVeh, x.joinTriggered, x.priority, x.skipLooped, x.startedGiven, x.flexArrival);
    a(x.posLat);
}
inline void fields(Codec& a, CFVars& x) {
    a(x.timeSinceStartup, x.accelDawdle, x.updateOffset, x.levelOfService, x.accelSign, x.rnd, x.aOld, x.gOld);
    a(x.headway, x.ggOld, x.accControlMode, x.caccControlMode, x.caccCommMode, x.accLastUpdate, x.minaccel);
    a(x.wouldacc, x.lastacc, x.realacc, x.lastrealacc, x.realleaderacc, x.lastleaderacc, x.v0_int, x.v0_old);
    a(x.t_off, x.w_gap, x.w_speed, x.w_error, x.v_est_l, x.v_est, x.s_est, x.respectMinGap, x.ap_update);
    a(x.stop, x.odometerAngles);
}
inline void fields(Codec& a, StopRecord& x) {
    a(x.busStop, x.lane, x.pos, x.parking, x.started, x.ended, x.parkingArea, x.until, x.arrival, x.loads);
    a(x.loaded, x.loadedContainers, x.tripId, x.split, x.sourceIndex, x.routeIdx, x.endPos);
}
inline void fields(Codec& a, RouteMetadata& x) {
    a(x.vehicle, x.params, x.stops);
}
inline void fields(Codec& a, ParkingMemory& x) {
    a(x.area, x.blockedAtTime, x.blockedAtTimeLocal);
}
inline void fields(Codec& a, ReplacedRoute& x) {
    a(x.edges, x.position, x.time, x.reason);
}
inline void fields(Codec& a, VehExtra& x) {
    a(x.control, x.replacedRoutes, x.routeMetadata, x.exitTimes, x.via, x.stopLog, x.rrActive, x.dwHeld);
    a(x.parkingBadges, x.parkingParams, x.parkingMemory, x.waitIntervals, x.lastLaneEntryTime, x.jumpEdge);
    a(x.jumpProceed, x.riders, x.hadPersonDevice, x.hadContainerDevice, x.ridersStopped, x.cargo);
    a(x.cargoStopped, x.line, x.otPrio, x.otMaxDelay, x.crMaxDelay, x.arrivalIdx, x.fullRoute, x.dwOldRoute);
    a(x.insertionChecks, x.stopUntilOffset, x.cfIgnoreIDs, x.cfIgnoreTypes, x.jmIgnoreIDs, x.jmIgnoreTypes, x.departPosLatProc);
    a(x.arrivalPosLatProc, x.departPosLat, x.arrivalPosLat);
}
inline void fields(Codec& a, VehExtraPtr& x) {
    a(x.p);
}
inline void fields(Codec& a, Veh& x) {
    a(x.id, x.depart, x.route, x.departLane, x.departSpeedMode, x.departPosMode, x.departSpeed, x.departPos);
    a(x.speedFactor, x.arrivalPosGiven, x.arrivalPos, x.arrivalSpeed, x.arrivalPosMode, x.arrivalLaneMode);
    a(x.arrivalLane, x.vclass, x.stops, x.status, x.haveToWaitOnNextLink, x.speedFactorGiven, x.routeIdx);
    a(x.departEdge, x.prevSpeed, x.waitingTime, x.timeLoss, x.stopSpeed, x.stopDist, x.junctionEntryTime);
    a(x.junctionEntryTimeNeverYield, x.junctionConflictEntryTime, x.lf, x.nextDriveItem, x.jcPassed);
    a(x.lastActionTime, x.actionStep, x.actionHaveStoppedFor, x.actionWaitingTime, x.actionSpeed);
    a(x.actionPosLat, x.actionShadowLatOffset, x.actionShadowDir, x.haveStoppedFor, x.enteredNormal);
    a(x.bestLanes, x.lastBestLanesEdge, x.lastBestLanesInternalLane, x.currentLaneInBestLanes, x.oldLane);
    a(x.oldPos, x.lc, x.transferTime, x.proceedTime, x.departTime, x.arrivalTime, x.routeLength);
    a(x.tripWaiting, x.departSpeedActual, x.departPosActual, x.stopTime, x.lastStepDist, x.waitingCount);
    a(x.departLaneActual, x.departNetworkLane, x.departLatActual, x.nLaneChanges, x.nTeleports);
    a(x.tripAmWaiting, x.emergencyStop, x.teleportLoopLane, x.aliasLane, x.aliasLoopLane, x.noRem);
    a(x.deviceProb, x.periodParam, x.reroutePeriod, x.rerouteNextPre, x.preRank, x.preRankStep);
    a(x.skipRoutingAt, x.rerouteNext, x.rerouteLast, x.deviceParam, x.nReroutes, x.fromTaz, x.toTaz);
    a(x.flowOrder, x.forceReroute, x.tripinfoDevice, x.initReplaced, x.routingDevice, x.rerouteAfterStop);
    a(x.routeError, x.insertionOrderMark, x.routingMode, x.jumpPending, x.departTriggered, x.departSplit);
    a(x.registeredWaiting, x.jumping, x.randomSeed, x.tripId, x.parkingReroutes, x.parkingSignal, x.extra);
}
inline void fields(Codec& a, LaneRT& x) {
    a(x.vehs, x.partials, x.brutto, x.netto, x.outbox, x.stay, x.arrived, x.arrivedLaneVehicles, x.parked);
    a(x.incoming, x.teleportVeh, x.nEmergency, x.teleportBlocked, x.teleportLimit, x.teleportReason);
}
inline void fields(Codec& a, EdgeRT& x) {
    a(x.lastBlockedBackPos, x.lastBlockedWaiting);
}
inline void fields(Codec& a, InductLoop& x) {
    a(x.lane, x.pos, x.endPos, x.onDet, x.lastLeaveTime, x.vTypes);
}
inline void fields(Codec& a, EdSample& x) {
    a(x.lane, x.sampled, x.dist, x.wait);
}
inline void fields(Codec& a, DetEvent& x) {
    a(x.det, x.veh, x.kind, x.time);
}
inline void fields(Codec& a, InductLoopInfo& x) {
    a(x.loop, x.lane, x.maxGap, x.jamThreshold, x.lastGreenTime, x.servedPhase);
}
// Only present in checkpoints with delay-area timing (revision 6).
inline void fields(Codec& a, DelayArea& x) {
    a(x.lane, x.length, x.indices, x.segments, x.occupants);
}
inline void fields(Codec& a, DelaySignal& x) {
    a(x.minLoss, x.extend, x.types, x.areas);
}
inline void fields(Codec& a, SignalArea& x) {
    a(x.view, x.types, x.haltTime, x.haltSpeed, x.jamGap, x.halted);
}
inline void fields(Codec& a, TLSRT& x) {
    a(x.step, x.lastSwitch, x.lastEnd, x.nextSwitch, x.actuated, x.maxGap, x.passingTime, x.detectorGap);
    a(x.jamThreshold, x.inactiveThreshold, x.loops, x.loopsForPhase, x.lastTrySwitchTime, x.railCrossing);
    a(x.cycleTime, x.coordinated, x.forced, x.multiTarget, x.decidedByRules, x.targets, x.crossingsForPhase);
    a(x.linkGreen, x.linkRed, x.linkMaxGreen, x.linkMinGreen, x.conditions, x.variables, x.detectors);
    a(x.timeGap, x.minGreenTime, x.openingDelay, x.openingTime, x.yellowTime, x.spaceGap);
}
inline void fields(Codec& a, LCMessage& x) {
    a(x.receiver, x.kind, x.value, x.flags);
}
inline void fields(Codec& a, GapReading& x) {
    a(x.gap, x.secure, x.speed);
}
inline void fields(Codec& a, ChangeGaps& x) {
    a(x.leader, x.follower, x.original);
}
inline void fields(Codec& a, LaneChangeEvent& x) {
    a(x.time, x.veh, x.from, x.to, x.pos, x.speed, x.reason, x.aliased, x.gaps);
}
inline void fields(Codec& a, BusStop& x) {
    a(x.id, x.lane, x.startPos, x.endPos, x.parkingLength, x.parkingFactor, x.endPositions, x.lastFreePos);
    a(x.lastParking, x.waitingCapacity, x.angle, x.numWaitingPersons, x.spotUsed, x.checkPersonCapacity, x.allowOvertakeRight);
    a(x.category, x.accesses, x.name, x.loadOrder);
}
inline void fields(Codec& a, BusStop::Access& x) {
    a(x.lane, x.startPos, x.endPos, x.length, x.exit);
}
inline void fields(Codec& a, ParkingLot& x) {
    a(x.vehicle, x.endPos, x.position, x.rotation);
}
inline void fields(Codec& a, ParkingArea& x) {
    a(x.id, x.lane, x.begPos, x.endPos, x.roadsideCapacity, x.capacity, x.onRoad, x.reservable, x.width);
    a(x.length, x.angle, x.departPos, x.badges, x.lots, x.parked, x.lastFreeLot, x.lastFreePos);
    a(x.egressBlocked, x.maxVehLength, x.numAlternatives, x.reservationTime, x.lastReservationTime);
    a(x.reservations, x.lastReservations, x.reservationMaxLength, x.lastReservationMaxLength);
    a(x.reservedVehicles, x.remoteReserved, x.lastRemoteReserved, x.lastStepOccupancy, x.updatePending);
    a(x.snapOccupancy, x.snapReservations, x.snapReservationMaxLength);
}
inline void fields(Codec& a, StopEvent& x) {
    a(x.veh, x.busStop, x.enter, x.pos, x.length);
}
template<class F> void visitOptions(F field) {
    field(&Options::seed);
    field(&Options::begin);
    field(&Options::timeToTeleport);
    field(&Options::timeToTeleportBidi);
    field(&Options::disconnectedTimeout);
    field(&Options::timeToTeleportHighways);
    field(&Options::ignoreJunctionBlocker);
    field(&Options::checkJunctions);
    field(&Options::checkJunctionsMinGap);
    field(&Options::timeToImpatience);
    field(&Options::waitingMemory);
    field(&Options::xmlFcdAcceleration);
    field(&Options::tripStatistics);
    field(&Options::brakingThreshold);
    field(&Options::routeSorted);
    field(&Options::routeIntended);
    field(&Options::routeLength);
    field(&Options::routeExits);
    field(&Options::routeUnfinished);
    field(&Options::routeSkipPT);
    field(&Options::routeLast);
    field(&Options::xmlSummaryPeriod);
    field(&Options::tripinfoUnfinished);
    field(&Options::withTaz);
    field(&Options::sumoOrder);
    field(&Options::lcColor);
    field(&Options::lcLevels);
    field(&Options::lcSingle);
    field(&Options::lcDynColor);
    field(&Options::deterministicSpeedFactor);
    field(&Options::edgedataPeriod);
    field(&Options::extrapolateDepartPos);
    field(&Options::summaryPeriod);
    field(&Options::pedOptions);
    field(&Options::rerouteProb);
    field(&Options::rerouteExplicit);
    field(&Options::reroutePeriod);
    field(&Options::rerouteRailSignal);
    field(&Options::reroutePrePeriod);
    field(&Options::routeSteps);
    field(&Options::adaptInterval);
    field(&Options::adaptSteps);
    field(&Options::adaptWeight);
    field(&Options::rerouteThresholdFactor);
    field(&Options::routingMode);
    field(&Options::sumoSeed);
    field(&Options::weightsRandomFactor);
    field(&Options::weightsRandomDynamic);
    field(&Options::weightsPriorityFactor);
    field(&Options::weightsSeparateTurns);
    field(&Options::stopTolerance);
    field(&Options::initWithLoadedWeights);
    field(&Options::bikeSpeeds);
    field(&Options::rerouteThresholdTime);
    field(&Options::rerouteSynchronize);
    field(&Options::ignoreRouteErrors);
    field(&Options::emergencyInsert);
    field(&Options::defaultActionStepLength);
    field(&Options::defaultActionStepLengthSet);
    field(&Options::ballisticSet);
    field(&Options::overtakeRight);
    field(&Options::maxDepartDelay);
    field(&Options::maxNumVehicles);
    field(&Options::tlsAllOff);
    field(&Options::tlsJamThreshold);
    field(&Options::tlsDetectorLength);
    field(&Options::useStopStarted);
    field(&Options::removeGridlocked);
    field(&Options::laneChangeDuration);
    field(&Options::lateralResolution);
    field(&Options::startupWaitThreshold);
    field(&Options::collisionMinGapFactor);
    field(&Options::carWalk);
    field(&Options::taxiWalk);
    field(&Options::walkTaxi);
    field(&Options::taxiWait);
    field(&Options::ridePublicLine);
    field(&Options::walkFactor);
    field(&Options::walkOppositeFactor);
    field(&Options::minorPenalty);
    field(&Options::turnaroundPenalty);
    field(&Options::collisionAction);
    field(&Options::insertionChecks);
    field(&Options::railMaxBlockLength);
    field(&Options::railMovingBlockMaxDist);
    field(&Options::railMaxTrainLength);
    field(&Options::reversalPenalty);
    field(&Options::timeToTeleportRSDeadlock);
    field(&Options::removeConstraint);
    field(&Options::eagerInsert);
    field(&Options::railMovingBlock);
    field(&Options::railSignalizedClasses);
    field(&Options::railMovingBlockClasses);
}
inline void fields(Codec& a, Siding& x) {
    a(x.start, x.end, x.length, x.intermediateEnds);
}
inline void fields(Codec& a, DwVehEvent& x) {
    a(x.veh, x.time, x.entry, x.reason);
}
inline void fields(Codec& a, DriveWay& x) {
    a(x.index, x.id, x.origin, x.lane, x.parent, x.route, x.coreSize, x.forwardEdgeCount, x.foundSignal);
    a(x.foundJump, x.terminateRoute, x.abortedBuild, x.bidiEnded, x.forward, x.bidi, x.bidiExtended, x.flank);
    a(x.conflictLanes, x.conflictLinks, x.foes, x.subs, x.reversals, x.sidings, x.deadlocks, x.trains);
    a(x.active, x.firstVehicle, x.events);
}
inline void fields(Codec& a, RailLinkInfo& x) {
    a(x.link, x.controlled, x.driveways, x.lastRerouteVehicle, x.lastRerouteTime);
}
inline void fields(Codec& a, RailSignal& x) {
    a(x.tls, x.id, x.links, x.state, x.driveWayIndex, x.movingBlock, x.constraints);
}
inline void fields(Codec& a, RailConstraint& x) {
    a(x.type, x.foeTrip, x.foeSignal, x.limit, x.active, x.trackers);
}
inline void fields(Codec& a, PassedTracker& x) {
    a(x.lane, x.passed, x.lastIndex);
}
inline void fields(Codec& a, RailWaitRelation& x) {
    a(x.railSignal, x.foe, x.constraint);
}
inline void fields(Codec& a, RailDeadlockFound& x) {
    a(x.resolved, x.seen, x.circle);
}
inline void fields(Codec& a, DriveWayEvent& x) {
    a(x.veh, x.lane, x.aux, x.enter, x.oldRoute);
}
inline void fields(Codec& a, FlowDef& x) {
    a(x.id, x.type, x.typeName, x.route, x.routeName, x.speedFactor, x.begin, x.end, x.poisson, x.value, x.number, x.proto);
    a(x.stops);
}
inline void fields(Codec& a, RouterProhibition& x) {
    a(x.edge, x.permissions, x.end);
}
inline void fields(Codec& a, Taz& x) {
    a(x.id, x.sources, x.sinks);
}
template<class F> void visitSim(F field, Codec* archive = nullptr) {
    field(&Sim::vehicleSteps);
    field(&Sim::peakRunning);
    field(&Sim::departedEvents);
    field(&Sim::arrivedEvents);
    field(&Sim::loadedEvents);
    field(&Sim::teleportStarts);
    field(&Sim::teleportEnds);
    field(&Sim::loadedVehicles);
    field(&Sim::waitIntervals);
    field(&Sim::remainingFlowVehicles);
    field(&Sim::net);
    field(&Sim::types);
    field(&Sim::routes);
    field(&Sim::routeStops);
    field(&Sim::rerouteStops);
    field(&Sim::routePeriods);
    field(&Sim::busStops);
    field(&Sim::stopsForbidOvertaking);
    field(&Sim::busStopIdx);
    field(&Sim::namedStops);
    field(&Sim::typeIdx);
    field(&Sim::routeIdx);
    field(&Sim::flows);
    field(&Sim::lastFlow);
    field(&Sim::typeDists);
    field(&Sim::routeDists);
    field(&Sim::veh);
    field(&Sim::kin);
    field(&Sim::lanes);
    field(&Sim::edgesRT);
    field(&Sim::approaching);
    field(&Sim::approachMoved);
    // Older archives included link lists per worker partition. Keep only the
    // empty length slot on disk and consume old lists without restoring them.
    if (archive) {
        std::vector<std::vector<int>> obsolete;
        (*archive)(obsolete);
    }
    field(&Sim::tlsRT);
    field(&Sim::loops);
    field(&Sim::laneLoops);
    field(&Sim::now);
    field(&Sim::step);
    field(&Sim::maxSpeedFactor);
    field(&Sim::minDecel);
    field(&Sim::maxMinGap);
    field(&Sim::collisionRows);
    field(&Sim::pending);
    field(&Sim::fileVehicles);
    field(&Sim::scheduledVehicles);
    field(&Sim::clientDepartures);
    field(&Sim::nextToLoad);
    field(&Sim::buildCursor);
    field(&Sim::nextBuildTime);
    field(&Sim::routeLastDepart);
    field(&Sim::running);
    field(&Sim::transfer);
    field(&Sim::insertFailed);
    field(&Sim::insertFailedLanes);
    field(&Sim::insertFailedOnEdge);
    field(&Sim::activeLanes);
    field(&Sim::laneActive);
    field(&Sim::partialLanes);
    field(&Sim::laneTouched);
    field(&Sim::nArrived);
    field(&Sim::nTeleported);
    field(&Sim::nTeleJam);
    field(&Sim::nTeleYield);
    field(&Sim::nTeleWrongLane);
    field(&Sim::nEmergencyStops);
    field(&Sim::nCollisions);
    field(&Sim::nLCStages);
    field(&Sim::nInserted);
    field(&Sim::lcEvents);
    field(&Sim::tripRows);
    field(&Sim::nLcPartialRebuilds);
    field(&Sim::lcStageEdges);
    field(&Sim::cfVars);
    field(&Sim::lat);
    field(&Sim::sl);
    field(&Sim::lcStratBlockedSnap);
    field(&Sim::latSnap);
    field(&Sim::lcManeuverSnap);
    field(&Sim::lcSpeedLatSnap);
    field(&Sim::sublane);
    field(&Sim::latRes);
    field(&Sim::cfHaveVars);
    field(&Sim::lcApproaches);
    field(&Sim::insertionPosLat);
    field(&Sim::descheduled);
    field(&Sim::rrEdges);
    field(&Sim::rtActive);
    field(&Sim::rtAdapt);
    field(&Sim::rtEngineFrom);
    field(&Sim::rtEdgeUpdates);
    field(&Sim::rtViaSucc);
    field(&Sim::tazs);
    field(&Sim::tazIdx);
    field(&Sim::rtPenalty);
    field(&Sim::rtPerm);
    field(&Sim::rtPermOrig);
    field(&Sim::rtHaveExtras);
    field(&Sim::preferenceLines);
    field(&Sim::rtPref);
    field(&Sim::rtPriorityFactor);
    field(&Sim::rtMinPriority);
    field(&Sim::rtPriorityRange);
    field(&Sim::rtSpeed);
    field(&Sim::rtPast);
    field(&Sim::rtBikeSpeed);
    field(&Sim::rtBikePast);
    field(&Sim::rtSteps);
    field(&Sim::rtPastIdx);
    field(&Sim::rtLastAdaptation);
    field(&Sim::rtNextAdaptation);
    field(&Sim::edgeDelayed);
    field(&Sim::preRerouteQueue);
    field(&Sim::rerouteQueue);
    field(&Sim::rtDue);
    field(&Sim::loadedWeights);
    field(&Sim::rerouters);
    field(&Sim::rerouterIdx);
    field(&Sim::laneRerouters);
    field(&Sim::speedSignLines);
    field(&Sim::trackAccumulatedWaiting);
    field(&Sim::vehIdOrder);
    field(&Sim::deferReroutes);
    field(&Sim::parkingAreas);
    field(&Sim::parkingAreaIdx);
    field(&Sim::laneParkingAreas);
    field(&Sim::paStart);
    field(&Sim::paStartStep);
    field(&Sim::laneExecOrder);
    field(&Sim::laneExecStep);
    field(&Sim::driveWays);
    field(&Sim::dwHot);
    field(&Sim::dwFoeOf);
    field(&Sim::nRsUpdates);
    field(&Sim::nRsSpeculative);
    field(&Sim::nRsReevaluated);
    field(&Sim::rsCommitting);
    field(&Sim::dwTouched);
    field(&Sim::rsTouched);
    field(&Sim::dwTouchedList);
    field(&Sim::rsTouchedList);
    field(&Sim::dwLookup);
    field(&Sim::railSignals);
    field(&Sim::tlsRail);
    field(&Sim::laneDriveWays);
    field(&Sim::switchDriveWays);
    field(&Sim::reversalDriveWays);
    field(&Sim::departureDriveways);
    field(&Sim::departureDrivewaysEnds);
    field(&Sim::endingDriveways);
    field(&Sim::departDrivewayIndex);
    field(&Sim::activeRailSignals);
    field(&Sim::railWaitRelations);
    field(&Sim::railConstraintLines);
    field(&Sim::railConstraints);
    field(&Sim::passedTrackers);
    field(&Sim::laneTracker);
    field(&Sim::railTripIdLookup);
    field(&Sim::railWrittenDeadlocks);
    field(&Sim::deadlockRows);
    field(&Sim::dwEvents);
    field(&Sim::railSignalized);
    field(&Sim::railActive);
    field(&Sim::railNewRoutes);
    field(&Sim::railRerouted);
    field(&Sim::railDeadlockLines);
    field(&Sim::railDeadlockChecks);
    field(&Sim::dwSucc);
    field(&Sim::dwPred);
    field(&Sim::kinSnap);
    field(&Sim::lcSnapStage);
    field(&Sim::lcCurStage);
    field(&Sim::lcStateSnap);
    field(&Sim::lcLeftSpaceSnap);
    field(&Sim::bruttoSnap);
    field(&Sim::lcMessages);
    field(&Sim::lcEventsPerEdge);
    field(&Sim::lcShadowPerEdge);
    field(&Sim::edgeLevel);
    field(&Sim::edgesByLevel);
    field(&Sim::edgesByColor);
    field(&Sim::lcEdges);
    field(&Sim::lcCheckOpened);
    field(&Sim::nLaneChangesTotal);
    field(&Sim::lcEdgeColor);
    field(&Sim::lcColorRank);
    field(&Sim::lcNbr);
    field(&Sim::lcPending);
    field(&Sim::nLcScheduleConflicts);
    field(&Sim::lcMaxSpanEdges);
    field(&Sim::nFurtherOverflow);
    field(&Sim::bruttoSnapLanes);
    field(&Sim::bruttoSnapMark);
    field(&Sim::pendingEdits);
    field(&Sim::scheduledEdits);
    field(&Sim::nextScheduledEdit);
    field(&Sim::seenNetVersion);
    field(&Sim::activeList);
    field(&Sim::trackActiveList);
    field(&Sim::amActive);
    field(&Sim::changedState);
    field(&Sim::lcToAdd);
    field(&Sim::routeMetadata);
    field(&Sim::sortedRoutes);
    field(&Sim::vehicleStats);
    field(&Sim::walkStats);
    field(&Sim::rideStats);
    field(&Sim::emergencyBraking);
    field(&Sim::reportedPersons);
    field(&Sim::personsLoaded);
    field(&Sim::personsInserted);
    field(&Sim::personsFinished);
    field(&Sim::personsTerminated);
    field(&Sim::personTeleports);
    field(&Sim::xmlLoaded);
    field(&Sim::xmlFlowLoaded);
    field(&Sim::xmlDiscarded);
    field(&Sim::randomPersonFlows);
    field(&Sim::xmlLoads);
    field(&Sim::xmlLoadCursor);
    field(&Sim::xmlDepartDelay);
    field(&Sim::xmlTravelTime);
    field(&Sim::edSampled);
    field(&Sim::edDist);
    field(&Sim::edWait);
    field(&Sim::edEntered);
    field(&Sim::edLastEnd);
    field(&Sim::persons);
    field(&Sim::personDepartPos);
    field(&Sim::personLineNumbers);
    field(&Sim::personLines);
    field(&Sim::waiting4Departure);
    field(&Sim::waitingUntil);
    field(&Sim::nPersonsRunning);
    field(&Sim::nPersonsArrived);
    field(&Sim::nPersonsEnded);
    field(&Sim::nPedsActive);
    field(&Sim::nPedsJammed);
    field(&Sim::timegapCrossing);
    field(&Sim::striping);
    field(&Sim::pedUsingInternalLanes);
    field(&Sim::ptScheds);
    field(&Sim::imPrefFactor);
    field(&Sim::vDefDepartLane);
    field(&Sim::vDefDepartSpeed);
    field(&Sim::pstates);
    field(&Sim::pedsOnLane);
    field(&Sim::pedActiveLanes);
    field(&Sim::approachingPersons);
    field(&Sim::waPaths);
    field(&Sim::waPathIdx);
    field(&Sim::minNextLength);
    field(&Sim::waFoes);
    field(&Sim::edgePersons);
    field(&Sim::personRows);
    field(&Sim::waiting4Vehicle);
    field(&Sim::waiting4Container);
    field(&Sim::nWaitingForVehicle);
    field(&Sim::nWalking);
    field(&Sim::haveNewWaiting);
    field(&Sim::triggeredWaiting);
    field(&Sim::nTriggeredDepart);
    field(&Sim::triggeredDue);
    field(&Sim::nVehWaiting);
    field(&Sim::rideArrivedWithVehicle);
    field(&Sim::alightLane);
    field(&Sim::alightLaneVehicles);
    field(&Sim::haveJoinSplit);
    field(&Sim::accessEvents);
    field(&Sim::pedParallel);
    field(&Sim::pedNonInteracting);
    field(&Sim::niEvents);
    field(&Sim::niEventSeq);
    field(&Sim::client);
}
inline void fields(Codec& a, Sim::ApproachRec& x) {
    a(x.link, x.ap);
}
inline void fields(Codec& a, Sim::RailRouteEdge& x) {
    a(x.original, x.turnaround, x.isVirtual, x.replacement, x.maxLength, x.startLength, x.via);
}
inline void fields(Codec& a, Sim::LoadedWeight& x) {
    a(x.begin, x.end, x.value);
}
inline void fields(Codec& a, Sim::RerouteInterval& x) {
    a(x.begin, x.end, x.closed, x.prohibitions, x.closedPermSet, x.closedLanes, x.closedLanesAffected);
    a(x.edgeProbs, x.edgeProbSum, x.isVia, x.routeProbs, x.routeProbSum, x.parkAreas, x.parkProbs);
    a(x.parkProbSum, x.permissionsAllowAll, x.overtakeLocations, x.stopAlternatives);
}
inline void fields(Codec& a, Sim::RerouteInterval::OvertakeLocation& x) {
    a(x.main, x.siding, x.sidingExit, x.sidingLength, x.minSaving, x.defer);
}
inline void fields(Codec& a, Sim::Rerouter& x) {
    a(x.id, x.edges, x.prob, x.off, x.timeThreshold, x.vTypes, x.vTypeIdx, x.intervals, x.haveParkProbs);
    a(x.distanceWeight, x.haveClosingUntil);
}
inline void fields(Codec& a, Sim::DeferredReroute& x) {
    a(x.veh, x.rerouter, x.interval, x.preMove, x.kin, x.routeIdx, x.taskOrder, x.seq, x.ownLaneAreas);
}
inline void fields(Codec& a, Sim::DwHot& x) {
    a(x.nTrains, x.origin, x.occFoes);
}
inline void fields(Codec& a, Sim::RsSpec& x) {
    a(x.abort, x.keep, x.state, x.reads, x.activeWrites, x.waits);
}
inline void fields(Codec& a, Sim::DwLookup& x) {
    a(x.link, x.firstIt, x.tailLen, x.dw, x.tailHash);
}
inline void fields(Codec& a, Sim::EditRequest& x) {
    a(x.kind, x.target, x.value, x.speedModified, x.closing, x.reopen, x.phases);
}
inline void fields(Codec& a, Sim::TripStats& x) {
    a(x.count, x.distance, x.speed, x.duration, x.waiting, x.loss, x.delay);
}
inline void fields(Codec& a, Sim::RideStats& x) {
    a(x.count, x.bus, x.rail, x.taxi, x.bike, x.aborted, x.distance, x.duration, x.waiting);
}
inline void fields(Codec& a, Sim::BrakeWarning& x) {
    a(x.vehicle, x.lane, x.decel, x.wished, x.severity);
}
inline void fields(Codec& a, Sim::LoadBatch& x) {
    a(x.at, x.vehicles, x.people);
}
inline void fields(Codec& a, Sim::PTSched& x) {
    a(x.flow, x.id, x.line, x.begin, x.offset, x.lastDepart, x.repetitionNumber, x.stops);
}
inline void fields(Codec& a, Sim::Alighting& x) {
    a(x.person, x.vehicle, x.lane, x.laneVehicles);
}
inline void fields(Codec& a, Sim::PedEvent& x) {
    a(x.kind, x.person, x.a, x.psi, x.arrivalTime, x.leavingTime);
}
inline void fields(Codec& a, TraciProgram& x) {
    a(x.id, x.type, x.phases, x.params, x.runtime);
}
inline void fields(Codec& a, Subscription& x) {
    a(x.domain, x.id, x.begin, x.end, x.vars);
}
inline void fields(Codec& a, ClientState& x) {
    a(x.initialized, x.routeNames, x.subscriptions, x.inactivePrograms);
}
