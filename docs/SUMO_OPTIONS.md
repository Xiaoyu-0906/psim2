# SUMO 1.28.0 command-line options

An unknown name fails. Explicit nonempty template defaults for unsupported options are accepted silently. Other unsupported values fail unless explicitly allowed with `--psim2.allow-unsupported`. GUI-only options, options that only quiet or format the console log, and `--device.rerouting.threads` are accepted silently, as `sumo` accepts them. `--meso-lane-queue` has no effect on microscopic lanes. `--mesosim` remains unsupported. Options that request a log or report psim2 does not write are accepted with a warning unless `--no-warnings` is set. Additional files that request unsupported detector, probe or timed-event output, or that contain unsupported calibrators, unbound WAUTs or vaporizers, require `--psim2.allow-unsupported` to continue without them. See [time-of-day programs](ROAD_CONTROL.md#time-of-day-programs) for supported WAUT bindings. See [type calibration](ROAD_CONTROL.md#type-calibration) for supported entry rules. See [Static checks and XML outputs](SUMO_OUTPUTS.md) for restrictions including deterministic statistics, discrete lane changes and additional file includes. See [checkpoints](STATE.md) for state option limits.

Discrete lane changes produce only a change event. As in SUMO, `--lanechange-output.started` and `--lanechange-output.ended` add no events in that mode. Lane change output with sublane or continuous motion remains unsupported.

For a route whose next edge cannot be reached from any lane permitted to the vehicle, `--time-to-teleport.disconnected` replaces the ordinary waiting limit. A negative value keeps the ordinary rule. Zero means the first step with positive waiting time. This option does not allow disconnected input by itself.

| Option | Aliases | Type | Handling |
|---|---|---|---|
| `--configuration-file` | c configuration | FILE | Launcher |
| `--save-configuration` | C save-config | FILE | Launcher |
| `--save-configuration.relative` | save-config.relative | BOOL | Launcher |
| `--save-template` |  | FILE | Unsupported |
| `--save-schema` |  | FILE | Unsupported |
| `--save-commented` | save-template.commented | BOOL | Unsupported |
| `--net-file` | n net | FILE | Launcher |
| `--route-files` | r routes | FILE | Launcher |
| `--additional-files` | a additional | FILE | Launcher |
| `--weight-files` | w weights | FILE | Converter |
| `--weight-attribute` | measure x | STR | Unsupported |
| `--load-state` |  | FILE | Engine |
| `--load-state.offset` |  | TIME | Engine |
| `--load-state.remove-vehicles` |  | STR[] | Engine |
| `--junction-taz` |  | BOOL | Converter |
| `--write-license` |  | BOOL | Unsupported |
| `--write-metadata` |  | BOOL | Unsupported |
| `--output-prefix` |  | STR | Launcher |
| `--output-suffix` |  | STR | Unsupported |
| `--precision` |  | INT | Unsupported |
| `--precision.geo` |  | INT | Unsupported |
| `--output.compression` |  | STR | Unsupported |
| `--output.format` |  | STR | Unsupported |
| `--output.column-header` |  | STR | Unsupported |
| `--output.column-separator` |  | STR | Unsupported |
| `--human-readable-time` | H | BOOL | Unsupported |
| `--netstate-dump` | ndump netstate netstate-output | FILE | Unsupported |
| `--netstate-dump.empty-edges` | dump-empty-edges netstate-output.empty-edges netstate.empty-edges | BOOL | Unsupported |
| `--netstate-dump.precision` | dump-precision netstate-output.precision netstate.precision | INT | Unsupported |
| `--emission-output` |  | FILE | Unsupported |
| `--emission-output.precision` |  | INT | Unsupported |
| `--emission-output.geo` |  | BOOL | Unsupported |
| `--emission-output.step-scaled` |  | BOOL | Unsupported |
| `--emission-output.attributes` |  | STR[] | Unsupported |
| `--battery-output` |  | FILE | Unsupported |
| `--battery-output.precision` |  | INT | Unsupported |
| `--elechybrid-output` |  | FILE | Unsupported |
| `--elechybrid-output.precision` |  | INT | Unsupported |
| `--elechybrid-output.aggregated` |  | BOOL | Unsupported |
| `--chargingstations-output` |  | FILE | Unsupported |
| `--chargingstations-output.aggregated` |  | BOOL | Unsupported |
| `--chargingstations-output.aggregated.write-unfinished` |  | BOOL | Unsupported |
| `--overheadwiresegments-output` |  | FILE | Unsupported |
| `--substations-output` |  | FILE | Unsupported |
| `--substations-output.precision` |  | INT | Unsupported |
| `--fcd-output` |  | FILE | Engine |
| `--fcd-output.geo` |  | BOOL | Unsupported |
| `--fcd-output.utm` |  | BOOL | Unsupported |
| `--fcd-output.signals` |  | BOOL | Unsupported |
| `--fcd-output.distance` |  | BOOL | Unsupported |
| `--fcd-output.acceleration` |  | BOOL | Engine |
| `--fcd-output.speed-relative` |  | BOOL | Unsupported |
| `--fcd-output.max-leader-distance` |  | FLOAT | Unsupported |
| `--fcd-output.params` |  | STR[] | Unsupported |
| `--fcd-output.filter-edges.input-file` |  | FILE | Unsupported |
| `--fcd-output.attributes` |  | STR[] | Unsupported |
| `--fcd-output.filter-shapes` |  | STR[] | Unsupported |
| `--fcd-output.skip-empty` |  | BOOL | Unsupported |
| `--person-fcd-output` | person-fcd | FILE | Unsupported |
| `--device.ssm.filter-edges.input-file` |  | FILE | Unsupported |
| `--full-output` |  | FILE | Unsupported |
| `--queue-output` |  | FILE | Unsupported |
| `--queue-output.period` |  | TIME | Unsupported |
| `--queue-output.aggregation` |  | TIME | Unsupported |
| `--queue-output.speed-threshold` |  | FLOAT | Unsupported |
| `--queue-output.percentile` |  | FLOAT | Unsupported |
| `--queue-output.skip-empty` |  | BOOL | Unsupported |
| `--vtk-output` |  | FILE | Unsupported |
| `--amitran-output` |  | FILE | Unsupported |
| `--summary-output` | summary | FILE | Engine |
| `--summary-output.period` |  | TIME | Engine |
| `--person-summary-output` |  | FILE | Engine |
| `--tripinfo-output` | tripinfo | FILE | Engine |
| `--tripinfo-output.write-unfinished` |  | BOOL | Engine |
| `--tripinfo-output.write-undeparted` |  | BOOL | Unsupported |
| `--personinfo-output` | personinfo | FILE | Unsupported |
| `--vehroute-output` | vehroutes | FILE | Engine |
| `--vehroute-output.exit-times` | vehroutes.exit-times | BOOL | Engine |
| `--vehroute-output.last-route` | vehroutes.last-route | BOOL | Engine |
| `--vehroute-output.sorted` | vehroutes.sorted | BOOL | Engine |
| `--vehroute-output.dua` | vehroutes.dua | BOOL | Unsupported |
| `--vehroute-output.cost` |  | BOOL | Unsupported |
| `--vehroute-output.intended-depart` | vehroutes.intended-depart | BOOL | Engine |
| `--vehroute-output.route-length` | vehroutes.route-length | BOOL | Engine |
| `--vehroute-output.write-unfinished` |  | BOOL | Engine |
| `--vehroute-output.skip-ptlines` |  | BOOL | Engine |
| `--vehroute-output.incomplete` |  | BOOL | Unsupported |
| `--vehroute-output.stop-edges` |  | BOOL | Unsupported |
| `--vehroute-output.speedfactor` |  | BOOL | Unsupported |
| `--vehroute-output.internal` |  | BOOL | Unsupported |
| `--personroute-output` | personroutes | FILE | Unsupported |
| `--link-output` |  | FILE | Unsupported |
| `--railsignal-block-output` |  | FILE | Unsupported |
| `--railsignal-vehicle-output` |  | FILE | Unsupported |
| `--bt-output` |  | FILE | Unsupported |
| `--lanechange-output` |  | FILE | Engine |
| `--lanechange-output.started` |  | BOOL | Accepted, no effect |
| `--lanechange-output.ended` |  | BOOL | Accepted, no effect |
| `--lanechange-output.xy` |  | BOOL | Unsupported |
| `--stop-output` |  | FILE | Engine |
| `--stop-output.write-unfinished` |  | BOOL | Unsupported |
| `--collision-output` |  | FILE | Unsupported |
| `--edgedata-output` |  | FILE | Launcher |
| `--lanedata-output` |  | FILE | Launcher |
| `--statistic-output` | statistics-output | FILE | Engine |
| `--deadlock-output` |  | FILE | Unsupported |
| `--save-state.times` |  | STR[] | Engine |
| `--save-state.period` |  | TIME | Engine |
| `--save-state.period.keep` |  | INT | Engine |
| `--save-state.prefix` |  | FILE | Engine |
| `--save-state.suffix` |  | STR | Engine |
| `--save-state.files` |  | FILE | Engine |
| `--save-state.rng` |  | BOOL | Engine |
| `--save-state.transportables` |  | BOOL | Engine |
| `--save-state.constraints` |  | BOOL | Engine |
| `--save-state.precision` |  | INT | Engine |
| `--pedestrian.jupedsim.wkt` |  | FILE | Unsupported |
| `--pedestrian.jupedsim.wkt.geo` |  | BOOL | Unsupported |
| `--pedestrian.jupedsim.py` |  | FILE | Unsupported |
| `--begin` | b | TIME | Launcher |
| `--end` | e | TIME | Launcher |
| `--step-length` |  | TIME | Converter |
| `--step-method.ballistic` |  | BOOL | Engine |
| `--extrapolate-departpos` |  | BOOL | Engine |
| `--threads` |  | INT | Engine |
| `--lateral-resolution` |  | FLOAT | Engine |
| `--route-steps` | s | TIME | Engine |
| `--no-internal-links` |  | BOOL | Converter |
| `--ignore-junction-blocker` |  | TIME | Engine |
| `--ignore-route-errors` |  | BOOL | Engine |
| `--ignore-accidents` |  | BOOL | Unsupported |
| `--collision.action` |  | STR | Engine |
| `--intermodal-collision.action` |  | STR | Unsupported |
| `--collision.stoptime` |  | TIME | Engine |
| `--intermodal-collision.stoptime` |  | TIME | Unsupported |
| `--collision.check-junctions` |  | BOOL | Engine |
| `--collision.check-junctions.mingap` |  | FLOAT | Engine |
| `--collision.mingap-factor` |  | FLOAT | Engine |
| `--keep-after-arrival` |  | TIME | Unsupported |
| `--max-num-vehicles` |  | INT | Engine |
| `--max-num-persons` |  | INT | Unsupported |
| `--max-num-teleports` |  | INT | Unsupported |
| `--scale` |  | FLOAT | Converter |
| `--scale-suffix` |  | STR | Unsupported |
| `--time-to-teleport` |  | TIME | Engine |
| `--time-to-teleport.highways` |  | TIME | Unsupported |
| `--time-to-teleport.highways.min-speed` |  | FLOAT | Unsupported |
| `--time-to-teleport.disconnected` |  | TIME | Engine |
| `--time-to-teleport.remove` |  | BOOL | Engine |
| `--time-to-teleport.remove-constraint` |  | BOOL | Engine |
| `--time-to-teleport.ride` |  | TIME | Unsupported |
| `--time-to-teleport.bidi` |  | TIME | Engine |
| `--time-to-teleport.railsignal-deadlock` |  | TIME | Engine |
| `--waiting-time-memory` |  | TIME | Engine |
| `--startup-wait-threshold` |  | TIME | Engine |
| `--max-depart-delay` |  | TIME | Engine |
| `--sloppy-insert` |  | BOOL | Unsupported |
| `--eager-insert` |  | BOOL | Engine |
| `--emergency-insert` |  | BOOL | Engine |
| `--insertion-checks` |  | STR | Engine |
| `--random-depart-offset` |  | TIME | Unsupported |
| `--lanechange.duration` |  | TIME | Engine |
| `--lanechange.overtake-right` |  | BOOL | Engine |
| `--tls.all-off` |  | BOOL | Engine |
| `--tls.actuated.show-detectors` |  | BOOL | Accepted with warning |
| `--tls.actuated.jam-threshold` |  | FLOAT | Engine |
| `--tls.actuated.detector-length` |  | FLOAT | Engine |
| `--tls.delay_based.detector-range` |  | FLOAT | Engine |
| `--tls.yellow.min-decel` |  | FLOAT | Unsupported |
| `--railsignal-moving-block` | railsignal.moving-block | BOOL | Engine |
| `--railsignal.moving-block.default-classes` |  | STR[] | Engine |
| `--railsignal.moving-block.max-dist` |  | FLOAT | Engine |
| `--railsignal.max-block-length` |  | FLOAT | Engine |
| `--railsignal.default-classes` |  | STR[] | Engine |
| `--slope-centered` |  | BOOL | Unsupported |
| `--time-to-impatience` |  | TIME | Engine |
| `--default.departspeed` |  | STR | Converter |
| `--default.departlane` |  | STR | Converter |
| `--default.action-step-length` |  | FLOAT | Engine |
| `--default.carfollowmodel` | carfollow.model | STR | Unsupported |
| `--default.speeddev` |  | FLOAT | Converter |
| `--default.emergencydecel` |  | STR | Converter |
| `--overhead-wire.solver` |  | BOOL | Unsupported |
| `--overhead-wire.recuperation` |  | BOOL | Unsupported |
| `--overhead-wire.substation-current-limits` |  | BOOL | Unsupported |
| `--emergencydecel.warning-threshold` |  | FLOAT | Engine |
| `--parking.maneuver` |  | BOOL | Unsupported |
| `--use-stop-ended` |  | BOOL | Converter |
| `--use-stop-started` |  | BOOL | Engine |
| `--pedestrian.model` |  | STR | Engine |
| `--pedestrian.timegap-crossing` |  | FLOAT | Engine |
| `--pedestrian.striping.stripe-width` |  | FLOAT | Engine |
| `--pedestrian.striping.dawdling` |  | FLOAT | Engine |
| `--pedestrian.striping.mingap-to-vehicle` |  | FLOAT | Engine |
| `--pedestrian.striping.jamtime` |  | TIME | Engine |
| `--pedestrian.striping.jamtime.crossing` |  | TIME | Engine |
| `--pedestrian.striping.jamtime.narrow` |  | TIME | Engine |
| `--pedestrian.striping.jamfactor` |  | FLOAT | Engine |
| `--pedestrian.striping.reserve-oncoming` |  | FLOAT | Engine |
| `--pedestrian.striping.reserve-oncoming.junctions` |  | FLOAT | Engine |
| `--pedestrian.striping.reserve-oncoming.max` |  | FLOAT | Engine |
| `--pedestrian.striping.legacy-departposlat` |  | BOOL | Engine |
| `--pedestrian.striping.walkingarea-detail` |  | INT | Engine |
| `--pedestrian.jupedsim.step-length` |  | TIME | Unsupported |
| `--pedestrian.jupedsim.exit-tolerance` |  | FLOAT | Unsupported |
| `--pedestrian.jupedsim.model` |  | STR | Unsupported |
| `--pedestrian.jupedsim.strength-neighbor-repulsion` |  | FLOAT | Unsupported |
| `--pedestrian.jupedsim.range-neighbor-repulsion` |  | FLOAT | Unsupported |
| `--pedestrian.jupedsim.strength-geometry-repulsion` |  | FLOAT | Unsupported |
| `--pedestrian.jupedsim.range-geometry-repulsion` |  | FLOAT | Unsupported |
| `--ride.stop-tolerance` |  | FLOAT | Unsupported |
| `--mapmatch.distance` |  | FLOAT | Converter |
| `--mapmatch.junctions` |  | BOOL | Converter |
| `--mapmatch.taz` |  | BOOL | Converter |
| `--weights.turnaround-penalty` |  | FLOAT | Engine |
| `--weights.reversal-penalty` |  | FLOAT | Engine |
| `--persontrip.walk-opposite-factor` |  | FLOAT | Engine |
| `--routing-algorithm` |  | STR | Unsupported |
| `--weights.random-factor` |  | FLOAT | Engine |
| `--weights.random-factor.dynamic` |  | BOOL | Engine |
| `--weights.minor-penalty` |  | FLOAT | Engine |
| `--weights.tls-penalty` |  | FLOAT | Unsupported |
| `--weights.priority-factor` |  | FLOAT | Engine |
| `--weights.separate-turns` |  | FLOAT | Engine |
| `--astar.all-distances` |  | FILE | Unsupported |
| `--astar.landmark-distances` |  | FILE | Unsupported |
| `--persontrip.walkfactor` |  | FLOAT | Engine |
| `--persontrip.transfer.car-walk` |  | STR[] | Engine |
| `--persontrip.transfer.taxi-walk` |  | STR[] | Engine |
| `--persontrip.transfer.walk-taxi` |  | STR[] | Engine |
| `--persontrip.default.group` |  | STR | Unsupported |
| `--persontrip.taxi.waiting-time` |  | TIME | Engine |
| `--persontrip.ride-public-line` |  | BOOL | Engine |
| `--railway.max-train-length` |  | FLOAT | Engine |
| `--replay-rerouting` |  | BOOL | Unsupported |
| `--device.rerouting.probability` |  | FLOAT | Engine |
| `--device.rerouting.explicit` | device.rerouting.knownveh | STR[] | Engine |
| `--device.rerouting.deterministic` |  | BOOL | Unsupported |
| `--device.rerouting.period` | device.routing.period | TIME | Engine |
| `--device.rerouting.pre-period` | device.routing.pre-period | TIME | Engine |
| `--device.rerouting.adaptation-weight` | device.routing.adaptation-weight | FLOAT | Engine |
| `--device.rerouting.adaptation-steps` | device.routing.adaptation-steps | INT | Engine |
| `--device.rerouting.adaptation-interval` | device.routing.adaptation-interval | TIME | Engine |
| `--device.rerouting.cch-update-threshold.factor` |  | FLOAT | Unsupported |
| `--device.rerouting.cch-update-threshold.constant` |  | TIME | Unsupported |
| `--device.rerouting.cch-ensemble` |  | INT | Unsupported |
| `--device.rerouting.threshold.factor` |  | FLOAT | Engine |
| `--device.rerouting.threshold.constant` |  | TIME | Engine |
| `--device.rerouting.invalidation` |  | BOOL | Unsupported |
| `--device.rerouting.with-taz` | device.routing.with-taz with-taz | BOOL | Engine and converter |
| `--device.rerouting.mode` |  | STR | Engine |
| `--device.rerouting.init-with-loaded-weights` |  | BOOL | Engine |
| `--device.rerouting.threads` | routing-threads | INT | Accepted, no effect |
| `--device.rerouting.synchronize` |  | BOOL | Engine |
| `--device.rerouting.railsignal` |  | BOOL | Engine |
| `--device.rerouting.bike-speeds` |  | BOOL | Engine |
| `--device.rerouting.output` |  | FILE | Unsupported |
| `--person-device.rerouting.probability` |  | FLOAT | Unsupported |
| `--person-device.rerouting.explicit` | person-device.rerouting.knownveh | STR[] | Unsupported |
| `--person-device.rerouting.deterministic` |  | BOOL | Unsupported |
| `--person-device.rerouting.period` | person-device.routing.period | TIME | Unsupported |
| `--person-device.rerouting.mode` |  | STR | Unsupported |
| `--person-device.rerouting.scope` |  | STR | Unsupported |
| `--verbose` | v | BOOL | Accepted with warning |
| `--print-options` |  | BOOL | Unsupported |
| `--help` | ? | BOOL | Launcher |
| `--version` | V | BOOL | Launcher |
| `--xml-validation` | X | STR | Accepted with warning |
| `--xml-validation.net` |  | STR | Accepted with warning |
| `--xml-validation.routes` |  | STR | Accepted with warning |
| `--no-warnings` | W suppress-warnings | BOOL | Launcher |
| `--aggregate-warnings` |  | INT | Accepted, no effect |
| `--log` | l log-file | FILE | Accepted with warning |
| `--message-log` |  | FILE | Accepted with warning |
| `--error-log` |  | FILE | Accepted with warning |
| `--log.timestamps` |  | BOOL | Accepted, no effect |
| `--log.processid` |  | BOOL | Unsupported |
| `--language` |  | STR | Accepted, no effect |
| `--duration-log.disable` | no-duration-log | BOOL | Accepted, no effect |
| `--duration-log.statistics` | t | BOOL | Accepted with warning |
| `--no-step-log` |  | BOOL | Accepted, no effect |
| `--step-log.period` |  | INT | Unsupported |
| `--emissions.volumetric-fuel` |  | BOOL | Unsupported |
| `--phemlight-path` |  | FILE | Unsupported |
| `--phemlight-year` |  | INT | Unsupported |
| `--phemlight-temperature` |  | FLOAT | Unsupported |
| `--device.emissions.probability` |  | FLOAT | Unsupported |
| `--device.emissions.explicit` | device.emissions.knownveh | STR[] | Unsupported |
| `--device.emissions.deterministic` |  | BOOL | Unsupported |
| `--device.emissions.begin` |  | STR | Unsupported |
| `--device.emissions.period` |  | STR | Unsupported |
| `--device.btreceiver.probability` |  | FLOAT | Unsupported |
| `--device.btreceiver.explicit` | device.btreceiver.knownveh | STR[] | Unsupported |
| `--device.btreceiver.deterministic` |  | BOOL | Unsupported |
| `--device.btreceiver.range` |  | FLOAT | Unsupported |
| `--device.btreceiver.all-recognitions` |  | BOOL | Unsupported |
| `--device.btreceiver.offtime` |  | FLOAT | Unsupported |
| `--device.btsender.probability` |  | FLOAT | Unsupported |
| `--device.btsender.explicit` | device.btsender.knownveh | STR[] | Unsupported |
| `--device.btsender.deterministic` |  | BOOL | Unsupported |
| `--person-device.btsender.probability` |  | FLOAT | Unsupported |
| `--person-device.btsender.explicit` | person-device.btsender.knownveh | STR[] | Unsupported |
| `--person-device.btsender.deterministic` |  | BOOL | Unsupported |
| `--person-device.btreceiver.probability` |  | FLOAT | Unsupported |
| `--person-device.btreceiver.explicit` | person-device.btreceiver.knownveh | STR[] | Unsupported |
| `--person-device.btreceiver.deterministic` |  | BOOL | Unsupported |
| `--device.stationfinder.probability` |  | FLOAT | Unsupported |
| `--device.stationfinder.explicit` | device.stationfinder.knownveh | STR[] | Unsupported |
| `--device.stationfinder.deterministic` |  | BOOL | Unsupported |
| `--device.stationfinder.rescueTime` |  | TIME | Unsupported |
| `--device.stationfinder.rescueAction` |  | STR | Unsupported |
| `--device.stationfinder.reserveFactor` |  | FLOAT | Unsupported |
| `--device.stationfinder.emptyThreshold` |  | FLOAT | Unsupported |
| `--device.stationfinder.radius` |  | TIME | Unsupported |
| `--device.stationfinder.maxEuclideanDistance` |  | FLOAT | Unsupported |
| `--device.stationfinder.repeat` |  | TIME | Unsupported |
| `--device.stationfinder.chargeType` |  | STR | Unsupported |
| `--device.stationfinder.waitForCharge` |  | TIME | Unsupported |
| `--device.stationfinder.minOpportunityDuration` |  | TIME | Unsupported |
| `--device.stationfinder.saturatedChargeLevel` |  | FLOAT | Unsupported |
| `--device.stationfinder.needToChargeLevel` |  | FLOAT | Unsupported |
| `--device.stationfinder.opportunisticChargeLevel` |  | FLOAT | Unsupported |
| `--device.stationfinder.replacePlannedStop` |  | FLOAT | Unsupported |
| `--device.stationfinder.maxDistanceToReplacedStop` |  | FLOAT | Unsupported |
| `--device.stationfinder.chargingStrategy` |  | STR | Unsupported |
| `--device.stationfinder.checkEnergyForRoute` |  | BOOL | Unsupported |
| `--device.battery.probability` |  | FLOAT | Unsupported |
| `--device.battery.explicit` | device.battery.knownveh | STR[] | Unsupported |
| `--device.battery.deterministic` |  | BOOL | Unsupported |
| `--device.battery.track-fuel` |  | BOOL | Unsupported |
| `--device.example.probability` |  | FLOAT | Unsupported |
| `--device.example.explicit` | device.example.knownveh | STR[] | Unsupported |
| `--device.example.deterministic` |  | BOOL | Unsupported |
| `--device.example.parameter` |  | FLOAT | Unsupported |
| `--device.ssm.probability` |  | FLOAT | Unsupported |
| `--device.ssm.explicit` | device.ssm.knownveh | STR[] | Unsupported |
| `--device.ssm.deterministic` |  | BOOL | Unsupported |
| `--device.ssm.measures` |  | STR | Unsupported |
| `--device.ssm.thresholds` |  | STR | Unsupported |
| `--device.ssm.trajectories` |  | BOOL | Unsupported |
| `--device.ssm.range` |  | FLOAT | Unsupported |
| `--device.ssm.extratime` |  | FLOAT | Unsupported |
| `--device.ssm.mdrac.prt` |  | FLOAT | Unsupported |
| `--device.ssm.file` |  | STR | Unsupported |
| `--device.ssm.geo` |  | BOOL | Unsupported |
| `--device.ssm.write-positions` |  | BOOL | Unsupported |
| `--device.ssm.write-lane-positions` |  | BOOL | Unsupported |
| `--device.ssm.write-na` |  | BOOL | Unsupported |
| `--device.ssm.exclude-conflict-types` |  | STR | Unsupported |
| `--device.toc.probability` |  | FLOAT | Unsupported |
| `--device.toc.explicit` | device.toc.knownveh | STR[] | Unsupported |
| `--device.toc.deterministic` |  | BOOL | Unsupported |
| `--device.toc.manualType` |  | STR | Unsupported |
| `--device.toc.automatedType` |  | STR | Unsupported |
| `--device.toc.responseTime` |  | FLOAT | Unsupported |
| `--device.toc.recoveryRate` |  | FLOAT | Unsupported |
| `--device.toc.lcAbstinence` |  | FLOAT | Unsupported |
| `--device.toc.initialAwareness` |  | FLOAT | Unsupported |
| `--device.toc.mrmDecel` |  | FLOAT | Unsupported |
| `--device.toc.dynamicToCThreshold` |  | FLOAT | Unsupported |
| `--device.toc.dynamicMRMProbability` |  | FLOAT | Unsupported |
| `--device.toc.mrmKeepRight` |  | BOOL | Unsupported |
| `--device.toc.mrmSafeSpot` |  | STR | Unsupported |
| `--device.toc.mrmSafeSpotDuration` |  | FLOAT | Unsupported |
| `--device.toc.maxPreparationAccel` |  | FLOAT | Unsupported |
| `--device.toc.ogNewTimeHeadway` |  | FLOAT | Unsupported |
| `--device.toc.ogNewSpaceHeadway` |  | FLOAT | Unsupported |
| `--device.toc.ogMaxDecel` |  | FLOAT | Unsupported |
| `--device.toc.ogChangeRate` |  | FLOAT | Unsupported |
| `--device.toc.useColorScheme` |  | BOOL | Unsupported |
| `--device.toc.file` |  | STR | Unsupported |
| `--device.driverstate.probability` |  | FLOAT | Unsupported |
| `--device.driverstate.explicit` | device.driverstate.knownveh | STR[] | Unsupported |
| `--device.driverstate.deterministic` |  | BOOL | Unsupported |
| `--device.driverstate.initialAwareness` |  | FLOAT | Unsupported |
| `--device.driverstate.errorTimeScaleCoefficient` |  | FLOAT | Unsupported |
| `--device.driverstate.errorNoiseIntensityCoefficient` |  | FLOAT | Unsupported |
| `--device.driverstate.speedDifferenceErrorCoefficient` |  | FLOAT | Unsupported |
| `--device.driverstate.headwayErrorCoefficient` |  | FLOAT | Unsupported |
| `--device.driverstate.freeSpeedErrorCoefficient` |  | FLOAT | Unsupported |
| `--device.driverstate.speedDifferenceChangePerceptionThreshold` |  | FLOAT | Unsupported |
| `--device.driverstate.headwayChangePerceptionThreshold` |  | FLOAT | Unsupported |
| `--device.driverstate.minAwareness` |  | FLOAT | Unsupported |
| `--device.driverstate.maximalReactionTime` |  | FLOAT | Unsupported |
| `--device.bluelight.probability` |  | FLOAT | Unsupported |
| `--device.bluelight.explicit` | device.bluelight.knownveh | STR[] | Unsupported |
| `--device.bluelight.deterministic` |  | BOOL | Unsupported |
| `--device.bluelight.reactiondist` |  | FLOAT | Unsupported |
| `--device.bluelight.mingapfactor` |  | FLOAT | Unsupported |
| `--device.fcd.probability` |  | FLOAT | Unsupported |
| `--device.fcd.explicit` | device.fcd.knownveh | STR[] | Unsupported |
| `--device.fcd.deterministic` |  | BOOL | Unsupported |
| `--device.fcd.begin` |  | STR | Engine |
| `--device.fcd.period` |  | STR | Engine |
| `--device.fcd.radius` |  | FLOAT | Unsupported |
| `--person-device.fcd.probability` |  | FLOAT | Unsupported |
| `--person-device.fcd.explicit` | person-device.fcd.knownveh | STR[] | Unsupported |
| `--person-device.fcd.deterministic` |  | BOOL | Unsupported |
| `--person-device.fcd.period` |  | STR | Unsupported |
| `--device.elechybrid.probability` |  | FLOAT | Unsupported |
| `--device.elechybrid.explicit` | device.elechybrid.knownveh | STR[] | Unsupported |
| `--device.elechybrid.deterministic` |  | BOOL | Unsupported |
| `--device.taxi.probability` |  | FLOAT | Unsupported |
| `--device.taxi.explicit` | device.taxi.knownveh | STR[] | Unsupported |
| `--device.taxi.deterministic` |  | BOOL | Unsupported |
| `--device.taxi.dispatch-algorithm` |  | STR | Unsupported |
| `--device.taxi.dispatch-algorithm.output` |  | FILE | Unsupported |
| `--device.taxi.dispatch-algorithm.params` |  | STR | Unsupported |
| `--device.taxi.dispatch-period` |  | TIME | Unsupported |
| `--device.taxi.dispatch-keep-unreachable` |  | TIME | Unsupported |
| `--device.taxi.idle-algorithm` |  | STR | Unsupported |
| `--device.taxi.idle-algorithm.output` |  | FILE | Unsupported |
| `--device.taxi.vclasses` | taxi.vclasses | STR[] | Unsupported |
| `--device.glosa.probability` |  | FLOAT | Unsupported |
| `--device.glosa.explicit` | device.glosa.knownveh | STR[] | Unsupported |
| `--device.glosa.deterministic` |  | BOOL | Unsupported |
| `--device.glosa.range` |  | FLOAT | Unsupported |
| `--device.glosa.max-speedfactor` |  | FLOAT | Unsupported |
| `--device.glosa.min-speed` |  | FLOAT | Unsupported |
| `--device.glosa.add-switchtime` |  | FLOAT | Unsupported |
| `--device.glosa.use-queue` |  | BOOL | Unsupported |
| `--device.glosa.override-safety` |  | BOOL | Unsupported |
| `--device.glosa.ignore-cfmodel` |  | BOOL | Unsupported |
| `--device.tripinfo.probability` |  | FLOAT | Unsupported |
| `--device.tripinfo.explicit` | device.tripinfo.knownveh | STR[] | Unsupported |
| `--device.tripinfo.deterministic` |  | BOOL | Unsupported |
| `--device.vehroute.probability` |  | FLOAT | Unsupported |
| `--device.vehroute.explicit` | device.vehroute.knownveh | STR[] | Unsupported |
| `--device.vehroute.deterministic` |  | BOOL | Unsupported |
| `--device.friction.probability` |  | FLOAT | Unsupported |
| `--device.friction.explicit` | device.friction.knownveh | STR[] | Unsupported |
| `--device.friction.deterministic` |  | BOOL | Unsupported |
| `--device.friction.stdDev` |  | FLOAT | Unsupported |
| `--device.friction.offset` |  | FLOAT | Unsupported |
| `--device.fcd-replay.probability` |  | FLOAT | Unsupported |
| `--device.fcd-replay.explicit` | device.fcd-replay.knownveh | STR[] | Unsupported |
| `--device.fcd-replay.deterministic` |  | BOOL | Unsupported |
| `--device.fcd-replay.files` | device.fcd-replay.file | FILE | Unsupported |
| `--device.fcd-replay.consistency` |  | STR[] | Unsupported |
| `--remote-port` |  | INT | Engine |
| `--num-clients` |  | INT | Launcher |
| `--mesosim` |  | BOOL | Unsupported |
| `--meso-ltm` |  | BOOL | Unsupported |
| `--meso-edgelength` |  | FLOAT | Unsupported |
| `--meso-tauff` |  | TIME | Unsupported |
| `--meso-taufj` |  | TIME | Unsupported |
| `--meso-taujf` |  | TIME | Unsupported |
| `--meso-taujj` |  | TIME | Unsupported |
| `--meso-jam-threshold` |  | FLOAT | Unsupported |
| `--meso-multi-queue` |  | BOOL | Unsupported |
| `--meso-lane-queue` |  | BOOL | Accepted, no effect |
| `--meso-ignore-lanes-by-vclass` | meso.ignore-lanes.by-vclass | STR[] | Unsupported |
| `--meso-junction-control` |  | BOOL | Unsupported |
| `--meso-junction-control.limited` |  | BOOL | Unsupported |
| `--meso-tls-penalty` |  | FLOAT | Unsupported |
| `--meso-tls-flow-penalty` |  | FLOAT | Unsupported |
| `--meso-minor-penalty` |  | TIME | Unsupported |
| `--meso-overtaking` |  | BOOL | Unsupported |
| `--meso-recheck` |  | TIME | Unsupported |
| `--meso-interpolate-pos` |  | BOOL | Unsupported |
| `--random` | abs-rand | BOOL | Launcher |
| `--seed` | srand | INT | Launcher |
| `--thread-rngs` |  | INT | Unsupported |
| `--gui-settings-file` | g | FILE | Accepted, no effect |
| `--quit-on-end` | Q | BOOL | Accepted, no effect |
| `--game` | G | BOOL | Accepted, no effect |
| `--game.mode` |  | STR | Accepted, no effect |
| `--start` | S | BOOL | Accepted, no effect |
| `--delay` | d | FLOAT | Accepted, no effect |
| `--breakpoints` | B | STR[] | Accepted, no effect |
| `--edgedata-files` | data-files m | FILE | Accepted, no effect |
| `--alternative-net-file` | N | FILE | Accepted, no effect |
| `--selection-file` |  | FILE | Accepted, no effect |
| `--demo` | D | BOOL | Accepted, no effect |
| `--disable-textures` | T | BOOL | Accepted, no effect |
| `--registry-viewport` |  | BOOL | Accepted, no effect |
| `--window-size` |  | STR[] | Accepted, no effect |
| `--window-pos` |  | STR[] | Accepted, no effect |
| `--tracker-interval` |  | TIME | Accepted, no effect |
| `--gui-testing` |  | BOOL | Accepted, no effect |
| `--gui-testing-debug` |  | BOOL | Accepted, no effect |
| `--gui-testing.setting-output` |  | FILE | Accepted, no effect |
| `--psim2.allow-unsupported` |  | BOOL | Launcher |
| `--psim2.net-updates` |  | FILE | Launcher |
| `--psim2.access-check` |  | STR | Engine |
| `--psim2.lc-color` |  | BOOL | Engine |
| `--psim2.ordered-parallel` |  | BOOL | Engine |
| `--psim2.grouped-parallel` |  | BOOL | Engine |
| `--psim2.reference-random` |  | BOOL | Engine and converter |
| `--psim2.sumo-order` |  | BOOL | Engine |
