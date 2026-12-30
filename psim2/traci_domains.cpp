// Getters and setters follow SUMO 1.28 libsumo::{Vehicle,Simulation,Lane,Edge,InductionLoop,TrafficLight}.
#include "traci.hpp"
#include <algorithm>
#include <numeric>

namespace ps {
using wire::Writer;
using wire::Reader;
using wire::Error;
namespace {
int lookup(const std::unordered_map<std::string,int>& map, const std::string& id, const char* kind) {
    auto it = map.find(id);
    if (it == map.end()) throw Error(std::string(kind) + " '" + id + "' is not known" + (std::string(kind) == "Vehicle" ? "." : ""));
    return it->second;
}
// Lane and edge setters use SUMO's list variant: an empty allow-list
// grants no classes and an empty deny-list grants all of them.
SVCPermissions readPermissions(Reader& in, bool deny) {
    in.type(tc::TYPE_STRINGLIST);
    const int count = in.count();
    SVCPermissions mask = 0;
    bool all = false;
    std::string unknown;
    for (int j = 0; j < count; ++j) {
        const auto name = in.string();
        if (name == "all") all = true;
        else {
            try {
                mask |= vclassFromName(name);
            } catch (const std::runtime_error& error) {
                unknown = error.what();
            }
        }
    }
    if (all) mask = VC_ALL;
    else if (!unknown.empty()) throw Error(unknown);
    return deny ? VC_ALL & ~mask : mask;
}

std::vector<std::string> permissionNames(SVCPermissions mask) {
    std::vector<std::string> names;
    for (SVCPermissions bit = 1; bit <= VC_ALL; bit <<= 1)
        if (mask & bit) names.emplace_back(vclassName(bit));
    return names;
}

std::vector<std::string> keys(const std::unordered_map<std::string,int>& map) {
    std::vector<std::string> result;
    for (const auto& item : map) result.push_back(item.first);
    std::sort(result.begin(), result.end());
    return result;
}
std::vector<std::string> ids(const Sim& s, const std::vector<int>& vs) {
    std::vector<std::string> result;
    for (int v : vs) result.push_back(s.veh[v].id);
    return result;
}
Error unsupported(int domain, int var) {
    return Error("TraCI variable " + std::to_string(var) + " for command " + std::to_string(domain) + " is not implemented by psim2");
}
bool visible(const Veh& v) { return v.status == VehStatus::RUNNING || v.status == VehStatus::PARKING; }

Time duration(Reader& r) {
    double d = r.typedDouble();
    if (std::abs(d) > 9e15) throw Error("Duration outside supported range");
    return TIME2STEPS(d);
}

void checkedState(const std::string& state, const TLSDef& d) {
    if (state.size() < d.links.size() || state.find_first_not_of("rRyYgGusoO") != std::string::npos)
        throw Error("Invalid phase state for traffic light '" + d.id + "'");
}

// MSLane::getNettoOccupancy, including the fractional body on predecessor lanes.
double occupancy(const Sim& s, int i) {
    const LaneRT& lane = s.lanes[i];
    const Lane& geometry = s.net.lanes[i];
    double length = lane.netto;
    for (int v : lane.partials) {
        if (s.sublane && s.kin[v].shadowLane == i) continue;
        length += s.kin[v].lane == geometry.bidi ? s.vt(v).length : geometry.length - s.backPositionOnLane(v, i);
    }
    if (!lane.vehs.empty()) {
        int rear = lane.vehs.front();
        length -= std::max(0., s.vt(rear).length - s.kin[rear].pos);
    }
    return length / geometry.length;
}

// @traci lane,edge getLastStepVehicleNumber getLastStepVehicleIDs getLastStepLength getLastStepMeanSpeed getLastStepOccupancy getLastStepHaltingNumber
void lastStep(const Sim& s, int domain, int var, int index, Writer& w) {
    const bool edge = domain == tc::CMD_GET_EDGE_VARIABLE;
    const std::vector<int> single = edge ? std::vector<int>{} : std::vector<int>{index};
    const auto& ls = edge ? s.net.edges[index].lanes : single;
    if (var == tc::LAST_STEP_MEAN_SPEED) {
        w.typedDouble(edge ? s.edgeMeanSpeed(index) : s.laneMeanSpeed(index));
        return;
    }
    if (var == tc::LAST_STEP_OCCUPANCY) {
        double occ = 0;
        for (int l : ls) occ += occupancy(s, l);
        w.typedDouble(occ / ls.size());
        return;
    }
    int count = 0, halted = 0;
    double length = 0;
    std::vector<std::string> names;
    for (int l : ls) {
        count += static_cast<int>(s.lanes[l].vehs.size());
        if (var == tc::LAST_STEP_VEHICLE_NUMBER) continue;
        for (int v : s.lanes[l].vehs) {
            if (var == tc::LAST_STEP_VEHICLE_ID_LIST) names.push_back(s.veh[v].id);
            if (var == tc::LAST_STEP_LENGTH) length += s.vt(v).length;
            if (var == tc::LAST_STEP_VEHICLE_HALTING_NUMBER && s.kin[v].speed < 0.1) ++halted;
        }
    }
    switch (var) {
        case tc::LAST_STEP_VEHICLE_NUMBER: w.typedInt(count); break;
        case tc::LAST_STEP_VEHICLE_HALTING_NUMBER: w.typedInt(halted); break;
        case tc::LAST_STEP_VEHICLE_ID_LIST: w.strings(names); break;
        case tc::LAST_STEP_LENGTH: w.typedDouble(count ? length / count : 0); break;
        default: throw unsupported(domain, var);
    }
}

void programValue(Writer& w, const TraciProgram& p) {
    w.compound(5);
    w.typedString(p.id);
    w.typedInt(p.type);
    w.typedInt(p.runtime.step);
    w.compound(static_cast<int>(p.phases.size()));
    for (const Phase& ph : p.phases) {
        w.compound(6);
        w.typedDouble(STEPS2TIME(ph.duration));
        w.typedString(ph.state);
        w.typedDouble(STEPS2TIME(ph.minDur));
        w.typedDouble(STEPS2TIME(ph.maxDur));
        w.compound(static_cast<int>(ph.next.size()));
        for (int next : ph.next) w.typedInt(next);
        w.typedString(ph.name);
    }
    w.compound(static_cast<int>(p.params.size()));
    for (const auto& kv : p.params) w.strings({kv.first, kv.second});
}

// A static logic follows its first successor. setPhase can enter any phase,
// so reject even disconnected zero-time cycles before activation.
void validatePhaseTimes(const std::vector<Phase>& phases) {
    enum Mark { unseen, visiting, complete };
    std::vector<Mark> mark(phases.size(), unseen);
    auto next = [&](size_t i) -> size_t {
        return phases[i].next.empty() ? (i + 1) % phases.size() : size_t(phases[i].next.front());
    };
    for (size_t i = 0; i < phases.size(); ++i) {
        size_t j = i;
        while (!phases[j].duration && mark[j] == unseen) {
            mark[j] = visiting;
            j = next(j);
        }
        if (mark[j] == visiting) throw Error("Cycle of zero-duration traffic light phases");
        for (j = i; mark[j] == visiting; j = next(j)) mark[j] = complete;
    }
}

void catchUp(TraciProgram& p, Time now) {
    // SUMO continues the clock of inactive fixed-time programs.
    if (p.type != tc::TRAFFICLIGHT_TYPE_STATIC || p.phases.empty()) return;
    while (p.runtime.nextSwitch < now) {
        const Phase& phase = p.phases[p.runtime.step];
        p.runtime.step = phase.next.empty() ? (p.runtime.step + 1) % (int)p.phases.size() : phase.next.front();
        p.runtime.lastSwitch[p.runtime.step] = p.runtime.nextSwitch;
        p.runtime.nextSwitch += p.phases[p.runtime.step].duration;
    }
}
}  // namespace

// MSVehicle::WaitingTimeCollector. Batch checkpoints can later be opened in a client.
void Sim::observeWaiting() {
    const Time cutoff = now - opt.waitingMemory;
    for (int v : running) {
        if (veh[v].waitingTime == 0) continue;
        auto& intervals = waitIntervals[v];
        if (!intervals.empty() && intervals.back().second == now - DELTA_T) intervals.back().second = now;
        else intervals.emplace_back(now - DELTA_T, now);
        while (!intervals.empty() && intervals.front().second <= cutoff) intervals.pop_front();
    }
}

TraciProgram TraciSession::activeProgram(int i) const {
    const auto& d = s.net.tls[i];
    return {d.programID, traciSignalType(d),
            d.phases, d.params, s.tlsRT[i]};
}

Writer TraciSession::get(int domain, int var, const std::string& id) const {
    Writer w;
    // @traci simulation getTime getCurrentTime getDeltaT getMinExpectedNumber getDepartedIDList getDepartedNumber getArrivedIDList getArrivedNumber getLoadedIDList getLoadedNumber getPendingVehicles getStartingTeleportNumber getEndingTeleportNumber
    if (domain == tc::CMD_GET_SIM_VARIABLE) {
        switch (var) {
            case tc::VAR_TIME: w.typedDouble(STEPS2TIME(s.now)); break;
            case tc::VAR_TIME_STEP: w.typedInt(static_cast<int>(s.now)); break;
            case tc::VAR_DELTA_T: w.typedDouble(TS); break;
            case tc::VAR_MIN_EXPECTED_VEHICLES:
                w.typedInt(static_cast<int>(s.loadedVehicles.size() + s.remainingFlowVehicles.size() + s.persons.size()) -
                           s.nPersonsEnded - s.nVehWaiting.load()); break;
            case tc::VAR_DEPARTED_VEHICLES_IDS: w.strings(ids(s,s.departedEvents)); break;
            case tc::VAR_DEPARTED_VEHICLES_NUMBER: w.typedInt(static_cast<int>(s.departedEvents.size())); break;
            case tc::VAR_ARRIVED_VEHICLES_IDS: w.strings(ids(s,s.arrivedEvents)); break;
            case tc::VAR_ARRIVED_VEHICLES_NUMBER: w.typedInt(static_cast<int>(s.arrivedEvents.size())); break;
            case tc::VAR_LOADED_VEHICLES_IDS: w.strings(ids(s,s.loadedEvents)); break;
            case tc::VAR_LOADED_VEHICLES_NUMBER: w.typedInt(static_cast<int>(s.loadedEvents.size())); break;
            case tc::VAR_PENDING_VEHICLES: w.strings(ids(s,s.pending)); break;
            case tc::VAR_TELEPORT_STARTING_VEHICLES_NUMBER: w.typedInt(s.teleportStarts); break;
            case tc::VAR_TELEPORT_ENDING_VEHICLES_NUMBER: w.typedInt(s.teleportEnds); break;
            default: throw unsupported(domain, var);
        }
        return w;
    }

    // @traci route getIDList getIDCount getEdges
    if (domain == tc::CMD_GET_ROUTE_VARIABLE) {
        if (var == tc::TRACI_ID_LIST) w.strings(keys(s.routeIdx));
        else if (var == tc::ID_COUNT) w.typedInt(static_cast<int>(s.routeIdx.size()));
        else if (var == tc::VAR_EDGES) {
            std::vector<std::string> edges;
            for (int e : s.routes[lookup(s.routeIdx, id, "Route")]) edges.push_back(s.net.edges[e].id);
            w.strings(edges);
        } else throw unsupported(domain, var);
        return w;
    }
    const bool vehicle = domain == tc::CMD_GET_VEHICLE_VARIABLE;
    const auto& index = domain == tc::CMD_GET_INDUCTIONLOOP_VARIABLE ? s.sensors.loopIdx :
                        vehicle ? s.loadedVehicles : domain == tc::CMD_GET_TL_VARIABLE ? s.net.tlsIdx :
                        domain == tc::CMD_GET_EDGE_VARIABLE ? s.net.edgeIdx : s.net.laneIdx;
    // @traci vehicle,lane,edge,trafficlight,inductionloop getIDList getIDCount
    if (var == tc::TRACI_ID_LIST || var == tc::ID_COUNT) {
        if (var == tc::ID_COUNT) {
            if (!vehicle) w.typedInt(static_cast<int>(index.size()));
            else w.typedInt(static_cast<int>(std::count_if(index.begin(), index.end(), [&](const auto& item) {
                return visible(s.veh[item.second]);
            })));
        } else if (vehicle) {
            std::vector<std::string> names;
            names.reserve(s.running.size());
            for (const auto& [name, v] : index) {
                if (visible(s.veh[v])) names.push_back(name);
            }
            std::sort(names.begin(), names.end());
            w.strings(names);
        } else w.strings(keys(index));
        return w;
    }
    // @traci inductionloop getPosition getLaneID getLastStepVehicleNumber getLastStepMeanSpeed getLastStepOccupancy getLastStepVehicleIDs getLastStepMeanLength getTimeSinceDetection
    if (domain == tc::CMD_GET_INDUCTIONLOOP_VARIABLE) {
        const auto& loop = s.sensors.loops[lookup(index, id, "Induction loop")];
        const auto r = loop.read(s);
        switch (var) {
            case tc::VAR_POSITION: w.typedDouble(loop.pos); break;
            case tc::VAR_LANE_ID: w.typedString(s.net.lanes[loop.lane].id); break;
            case tc::LAST_STEP_VEHICLE_NUMBER: w.typedInt(static_cast<int>(r.ids.size())); break;
            case tc::LAST_STEP_VEHICLE_ID_LIST: w.strings(r.ids); break;
            case tc::LAST_STEP_MEAN_SPEED: w.typedDouble(r.speed); break;
            case tc::LAST_STEP_LENGTH: w.typedDouble(r.length); break;
            case tc::LAST_STEP_OCCUPANCY: w.typedDouble(r.occupancy); break;
            case tc::LAST_STEP_TIME_SINCE_DETECTION: w.typedDouble(r.since); break;
            default: throw unsupported(domain, var);
        }
        return w;
    }
    // @traci vehicle getSpeed getPosition getAngle getRoadID getLaneID getLaneIndex getLanePosition getTypeID getWaitingTime getAccumulatedWaitingTime getAllowedSpeed getTimeLoss getLength getMinGap
    if (vehicle) {
        const int v = lookup(index, id, "Vehicle");
        const Veh& x = s.veh[v];
        const Kin& k = s.kin[v];
        const bool on = x.status == VehStatus::RUNNING, park = x.status == VehStatus::PARKING;
        const double invalid = tc::INVALID_DOUBLE_VALUE;
        switch (var) {
            case tc::VAR_SPEED: w.typedDouble(visible(x) ? k.speed : invalid); break;
            case tc::VAR_POSITION: {
                Pos p = park ? s.vehPositionParked(v) : on ? s.vehPosition(v) : Pos{invalid,invalid};
                w.byte(tc::POSITION_2D); w.real(p.x); w.real(p.y); break;
            }
            case tc::VAR_ANGLE: w.typedDouble(visible(x) ? traciVehicleAngle(s, v) : invalid); break;
            case tc::VAR_ROAD_ID: w.typedString(visible(x) ? s.net.edges[s.net.lanes[k.lane].edge].id : ""); break;
            case tc::VAR_LANE_ID: w.typedString(on ? s.net.lanes[k.lane].id : ""); break;
            case tc::VAR_LANE_INDEX: w.typedInt(on ? s.net.lanes[k.lane].index : tc::INVALID_INT_VALUE); break;
            case tc::VAR_LANEPOSITION: w.typedDouble(visible(x) ? k.pos : invalid); break;
            case tc::VAR_TYPE: w.typedString(s.vt(v).id); break;
            case tc::VAR_WAITING_TIME: w.typedDouble(STEPS2TIME(x.waitingTime)); break;
            case tc::VAR_ACCUMULATED_WAITING_TIME: {
                Time ticks = 0;
                auto it = s.waitIntervals.find(v);
                if (it != s.waitIntervals.end()) for (const auto& span : it->second)
                    ticks += std::max<Time>(0, span.second - std::max(span.first, s.now - s.opt.waitingMemory));
                w.typedDouble(STEPS2TIME(ticks)); break;
            }
            case tc::VAR_ALLOWED_SPEED: w.typedDouble(on ? s.laneVehMaxSpeed(k.lane, v) : invalid); break;
            case tc::VAR_TIMELOSS: w.typedDouble(x.timeLoss); break;
            case tc::VAR_LENGTH: w.typedDouble(s.vt(v).length); break;
            case tc::VAR_MINGAP: w.typedDouble(s.vt(v).minGap); break;
            default: return getVehicle(v, var);
        }
        return w;
    }
    // @traci lane getLength getMaxSpeed getEdgeID getShape getAllowed getDisallowed getLinks getLinkNumber
    if (domain == tc::CMD_GET_EDGE_VARIABLE || domain == tc::CMD_GET_LANE_VARIABLE) {
        const bool lane = domain == tc::CMD_GET_LANE_VARIABLE;
        const int i = lookup(index, id, lane ? "Lane" : "Edge");
        if (lane && var == tc::VAR_LENGTH) w.typedDouble(s.net.lanes[i].length);
        else if (lane && var == tc::VAR_MAXSPEED) w.typedDouble(s.net.lanes[i].speed);
        else if (lane && var == tc::LANE_LINK_NUMBER) w.typedInt(static_cast<int>(s.net.lanes[i].links.size()));
        else if (lane && var == tc::LANE_LINKS) return getLinks(i);
        else if (lane && var == tc::LANE_ALLOWED) w.strings(permissionNames(s.net.lanes[i].permissions));
        else if (lane && var == tc::LANE_DISALLOWED) w.strings(permissionNames(VC_ALL & ~s.net.lanes[i].permissions));
        else if (lane && var == tc::LANE_EDGE_ID) w.typedString(s.net.edges[s.net.lanes[i].edge].id);
        else if (lane && var == tc::VAR_SHAPE) {
            const auto& shape = s.net.lanes[i].shape;
            w.byte(tc::TYPE_POLYGON);
            if (shape.size() > 255) { w.byte(0); w.integer(static_cast<int>(shape.size())); }
            else w.byte(static_cast<int>(shape.size()));
            for (const auto& p : shape) { w.real(p.x); w.real(p.y); }
        } else lastStep(s, domain, var, i, w);
        return w;
    }
    // @traci trafficlight getRedYellowGreenState getPhase getPhaseDuration getProgram getNextSwitch getSpentDuration getPhaseName getControlledLanes getControlledLinks getAllProgramLogics
    const int i = lookup(index, id, "Traffic light");
    const auto& d = s.net.tls[i];
    const auto& rt = s.tlsRT[i];
    switch (var) {
        case tc::TL_RED_YELLOW_GREEN_STATE:
            if (d.phases.empty()) {
                std::string state;
                for (const auto& ls : d.links) state += ls.empty() ? 'r' : s.net.links[ls.front()].state;
                w.typedString(state);
            } else w.typedString(d.phases[rt.step].state);
            break;
        case tc::TL_CURRENT_PHASE: w.typedInt(rt.step); break;
        case tc::TL_PHASE_DURATION: w.typedDouble(d.phases.empty() ? 0 : STEPS2TIME(d.phases[rt.step].duration)); break;
        case tc::TL_CURRENT_PROGRAM: w.typedString(d.programID); break;
        case tc::TL_NEXT_SWITCH: w.typedDouble(STEPS2TIME(rt.nextSwitch)); break;
        case tc::VAR_NAME: w.typedString(d.phases.empty() ? "" : d.phases[rt.step].name); break;
        case tc::TL_SPENT_DURATION: w.typedDouble(d.phases.empty() ? 0 : STEPS2TIME(s.now - rt.lastSwitch[rt.step])); break;
        case tc::TL_CONTROLLED_LANES: {
            std::vector<std::string> ls;
            for (const auto& group : d.lanes) for (int l : group) ls.push_back(s.net.lanes[l].id);
            w.strings(ls); break;
        }
        case tc::TL_CONTROLLED_LINKS: {
            size_t count = 1 + d.links.size();
            for (const auto& group : d.links) count += group.size();
            w.compound(static_cast<int>(count));
            w.typedInt(static_cast<int>(d.links.size()));
            for (const auto& group : d.links) {
                w.typedInt(static_cast<int>(group.size()));
                for (int li : group) {
                    const Link& l = s.net.links[li];
                    w.strings({s.net.lanes[l.laneBefore].id,s.net.lanes[l.lane].id,l.via < 0 ? "" : s.net.lanes[l.via].id});
                }
            }
            break;
        }
        case tc::TL_COMPLETE_DEFINITION_RYG: {
            std::map<std::string,TraciProgram> all;
            all.emplace(d.programID, activeProgram(i));
            for (const auto& entry : inactivePrograms) if (entry.first.first == i) {
                auto p = entry.second;
                catchUp(p, s.now);
                all.emplace(p.id, std::move(p));
            }
            w.compound(static_cast<int>(all.size()));
            for (const auto& entry : all) programValue(w, entry.second);
            break;
        }
        default: throw unsupported(domain, var);
    }
    return w;
}

void TraciSession::activate(int index, const TraciProgram& p) {
    auto& d = s.net.tls[index];
    const std::string before = d.phases.empty() ? "" : d.phases[s.tlsRT[index].step].state;
    if (d.programID != p.id) inactivePrograms[{index,d.programID}] = activeProgram(index);
    inactivePrograms.erase({index,p.id});
    d.programID = p.id;
    d.type = p.type == tc::TRAFFICLIGHT_TYPE_ACTUATED ? "actuated" : "static";
    d.phases = p.phases;
    d.params = p.params;
    TLSRT& r = s.tlsRT[index];
    r = p.runtime;
    // MSTLLogicControl::TLSLogicVariants::switchTo: with other colours the phase counts as new
    if (!d.phases.empty() && d.phases[r.step].state != before) r.lastSwitch[r.step] = s.now;
    s.setTLSignals(index);
}

void TraciSession::set(int domain, int var, const std::string& id, Reader& in) {
    if (domain == tc::CMD_SET_ROUTE_VARIABLE) {
        if (var != tc::ADD) throw unsupported(domain, var);
        addRoute(id, in);
        return;
    }
    if (domain == tc::CMD_SET_VEHICLE_VARIABLE) {
        if (var == tc::ADD_FULL) {
            addVehicle(id, in);
            return;
        }
        // TraCIServerAPI_Vehicle::processSet checks the ID before libsumo does.
        const auto it = s.loadedVehicles.find(id);
        if (it == s.loadedVehicles.end()) throw Error("Vehicle '" + id + "' is not known");
        setVehicle(it->second, var, in);
        return;
    }
    // @traci lane,edge setMaxSpeed setAllowed setDisallowed
    if (domain == tc::CMD_SET_LANE_VARIABLE || domain == tc::CMD_SET_EDGE_VARIABLE) {
        const bool lane = domain == tc::CMD_SET_LANE_VARIABLE;
        const int index = lane ? lookup(s.net.laneIdx, id, "Lane") : lookup(s.net.edgeIdx, id, "Edge");
        Sim::EditRequest edit{};
        if (var == tc::VAR_MAXSPEED) {
            edit.kind = Sim::EditRequest::LANE_SPEED;
            edit.value = in.typedDouble();
            if (edit.value != 0 && (edit.value < MIN_CLIENT_SPEED || edit.value > MAX_CLIENT_SPEED))
                throw Error("Lane speed outside the supported range");
        } else if (var == tc::LANE_ALLOWED || var == tc::LANE_DISALLOWED) {
            edit.kind = Sim::EditRequest::LANE_PERMISSIONS;
            edit.value = readPermissions(in, var == tc::LANE_DISALLOWED);
        } else throw unsupported(domain, var);
        in.end();
        // Complete validation before changing any lane. An edge command is one
        // batch, so its neighbors see a single permissions refresh and revision.
        auto queue = [&](int l) {
            edit.target = l;
            s.pendingEdits.push_back(edit);
        };
        if (lane) queue(index);
        else for (int l : s.net.edges[index].lanes) queue(l);
        s.applyEdits();
        return;
    }
    const int i = lookup(s.net.tlsIdx, id, "Traffic light");
    auto& d = s.net.tls[i];
    auto& r = s.tlsRT[i];
    if (d.type == "rail_signal" || d.type == "rail_crossing") throw Error("Rail signal setters are not implemented by psim2");
    if (d.type == "delay_based" && var != tc::TL_PHASE_INDEX && var != tc::TL_PHASE_DURATION)
        throw Error("Replacing a delay-based program is not implemented by psim2");
    // @traci trafficlight setPhase setPhaseDuration setProgram setRedYellowGreenState setProgramLogic
    if (var == tc::TL_PHASE_INDEX) {
        const int phase = in.typedInt();
        in.end();
        if (phase < 0 || phase >= static_cast<int>(d.phases.size())) throw Error("The phase index " + std::to_string(phase) +
            " is not in the allowed range [0," + std::to_string(d.phases.size()-1) + "].");
        if (r.step != phase) r.lastSwitch[phase] = s.now;
        r.step = phase;
        if (!r.actuated) r.nextSwitch = s.now + d.phases[phase].duration;  // (MSActuatedTrafficLightLogic keeps its timing)
        s.setTLSignals(i);
    } else if (var == tc::TL_PHASE_DURATION) {
        const Time delta = duration(in);
        in.end();
        r.nextSwitch = s.now + std::max<Time>(0, delta);
        r.forced = r.actuated;
    } else if (var == tc::TL_PROGRAM) {
        const auto id2 = in.typedString();
        in.end();
        if (d.programID == id2) return;
        auto it = inactivePrograms.find({i,id2});
        if (it == inactivePrograms.end()) throw Error("Unknown program '" + id2 + "' for traffic light '" + id + "'");
        auto p = it->second;
        if (p.type == tc::TRAFFICLIGHT_TYPE_DELAYBASED) throw Error("Activating a secondary delay-based program is not implemented by psim2");
        if (p.type == tc::TRAFFICLIGHT_TYPE_ACTUATED && !p.runtime.actuated) throw Error("Activating an imported secondary actuated program is not implemented by psim2");
        catchUp(p, s.now);
        activate(i, p);
    } else if (var == tc::TL_RED_YELLOW_GREEN_STATE) {
        const auto state = in.typedString();
        in.end();
        checkedState(state, d);
        if (d.programID == "online") {
            d.phases[0].state = state;
            r.lastSwitch[0] = -1;  // SUMO installs a new phase here, whose start is not known
            s.setTLSignals(i);
            return;
        }
        const auto used = inactivePrograms.find({i, "online"});
        if (used != inactivePrograms.end()) {
            auto again = used->second;
            catchUp(again, s.now);
            again.phases[0].state = state;
            again.runtime.lastSwitch[0] = -1;
            activate(i, again);
            return;
        }
        TraciProgram p;
        p.id = "online";
        const Time day = TIME2STEPS(86400.);
        p.phases = {Phase{day,day,day,state}};
        p.runtime.lastSwitch = {s.now};
        p.runtime.lastEnd = {s.now};
        p.runtime.nextSwitch = s.now + day;
        activate(i, p);
    } else if (var == tc::TL_COMPLETE_PROGRAM_RYG) {
        TraciProgram p;
        in.compound(5);
        p.id = in.typedString();
        p.type = in.typedInt();
        if (p.type != tc::TRAFFICLIGHT_TYPE_STATIC) throw Error("Installing a non-static program is not implemented by psim2");
        p.runtime.step = in.typedInt();
        const int n = in.compound();
        if (p.runtime.step < 0 || p.runtime.step >= n) throw Error("set program: parameter index must be less than parameter phase number.");
        for (int j=0; j<n; ++j) {
            in.compound(6);
            Phase phase;
            phase.duration = duration(in);
            if (phase.duration < 0) throw Error("A phase must have nonnegative duration");
            phase.state = in.typedString();
            checkedState(phase.state, d);
            if (j && phase.state.size() != p.phases.front().state.size())
                throw Error("Mismatching phase state length");
            phase.minDur = duration(in);
            phase.maxDur = duration(in);
            int m = in.compound();
            while (m--) {
                int next = in.typedInt();
                if (next < 0 || next >= n) throw Error("Invalid next phase index");
                phase.next.push_back(next);
            }
            phase.name = in.typedString();
            p.phases.push_back(std::move(phase));
        }
        int nparams = in.compound();
        while (nparams--) {
            in.type(tc::TYPE_STRINGLIST);
            if (in.integer() != 2) throw Error("Expected key and value in program parameter");
            auto key = in.string();
            p.params.emplace_back(key, in.string());
        }
        in.end();
        validatePhaseTimes(p.phases);
        p.runtime.lastSwitch.assign(n,s.now);
        p.runtime.lastEnd.assign(n,s.now);
        p.runtime.nextSwitch = s.now + p.phases[0].duration;
        auto it = inactivePrograms.find({i,p.id});
        if (it != inactivePrograms.end()) {
            p.runtime.nextSwitch = it->second.runtime.nextSwitch;
            it->second = std::move(p);
        } else {
            if (p.id == d.programID) p.runtime.nextSwitch = r.nextSwitch;
            else s.warnSignalProgram(d, p.id, p.phases);
            activate(i,p);
        }
    } else throw unsupported(domain, var);
}
}  // namespace ps
