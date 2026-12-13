// SUMO 1.28 MSTransportable, MSStageWalking, MSPModel_Striping and
// MSRailSignalConstraint XML semantics (DLR and contributors, EPL-2.0).
#include "state.hpp"
#include <iomanip>
#include <sstream>

namespace ps::state {
namespace {
std::string laneName(const Sim& s, int lane) {
    return lane < 0 ? "null" : s.net.lanes.at(lane).id;
}

std::string stageState(const Sim& s, const Person& p) {
    const auto& stage = p.plan.at(p.step);
    std::ostringstream state;
    state.imbue(std::locale::classic());
    // SUMOVehicleParameter has an explicit vType and an optional departure position.
    constexpr int typeSet = 2, departPosSet = 8;
    const bool position = p.plan.size() > 1 && p.plan[1].kind == PStage::WALKING;
    // A completed routing request is a placeholder in the internal plan.
    // Its expanded walking stages are the only ones emitted in SUMO XML.
    const auto skipped = std::count_if(p.plan.begin(), p.plan.begin() + p.step,
        [](const auto& st) { return st.kind == PStage::TRIP; });
    state << (typeSet | (position ? departPosSet : 0)) << ' ' << p.step - skipped << ' ' << stage.departed;
    if (stage.kind != PStage::WALKING) return state.str();
    state << ' ' << stage.routeStep << ' ' << stage.lastEdgeEntryTime;
    if (stage.exitTimes.empty()) state << " -1";
    else {
        state << ' ' << stage.exitTimes.size();
        for (Time t : stage.exitTimes) state << ' ' << t;
    }
    if (s.pedNonInteracting) {
        state << ' ' << stage.niLastEntry << ' ' << stage.niDuration;
        return state.str();
    }
    const auto& x = s.pstates.at(stage.pstate);
    int from = -1, to = -1, before = -1, after = -1;
    if (x.wap >= 0) {
        const auto& path = s.waPaths.at(x.wap);
        from = path.from;
        to = path.to;
    }
    if (x.nli.link >= 0) {
        const auto& link = s.net.links.at(x.nli.link);
        before = link.laneBefore;
        after = link.via >= 0 ? link.via : link.lane;
    }
    state << ' ' << laneName(s, x.lane) << ' ' << x.edgePos << ' ' << x.posLat << ' ' << x.dir
          << ' ' << x.speed << ' ' << x.speedLat << ' ' << x.waitingToEnter << ' ' << x.waitingTime
          << ' ' << x.totalWaitingTime << ' ' << laneName(s, from) << ' ' << laneName(s, to)
          << ' ' << x.jammed << ' ' << laneName(s, x.nli.lane) << ' ' << laneName(s, before)
          << ' ' << laneName(s, after) << ' ' << x.nli.dir;
    return state.str();
}

void writePlan(std::ostream& out, const Sim& s, const PStage& stage) {
    if (stage.kind == PStage::WAITING_FOR_DEPART || stage.kind == PStage::TRIP) return;
    if (stage.kind == PStage::WALKING) {
        out << "            <walk edges=\"";
        for (size_t i = 0; i < stage.route.size(); ++i)
            out << (i ? " " : "") << xmlEscape(s.net.edges.at(stage.route[i]).id);
        out << "\"";
        if (stage.hasArrivalPos) out << " arrivalPos=\"" << stage.arrivalPos << "\"";
        if (stage.walkingTime > 0) out << " duration=\"" << STEPS2TIME(stage.walkingTime) << "\"";
        else if (stage.speed > 0) out << " speed=\"" << stage.speed << "\"";
    } else {
        out << "            <stop edge=\"" << xmlEscape(s.net.edges.at(stage.destination).id) << "\"";
        if (!stage.arrivalPosUnspecified) out << " endPos=\"" << stage.arrivalPos << "\"";
        if (stage.duration >= 0) out << " duration=\"" << STEPS2TIME(stage.duration) << "\"";
        if (stage.until >= 0) out << " until=\"" << STEPS2TIME(stage.until) << "\"";
        if (!stage.actType.empty()) out << " actType=\"" << xmlEscape(stage.actType) << "\"";
    }
    if (stage.departed >= 0)
        out << " started=\"" << formatSumoTime(STEPS2TIME(stage.departed)) << "\" ended=\""
            << (stage.arrived < 0 ? "-1" : formatSumoTime(STEPS2TIME(stage.arrived))) << "\"";
    out << "/>\n";
}
}  // namespace

void writeWalkers(std::ostream& out, const Sim& s, std::set<std::string>& types) {
    if (!s.opt.state.transportables || s.persons.empty()) return;
    int waiting = 0;
    for (const auto& p : s.persons) {
        if (p.container || p.triggered)
            throw std::runtime_error("save-state.transportables: container or triggered plan " + p.id);
        if (p.terminated) continue;
        if (!p.departed) ++waiting;
        for (size_t i = 0; i < p.plan.size(); ++i) {
            const auto& stage = p.plan[i];
            if (stage.kind == PStage::TRIP && i < size_t(p.step)) continue;
            if ((stage.kind != PStage::WALKING && stage.kind != PStage::WAITING &&
                 stage.kind != PStage::WAITING_FOR_DEPART) || stage.destinationStop >= 0)
                throw std::runtime_error("save-state.transportables: ride, access, unresolved trip or station plan " + p.id);
        }
        const auto& type = s.types.at(p.type);
        if (type.id != "DEFAULT_PEDTYPE" && types.insert(type.id).second)
            out << "    <vType id=\"" << xmlEscape(type.id) << "\" vClass=\"pedestrian\" maxSpeed=\""
                << type.maxSpeed << "\" desiredMaxSpeed=\"" << type.desiredMaxSpeed
                << "\" width=\"" << type.width << "\" length=\"" << type.length << "\"/>\n";
    }
    out << "    <transportables type=\"person\" state=\"" << s.nPersonsRunning << ' ' << s.persons.size()
        << ' ' << s.nPersonsEnded << ' ' << waiting << ' ' << s.nPersonsArrived << " 0 " << s.nPedsJammed
        << ' ' << s.nWaitingForVehicle << ' ' << s.haveNewWaiting << "\">\n";
    for (const auto& p : s.persons) {
        if (p.terminated) continue;
        out << "        <person id=\"" << xmlEscape(p.id) << "\" type=\"" << xmlEscape(s.types.at(p.type).id)
            << "\" depart=\"" << formatSumoTime(STEPS2TIME(p.depart)) << "\"";
        if (p.plan.size() > 1 && p.plan[1].kind == PStage::WALKING)
            out << " departPos=\"" << p.plan[1].departPos << "\"";
        out << " speedFactor=\"" << std::setprecision(std::max(4, s.opt.state.precision)) << p.speedFactor
            << std::setprecision(s.opt.state.precision) << "\" state=\"" << xmlEscape(stageState(s, p)) << "\">\n";
        for (const auto& stage : p.plan) writePlan(out, s, stage);
        out << "        </person>\n";
    }
    out << "    </transportables>\n";
}

void writeConstraints(std::ostream& out, const Sim& s) {
    static const std::array<const char*,5> tags = {
        "predecessor", "insertionPredecessor", "foeInsertion", "insertionOrder", "bidiPredecessor"};
    if (s.opt.state.constraints) for (const auto& signal : s.railSignals) {
        if (signal.constraints.empty()) continue;
        out << "    <railSignalConstraints id=\"" << xmlEscape(signal.id) << "\">\n";
        for (const auto& [trip, ids] : signal.constraints) for (int id : ids) {
            const auto& c = s.railConstraints.at(id);
            out << "        <" << tags.at(c.type) << " tripId=\"" << xmlEscape(trip)
                << "\" tl=\"" << xmlEscape(s.railSignals.at(c.foeSignal).id)
                << "\" foes=\"" << xmlEscape(c.foeTrip) << "\"";
            if (c.limit > 1) out << " limit=\"" << c.limit << "\"";
            if (!c.active) out << " active=\"0\"";
            out << "/>\n";
        }
        out << "    </railSignalConstraints>\n";
    }
    for (const auto& tracker : s.passedTrackers) {
        if (tracker.lastIndex < 0) continue;
        const size_t n = tracker.passed.back().empty() ? size_t(tracker.lastIndex + 1) : tracker.passed.size();
        out << "    <railSignalConstraintTracker lane=\"" << xmlEscape(laneName(s, tracker.lane))
            << "\" index=\"" << tracker.lastIndex << "\" state=\"";
        for (size_t i = 0; i < n; ++i) out << (i ? " " : "") << xmlEscape(tracker.passed.at(i));
        out << "\"/>\n";
    }
}
// SUMO 1.28 MSLane::saveState includes reservations on otherwise empty
// approaches to a rail signal. Occupancy alone can release a waiting train.
void writeLanes(std::ostream& out, const Sim& s) {
    for (size_t i = 0; i < s.lanes.size(); ++i) {
        const auto& lane = s.net.lanes[i];
        const auto& occupants = s.lanes[i].vehs;
        bool rail = false;
        if (s.railActive && !lane.links.empty()) {
            const auto it = s.net.junctionIdx.find(s.net.edges[lane.edge].to);
            if (it != s.net.junctionIdx.end()) {
                const auto& type = s.net.junctions[it->second].type;
                rail = type == "rail_signal" || type == "rail_crossing";
            }
        }
        if (occupants.empty() && (!rail || std::none_of(lane.links.begin(), lane.links.end(),
                [&](int link) { return !s.approaching.at(link).empty(); }))) continue;
        out << "    <lane id=\"" << xmlEscape(lane.id) << "\">";
        if (!occupants.empty()) {
            out << "<vehicles value=\"";
            for (int v : occupants) out << (v == occupants.front() ? "" : " ") << xmlEscape(s.veh.at(v).id);
            out << "\"/>";
        }
        if (rail) for (int index : lane.links) {
            const auto& list = s.approaching.at(index);
            if (list.empty()) continue;
            const auto& link = s.net.links.at(index);
            out << "\n        <link to=\"" << xmlEscape(laneName(s, link.via >= 0 ? link.via : link.lane)) << "\">\n";
            for (const auto& a : list) {
                out << "            <approaching id=\"" << xmlEscape(s.veh.at(a.veh).id)
                    << "\" arrivalTime=\"" << a.arrivalTime << "\" arrivalSpeed=\"" << a.arrivalSpeed
                    << "\" departSpeed=\"" << a.leaveSpeed << "\" request=\"" << a.willPass
                    << "\" arrivalSpeedBraking=\"" << a.arrivalSpeedBraking << "\" waitingTime=\"" << a.waitingTime
                    << "\" distance=\"" << a.dist << "\"";
                if (a.latOffset != 0) out << " posLat=\"" << a.latOffset << "\"";
                out << "/>\n";
            }
            out << "        </link>";
        }
        out << "</lane>\n";
    }
}

// MSDriveWay loads parents by route and associates children by parent ID.
void writeDriveWays(std::ostream& out, const Sim& s) {
    auto write = [&](const DriveWay& d) {
        out << (d.parent < 0 ? "    <driveWay" : "    <subDriveWay")
            << " id=\"" << xmlEscape(d.id) << "\" edges=\"";
        for (size_t i = 0; i < d.route.size(); ++i)
            out << (i ? " " : "") << xmlEscape(s.net.edges.at(d.route[i]).id);
        out << "\"";
        if (!d.trains.empty()) {
            out << " vehicles=\"";
            for (int v : d.trains) out << (v == *d.trains.begin() ? "" : " ") << xmlEscape(s.veh.at(v).id);
            out << "\"";
        }
        out << "/>\n";
    };
    for (const auto& d : s.driveWays) {
        if (!d || d->parent >= 0) continue;
        auto occupied = [&](int sub) { return !s.driveWays.at(sub)->trains.empty(); };
        if (d->trains.empty() && std::none_of(d->subs.begin(), d->subs.end(), occupied)) continue;
        write(*d);
        for (int sub : d->subs) if (occupied(sub)) write(*s.driveWays.at(sub));
    }
}
}  // namespace ps::state
