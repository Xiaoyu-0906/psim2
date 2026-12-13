// SUMO 1.28 network state interchange. Field order follows MSVehicle::saveState,
// MSBaseVehicle, MSAbstractLaneChangeModel and MSDevice_Tripinfo (DLR and
// contributors, EPL-2.0). The private image is invisible to SUMO.
#include "state.hpp"
#include <iomanip>
#include <limits>
#include <sstream>

namespace ps::state {
namespace {
constexpr double hysteresis = 1e7;
std::string base64(const std::string& bytes) {
    static const char alphabet[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string result;
    result.reserve(4 * ((bytes.size() + 2) / 3));
    for (size_t i = 0; i < bytes.size(); i += 3) {
        unsigned n = static_cast<unsigned char>(bytes[i]) << 16;
        if (i+1 < bytes.size()) n |= static_cast<unsigned char>(bytes[i+1]) << 8;
        if (i+2 < bytes.size()) n |= static_cast<unsigned char>(bytes[i+2]);
        result += alphabet[n >> 18];
        result += alphabet[n >> 12 & 63];
        result += i+1 < bytes.size() ? alphabet[n >> 6 & 63] : '=';
        result += i+2 < bytes.size() ? alphabet[n & 63] : '=';
    }
    return result;
}

// Ages use the most recent interval first, including an older interval
// whose beginning lies outside the current waiting-memory window.
void writeHistory(std::ostream& out, const Sim& s, const Veh& v) {
    const auto& intervals = v.exr().waitIntervals;
    out << "\" waitingTime=\"" << s.opt.waitingMemory << " " << intervals.size();
    for (auto it = intervals.rbegin(); it != intervals.rend(); ++it)
        out << " " << it->first << " " << it->second;
    out << "\" lcStateBase=\"" << double(v.lc.ownState);
    for (const auto& a : v.lc.advices) out << " " << a.accel << " " << double(a.flag);
    if (s.opt.laneChangeDuration > 0)
        out << "\" lcState=\"" << v.lc.speedLat << " " << v.lc.completion << " " << double(v.lc.lcDirection);
}

// MSDevice_Tripinfo::saveState uses a separate stream for its internal
// units. In particular the waiting time and stopping time are milliseconds.
void writeTripDevice(std::ostream& out, const Sim& s, const Veh& v) {
    out << "        <device id=\"tripinfo_" << xmlEscape(v.id) << "\"";
    if (v.status != VehStatus::PENDING && v.departNetworkLane >= 0) {
        std::ostringstream data;
        data.imbue(std::locale::classic());
        data << std::setprecision(std::numeric_limits<double>::max_digits10)
             << s.net.lanes.at(v.departNetworkLane).id << " " << v.departLatActual << " "
             << v.departSpeedActual << " " << v.routeLength << " " << TIME2STEPS(v.tripWaiting) << " "
             << v.tripAmWaiting << " " << v.waitingCount << " " << TIME2STEPS(v.stopTime) << " "
             << (v.status == VehStatus::PARKING ? v.transferTime : -1) << " -1000 NONE -1 0 -1";
        out << " state=\"" << xmlEscape(data.str()) << "\"";
    }
    out << "/>\n";
}

void writeVehicle(std::ostream& out, const Sim& s, int i, const std::string& route) {
    const auto& v = s.veh[i];
    const auto& k = s.kin[i];
    const bool pending = v.status == VehStatus::PENDING;
    const bool stopped = s.isStopped(i);
    const int digits = s.opt.state.precision;
    // Two-decimal position/speed and time-loss values can change the next
    // step or the final rounded trip. Honor an explicit precision request.
    const int motion = s.opt.state.precisionSet ? digits : std::numeric_limits<double>::max_digits10;
    // Use the declared parameter bits, even for an explicitly named default.
    // Old native scenes and client additions only have resolved values.
    constexpr long long typeSet = 2, speedSet = 16, forceReroute = 1 << 18;
    const auto entry = s.stateVehicleFlags.find(v.id);
    const auto flags = (entry == s.stateVehicleFlags.end() ? 0LL : entry->second)
        | (s.vt(i).id == "DEFAULT_VEHTYPE" ? 0 : typeSet) | (v.forceReroute ? forceReroute : 0)
        | (entry == s.stateVehicleFlags.end() && v.departSpeedMode == DS_GIVEN ? speedSet : 0);
    const double angle = k.lane >= 0 && !pending ? geom::naviDegree(s.vehAngle(i)) : 90;
    // SUMO's insertion State initializes myLastCoveredDist from the entry
    // speed. No motion step has yet written psim2's lastStepDist at this cut.
    const double covered = !pending && v.lastActionTime == s.now ? SPEED2DIST(k.speed) : v.lastStepDist;
    out << "    <vehicle id=\"" << xmlEscape(v.id) << "\"";
    if (flags & typeSet) out << " type=\"" << xmlEscape(s.vt(i).id) << "\"";
    out << " depart=\"" << formatSumoTime(STEPS2TIME(v.depart)) << "\" route=\"" << xmlEscape(route)
        << "\" distance=\"" << std::setprecision(motion) << (pending ? 0 : v.routeLength + v.departPosActual) << " " << v.nReroutes
        << "\" speedFactor=\"" << std::setprecision(std::max(4, motion)) << v.speedFactor << std::setprecision(motion)
        << "\" state=\"" << flags << " " << (pending ? TIME_MAX : TIME2STEPS(v.departTime)) << " " << v.routeIdx << " "
        << (pending ? -1. : v.departPosActual) << " " << v.waitingTime << " " << v.timeLoss << " "
        << v.lastActionTime << " " << stopped << " " << (stopped ? v.stops.front().duration : 0)
        << " 0 " << v.junctionEntryTime << " " << v.junctionConflictEntryTime << " " << v.junctionEntryTimeNeverYield
        << "\" pos=\"" << k.pos << " " << k.backPos << " " << covered
        << "\" speed=\"" << k.speed << " " << v.prevSpeed << "\" angle=\"" << std::setprecision(digits) << angle
        << "\" posLat=\"" << std::setprecision(motion) << k.posLat;
    out << std::setprecision(digits);
    writeHistory(out, s, v);
    out << "\" lcState2=\"" << v.lc.speedGainProbLeft << " "
        << v.lc.speedGainProbRight << " " << v.lc.keepRightProb << " "
        << static_cast<long long>(v.lc.lookAheadSpeed * hysteresis) << " " << v.lc.dontBrake << "\"";
    if (pending && v.departLane >= 0) out << " departLane=\"" << v.departLane << "\"";
    if (v.forceReroute) out << " reroute=\"1\"";
    if (v.departSpeedMode == DS_MAX) out << " departSpeed=\"max\"";
    if (v.departSpeedMode == DS_GIVEN)
        out << " departSpeed=\"" << std::setprecision(motion) << v.departSpeed << std::setprecision(digits) << "\"";
    const bool trip = v.tripinfoDevice && !s.opt.xmlTripPath.empty();
    if (!trip && v.stops.empty()) { out << "/>\n"; return; }
    out << ">\n";
    for (const auto& stop : v.stops) {
        out << "        <stop ";
        if (stop.busStop >= 0) out << "busStop=\"" << xmlEscape(s.busStops.at(stop.busStop).id);
        else out << "lane=\"" << xmlEscape(s.net.lanes.at(stop.lane).id);
        out << "\" endPos=\"" << stop.endPos << "\" duration=\"" << STEPS2TIME(std::max<Time>(0,stop.duration)) << "\"";
        if (stop.until >= 0) out << " until=\"" << STEPS2TIME(stop.until) << "\"";
        if (stop.parking) out << " parking=\"true\"";
        out << "/>\n";
    }
    if (trip) writeTripDevice(out, s, v);
    out << "    </vehicle>\n";
}
}  // namespace

std::string xml(Sim& s, const std::string& image) {
    const auto& o = s.opt.state;
    std::ostringstream out;
    out.imbue(std::locale::classic());
    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        << "<snapshot type=\"micro\" version=\"1.28.0\" time=\"" << formatSumoTime(STEPS2TIME(s.now)) << "\"";
    if (!s.driveWays.empty()) out << " rail=\"1\"";
    if (o.constraints) out << " constraints=\"1\"";
    // SUMO 1.28 parses and writes lcExperimental1, but route.xsd omits it.
    // Only documents using that extension lack an applicable schema.
    const bool extended = std::any_of(s.stateTypeFields.begin(), s.stateTypeFields.end(),
        [](const auto& item) { return item.second.count("lcExperimental1"); });
    if (!extended)
        out << " xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\""
            << " xsi:noNamespaceSchemaLocation=\"http://sumo.dlr.de/xsd/state_file.xsd\"";
    out << ">\n" << std::fixed << std::setprecision(o.precision);
    // A processing instruction keeps extensions out of SUMO's element schema.
    out << "<?psim2 " << metadata(s);
    if (o.rng) out << " counterSeed=" << s.opt.seed;
    out << "?>\n";
    std::vector<std::string> names(s.routes.size());
    for (const auto& it : s.routeIdx) names.at(it.second) = it.first;
    std::vector<int> ids;
    std::set<int> used;
    for (size_t i = 0; i < s.veh.size(); ++i) {
        const auto& v = s.veh[i];
        if (v.status == VehStatus::REMOVED || v.status == VehStatus::ARRIVED) continue;
        if (v.status == VehStatus::PENDING && ((i >= s.buildCursor && i < s.fileVehicles)
            || (v.fromFlow() && i >= s.nextToLoad))) continue;
        ids.push_back(int(i));
        used.insert(v.route);
        if (names.at(v.route).empty()) names[v.route] = "!" + v.id + "!ps" + std::to_string(v.route);
    }
    for (int r : used) {
        out << "    <route id=\"" << xmlEscape(names[r]) << "\" state=\"" << (names[r].front() != '!') << "\" edges=\"";
        const char* separator = "";
        for (int e : s.routes[r]) {
            out << separator << xmlEscape(s.net.edges.at(e).id);
            separator = " ";
        }
        out << "\"/>\n";
    }
    out << "    <delay number=\"" << s.running.size() + s.transfer.size() << "\" begin=\"" << ids.size() + s.nArrived
        << "\" end=\"" << s.nArrived << "\" depart=\"" << STEPS2TIME(s.xmlDepartDelay)
        << "\" time=\"" << STEPS2TIME(s.xmlTravelTime) << "\" speedFactor=\"" << s.maxSpeedFactor
        << "\" decel=\"" << s.minDecel << "\"/>\n";
    writeTypes(out, s);
    for (int i : ids) writeVehicle(out, s, i, names[s.veh[i].route]);
    writeWalkers(out, s);
    for (int i : s.transfer) {
        const auto& v = s.veh[i];
        out << "    <vehicleTransfer id=\"" << xmlEscape(v.id) << "\" depart=\"" << v.proceedTime << "\"";
        if (v.status == VehStatus::PARKING) out << " parking=\"" << xmlEscape(s.net.lanes.at(s.kin[i].lane).id) << "\"";
        if (v.jumping) out << " jump=\"true\"";
        out << "/>\n";
    }
    writeLanes(out, s);
    writeConstraints(out, s);
    for (size_t i = 0; i < s.tlsRT.size(); ++i) {
        const auto& d = s.net.tls[i];
        const auto& r = s.tlsRT[i];
        if (d.phases.empty() || r.lastSwitch.empty()) continue;
        Time spent = s.now - r.lastSwitch.at(r.step), cycle = spent;
        for (int j = 0; j < r.step; ++j) cycle += d.phases[j].duration;
        out << "    <tlLogic id=\"" << xmlEscape(d.id) << "\" programID=\"" << xmlEscape(d.programID)
            << "\" phase=\"" << r.step << "\" duration=\"" << spent << "\" until=\"" << r.nextSwitch
            << "\" cycleTime=\"" << cycle << "\" active=\"1\"/>\n";
    }
    writeDriveWays(out, s);
    out << "<?psim2-image " << base64(image) << "?>\n</snapshot>\n";
    return out.str();
}
}  // namespace ps::state
