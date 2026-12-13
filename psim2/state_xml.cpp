// SUMO 1.28 network state interchange. Field order follows MSVehicle::saveState,
// MSBaseVehicle and MSLCM_LC2013. The private image is invisible to SUMO.
#include "state.hpp"
#include <iomanip>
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

void writeVehicle(std::ostream& out, const Sim& s, int i, const std::string& route) {
    const auto& v = s.veh[i];
    const auto& k = s.kin[i];
    const bool pending = v.status == VehStatus::PENDING;
    const bool stopped = s.isStopped(i);
    const int digits = s.opt.state.precision;
    // SUMOVehicleParameter fields present in this projection.
    constexpr int typeSet = 2, speedSet = 16, forceReroute = 1 << 18;
    const int flags = typeSet | (v.forceReroute ? forceReroute : 0)
        | (v.departSpeedMode == DS_GIVEN || v.departSpeedMode == DS_MAX ? speedSet : 0);
    const double angle = k.lane >= 0 && !pending ? geom::naviDegree(s.vehAngle(i)) : 90;
    out << "    <vehicle id=\"" << xmlEscape(v.id) << "\" type=\"" << xmlEscape(s.vt(i).id)
        << "\" depart=\"" << STEPS2TIME(v.depart) << "\" route=\"" << xmlEscape(route)
        << "\" distance=\"" << (pending ? 0 : v.routeLength + v.departPosActual) << " " << v.nReroutes
        << "\" speedFactor=\"" << std::setprecision(std::max(4,digits)) << v.speedFactor << std::setprecision(digits)
        << "\" state=\"" << flags << " " << (pending ? TIME_MAX : TIME2STEPS(v.departTime)) << " " << v.routeIdx << " "
        << (pending ? -1. : v.departPosActual) << " " << v.waitingTime << " " << v.timeLoss << " "
        << v.lastActionTime << " " << stopped << " " << (stopped ? v.stops.front().duration : 0)
        << " 0 " << v.junctionEntryTime << " " << v.junctionConflictEntryTime << " " << v.junctionEntryTimeNeverYield
        << "\" pos=\"" << k.pos << " " << k.backPos << " " << v.lastStepDist
        << "\" speed=\"" << k.speed << " " << v.prevSpeed << "\" angle=\"" << angle << "\" posLat=\"" << k.posLat
        << "\" waitingTime=\"" << s.opt.waitingMemory << (v.waitingTime ? " 1 0 " + std::to_string(v.waitingTime) : " 0")
        << "\" lcStateBase=\"" << v.lc.speedLat << "\" lcState2=\"" << v.lc.speedGainProbLeft << " "
        << v.lc.speedGainProbRight << " " << v.lc.keepRightProb << " "
        << static_cast<long long>(v.lc.lookAheadSpeed * hysteresis) << " " << v.lc.dontBrake << "\"";
    if (pending && v.departLane >= 0) out << " departLane=\"" << v.departLane << "\"";
    if (v.forceReroute) out << " reroute=\"1\"";
    if (v.departSpeedMode == DS_MAX) out << " departSpeed=\"max\"";
    if (v.departSpeedMode == DS_GIVEN) out << " departSpeed=\"" << v.departSpeed << "\"";
    if (v.stops.empty()) { out << "/>\n"; return; }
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
    out << " xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\""
        << " xsi:noNamespaceSchemaLocation=\"http://sumo.dlr.de/xsd/state_file.xsd\">\n" << std::fixed << std::setprecision(o.precision);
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
        out << "    <route id=\"" << xmlEscape(names[r]) << "\" state=\"1\" edges=\"";
        const char* separator = "";
        for (int e : s.routes[r]) {
            out << separator << xmlEscape(s.net.edges.at(e).id);
            separator = " ";
        }
        out << "\"/>\n";
    }
    out << "    <delay number=\"" << ids.size() + s.nArrived << "\" begin=\"" << s.nInserted
        << "\" end=\"" << s.nArrived << "\" depart=\"" << STEPS2TIME(s.xmlDepartDelay)
        << "\" time=\"" << STEPS2TIME(s.xmlTravelTime) << "\" speedFactor=\"" << s.maxSpeedFactor
        << "\" decel=\"" << s.minDecel << "\"/>\n";
    std::set<std::string> types;
    for (int i : ids) {
        const auto& t = s.vt(i);
        if (!types.insert(t.id).second || t.id == "DEFAULT_VEHTYPE") continue;
        out << "    <vType id=\"" << xmlEscape(t.id) << "\" vClass=\"" << vclassName(t.vclass)
            << "\" sigma=\"" << t.sigma << "\" length=\"" << t.length
            << "\" minGap=\"" << t.minGap << "\" accel=\"" << t.accel << "\" decel=\"" << t.decel
            << "\" tau=\"" << t.tau << "\" maxSpeed=\"" << t.maxSpeed << "\"/>\n";
    }
    for (int i : ids) writeVehicle(out, s, i, names[s.veh[i].route]);
    writeWalkers(out, s, types);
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
