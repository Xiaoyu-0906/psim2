// SUMO 1.28 default attributes (MSFCDExport, MSNet::writeSummaryOutput, MSDevice_Tripinfo).
#include "model.hpp"
#include <stdexcept>
#include <iomanip>
#include <sstream>
#include <unistd.h>

namespace ps {
std::string xmlEscape(const std::string& text) {
    std::string out;
    out.reserve(text.size());
    for (const char c : text) {
        switch (c) {
            case '&': out += "&amp;"; break;
            case '<': out += "&lt;"; break;
            case '>': out += "&gt;"; break;
            case '"': out += "&quot;"; break;
            case '\'': out += "&apos;"; break;
            default: out += c;
        }
    }
    return out;
}

XmlOutput::~XmlOutput() {
    if (file) std::fclose(file);
}

void XmlOutput::open(const std::string& destination, const char* rootName, const char* schema) {
    if (destination.empty()) return;
    path = destination;
    root = rootName;
    if (path == "stdout" || path == "stderr") {
        int copy = dup(path == "stdout" ? STDOUT_FILENO : STDERR_FILENO);
        if (copy < 0) throw std::runtime_error("cannot duplicate " + path);
        file = fdopen(copy, "w");
        if (!file) { ::close(copy); throw std::runtime_error("cannot write " + path); }
    } else {
        file = openNamedOutput(path);
    }
    std::fprintf(file, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
                 "<%s xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" "
                 "xsi:noNamespaceSchemaLocation=\"http://sumo.dlr.de/xsd/%s\">\n", rootName, schema);
}

void XmlOutput::close() {
    if (!file) return;
    const bool failed = std::fprintf(file, "</%s>\n", root.c_str()) < 0 || std::ferror(file);
    const int result = std::fclose(file);
    file = nullptr;
    if (failed || result != 0) throw std::runtime_error("cannot finish XML output " + path);
}

void Sim::writeXmlFcd() {
    FILE* out = xmlFcd.file;
    std::fprintf(out, "    <timestep time=\"%s\">\n", formatSumoTime(STEPS2TIME(now)).c_str());
    for (int v : fcdVehicles()) {
        const Veh& x = veh[v];
        const Kin& k = kin[v];
        const bool parked = x.status == VehStatus::PARKING;
        const Lane& lane = net.lanes[k.lane];
        Pos xy = parked ? vehPositionParked(v) : vehPosition(v);
        std::fprintf(out, "        <vehicle id=\"%s\" x=\"%.2f\" y=\"%.2f\"",
                     xmlEscape(x.id).c_str(), xy.x, xy.y);
        if (net.haveElevation) {
            double z = 0, offset = 0;
            lane.elevationAtOffset(lane.interpolateLanePosToGeometryPos(k.pos), z, offset);
            std::fprintf(out, " z=\"%.2f\"", z);
        }
        const double angle = geom::naviDegree(parked ? vehAngleParked(v) : vehAngle(v));
        std::fprintf(out, " angle=\"%.2f\" type=\"%s\" speed=\"%.2f\" pos=\"%.2f\" lane=\"%s\" slope=\"%.2f\"/>\n",
                     angle, xmlEscape(vt(v).id).c_str(), k.speed, k.pos, xmlEscape(lane.id).c_str(), cfSlope(v));
    }
    if (!persons.empty()) writePersonFcd(true);
    std::fputs("    </timestep>\n", out);
}

void Sim::writeXmlTrip(int v, bool unfinished, bool teleported, double duration, double length, double stopped) {
    const Veh& x = veh[v];
    const Kin& k = kin[v];
    FILE* out = xmlTrip.file;
    const std::string id = xmlEscape(x.id);
    const std::string departLane = x.departNetworkLane >= 0 ? xmlEscape(net.lanes[x.departNetworkLane].id) : "";
    std::fprintf(out, "    <tripinfo id=\"%s\" depart=\"%s\" departLane=\"%s\" departPos=\"%.2f\"",
                 id.c_str(), formatSumoTime(x.departTime).c_str(), departLane.c_str(), x.departPosActual);
    if (sublane) std::fprintf(out, " departPosLat=\"%.2f\"", x.departLatActual);
    std::fprintf(out, " departSpeed=\"%.2f\" departDelay=\"%s\" arrival=\"%s\" arrivalLane=\"%s\" arrivalPos=\"%.2f\"",
                 x.departSpeedActual, formatSumoTime(x.departTime - STEPS2TIME(x.depart)).c_str(),
                 formatSumoTime(unfinished ? -1 : x.arrivalTime).c_str(),
                 unfinished || k.lane < 0 ? "" : xmlEscape(net.lanes[k.lane].id).c_str(), unfinished ? -1 : x.arrivalPos);
    if (sublane) std::fprintf(out, " arrivalPosLat=\"%.2f\"", unfinished ? 0. : k.posLat);
    std::string devices = "tripinfo_" + id;
    if (x.routingDevice) devices += " routing_" + id;
    if (xmlFcd.file) devices += " fcd_" + id;
    if (x.exr().hadPersonDevice) devices += " person_" + id;
    if (x.exr().hadContainerDevice) devices += " container_" + id;
    std::fprintf(out, " arrivalSpeed=\"%.2f\" duration=\"%s\" routeLength=\"%.2f\" waitingTime=\"%s\" waitingCount=\"%d\""
                 " stopTime=\"%s\" timeLoss=\"%s\" rerouteNo=\"%d\" devices=\"%s\" vType=\"%s\" speedFactor=\"%.2f\" vaporized=\"%s\"/>\n",
                 unfinished ? -1 : k.speed, formatSumoTime(duration).c_str(), length, formatSumoTime(x.tripWaiting).c_str(),
                 x.waitingCount, formatSumoTime(stopped).c_str(), formatSumoTime(x.timeLoss).c_str(), x.nReroutes,
                 devices.c_str(), xmlEscape(vt(v).id).c_str(), x.speedFactor, teleported ? "teleport" : (unfinished && routeEdge(v, 1) >= 0 ? "end" : ""));
}

namespace {
std::string stageTime(Time value) {
    return value == TIME_MAX ? "-1" : formatSumoTime(STEPS2TIME(value));
}
void addStageTime(Time& total, Time value) {
    if (value == TIME_MAX) total = TIME_MAX;
    else if (total != TIME_MAX) total += value;
}
std::string stageNumber(double value) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(2) << value;
    return os.str();
}
}

// MSTransportable::tripInfoOutput, including incomplete stages and time spent waiting to board.
void Sim::writeXmlPersonTrip(int pi, Time outputTime) {
    const Person& p = persons[pi];
    if (p.plan.empty()) return;
    Time duration = 0, waiting = 0, loss = 0, travel = 0;
    std::ostringstream stages;
    stages << std::fixed << std::setprecision(2);
    for (const PStage& st : p.plan) {
        if (st.kind == PStage::WAITING_FOR_DEPART || st.kind == PStage::TRIP) continue;
        Time dur = st.arrived < 0 ? TIME_MAX : st.arrived - st.departed;
        Time move = dur, wait = 0, lost = 0;
        const auto dep = stageTime(st.departed < 0 ? TIME_MAX : st.departed);
        const auto arr = stageTime(st.arrived < 0 ? TIME_MAX : st.arrived);
        const auto pos = st.arrived < 0 ? "-1" : stageNumber(st.arrivalPos);
        const auto elapsed = st.departed < 0 ? "-1" : stageTime(st.arrived < 0 ? outputTime-st.departed : dur);
        if (st.kind == PStage::WALKING) {
            const double speed = walkMaxSpeed(pi, st);
            const double distance = walkDistance(p, st, true);
            lost = st.arrived < 0 ? 0 : dur - TIME2STEPS(distance / speed);
            if (lost < 0 && lost > TIME2STEPS(-0.1)) lost = 0;
            wait = st.pstate < 0 ? 0 : pstates[st.pstate].totalWaitingTime;
            stages << "        <walk depart=\"" << dep << "\" departPos=\"" << st.departPos << "\" arrival=\"" << arr
                   << "\" arrivalPos=\"" << pos << "\" duration=\"" << elapsed << "\" routeLength=\""
                   << (st.arrived < 0 ? "-1" : stageNumber(distance)) << "\" timeLoss=\"" << stageTime(lost)
                   << "\" maxSpeed=\"" << speed << "\" waitingTime=\"" << stageTime(wait) << "\"/>\n";
        } else if (st.kind == PStage::WAITING) {
            move = 0;
            stages << "        <stop duration=\"" << stageTime(dur) << "\" arrival=\"" << stageTime(st.arrived)
                   << "\" arrivalPos=\"" << st.arrivalPos << "\" actType=\""
                   << (st.actType.empty() ? "waiting" : xmlEscape(st.actType)) << "\"/>\n";
        } else if (st.kind == PStage::DRIVING) {
            dur = st.arrived < 0 ? TIME_MAX : st.arrived - st.waitingSince;
            wait = st.waitingSince < 0 ? TIME_MAX : (st.departed < 0 ? outputTime : st.departed) - st.waitingSince;
            lost = st.arrived < 0 ? TIME_MAX : TIME2STEPS(st.rideTimeLoss);
            double distance = st.vehicleDistance;
            if (st.arrived < 0 && st.vehicle >= 0) distance = vehOdometer(st.vehicle) - distance;
            stages << "        <" << (p.container ? "transport" : "ride") << " waitingTime=\"" << stageTime(wait)
                   << "\" vehicle=\"" << (st.vehicleId.empty() ? "NULL" : xmlEscape(st.vehicleId))
                   << "\" depart=\"" << dep << "\" arrival=\"" << arr << "\" arrivalPos=\"" << pos
                   << "\" duration=\"" << elapsed << "\" routeLength=\""
                   << (st.arrived < 0 && st.vehicle < 0 ? "-1" : stageNumber(distance))
                   << "\" timeLoss=\"" << stageTime(lost) << "\"/>\n";
        } else if (st.kind == PStage::ACCESS) {
            stages << "        <access";
            if (st.destinationStop >= 0) stages << " stop=\"" << xmlEscape(busStops[st.destinationStop].id) << "\"";
            stages << " depart=\"" << dep << "\" arrival=\"" << arr << "\" duration=\"" << stageTime(dur)
                   << "\" routeLength=\"" << st.accessDist << "\"/>\n";
        } else if (st.kind == PStage::TRANSHIP) {
            stages << "        <tranship depart=\"" << stageTime(st.departed) << "\" departPos=\"" << st.departPos
                   << "\" arrival=\"" << stageTime(st.arrived) << "\" arrivalPos=\"" << st.arrivalPos
                   << "\" duration=\"" << stageTime(dur) << "\" routeLength=\""
                   << (st.arrived < 0 ? -1. : st.speed * STEPS2TIME(dur)) << "\" maxSpeed=\"" << st.speed << "\"/>\n";
        }
        addStageTime(duration, dur);
        addStageTime(waiting, wait);
        addStageTime(loss, lost);
        addStageTime(travel, move);
    }
    const char* tag = p.container ? "containerinfo" : "personinfo";
    std::fprintf(xmlTrip.file, "    <%s id=\"%s\" depart=\"%s\" type=\"%s\"", tag, xmlEscape(p.id).c_str(),
                 stageTime(p.plan.front().departed < 0 ? TIME_MAX : p.plan.front().departed).c_str(), xmlEscape(types[p.type].id).c_str());
    if (!p.container) std::fprintf(xmlTrip.file, " speedFactor=\"%.2f\"", p.speedFactor);
    std::fprintf(xmlTrip.file, " duration=\"%s\" waitingTime=\"%s\" timeLoss=\"%s\" traveltime=\"%s\">\n%s    </%s>\n",
                 stageTime(duration).c_str(), stageTime(waiting).c_str(), stageTime(loss).c_str(), stageTime(travel).c_str(),
                 stages.str().c_str(), tag);
}

void Sim::writeXmlSummary() {
    int halting = 0, stopped = 0, moving = 0;
    double speeds = 0, relativeSpeeds = 0;
    for (int v : running) {
        if (veh[v].status != VehStatus::RUNNING) continue;
        halting += kin[v].speed < HALTING_SPEED;
        if (isStopped(v)) { ++stopped; continue; }
        ++moving;
        // MSVehicleControl::getVehicleMeanSpeeds uses MSBaseVehicle::getEdge
        // (the route edge) even while the vehicle occupies an internal lane.
        const auto& edge = net.edges[curEdge(v)];
        const double limit = net.lanes[edge.lanes.front()].speed;
        speeds += kin[v].speed;
        if (limit > 0) relativeSpeeds += kin[v].speed / limit;
    }
    for (int v : transfer) if (veh[v].status == VehStatus::PARKING) ++stopped;
    const int ended = nArrived + xmlDiscarded;
    std::fprintf(xmlSummary.file, "    <step time=\"%s\" loaded=\"%d\" inserted=\"%d\" running=\"%zu\" waiting=\"%zu\""
                 " ended=\"%d\" arrived=\"%d\" collisions=\"%d\" teleports=\"%d\" halting=\"%d\" stopped=\"%d\""
                 " meanWaitingTime=\"%.2f\" meanTravelTime=\"%.2f\" meanSpeed=\"%.2f\" meanSpeedRelative=\"%.2f\" discarded=\"%d\"/>\n",
                 formatSumoTime(STEPS2TIME(now)).c_str(), xmlLoaded, nInserted, running.size()+transfer.size(), pending.size(),
                 ended, nArrived, nCollisions, nTeleported, halting, stopped,
                 nInserted ? STEPS2TIME(xmlDepartDelay) / nInserted : -1., ended ? STEPS2TIME(xmlTravelTime) / ended : -1.,
                 moving ? speeds / moving : -1., moving ? relativeSpeeds / moving : -1., xmlDiscarded);
}
}  // namespace ps
