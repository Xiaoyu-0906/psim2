// SUMO 1.28 attributes (MSFCDExport, MSDevice_FCD, MSNet::writeSummaryOutput, MSDevice_Tripinfo).
#include "model.hpp"
#include "fcd_output.hpp"
#include "net_update.hpp"
#include <stdexcept>
#include <iomanip>
#include <sstream>
#include <unistd.h>

namespace ps {
namespace {
void appendEscaped(std::string& out, const std::string& text) {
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
}
}  // namespace

std::string xmlEscape(const std::string& text) {
    std::string out;
    out.reserve(text.size());
    appendEscaped(out, text);
    return out;
}

XmlOutput::~XmlOutput() {
    // Keep completed records readable after a simulation error. Never
    // synthesize missing steps or replace the original exception.
    if (file) seal(true);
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
    if (!schema) {
        std::fprintf(file, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<%s>\n", rootName);
        return;
    }
    std::fprintf(file, "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
                 "<%s xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" "
                 "xsi:noNamespaceSchemaLocation=\"http://sumo.dlr.de/xsd/%s\">\n", rootName, schema);
}

bool XmlOutput::seal(bool partial) noexcept {
    if (partial && !std::ferror(file))
        std::fputs("    <!-- psim2: partial output, run interrupted -->\n", file);
    const bool failed = std::fprintf(file, "</%s>\n", root.c_str()) < 0 || std::ferror(file);
    const int result = std::fclose(file);
    file = nullptr;
    return !failed && result == 0;
}

void XmlOutput::close() {
    if (file && !seal(false)) throw std::runtime_error("cannot finish XML output " + path);
}

void Sim::writeXmlFcd() {
    FILE* out = xmlFcd.file;
    const int digits = sumoPrecision();
    const auto vehicles = fcdVehicles();
    // Match SUMO's compact empty steps in acceleration traces. Keep the
    // original byte representation of default traces.
    if (opt.xmlFcdAcceleration && vehicles.empty() && persons.empty()) {
        std::fprintf(out, "    <timestep time=\"%s\"/>\n", formatSumoTime(STEPS2TIME(now)).c_str());
        return;
    }
    std::fprintf(out, "    <timestep time=\"%s\">\n", formatSumoTime(STEPS2TIME(now)).c_str());
    std::string buffer;
    if (!vehicles.empty()) buffer.reserve(std::min(fcdBatchBytes, vehicles.size() * 160));
    auto number = [&](const char* field, double value) {
        buffer += field;
        appendFixed(buffer, value, digits);
        buffer += '"';
    };
    auto text = [&](const char* field, const std::string& value) {
        buffer += field;
        appendEscaped(buffer, value);
        buffer += '"';
    };
    for (int v : vehicles) {
        const Veh& x = veh[v];
        const Kin& k = kin[v];
        // MSVehicle::getPosition switches at the stop, before transfer.
        const bool parked = isParking(v);
        const Lane& lane = net.lanes[k.lane];
        Pos xy = parked ? vehPositionParked(v) : vehPosition(v);
        text("        <vehicle id=\"", x.id);
        number(" x=\"", xy.x);
        number(" y=\"", xy.y);
        if (net.haveElevation) number(" z=\"", vehFront(v).z);
        number(" angle=\"", geom::naviDegree(parked ? vehAngleParked(v) : vehAngle(v)));
        text(" type=\"", vt(v).id);
        number(" speed=\"", k.speed);
        number(" pos=\"", k.pos);
        text(" lane=\"", lane.id);
        number(" slope=\"", cfSlope(v));
        if (opt.xmlFcdAcceleration) number(" acceleration=\"", k.accel);
        buffer += "/>\n";
        // Persons and cargo are written directly to the same stream. Keep
        // each rider immediately after its vehicle, even at a batch boundary.
        const auto& extra = x.exr();
        if (buffer.size() >= fcdBatchBytes || !extra.riders.empty() || !extra.cargo.empty())
            flushFcd(out, buffer, "XML trajectory");
        for (int pi : extra.riders) writePersonXml(pi, personPoint(pi));
        for (int pi : extra.cargo) writePersonXml(pi, personPoint(pi));
    }
    flushFcd(out, buffer, "XML trajectory");
    if (!persons.empty()) writePersonsXml();
    std::fputs("    </timestep>\n", out);
}

void Sim::writeXmlTrip(int v, bool unfinished, bool teleported, double duration, double length, double stopped) {
    const Veh& x = veh[v];
    const Kin& k = kin[v];
    FILE* out = xmlTrip.file;
    const int digits = sumoPrecision();
    const std::string id = xmlEscape(x.id);
    std::string departLane = x.departNetworkLane >= 0 ? xmlEscape(net.lanes[x.departNetworkLane].id) : "";
    if (netUpdates && x.departNetworkLane < 0) {
        const auto old = netUpdates->departureIDs.find(v);
        if (old != netUpdates->departureIDs.end()) departLane = xmlEscape(old->second);
    }
    std::fprintf(out, "    <tripinfo id=\"%s\" depart=\"%s\" departLane=\"%s\" departPos=\"%.*f\"",
                 id.c_str(), formatSumoTime(x.departTime).c_str(), departLane.c_str(), digits, x.departPosActual);
    if (sublane) std::fprintf(out, " departPosLat=\"%.*f\"", digits, x.departLatActual);
    std::fprintf(out, " departSpeed=\"%.*f\" departDelay=\"%s\" arrival=\"%s\" arrivalLane=\"%s\" arrivalPos=\"%.*f\"",
                 digits, x.departSpeedActual, formatSumoTime(x.departTime - STEPS2TIME(x.depart)).c_str(),
                 formatSumoTime(unfinished ? -1 : x.arrivalTime).c_str(),
                 unfinished || k.lane < 0 ? "" : xmlEscape(net.lanes[k.lane].id).c_str(), digits, unfinished ? -1 : x.arrivalPos);
    if (sublane) std::fprintf(out, " arrivalPosLat=\"%.*f\"", digits, unfinished ? 0. : k.posLat);
    std::string devices;
    if (recordRoute(v)) devices = "vehroute_" + id + " ";
    devices += "tripinfo_" + id;
    if (x.routingDevice) devices += " routing_" + id;
    if (xmlFcd.file) devices += " fcd_" + id;
    if (x.exr().hadPersonDevice) devices += " person_" + id;
    if (x.exr().hadContainerDevice) devices += " container_" + id;
    std::fprintf(out, " arrivalSpeed=\"%.*f\" duration=\"%s\" routeLength=\"%.*f\" waitingTime=\"%s\" waitingCount=\"%d\""
                 " stopTime=\"%s\" timeLoss=\"%s\" rerouteNo=\"%d\" devices=\"%s\" vType=\"%s\" speedFactor=\"%.*f\" vaporized=\"%s\"/>\n",
                 digits, unfinished ? -1 : k.speed, formatSumoTime(duration).c_str(), digits, length, formatSumoTime(x.tripWaiting).c_str(),
                 x.waitingCount, formatSumoTime(stopped).c_str(), formatSumoTime(x.timeLoss).c_str(), x.nReroutes,
                 devices.c_str(), xmlEscape(vt(v).id).c_str(), digits, x.speedFactor, x.status == VehStatus::REMOVED && !unfinished ? "traci" :
                 teleported ? "teleport" : (unfinished && routeEdge(v, 1) >= 0 ? "end" : ""));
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
    os << std::fixed << std::setprecision(sumoPrecision()) << value;
    return os.str();
}
}

// MSTransportable::tripInfoOutput, including incomplete stages and time spent waiting to board.
void Sim::writeXmlPersonTrip(int pi, Time outputTime) {
    const Person& p = persons[pi];
    if (p.plan.empty()) return;
    Time duration = 0, waiting = 0, loss = 0, travel = 0;
    std::ostringstream stages;
    stages << std::fixed << std::setprecision(sumoPrecision());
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
            if (tripStatsEnabled() && st.departed >= 0) {
                ++walkStats.count;
                walkStats.distance += distance;
                walkStats.duration += st.arrived < 0 ? outputTime - st.departed : dur;
                walkStats.loss += lost;
            }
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
            if (tripStatsEnabled()) {
                auto& totals = rideStats[p.container];
                ++totals.count;
                // MSStageDriving::tripInfoOutput shows elapsed time for an
                // incomplete ride, but only counts a completed ride in totals.
                const Time riding = st.departed < 0 || st.arrived < 0 ? 0 : st.arrived - st.departed;
                if (riding > 0) {
                    totals.duration += riding;
                    totals.waiting += wait == TIME_MAX ? 0 : wait;
                    totals.distance += distance;
                    if (st.rideClass == VC_BICYCLE) ++totals.bike;
                    else if (st.rideLine) {
                        if (isRailway(st.rideClass)) ++totals.rail;
                        else if (st.rideClass == VC_TAXI) ++totals.taxi;
                        else ++totals.bus;
                    }
                } else ++totals.aborted;
            }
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
    if (!xmlTrip.file) return;
    const char* tag = p.container ? "containerinfo" : "personinfo";
    std::fprintf(xmlTrip.file, "    <%s id=\"%s\" depart=\"%s\" type=\"%s\"", tag, xmlEscape(p.id).c_str(),
                 stageTime(p.plan.front().departed < 0 ? TIME_MAX : p.plan.front().departed).c_str(), xmlEscape(types[p.type].id).c_str());
    if (!p.container) std::fprintf(xmlTrip.file, " speedFactor=\"%.*f\"", sumoPrecision(), p.speedFactor);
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
    const int digits = sumoPrecision();
    std::fprintf(xmlSummary.file, "    <step time=\"%s\" loaded=\"%d\" inserted=\"%d\" running=\"%zu\" waiting=\"%zu\""
                 " ended=\"%d\" arrived=\"%d\" collisions=\"%d\" teleports=\"%d\" halting=\"%d\" stopped=\"%d\""
                 " meanWaitingTime=\"%.*f\" meanTravelTime=\"%.*f\" meanSpeed=\"%.*f\" meanSpeedRelative=\"%.*f\" discarded=\"%d\"/>\n",
                 formatSumoTime(STEPS2TIME(now)).c_str(), xmlLoaded, nInserted, running.size()+transfer.size(), pending.size(),
                 ended, nArrived, nCollisions, nTeleported, halting, stopped,
                 digits, nInserted ? STEPS2TIME(xmlDepartDelay) / nInserted : -1., digits, ended ? STEPS2TIME(xmlTravelTime) / ended : -1.,
                 digits, moving ? speeds / moving : -1., digits, moving ? relativeSpeeds / moving : -1., xmlDiscarded);
}

// Deterministic fields of SUMO 1.28 MSNet::writeStatistics and MSDevice_Tripinfo
// (DLR, EPL-2.0). Real clock and host throughput cannot be replayed.
void Sim::writeXmlStatistics(Time end) {
    const Time begin = TIME2STEPS(opt.begin);
    std::ostringstream out;
    out << std::fixed << std::setprecision(sumoPrecision());
    out << "    <performance begin=\"" << formatSumoTime(STEPS2TIME(begin))
        << "\" end=\"" << formatSumoTime(STEPS2TIME(end))
        << "\" duration=\"" << formatSumoTime(STEPS2TIME(end - begin)) << "\"/>\n"
        << "    <vehicles loaded=\"" << xmlLoaded << "\" inserted=\"" << nInserted
        << "\" running=\"" << running.size() + transfer.size() << "\" waiting=\"" << pending.size() << "\"/>\n"
        << "    <teleports total=\"" << nTeleported << "\" jam=\"" << nTeleJam
        << "\" yield=\"" << nTeleYield << "\" wrongLane=\"" << nTeleWrongLane << "\"/>\n"
        << "    <safety collisions=\"" << nCollisions << "\" emergencyStops=\"" << nEmergencyStops
        << "\" emergencyBraking=\"" << emergencyBraking.load() << "\"/>\n"
        << "    <persons loaded=\"" << personsLoaded << "\" running=\"" << reportedPersons.size()
        << "\" jammed=\"" << nPedsJammed << "\"/>\n"
        << "    <personTeleports total=\"" << personTeleports << "\" abortWait=\"0\" wrongDest=\""
        << personTeleports << "\"/>\n";
    if (tripStatsEnabled()) {
        // SUMO averages integer milliseconds before converting back to seconds.
        Time pendingDelay = 0;
        int waiting = 0;
        if (opt.tripinfoUnfinished) {
            for (int v : pending) {
                if (veh[v].tripinfoDevice && veh[v].depart <= end) {
                    pendingDelay += end - veh[v].depart;
                    ++waiting;
                }
            }
        }
        for (int i = 0; i < 2; ++i) {
            const auto& t = vehicleStats[i];
            if (i && !t.count) break;
            const int n = std::max(1, t.count);
            out << "    <" << (i ? "bike" : "vehicle") << "TripStatistics count=\"" << t.count
                << "\" routeLength=\"" << t.distance / n << "\" speed=\"" << t.speed / n
                << "\" duration=\"" << STEPS2TIME(t.duration / n)
                << "\" waitingTime=\"" << STEPS2TIME(t.waiting / n)
                << "\" timeLoss=\"" << STEPS2TIME(t.loss / n)
                << "\" departDelay=\"" << STEPS2TIME(t.delay / n);
            if (!i) out << "\" departDelayWaiting=\"" << (opt.tripinfoUnfinished ? STEPS2TIME(pendingDelay / std::max(1, waiting)) : -1.);
            out << "\" totalTravelTime=\"" << formatSumoTime(STEPS2TIME(t.duration));
            if (!i) out << "\" totalDepartDelay=\"" << formatSumoTime(STEPS2TIME(t.delay + vehicleStats[1].delay + pendingDelay));
            out << "\"/>\n";
        }
        const int walks = std::max(1, walkStats.count);
        out << "    <pedestrianStatistics number=\"" << walkStats.count << "\" routeLength=\"" << walkStats.distance / walks
            << "\" duration=\"" << STEPS2TIME(walkStats.duration / walks)
            << "\" timeLoss=\"" << STEPS2TIME(walkStats.loss / walks) << "\"/>\n";
        for (int i = 0; i < 2; ++i) {
            const auto& t = rideStats[i];
            out << "    <" << (i ? "transport" : "ride") << "Statistics number=\"" << t.count;
            if (t.count) {
                out << "\" waitingTime=\"" << STEPS2TIME(t.waiting / t.count)
                    << "\" routeLength=\"" << t.distance / t.count << "\" duration=\"" << STEPS2TIME(t.duration / t.count)
                    << "\" bus=\"" << t.bus << "\" train=\"" << t.rail << "\" taxi=\"" << t.taxi
                    << "\" bike=\"" << t.bike << "\" aborted=\"" << t.aborted;
            }
            out << "\"/>\n";
        }
    }
    std::fputs(out.str().c_str(), xmlStatistics.file);
}
}  // namespace ps
