// Adapted from Eclipse SUMO 1.28.0 MSDevice_Vehroutes, SUMOVehicleParameter,
// MSStopOut and MSAbstractLaneChangeModel::laneChangeOutput (DLR, EPL-2.0).
#include "net_update.hpp"
#include <iomanip>
#include <sstream>

namespace ps {
namespace {
std::string decode(const std::string& text) {
    if (text.size() % 2) throw std::runtime_error("invalid route field");
    const auto digit = [](char c) {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return c - 'a' + 10;
        throw std::runtime_error("invalid route field encoding");
    };
    std::string result;
    for (size_t i = 0; i < text.size(); i += 2) {
        const int b = digit(text[i]) * 16 + digit(text[i + 1]);
        if (b < 32 && b != 9 && b != 10 && b != 13) throw std::runtime_error("control character in route field");
        result += static_cast<char>(b);
    }
    return result;
}

std::string number(double x, int precision = sumoPrecision(), bool prune = false) {
    std::ostringstream os;
    os << std::fixed << std::setprecision(precision) << x;
    std::string result = os.str();
    if (prune) {
        const size_t keep = result.find('.') + 3;
        while (result.size() > keep && result.back() == '0') result.pop_back();
    }
    return result;
}

// Explicit numbers use the output precision, resolved keywords use
// GIVEN_VEHROUTE precision in SUMOVehicleParameter.
bool givenNumber(const std::string& value) {
    char* end;
    std::strtod(value.c_str(), &end);
    return end != value.c_str() && !*end;
}

std::string numericOrLiteral(const std::string& value) {
    char* end;
    const double x = std::strtod(value.c_str(), &end);
    return end != value.c_str() && !*end ? number(x) : value;
}

std::string timeText(Time t) { return t < 0 ? "-1" : formatSumoTime(STEPS2TIME(t)); }

void attr(std::ostream& out, const std::string& key, const std::string& value) {
    out << ' ' << key << "=\"" << xmlEscape(value) << '"';
}

void stopFields(std::ostream& out, const RouteFields& fields, Time started, Time ended, Time until, Time arrival, bool exits) {
    out << "        <stop";
    for (const auto& [key, value] : fields) {
        if (key == "until" && until >= 0) {
            // Flow repetitions have distinct absolute times, even with shared route metadata.
            attr(out, key, timeText(until));
        } else if (key == "arrival" && arrival >= 0) {
            attr(out, key, timeText(arrival));
        } else if (key == "duration" || key == "until" || key == "arrival" || key == "endPos" || key == "startPos"
            || key == "posLat" || key == "speed" || key == "extension" || key == "jump") {
            attr(out, key, numericOrLiteral(value));
        } else if (key == "parking" || key == "friendlyPos" || key == "onDemand") {
            attr(out, key, value == "true" || value == "1" || value == "yes" || value == "offRoad" ? "1" : "0");
        } else {
            attr(out, key, value);
        }
    }
    if (exits) {
        attr(out, "started", timeText(started));
        attr(out, "ended", timeText(ended));
    }
    out << "/>\n";
}
}  // namespace

void RouteMetadata::add(const std::string& group, const std::string& field) {
    if (group == "vrstop") {
        stops.emplace_back();
        return;
    }
    const size_t sep = field.find(':');
    if (sep == std::string::npos) throw std::runtime_error("missing route field separator");
    const std::string key = decode(field.substr(0, sep)), value = decode(field.substr(sep + 1));
    if (group == "vrparam") {
        params.emplace_back(key, value);
        return;
    }
    // Attribute names never contain user text or markup from a native scene.
    if (key.empty() || !std::isalpha(static_cast<unsigned char>(key[0]))
        || key.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_.-") != std::string::npos) {
        throw std::runtime_error("invalid route attribute name");
    }
    if (group == "vrattr") vehicle.emplace_back(key, value);
    else if (!stops.empty()) stops.back().emplace_back(key, value);
    else throw std::runtime_error("route field outside stop");
}

bool Sim::recordRoute(int v) const {
    return xmlRoutes.file && (!opt.routeSkipPT || veh[v].exr().line.empty());
}

// MSDevice_Vehroutes::writeOutput. An explicit procedural departure uses the
// realized value, retaining up to four decimals even at the default precision.
void Sim::writeXmlRoute(int v, bool unfinished) {
    const Veh& x = veh[v];
    const auto& extra = x.exr();
    const Time depart = opt.routeIntended ? x.depart : TIME2STEPS(x.departTime);
    std::ostringstream out;
    out << "    <vehicle";
    attr(out, "id", x.id);
    if (vt(v).id != "DEFAULT_VEHTYPE") attr(out, "type", vt(v).id);
    attr(out, "depart", timeText(depart));
    static const RouteMetadata empty;
    const auto& fields = extra.routeMetadata < 0 ? empty : routeMetadata.at(extra.routeMetadata);
    bool factor = false;
    for (const auto& [key, value] : fields.vehicle) {
        if (key == "departLane") attr(out, key, std::to_string(x.departLaneActual));
        else if (key == "departPos") {
            const bool given = givenNumber(value) || value == "stop";
            attr(out, key, given ? number(x.departPosActual) : number(x.departPosActual, 4, true));
        }
        else if (key == "departPosLat") attr(out, key, number(x.departLatActual));
        else if (key == "departSpeed") {
            const bool given = givenNumber(value) || value == "limit";
            attr(out, key, given ? number(x.departSpeedActual) : number(x.departSpeedActual, 4, true));
            factor = true;
        } else if (key == "speedFactor") factor = true;
        else if (key == "arrivalPos" || key == "arrivalSpeed" || key == "arrivalPosLat") attr(out, key, numericOrLiteral(value));
        else attr(out, key, value);
    }
    if (factor) attr(out, "speedFactor", number(x.speedFactor, 4));
    if (!unfinished) attr(out, "arrival", formatSumoTime(x.arrivalTime));
    // MSDevice_Vehroutes preserves the untravelled tail after arrivalEdge.
    const auto& edges = routes.at(extra.fullRoute >= 0 ? extra.fullRoute : x.route);
    const auto* trip = updates::liveTrip(*this, v);
    const size_t prior = trip ? trip->prefix.size() : 0;
    if (opt.routeLength && trip && (prior || trip->offRoad)) {
        attr(out, "routeLength", number(x.routeLength + (unfinished ? std::max(0., kin[v].pos) : 0.)));
    } else if (opt.routeLength) {
        const auto n = std::min(edges.size(), static_cast<size_t>(x.routeIdx + 1));
        const std::vector<int> part(edges.begin(), edges.begin() + n);
        const double to = unfinished ? kin[v].pos : x.arrivalPos;
        attr(out, "routeLength", number(routeDistanceBetween(part, x.departPosActual, to)));
    }
    out << ">\n";
    const bool alternatives = !extra.replacedRoutes.empty() || (trip && !trip->history.empty());
    if (alternatives) out << "        <routeDistribution>\n";
    if (trip) for (const auto& old : trip->history) {
        out << "            <route";
        attr(out, "replacedOnEdge", old.position < 0 ? "" : old.edges.at(old.position));
        if (old.position > 0) attr(out, "replacedOnIndex", std::to_string(old.position));
        attr(out, "reason", old.reason);
        attr(out, "replacedAtTime", timeText(old.time));
        attr(out, "probability", "0");
        std::string ids;
        for (const auto& id : old.edges) {
            if (!ids.empty()) ids += ' ';
            ids += id;
        }
        attr(out, "edges", ids);
        out << "/>\n";
    }
    for (const auto& old : extra.replacedRoutes) {
        out << "            <route";
        attr(out, "replacedOnEdge", old.position < 0 ? "" : net.edges.at(old.edges.at(old.position)).id);
        if (old.position >= 0 && prior + old.position > 0)
            attr(out, "replacedOnIndex", std::to_string(prior + old.position));
        attr(out, "reason", old.reason);
        attr(out, "replacedAtTime", timeText(old.time));
        attr(out, "probability", "0");
        std::string ids;
        if (trip) for (const auto& id : trip->prefix) {
            if (!ids.empty()) ids += ' ';
            ids += id;
        }
        for (const int edge : old.edges) {
            if (!ids.empty()) ids += ' ';
            ids += net.edges.at(edge).id;
        }
        attr(out, "edges", ids);
        if (opt.routeLength && !old.edges.empty()) {
            const double length = routeDistanceBetween(old.edges, x.departPosActual, net.edges.at(old.edges.back()).length);
            attr(out, "routeLength", number(length));
        }
        out << "/>\n";
    }
    if (alternatives) out << "    ";
    out << "        <route edges=\"";
    if (trip) for (size_t i = 0; i < prior; ++i) {
        if (i) out << ' ';
        out << xmlEscape(trip->prefix[i]);
    }
    for (size_t i = 0; i < edges.size(); ++i) {
        if (prior || i) out << ' ';
        out << xmlEscape(net.edges.at(edges[i]).id);
    }
    out << '"';
    if (opt.routeExits) {
        out << " exitTimes=\"";
        for (size_t i = 0; i < prior + edges.size(); ++i) {
            if (i) out << ' ';
            if (i < extra.exitTimes.size()) out << timeText(extra.exitTimes[i]);
            else if (!unfinished && i == extra.exitTimes.size()) out << formatSumoTime(x.arrivalTime);
            else out << "-1";
        }
        out << '"';
    }
    out << "/>\n";
    if (alternatives) out << "        </routeDistribution>\n";
    const auto writeStop = [&](int index, Time started, Time ended, Time until, Time arrival) {
        if (index >= 0 && static_cast<size_t>(index) < fields.stops.size()) {
            stopFields(out, fields.stops[index], started, ended, until, arrival, opt.routeExits);
        }
    };
    for (const auto& stop : extra.stopLog) writeStop(stop.sourceIndex, stop.started, stop.ended, stop.until, stop.arrival);
    if (unfinished && isStopped(v)) writeStop(x.stops.front().sourceIndex, x.stops.front().started, -1, x.stops.front().until, x.stops.front().arrival);
    for (const auto& [name, value] : fields.params) {
        out << "        <param";
        attr(out, "key", name);
        attr(out, "value", value);
        out << "/>\n";
    }
    out << "    </vehicle>\n";
    if (opt.routeSorted) sortedRoutes.emplace(std::make_pair(depart, v), out.str());
    else std::fputs(out.str().c_str(), xmlRoutes.file);
}

// A stop ends in the owning lane's worker. Merge the per-vehicle records by
// time and stable numerical id before writing any XML from the main thread.
void Sim::writeXmlStops() {
    std::vector<std::pair<int, const StopRecord*>> records;
    for (int v = 0; v < static_cast<int>(veh.size()); ++v) {
        for (const auto& stop : veh[v].exr().stopLog) records.emplace_back(v, &stop);
    }
    std::stable_sort(records.begin(), records.end(), [](const auto& a, const auto& b) {
        return a.second->ended < b.second->ended;
    });
    for (const auto& [v, record] : records) {
        const StopRecord& stop = *record;
        std::ostringstream out;
        out << "    <stopinfo";
        attr(out, "id", veh[v].id);
        attr(out, "type", vt(v).id);
        attr(out, "lane", net.lanes.at(stop.lane).id);
        attr(out, "pos", number(stop.pos));
        attr(out, "parking", stop.parking ? "1" : "0");
        attr(out, "started", timeText(stop.started));
        attr(out, "ended", timeText(stop.ended));
        if (stop.until >= 0) attr(out, "delay", number(STEPS2TIME(stop.ended - stop.until)));
        if (stop.arrival >= 0) attr(out, "arrivalDelay", number(STEPS2TIME(stop.started - stop.arrival)));
        if (stop.busStop >= 0) {
            const auto& station = busStops.at(stop.busStop);
            attr(out, station.category == 'E' ? "chargingStation" : station.category == 'C' ? "containerStop" : "busStop",
                 station.id);
        }
        if (stop.parkingArea >= 0) attr(out, "parkingArea", parkingAreas.at(stop.parkingArea).id);
        if (!stop.tripId.empty()) attr(out, "tripId", stop.tripId);
        if (!stop.split.empty()) attr(out, "split", stop.split);
        attr(out, "initialPersons", std::to_string(stop.loads.persons));
        attr(out, "loadedPersons", std::to_string(stop.loaded));
        attr(out, "unloadedPersons", std::to_string(stop.loads.unloaded));
        attr(out, "initialContainers", std::to_string(stop.loads.containers));
        attr(out, "loadedContainers", std::to_string(stop.loadedContainers));
        attr(out, "unloadedContainers", std::to_string(stop.loads.unloadedContainers));
        attr(out, "blockedDuration", timeText(stop.loads.blockedAt < 0 ? 0 : stop.started - stop.loads.blockedAt));
        out << "/>\n";
        std::fputs(out.str().c_str(), xmlStops.file);
    }
}

void Sim::writeXmlChange(const LaneChangeEvent& e) {
    const Lane& from = net.lanes[e.from];
    const Lane& to = net.lanes[e.to];
    std::ostringstream out;
    out << "    <change";
    attr(out, "id", veh[e.veh].id);
    attr(out, "type", vt(e.veh).id);
    attr(out, "time", formatSumoTime(e.time));
    attr(out, "from", from.id);
    attr(out, "to", to.id);
    attr(out, "dir", std::to_string(to.index - from.index));
    attr(out, "speed", number(e.speed));
    attr(out, "pos", number(e.pos));
    std::string reason;
    const std::pair<int, const char*> reasons[] = {
        {LCA_STRATEGIC, "strategic"}, {LCA_COOPERATIVE, "cooperative"}, {LCA_SPEEDGAIN, "speedGain"},
        {LCA_KEEPRIGHT, "keepRight"}, {LCA_TRACI, "traci"}, {LCA_URGENT, "urgent"}, {LCA_SUBLANE, "sublane"}
    };
    for (const auto& [bit, label] : reasons) {
        if (e.reason & bit) {
            if (!reason.empty()) reason += '|';
            reason += label;
        }
    }
    attr(out, "reason", reason);
    const auto emit = [&](const std::string& prefix, const GapReading& g) {
        attr(out, prefix + "Gap", g.speed < 0 ? "None" : number(g.gap));
        attr(out, prefix + "SecureGap", g.speed < 0 ? "None" : number(g.secure));
        attr(out, prefix + "Speed", g.speed < 0 ? "None" : number(g.speed));
    };
    emit("leader", e.gaps.leader);
    emit("follower", e.gaps.follower);
    emit("origLeader", e.gaps.original);
    out << "/>\n";
    std::fputs(out.str().c_str(), xmlChanges.file);
}

// MSTransportable::routeOutput and MSStageDriving / MSStageWalking.
void Sim::writeXmlPersonRoute(int pi) {
    const Person& p = persons[pi];
    const char* tag = p.container ? "container" : "person";
    std::ostringstream out;
    out << "    <" << tag;
    attr(out, "id", p.id);
    const auto& type = types[p.type].id;
    if (type != "DEFAULT_PEDTYPE" && type != "DEFAULT_CONTAINERTYPE") attr(out, "type", type);
    attr(out, "depart", p.triggered ? "triggered" : timeText(p.depart));
    if (personDepartPos[pi] != "-") attr(out, "departPos", numericOrLiteral(personDepartPos[pi]));
    if (p.arrived) attr(out, "arrival", formatSumoTime(p.arrivalTime));
    out << ">\n";
    for (const auto& stage : p.plan) {
        if (stage.kind == PStage::WAITING_FOR_DEPART || stage.kind == PStage::TRIP || stage.kind == PStage::ACCESS) continue;
        const auto edgeName = [&](int edge) { return net.edges.at(edge).id; };
        const auto destination = [&]() {
            if (stage.destinationStop >= 0) {
                attr(out, p.container ? "containerStop" : "busStop", busStops[stage.destinationStop].id);
            } else if (stage.destinationParking >= 0) {
                attr(out, "parkingArea", parkingAreas[stage.destinationParking].id);
            } else if (stage.hasArrivalPos || (stage.kind == PStage::DRIVING && !stage.arrivalPosUnspecified)) {
                attr(out, "arrivalPos", number(stage.arrivalPos));
            }
        };
        if (stage.kind == PStage::DRIVING) {
            out << (p.container ? "        <transport" : "        <ride");
            if (stage.origin >= 0) attr(out, "from", edgeName(stage.origin));
            attr(out, "to", edgeName(stage.destination));
            destination();
            std::string lines;
            for (const auto& name : stage.lines) lines += (lines.empty() ? "" : " ") + name;
            if (lines != "ANY" && !lines.empty()) attr(out, "lines", lines);
            if (!stage.intendedVeh.empty()) attr(out, "intended", stage.intendedVeh);
            if (opt.routeLength) attr(out, "routeLength", number(stage.vehicleDistance));
            if (opt.routeExits) attr(out, "vehicle", stage.vehicleId.empty() ? "NULL" : stage.vehicleId);
        } else if (stage.kind == PStage::WALKING || stage.kind == PStage::TRANSHIP) {
            out << (p.container ? "        <tranship" : "        <walk");
            std::string edges, times;
            for (size_t i = 0; i < stage.route.size(); ++i) {
                edges += (i ? " " : "") + edgeName(stage.route[i]);
                if (opt.routeExits) times += (i ? " " : "") + (i < stage.exitTimes.size() ? timeText(stage.exitTimes[i]) : "-1");
            }
            attr(out, "edges", edges);
            // Unfinished SUMO XML can describe the reachable prefix,
            // not the pending goal. Never place a remote stop or the
            // target's arrival offset on the last surviving sidewalk.
            if (stage.waitingForPath()) {
                const double at = stage.pstate < 0 ? stage.departPos : pstates.at(stage.pstate).edgePos;
                attr(out, "arrivalPos", number(at));
            } else destination();
            if (stage.walkingTime > 0) attr(out, "duration", timeText(stage.walkingTime));
            else if (stage.speed > 0) attr(out, "speed", number(stage.speed));
            if (opt.routeLength && !p.container) {
                attr(out, "routeLength", stage.departed < 0 ? "-1" : number(walkDistance(p, stage, true)));
            }
            if (opt.routeExits && !p.container) attr(out, "exitTimes", times);
        } else {
            out << "        <stop";
            destination();
            if (stage.duration >= 0) attr(out, "duration", timeText(stage.duration));
            if (stage.until >= 0) attr(out, "until", timeText(stage.until));
            if (!stage.actType.empty()) attr(out, "actType", stage.actType);
        }
        if (opt.routeExits) {
            attr(out, "started", timeText(stage.departed));
            attr(out, "ended", timeText(stage.arrived));
        }
        out << "/>\n";
    }
    out << "    </" << tag << ">\n";
    if (opt.routeSorted) sortedRoutes.emplace(std::make_pair(p.depart, std::numeric_limits<int>::min() + pi), out.str());
    else std::fputs(out.str().c_str(), xmlRoutes.file);
}

// MSNet::writeSummaryOutput. Iterate only departed, unfinished persons.
void Sim::writeXmlPersonSummary(int closedAtEnd) {
    int walking = 0, riding = 0, waiting = 0, stopping = 0;
    for (int i : reportedPersons) {
        const auto& p = persons[i];
        const auto& stage = p.plan.at(p.step);
        if (stage.kind == PStage::WALKING || stage.kind == PStage::ACCESS) ++walking;
        else if (stage.kind == PStage::DRIVING) {
            if (stage.vehicle >= 0) ++riding;
            else ++waiting;
        } else ++stopping;
    }
    std::fprintf(xmlPersonSummary.file, "    <step time=\"%s\" loaded=\"%d\" inserted=\"%d\" walking=\"%d\""
                 " waitingForRide=\"%d\" riding=\"%d\" stopping=\"%d\" jammed=\"%d\" ended=\"%d\" arrived=\"%d\""
                 " teleports=\"%d\" discarded=\"%d\"/>\n",
                 timeText(now).c_str(), personsLoaded, personsInserted, walking, waiting, riding, stopping,
                 nPedsJammed, personsTerminated + closedAtEnd, personsFinished, personTeleports, personsTerminated - personsFinished);
}

void Sim::finishVehicleOutputs() {
    if (xmlRoutes.file && opt.routeUnfinished) {
        // MSDevice_Vehroutes::writePendingOutput flushes vehicles first.
        for (int v = 0; v < static_cast<int>(veh.size()); ++v) {
            const auto status = veh[v].status;
            if ((status == VehStatus::RUNNING || status == VehStatus::PARKING || status == VehStatus::TELEPORTING)
                && recordRoute(v)) writeXmlRoute(v, true);
        }
        for (int pi = 0; pi < static_cast<int>(persons.size()); ++pi) {
            if (persons[pi].departed && !persons[pi].terminated) writeXmlPersonRoute(pi);
        }
    }
    for (const auto& item : sortedRoutes) std::fputs(item.second.c_str(), xmlRoutes.file);
    sortedRoutes.clear();
    if (xmlStops.file) writeXmlStops();
    xmlRoutes.close();
    xmlStops.close();
    xmlChanges.close();
}
}  // namespace ps
