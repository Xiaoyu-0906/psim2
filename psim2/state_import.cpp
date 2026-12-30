// Read SUMO 1.28 micro snapshots, or the lossless extension of our own files.
// No external entities or filesystem references are followed by the XML reader.
#include "state.hpp"
#include "scene.hpp"
#include "traci.hpp"
#include <expat.h>
#include <sstream>

namespace ps::state {
namespace {
using Attrs = std::map<std::string,std::string>;

void check(bool valid, const std::string& reason) {
    if (!valid) throw std::runtime_error("state: " + reason);
}
std::string attr(const Attrs& row, const std::string& name, const std::string& fallback = "") {
    auto it = row.find(name);
    if (it != row.end()) return it->second;
    check(!fallback.empty(), "missing attribute " + name);
    return fallback;
}
template<class... T> void values(const std::string& text, T&... out) {
    std::istringstream in(text);
    in.imbue(std::locale::classic());
    check(bool((in >> ... >> out)), "invalid numeric tuple " + text);
}
Time timeValue(const std::string& value) {
    const double sec = sceneNumber(value);
    check(std::abs(sec) < 9e12, "time out of range");
    return TIME2STEPS(sec);
}

std::string unpack(const std::string& text) {
    static const std::string alphabet = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::array<int,256> index;
    index.fill(-1);
    for (int i = 0; i < 64; ++i) index[unsigned(alphabet[i])] = i;
    std::string bytes;
    bytes.reserve(text.size() / 4 * 3);
    check(text.size() % 4 == 0, "invalid image length");
    unsigned acc = 0, bits = 0;
    size_t padding = 0;
    for (unsigned char c : text) {
        if (c == '=') { ++padding; continue; }
        if (index[c] < 0 || padding) throw std::runtime_error("state: invalid image encoding");
        acc = (acc << 6) | unsigned(index[c]);
        bits += 6;
        if (bits >= 8) {
            bits -= 8;
            bytes += char((acc >> bits) & 255);
        }
    }
    check(padding <= 2 && bits == padding * 2, "invalid image padding");
    return bytes;
}

struct Snapshot {
    Time time = -1;
    std::string image, header, lane, unsupported;
    std::map<std::string,std::string> occupants;
    std::vector<Attrs> routes, vehicles, signals, types;
    std::map<std::string,std::vector<Attrs>> stops;
    Attrs delay;
    std::exception_ptr failure;
    int depth = 0;
    bool inVehicle = false;
    void element(const std::string& name, const char** attrs) {
        ++depth;
        if (!header.empty()) return;
        Attrs row;
        for (; *attrs; attrs += 2) row.emplace(attrs[0],attrs[1]);
        if (depth == 1) {
            check(name == "snapshot" && attr(row,"type","micro") == "micro", "expected a micro snapshot");
            time = timeValue(attr(row,"time"));
        } else if (name == "route") routes.push_back(std::move(row));
        else if (name == "vType") types.push_back(std::move(row));
        else if (name == "vehicle") { vehicles.push_back(std::move(row)); inVehicle = true; }
        else if (name == "stop" && inVehicle) stops[attr(vehicles.back(),"id")].push_back(std::move(row));
        else if (name == "lane") lane = attr(row,"id");
        else if (name == "vehicles") {
            std::istringstream ids(attr(row,"value"));
            for (std::string id; ids >> id;)
                check(occupants.emplace(id,lane).second, "duplicate lane occupant " + id);
        } else if (name == "tlLogic") signals.push_back(std::move(row));
        else if (name == "delay") delay = std::move(row);
        else if (name == "vehicleTransfer" || name == "transportables" || name == "flow" || name == "flowState" ||
                 name == "person" || name == "container" || name == "segment") unsupported = name;
    }
};

void parse(Snapshot& doc, const std::string& data, const std::string& path) {
    check(data.find("<!DOCTYPE") == std::string::npos, "DOCTYPE is not supported");
    std::unique_ptr<XML_ParserStruct, decltype(&XML_ParserFree)> xml(XML_ParserCreate("UTF-8"), XML_ParserFree);
    if (!xml) throw std::bad_alloc();
    XML_SetUserData(xml.get(), &doc);
    XML_SetElementHandler(xml.get(), [](void* ctx, const char* name, const char** attrs) {
        auto& d = *static_cast<Snapshot*>(ctx);
        if (d.failure) return;
        try { d.element(name, attrs); }
        catch (...) { d.failure = std::current_exception(); }
    }, [](void* ctx, const char* name) {
        auto& d = *static_cast<Snapshot*>(ctx);
        if (!std::strcmp(name, "vehicle")) d.inVehicle = false;
        --d.depth;
    });
    XML_SetProcessingInstructionHandler(xml.get(), [](void* ctx, const char* target, const char* text) {
        auto& d = *static_cast<Snapshot*>(ctx);
        if (d.failure) return;
        try {
            if (!std::strcmp(target, "psim2")) {
                check(d.depth == 1 && d.header.empty() && *text, "duplicate or invalid state header");
                d.header = text;
            } else if (!std::strcmp(target, "psim2-image")) {
                check(!d.header.empty() && d.image.empty(), "missing header or duplicate image");
                d.image = unpack(text);
            }
        } catch (...) { d.failure = std::current_exception(); }
    });
    const auto result = XML_Parse(xml.get(), data.data(), int(data.size()), XML_TRUE);
    if (doc.failure) std::rethrow_exception(doc.failure);
    if (result != XML_STATUS_OK) {
        const auto code = XML_GetErrorCode(xml.get());
        const auto pos = size_t(XML_GetCurrentByteIndex(xml.get()));
        const char* reason = XML_ErrorString(code);
        // Match SUMO's Xerces diagnostic for a bare attribute name.
        if (code == XML_ERROR_INVALID_TOKEN && pos < data.size() && pos > 0 &&
            std::isspace(static_cast<unsigned char>(data[pos-1])) && std::isalpha(static_cast<unsigned char>(data[pos])))
            reason = "equal sign expected";
        throw std::runtime_error("Loading state from '" + path + "' failed, check whether SUMO versions match. " +
            reason + "\n In file '" + path + "'\n At line/column " + std::to_string(XML_GetCurrentLineNumber(xml.get()) + 1)
            + "/" + std::to_string(XML_GetCurrentColumnNumber(xml.get()) + 1) + ".");
    }
    check(doc.time >= 0, "invalid snapshot time");
    check(doc.header.empty() == doc.image.empty(), "incomplete native checkpoint");
}

void loadDefinitions(Sim& s, const Snapshot& doc) {
    for (const auto& row : doc.routes) {
        const auto id = attr(row,"id");
        std::istringstream input(attr(row,"edges"));
        std::vector<int> edges;
        for (std::string edge; input >> edge;) {
            const int e = sceneId(s.net.edgeIdx, edge, "state edge");
            check(!s.net.edges[e].lanes.empty(), "route edge has no lanes");
            edges.push_back(e);
        }
        check(!edges.empty(), "empty route " + id);
        const auto it = s.routeIdx.find(id);
        if (it != s.routeIdx.end() && s.routes[it->second] == edges) continue;
        s.routeIdx[id] = int(s.routes.size());
        s.routes.push_back(std::move(edges));
    }
    for (const auto& row : doc.types) {
        const auto id = attr(row,"id");
        if (s.typeIdx.count(id)) continue;
        VType type;
        type.id = id;
        if (row.count("vClass")) type.vclass = vclassFromName(row.at("vClass"));
        check(!isRailway(type.vclass), "SUMO rail state import unavailable");
        auto set = [&](const char* key, double& target) {
            if (row.count(key)) target = sceneNumber(row.at(key));
        };
        set("accel", type.accel);
        set("decel", type.decel);
        set("length", type.length);
        set("minGap", type.minGap);
        set("sigma", type.sigma);
        set("maxSpeed", type.maxSpeed);
        set("tau", type.tau);
        check(type.length > 0 && type.decel > 0 && type.maxSpeed > 0 && type.accel >= 0, "invalid type " + id);
        set("actionStepLength", type.actionStepLength);
        type.initDerived();
        s.initCarFollowModel(type);
        s.net.usedClasses |= type.vclass;
        s.typeIdx[id] = int(s.types.size());
        s.types.push_back(std::move(type));
    }
}

void loadSignal(Sim& s, const Attrs& row) {
    if (attr(row,"active","1") == "0" || attr(row,"active","1") == "false") return;
    const auto id = attr(row,"id");
    int i = sceneId(s.net.tlsIdx,id,"state signal");
    auto& d = s.net.tls[i];
    auto& r = s.tlsRT[i];
    check(d.programID == attr(row,"programID") && d.type == "static", "expected matching fixed-time program " + id);
    r.step = sceneInteger(attr(row,"phase"));
    check(size_t(r.step) < d.phases.size(), "unknown phase " + id);
    r.lastSwitch.at(r.step) = s.now - sceneInteger<Time>(attr(row,"duration"));
    r.nextSwitch = sceneInteger<Time>(attr(row,"until"));
    check(r.nextSwitch >= s.now, "expired phase " + id);
    s.setTLSignals(i);
}

void loadVehicle(Sim& s, const Snapshot& doc, const Attrs& row, int i) {
    auto& x = s.veh.at(i);
    auto& k = s.kin.at(i);
    x.route = sceneId(s.routeIdx,attr(row,"route"),"state route");
    k.type = sceneId(s.typeIdx,attr(row,"type","DEFAULT_VEHTYPE"),"state type");
    x.vclass = s.vt(i).vclass;
    x.speedFactor = sceneNumber(attr(row,"speedFactor","1"));
    x.depart = timeValue(attr(row,"depart"));
    long long flags;
    int stopped, past;
    Time depart, duration;
    values(attr(row,"state"),flags,depart,x.routeIdx,x.departPosActual,x.waitingTime,x.timeLoss,
           x.lastActionTime,stopped,duration,past,x.junctionEntryTime,x.junctionConflictEntryTime,x.junctionEntryTimeNeverYield);
    const auto& route = s.routes[x.route];
    check(size_t(x.routeIdx) < route.size(), "bad route index for " + x.id);
    s.resolveArrival(i);
    const auto stops = doc.stops.find(x.id);
    if (stops != doc.stops.end()) {
        x.stops.clear();
        int r = x.routeIdx;
        for (int j = past; j < int(stops->second.size()); ++j) {
            const auto& st = stops->second.at(j);
            Stop stop;
            if (st.count("busStop")) {
                stop.busStop = sceneId(s.busStopIdx, st.at("busStop"), "bus stop");
                stop.lane = s.busStops[stop.busStop].lane;
            } else stop.lane = sceneId(s.net.laneIdx, attr(st,"lane"), "stop lane");
            const auto& lane = s.net.lanes[stop.lane];
            while (r < int(route.size()) && route[r] != lane.edge) ++r;
            check(r < int(route.size()), "stop outside route " + x.id);
            stop.routeIdx = r;
            stop.endPos = st.count("endPos") ? sceneNumber(st.at("endPos")) : lane.length;
            stop.startPos = st.count("startPos") ? sceneNumber(st.at("startPos")) : std::max(0., stop.endPos - 0.2);
            if (stop.busStop >= 0) {
                stop.startPos = s.busStops[stop.busStop].startPos;
                stop.endPos = s.busStops[stop.busStop].endPos;
            }
            stop.duration = timeValue(attr(st,"duration","0"));
            if (st.count("until")) stop.until = timeValue(st.at("until"));
            if (stopped && x.stops.empty()) { stop.reached = true; stop.duration = duration; }
            x.stops.push_back(stop);
        }
    }
    if (depart == TIME_MAX) {
        check(!doc.occupants.count(x.id), "pending vehicle on lane " + x.id);
        return;
    }
    int l = sceneId(s.net.laneIdx, sceneId(doc.occupants,x.id,"lane assignment"),"state lane");
    const auto& lane = s.net.lanes[l];
    check(lane.edge == route[x.routeIdx] || lane.internal, "position outside route " + x.id);
    double pos, back, speed, prev;
    values(attr(row,"pos"),pos,back,x.lastStepDist);
    values(attr(row,"speed"),speed,prev);
    check(speed >= 0 && pos >= 0 && pos <= lane.length + 0.1, "invalid position or speed " + x.id);
    const auto last = x.lastActionTime;
    const auto departPos = x.departPosActual;
    s.insertionPosLat = sceneNumber(attr(row,"posLat","0"));
    s.incorporate(i,l,pos,speed);
    k.backPos = back;
    k.accel = SPEED2ACCEL(speed - prev);
    x.prevSpeed = prev;
    x.lastActionTime = last;
    x.departPosActual = departPos;
    x.departTime = STEPS2TIME(depart);
    x.departSpeedActual = x.departSpeed;
    x.departLaneActual = std::max(0,x.departLane);
    const auto& first = s.net.edges.at(route.front()).lanes;
    x.departNetworkLane = first.at(std::min(size_t(x.departLaneActual),first.size()-1));
    values(attr(row,"distance","0 0"),x.routeLength,x.nReroutes);
    x.routeLength -= departPos;
    if (row.count("lcState2")) {
        long long look;
        values(row.at("lcState2"),x.lc.speedGainProbLeft,x.lc.speedGainProbRight,x.lc.keepRightProb,look,x.lc.dontBrake);
        x.lc.lookAheadSpeed = double(look) / 1e7;
    }
    if (row.count("waitingTime")) {
        std::istringstream intervals(row.at("waitingTime"));
        Time memory, begin, end;
        int count;
        check(bool(intervals >> memory >> count) && count >= 0, "invalid waiting history");
        // SUMO keeps an interval overlapping the memory horizon in full.
        while (count-- > 0) {
            check(bool(intervals >> begin >> end) && begin >= 0 && begin <= end && begin <= memory, "invalid waiting interval");
            s.waitIntervals[i].emplace_front(s.now-end, s.now-begin);
        }
    }
    s.running.push_back(i);
}

void importRoad(Sim& s, const Snapshot& doc) {
    check(doc.unsupported.empty(), "unsupported SUMO state element " + doc.unsupported);
    check(!s.sublane && !s.railActive && s.persons.empty() && !s.hasRerouters() && s.opt.measurements.empty()
          && s.programSchedules.empty(),
          "SUMO import requires ordinary road traffic without devices");
    // beginRun normally creates these tables when opening streams. The
    // staging simulation must not reopen or truncate the caller's outputs.
    s.laneActive.assign(s.lanes.size(), 0);
    s.amActive.assign(s.lanes.size(), 0);
    if (s.opt.edgedataPeriod > 0) {
        s.edSampled.assign(s.lanes.size(), 0);
        s.edDist.assign(s.lanes.size(), 0);
        s.edWait.assign(s.lanes.size(), 0);
        s.edEntered.assign(s.lanes.size(), 0);
        s.edLastEnd = doc.time;
    }
    s.now = doc.time;
    s.step = int(doc.time / DELTA_T);
    s.opt.begin = STEPS2TIME(s.now);
    loadDefinitions(s, doc);
    for (const auto& row : doc.signals) loadSignal(s,row);
    s.loadRoutesStep();
    std::map<std::string,int> index;
    for (size_t i = 0; i < s.veh.size(); ++i) index[s.veh[i].id] = int(i);
    std::set<std::string> restored;
    for (const auto& row : doc.vehicles) {
        const auto id = attr(row,"id");
        check(restored.insert(id).second, "duplicate vehicle " + id);
        if (!index.count(id)) {
            Veh v;
            v.id = id;
            parseVehicleDefinitions(v, attr(row,"departLane","first"), attr(row,"departSpeed","0"),
                                    attr(row,"departPos","base"), attr(row,"arrivalPos","max"),
                                    attr(row,"arrivalLane","current"), attr(row,"arrivalSpeed","current"));
            v.route = sceneId(s.routeIdx,attr(row,"route"),"state route");
            const int type = sceneId(s.typeIdx,attr(row,"type","DEFAULT_VEHTYPE"),"state type");
            index[id] = s.addRuntimeVehicle(std::move(v),type);
        }
        const int i = index.at(id);
        loadVehicle(s,doc,row,i);
        if (s.opt.interactive()) s.loadedVehicles[id] = i;
    }
    check(doc.occupants.size() == s.running.size(), "unresolved lane occupants");
    // Keep the existing demand order, skipping all departures already accounted
    // for in the image. A vehicle without a lane may be waiting to enter.
    while (s.nextToLoad < s.scheduledVehicles && s.veh[s.nextToLoad].depart < s.now) {
        int i = int(s.nextToLoad++);
        auto& x = s.veh[i];
        if (!restored.count(x.id)) { x.status = VehStatus::REMOVED; s.loadedVehicles.erase(x.id); }
        else if (x.status == VehStatus::PENDING) s.pending.push_back(i);
    }
    for (size_t i = s.scheduledVehicles; i < s.veh.size(); ++i)
        if (s.veh[i].status == VehStatus::PENDING && restored.count(s.veh[i].id)) s.clientDepartures.push_back(int(i));
    std::stable_sort(s.clientDepartures.begin(), s.clientDepartures.end(), [&](int a, int b) { return s.veh[a].depart < s.veh[b].depart; });
    std::sort(s.running.begin(), s.running.end());
    s.nArrived = sceneInteger(attr(doc.delay,"end","0"));
    s.nInserted = int(s.running.size()) + s.nArrived;
    s.xmlDepartDelay = timeValue(attr(doc.delay,"depart","0"));
    s.xmlTravelTime = timeValue(attr(doc.delay,"time","0"));
    for (int i : s.running) s.updateBestLanes(i, true, s.kin[i].lane, s.isInternal(s.kin[i].lane));
    s.rebuildPartials();
    s.loadedEvents.clear();
    if (s.opt.interactive()) {
        TraciSession session(s);  // reconstruct route names and inactive programs
    }
}

}  // namespace
void readXml(Sim& s, const std::string& data, const std::string& path) {
    Snapshot doc;
    parse(doc, data, path);
    if (!doc.image.empty()) {
        restore(s, doc.image, doc.time, doc.header);
        return;
    }
    check(s.delaySignals.empty(), "a SUMO snapshot lacks delay detector history");
    check(!s.replay, "reference random mode requires a native checkpoint");
    check(!s.netUpdates, "cannot bind a foreign snapshot to network updates");
    Options options = s.opt;
    options.threads = 1;
    options.begin = 0;
    Sim next(options);
    next.load(s.stateScene);
    importRoad(next, doc);
    install(s, next, doc.time);
}
}  // namespace ps::state
