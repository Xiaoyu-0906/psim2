// Loading, the per-step phase sequence and outputs.
// Teleport thresholds follow Eclipse SUMO 1.28.0 MSLane::executeMovements (EPL-2.0).
// Departure buckets follow Eclipse SUMO 1.28.0 MSVehicleContainer and MSInsertionControl (EPL-2.0).
//
// Step order follows MSNet::simulationStep: traffic-light switches, plan
// movements, register junction approaches, execute movements, lane
// changing, insertion, teleport/parking transfers.
#include <cfloat>
#include <numeric>
#include <random>
#include <optional>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <zlib.h>

#include "model.hpp"
#include "fcd_output.hpp"
#include "native_csv.hpp"
#include "net_update.hpp"

#include "scene.hpp"

namespace ps {

Time DELTA_T = 1000;
double TS = 1.0;
bool BALLISTIC = false;

static double nowSec() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

static void setTypeParam(VType& t, const std::string& key, double value) {
    if (key == "accel") t.accel = value;
    else if (key == "decel") t.decel = value;
    else if (key == "emergencyDecel") t.emergencyDecel = value;
    else if (key == "apparentDecel") t.apparentDecel = value;
    else if (key == "tau") t.tau = value;
    else if (key == "sigma") t.sigma = value;
    else if (key == "length") t.length = value;
    else if (key == "minGap") t.minGap = value;
    else if (key == "maxSpeed") t.maxSpeed = value;
    else if (key == "desiredMaxSpeed") t.desiredMaxSpeed = value;
    else if (key == "speedFactorMean") t.speedFactorMean = value;
    else if (key == "speedFactorDev") t.speedFactorDev = value;
    else if (key == "speedFactorMin") t.speedFactorMin = value;
    else if (key == "speedFactorMax") t.speedFactorMax = value;
    else if (key == "lcStrategic") t.lcStrategic = value;
    else if (key == "lcCooperative") t.lcCooperative = value;
    else if (key == "lcSpeedGain") t.lcSpeedGain = value;
    else if (key == "lcKeepRight") t.lcKeepRight = value;
    else if (key == "lcAssertive") t.lcAssertive = value;
    else if (key == "maxSpeedLat") { t.maxSpeedLat = value; t.maxSpeedLatSet = true; }
    else if (key == "lcMaxSpeedLatStanding") t.lcMaxSpeedLatStanding = value;
    else if (key == "lcMaxSpeedLatFactor") t.lcMaxSpeedLatFactor = value;
    else if (key == "lcLookaheadLeft") t.lcLookaheadLeft = value;
    else if (key == "lcSpeedGainRight") t.lcSpeedGainRight = value;
    else if (key == "lcSpeedGainLookahead") { t.lcSpeedGainLookahead = value; t.lcSpeedGainLookaheadSet = true; }
    else if (key == "lcSpeedGainRemainTime") t.lcSpeedGainRemainTime = value;
    else if (key == "lcSpeedGainUrgency") t.lcSpeedGainUrgency = value;
    else if (key == "lcCooperativeSpeed") t.lcCooperativeSpeed = value;
    else if (key == "lcKeepRightAcceptanceTime") t.lcKeepRightAcceptanceTime = value;
    else if (key == "lcOvertakeDeltaSpeedFactor") t.lcOvertakeDeltaSpeedFactor = value;
    else if (key == "lcCooperativeHelpTime") t.lcCooperativeHelpTime = value;
    else if (key == "lcCooperativeHelpThreshold") t.lcCooperativeHelpThreshold = value;
    else if (key == "lcCooperativeMinSpeed") t.lcCooperativeMinSpeed = value;
    else if (key == "lcStrategicLookahead") t.lcStrategicLookahead = value;
    else if (key == "lcExperimental1") t.lcExperimental1 = value;
    else if (key == "lcCooperativeRoundabout") t.lcCooperativeRoundabout = value;
    else if (key == "lcOvertakeRight") t.lcOvertakeRight = value;
    else if (key == "lcModel") t.lcModel = (int)value;
    else if (key == "lcSublane") t.lcSublane = value;
    else if (key == "lcPushy") t.lcPushy = value;
    else if (key == "lcPushyGap") t.lcPushyGap = value;
    else if (key == "lcImpatience") t.lcImpatience = value;
    else if (key == "lcTimeToImpatience") t.lcTimeToImpatience = value;
    else if (key == "lcAccelLat") t.lcAccelLat = value;
    else if (key == "lcTurnAlignmentDistance") t.lcTurnAlignmentDistance = value;
    else if (key == "lcLaneDiscipline") t.lcLaneDiscipline = value;
    else if (key == "lcSigma") t.lcSigma = value;
    else if (key == "lcMaxDistLatStanding") t.lcMaxDistLatStanding = value;
    else if (key == "lcOpposite") t.lcOpposite = value;
    else if (key == "minGapLat") t.minGapLat = value;
    else if (key == "latAlignment") t.latAlignment = (int)value;
    else if (key == "latAlignmentOffset") t.latAlignmentOffset = value;
    else if (key == "width") t.width = value;
    else if (key == "personCapacity") t.personCapacity = (int)value;
    else if (key == "containerCapacity") t.containerCapacity = (int)value;
    else if (key == "boardingDuration") t.boardingDuration = TIME2STEPS(value);
    else if (key == "loadingDuration") t.loadingDuration = TIME2STEPS(value);
    else if (key == "boardingFactor") t.boardingFactor = value;
    else if (key == "impatience") t.impatience = value;
    else if (key == "jmIgnoreKeepClearTime") {
        if (value < 0 && value != -1) throw std::runtime_error("jmIgnoreKeepClearTime must be -1 or nonnegative");
        t.jmIgnoreKeepClearTime = value;
    }
    else if (key == "jmDriveAfterRedTime") t.jmDriveAfterRedTime = value;
    else if (key == "jmDriveRedSpeed") t.jmDriveRedSpeed = value;
    else if (key == "jmDriveAfterYellowTime") t.jmDriveAfterYellowTime = value;
    else if (key == "timegapCrossing") t.timegapCrossing = value;
    else if (key == "locomotiveLength") t.locomotiveLength = value;
    else if (key == "shapeKind") t.shapeKind = (int)value;
    else if (key == "jmIgnoreFoeProb") t.jmIgnoreFoeProb = value;
    else if (key == "jmIgnoreFoeSpeed") t.jmIgnoreFoeSpeed = value;
    else if (key == "jmIgnoreJunctionFoeProb") t.jmIgnoreJunctionFoeProb = value;
    else if (key == "jmCrossingGap") t.jmCrossingGap = value;
    else if (key == "jmStoplineGap") t.jmStoplineGap = value;
    else if (key == "jmStoplineGapMinor") t.jmStoplineGapMinor = value;
    else if (key == "jmStoplineCrossingGap") t.jmStoplineCrossingGap = value;
    else if (key == "jmTimegapMinor") t.jmTimegapMinor = value;
    else if (key == "jmExtraGap") t.jmExtraGap = value;
    else if (key == "lcContRight") t.lcContRight = value;
    else if (key == "timeToTeleport") t.timeToTeleport = value;
    else if (key == "timeToTeleportBidi") t.timeToTeleportBidi = value;
    else if (key == "jmAllwayStopWait") t.jmAllwayStopWait = value;
    else if (key == "jmStopSignWait") t.jmStopSignWait = value;
    else if (key == "jmAdvance") t.jmAdvance = value;
    else if (key == "actionStepLength") t.actionStepLength = value;
    else if (key == "speedFactorPremature") t.speedFactorPremature = value;
    else throw std::runtime_error("unknown vType parameter " + key);
}


namespace {
// the lines of a text file, gzip-compressed or not (zlib reads uncompressed files unchanged)
class LineReader {
public:
    explicit LineReader(const std::string& path) : f(gzopen(path.c_str(), "rb")) {
        if (f == nullptr) {
            throw std::runtime_error("cannot open " + path);
        }
        gzbuffer(f, 1 << 18);
    }
    ~LineReader() { gzclose(f); }
    LineReader(const LineReader&) = delete;
    LineReader& operator=(const LineReader&) = delete;
    void rewind() {
        gzrewind(f);
        pos = len = 0;
        eof = false;
    }
    // like std::getline: false at the end of the file
    bool getline(std::string& line) {
        line.clear();
        while (true) {
            if (pos == len) {
                if (eof) {
                    return !line.empty();
                }
                const int n = gzread(f, buf, sizeof(buf));
                if (n < 0) {
                    throw std::runtime_error("read error");
                }
                if (n == 0) {
                    eof = true;
                    return !line.empty();
                }
                pos = 0;
                len = (size_t)n;
            }
            const char* start = buf + pos;
            const char* nl = static_cast<const char*>(std::memchr(start, '\n', len - pos));
            if (nl != nullptr) {
                line.append(start, (size_t)(nl - start));
                pos = (size_t)(nl - buf) + 1;
                return true;
            }
            line.append(start, len - pos);
            pos = len;
        }
    }

private:
    gzFile f;
    char buf[1 << 16];
    size_t pos = 0, len = 0;
    bool eof = false;
};
}  // namespace

void Sim::loadRecord(const std::vector<std::string>& tok, size_t line, double typeDraw) {
    // The trailing fields of older formats are optional. Check the required prefix before indexing.
    static const std::unordered_map<std::string, size_t> required = {
        {"STEP",2}, {"TYPE",3}, {"CFTYPE",3}, {"TYPECAL",6}, {"TAZ",4}, {"WEIGHT",5}, {"PREFERENCE",5},
        {"TYPEDIST",4}, {"RSC",7}, {"DEADLOCK",2}, {"RAILTYPE",3}, {"BUSSTOP",6}, {"BSPARAM",4},
        {"BSACCESS",6}, {"VDEFAULTS",3}, {"PTSCHED",8}, {"PARKINGAREA",14}, {"PASPACE",4},
        {"ROUTE",3}, {"ROUTESTOP",3}, {"VEH",9}, {"FLOW",15}, {"STOP",6}, {"VOPT",3}, {"REROUTER",7},
        {"RRINTERVAL",4}, {"RRCLOSE",4}, {"RRCLOSELANE",4}, {"RRDEST",4}, {"RRVIA",4},
        {"RRROUTE",4}, {"RRSTOP",6}, {"RRCYCLE",3}, {"RRPARK",5}, {"RROVERTAKE",6}, {"RRSTATION",3}, {"VSS",3}, {"XMLLOAD",4}, {"PERSON",6}, {"PFLOW",10},
        {"CONTAINER",6}, {"CFLOW",10}, {"PWALK",9}, {"PSTOP",5}, {"PTRIP",10},
        {"PRIDE",7}, {"PTRANSHIP",7}, {"EDGE",6}, {"ETYPE",3}, {"LIMIT",4}, {"LANE",11}, {"LANEZ",3},
        {"LBIDI",3}, {"ACCELLANE",2}, {"STOPOFFSET",4}, {"ROUTEDIST",4}, {"JUNC",5}, {"REQ",6}, {"CONN",11}, {"TLS",5}, {"PHASE",6},
        {"NETVERSION",3}, {"LEFTHAND",1}, {"NOINTERNAL",1}, {"ROUNDABOUT",2}, {"TLPARAM",4}, {"TLPROGRAM",5}, {"ALTPHASE",6}, {"ALTPARAM",4},
        {"TLCOND",4}, {"TLFUNC",4}, {"TLASSIGN",6}, {"TLLOOP",5}, {"TLAREA",8}, {"WAUT",6}
    };
    const auto schema = required.find(tok[0]);
    if (schema == required.end()) throw std::runtime_error("unknown record");
    if (tok.size() < schema->second) {
        throw std::runtime_error("missing field " + std::to_string(tok.size()) + " (expected at least " +
                                 std::to_string(schema->second - 1) + " fields)");
    }
    // Both live publications and initial loads contain many more road
    // records than devices. Keep the field check above on every path.
    const auto& k = tok[0];
    if (k == "LANE" || k == "CONN" || k == "EDGE" || k == "JUNC" || k == "REQ") {
        net.loadLine(tok, line);
        return;
    }
    if (k == "STOP" || k == "VOPT") {
        if ((lastFlow < 0 && (veh.empty() || tok[1] != veh.back().id)) ||
            (lastFlow >= 0 && tok[1] != flows[lastFlow].id)) {
            throw std::runtime_error("expected preceding vehicle or flow '" + tok[1] + "'");
        }
    }
    if (k == "TYPECAL") {
        addTypeInterval(tok);
    } else if (k == "WAUT") {
        loadProgramSchedule(tok);
    } else if (k == "TLAREA") {
        loadSignalArea(tok);
    } else if (k == "STEP") {
        TS = sceneNumber(tok[1], "step length");
        if (TS < 0.001 || TS >= STEPS2TIME(TIME_MAX)) throw std::runtime_error("step length outside representable milliseconds");
        DELTA_T = TIME2STEPS(TS);
        TS = STEPS2TIME(DELTA_T);  // dynamics and the public clock must advance by the same interval
    } else if (k == "TYPE") {
        VType t;
        t.id = tok[1];
        t.vclass = vclassFromName(tok[2]);
        net.usedClasses |= t.vclass;
        net.usedIgnoring |= t.vclass == 0;
        for (size_t i = 3; i < tok.size(); ++i) {
            const size_t eq = tok[i].find('=');
            if (eq == std::string::npos) throw std::runtime_error("expected key=value, got " + tok[i]);
            const auto key = tok[i].substr(0, eq);
            const auto value = tok[i].substr(eq + 1);
            if (key == "guiShape" || key == "parkingBadges" || key == "probability" || key == "scale"
                || key.rfind("param.", 0) == 0) {
                stateTypeFields[t.id][key] = sceneToken(value);
            } else {
                setTypeParam(t, key, sceneNumber(value, key.c_str()));
                stateTypeFields[t.id][key] = value;
            }
        }
        t.initDerived();
        initCarFollowModel(t);
        trackAccumulatedWaiting |= t.jmIgnoreKeepClearTime > 0;
        typeIdx[t.id] = (int)types.size();
        types.push_back(t);
    } else if (k == "CFTYPE") {
        setCarFollowModel(types[sceneId(typeIdx, tok[1], "type")], tok);
        stateTypeFields[tok[1]]["carFollowModel"] = tok[2];
    } else if (k == "TAZ") {
        // TAZ id source,source...|- sink,sink...|-
        Taz z;
        z.id = tok[1];
        auto edgesOf = [&](const std::string& list, std::vector<int>& into) {
            if (list == "-") {
                return;
            }
            std::stringstream ss(list);
            std::string e;
            while (std::getline(ss, e, ',')) {
                into.push_back(sceneId(net.edgeIdx, e, "edge"));
            }
        };
        edgesOf(tok[2], z.sources);
        edgesOf(tok[3], z.sinks);
        tazIdx[z.id] = (int)tazs.size();
        tazs.push_back(z);
    } else if (k == "WEIGHT") {
        // WEIGHT edge begin end traveltime (MSNet::getWeightsStorage)
        loadedWeights.at(sceneId(net.edgeIdx, tok[1], "edge")).push_back({sceneNumber(tok[2]), sceneNumber(tok[3]), sceneNumber(tok[4])});
    } else if (k == "PREFERENCE") {
        preferenceLines.push_back(tok);  // resolved with the vehicle types (buildRoutingGraph)
    } else if (k == "TYPEDIST") {
        // TYPEDIST id type prob type prob ...
        if (tok.size() % 2) throw std::runtime_error("missing type probability");
        std::vector<std::pair<int, double>>& d = typeDists[tok[1]];
        double total = 0;
        for (size_t i = 2; i + 1 < tok.size(); i += 2) {
            const double weight = sceneNumber(tok[i + 1], "type probability");
            if (weight < 0) throw std::runtime_error("negative type probability");
            total += weight;
            d.push_back({sceneId(typeIdx, tok[i], "type"), weight});
        }
        if (!(total > 0 && std::isfinite(total))) throw std::runtime_error("invalid type probability sum");
    } else if (k == "RSC") {
        railConstraintLines.push_back(tok);
        if (net.escapedTLS) {
            auto& fields = railConstraintLines.back();
            fields[1] = sceneToken(fields[1]);
            fields[4] = sceneToken(fields[4]);
        }
    } else if (k == "DEADLOCK") {
        railDeadlockLines.emplace_back(tok.begin() + 1, tok.end());
        if (net.escapedTLS) {
            for (auto& id : railDeadlockLines.back()) id = sceneToken(id);
        }
    } else if (k == "RAILTYPE") {
        setRailType(types[sceneId(typeIdx, tok[1], "type")], tok);
        auto& fields = stateTypeFields[tok[1]];
        fields["carFollowModel"] = "Rail";
        fields["trainType"] = tok[2];
        for (size_t i = 3; i < tok.size(); ++i) {
            const auto eq = tok[i].find('=');
            if (eq == std::string::npos) throw std::runtime_error("expected rail key=value");
            fields[tok[i].substr(0,eq)] = tok[i].substr(eq + 1);
        }
    } else if (k == "BSPARAM") {
        if (tok[2] != "allowOvertakeRight") throw std::runtime_error("unknown stop parameter " + tok[2]);
        busStops[sceneId(busStopIdx, tok[1], "bus stop")].allowOvertakeRight = tok[3] != "0";
        stopsForbidOvertaking |= tok[3] == "0";
    } else if (k == "BUSSTOP") {
        BusStop b;
        b.id = tok[1];
        b.lane = sceneId(net.laneIdx, tok[2], "lane");
        // NLTriggerBuilder::parseAndBuildStoppingPlace, SUMORouteHandler::checkStopPos: the end defaults to
        // the lane end, negative positions count from the lane end
        const double laneLength = net.lanes[b.lane].length;
        b.startPos = sceneNumber(tok[3]);
        b.endPos = tok[4] == "-" ? laneLength : sceneNumber(tok[4]);
        if (b.startPos < 0) {
            b.startPos += laneLength;
        }
        if (b.endPos < 0) {
            b.endPos += laneLength;
        }
        // friendlyPos (without it SUMO refuses invalid positions)
        b.endPos = std::max(POSITION_EPS, std::min(b.endPos, laneLength));
        b.startPos = std::max(0.0, std::min(b.startPos, b.endPos - POSITION_EPS));
        b.parkingLength = sceneNumber(tok[5]);
        b.parkingFactor = b.parkingLength <= 0 ? 1 : (b.endPos - b.startPos) / b.parkingLength;
        b.lastFreePos = b.endPos;
        if (tok.size() > 7) {
            b.angle = sceneNumber(tok[7]) * M_PI / 180.;  // NLTriggerBuilder: default 90 degrees
        }
        if (tok.size() > 8) {
            b.category = tok[8][0];
        }
        if (tok.size() > 6 && tok[6] != "-") {
            b.waitingCapacity = sceneInteger(tok[6]);
        } else {
            // NLTriggerBuilder::parseAndBuildStoppingPlace: three rows of persons (at least 6), one of containers
            const int abreast = std::max(1, (int)std::floor((b.endPos - b.startPos) / (b.category == 'C' ? 2.5 : 0.8)));
            b.waitingCapacity = b.category == 'C' ? abreast : std::max(abreast * 3, 6);
        }
        if (tok.size() > 9) {
            b.loadOrder = sceneInteger(tok[9]);
            for (size_t i = 10; i < tok.size(); ++i) {
                b.name += (i > 10 ? " " : "") + tok[i];
            }
        }
        busStopIdx[b.id] = (int)busStops.size();
        busStops.push_back(b);
    } else if (k == "BSACCESS") {
        // NLTriggerBuilder::addAccess, MSStoppingPlace::addAccess (BSACCESS stop lane pos|random|doors|carriage length
        // friendlyPos)
        BusStop& b = busStops[sceneId(busStopIdx, tok[1], "stop")];
        BusStop::Access acc;
        acc.lane = sceneId(net.laneIdx, tok[2], "lane");
        const double laneLength = net.lanes[acc.lane].length;
        if (tok[3] == "random" || tok[3] == "doors" || tok[3] == "carriage") {
            acc.startPos = 0;
            acc.endPos = laneLength;
            acc.exit = tok[3] == "doors" ? 1 : (tok[3] == "carriage" ? 2 : 0);
        } else {
            acc.startPos = sceneNumber(tok[3]);
            if (acc.startPos < 0) {
                acc.startPos += laneLength;
            }
            if (tok[5] == "1") {
                acc.startPos = std::max(0.0, std::min(acc.startPos, laneLength));
            }
            acc.endPos = acc.startPos;
        }
        acc.length = sceneNumber(tok[4]);
        if (acc.length < 0) {
            const Lane& al = net.lanes[acc.lane];
            const Lane& sl = net.lanes[b.lane];
            const Pos accPos = geom::positionAtOffset(al.shape, al.interpolateLanePosToGeometryPos((acc.startPos + acc.endPos) / 2.), 0);
            const Pos stopPos = geom::positionAtOffset(sl.shape, sl.interpolateLanePosToGeometryPos((b.startPos + b.endPos) / 2.), 0);
            acc.length = accPos.distanceTo2D(stopPos);
        }
        bool dup = false;
        for (const BusStop::Access& o : b.accesses) {
            dup = dup || o.lane == acc.lane;
        }
        if (dup) {
            throw std::runtime_error("Duplicate access on lane '" + tok[2] + "' for stop '" + tok[1] + "'");
        }
        if ((net.lanes[acc.lane].permissions & VC_PEDESTRIAN) != 0) {
            b.accesses.push_back(acc);
        }
    } else if (k == "VDEFAULTS") {
        vDefDepartLane = tok[1];
        vDefDepartSpeed = tok[2];
    } else if (k == "PTSCHED") {
        // PTSCHED F|V id line begin repetitionNumber offset lastDepart stop:until...
        PTSched ps;
        ps.flow = tok[1] == "F";
        ps.id = tok[2];
        ps.line = tok[3];
        ps.begin = sceneInteger<long long>(tok[4]);
        ps.repetitionNumber = sceneInteger<long long>(tok[5]);
        ps.offset = sceneInteger<long long>(tok[6]);
        ps.lastDepart = sceneInteger<long long>(tok[7]);
        for (size_t i = 8; i < tok.size() && tok[i] != "-"; ++i) {
            const size_t c = tok[i].rfind(':');
            const std::string place = tok[i].substr(0, c);
            ps.stops.push_back({place == "-" ? "" : place, sceneInteger<long long>(tok[i].substr(c + 1))});
        }
        ptScheds.push_back(std::move(ps));
    } else if (k == "PARKINGAREA" || k == "PASPACE") {
        parseParkingAreaLine(tok);
    } else if (k == "ROUTE") {
        std::vector<int> r;
        for (size_t i = 2; i < tok.size(); ++i) {
            r.push_back(sceneId(net.edgeIdx, tok[i], "edge"));
        }
        routeIdx[tok[1]] = (int)routes.size();
        routes.push_back(r);
    } else if (k == "ROUTEDIST") {
        // ROUTEDIST id route prob route prob ...
        if (tok.size() % 2) throw std::runtime_error("missing route probability");
        std::vector<std::pair<int, double>>& d = routeDists[tok[1]];
        for (size_t i = 2; i + 1 < tok.size(); i += 2) {
            d.push_back({sceneId(routeIdx, tok[i], "route"), sceneNumber(tok[i + 1])});
        }
    } else if (k == "ROUTESTOP") {
        // Timed lane/edge stop in STOP format, or an explicit unsupported marker.
        if (!(tok.size() == 3 && tok[2] == "unsupported") &&
            !(tok.size() == 6 && tok[2][0] == '@' && tok[5] == "0"))
            throw std::runtime_error("invalid named route stop");
        routeStops[sceneId(routeIdx, tok[1], "route")].push_back(tok);
    } else if (k == "RRSTOP") {
        rerouteStops[sceneId(routeIdx, tok[1], "route")].push_back(tok);
    } else if (k == "RRCYCLE") {
        routePeriods[sceneId(routeIdx, tok[1], "route")] = TIME2STEPS(sceneNumber(tok[2]));
    } else if (k == "VEH") {
        parseVehicleLine(tok, typeDraw);
    } else if (k == "FLOW") {
        parseFlowLine(tok);
    } else if (k == "STOP") {
        parseStopLine(tok);
    } else if (k == "VOPT") {
        parseVehicleOptions(tok);
    } else if (k == "REROUTER" || k.rfind("RR", 0) == 0) {
        parseRerouterLine(tok);
    } else if (k == "VSS") {
        sceneHasSpeedSigns = true;
        speedSignLines.push_back(tok);  // after the network
    } else if (k == "XMLLOAD") {
        const LoadBatch batch{sceneInteger<Time>(tok[1]), sceneInteger(tok[2]), sceneInteger(tok[3])};
        if (batch.vehicles < 0 || batch.people < 0 || (!xmlLoads.empty() &&
                (batch.at < xmlLoads.back().at || batch.vehicles < xmlLoads.back().vehicles ||
                 batch.people < xmlLoads.back().people))) throw std::runtime_error("invalid XMLLOAD counts");
        xmlLoads.push_back(batch);
    } else if (k == "PERSON" || k == "PFLOW" || k == "PWALK" || k == "PSTOP" || k == "PTRIP" || k == "PRIDE" || k == "CONTAINER"
               || k == "CFLOW" || k == "PTRANSHIP") {
        if (k == "PFLOW") randomPersonFlows = true;
        personLineNumbers.push_back(line);
        personLines.push_back(tok);  // resolved after the network (edge lengths)
    } else {
        net.loadLine(tok, line);
    }
}

void Sim::load(const std::string& file) {
    if (opt.referenceRandom) replay = std::make_unique<OrderedRandom>(opt.sumoSeed);
    stateScene = file;
    trackAccumulatedWaiting |= opt.state.scheduled() || opt.interactive();
    const bool identify = opt.interactive() || opt.state.scheduled() || !opt.state.load.empty();
    LineReader in(file);
    std::string line;
    // Size the large graph vectors in the existing vehicle-count pass.
    // Do not interpret numeric fields or change their diagnostics here.
    size_t nVeh = 0, nLanes = 0, nLinks = 0, nEdges = 0, nJunctions = 0;
    bool hasWeights = false;
    while (in.getline(line)) {
        const auto tag = sceneTag(line);
        if (tag == "VEH") ++nVeh;
        else if (tag == "LANE") ++nLanes;
        else if (tag == "CONN") ++nLinks;
        else if (tag == "EDGE") ++nEdges;
        else if (tag == "JUNC") ++nJunctions;
        else if (tag == "WEIGHT") hasWeights = true;
    }
    veh.reserve(nVeh);
    kin.reserve(nVeh);
    net.lanes.reserve(nLanes);
    net.laneIdx.reserve(nLanes);
    net.links.reserve(nLinks);
    net.edges.reserve(nEdges);
    net.edgeIdx.reserve(nEdges);
    if (hasWeights) loadedWeights.resize(nEdges);
    net.junctions.reserve(nJunctions);
    net.junctionIdx.reserve(nJunctions);
    // SUMO 1.28 MSRouteHandler::myParsingRNG is independent of the
    // worker streams. Store draws by file slot, never by thread order.
    std::optional<std::mt19937> typeStream;
    std::vector<double> typeDraws;
    in.rewind();
    size_t lineNumber = 0;
    std::vector<std::string> tok;
    while (in.getline(line)) {
        ++lineNumber;
        if (identify) sceneCRC = crc32(sceneCRC, reinterpret_cast<const Bytef*>(line.c_str()), line.size() + 1);
        if (line.empty() || line[0] == '#') {
            continue;
        }
        splitSceneRecord(line, tok);
        if (tok.empty() || tok[0][0] == '#') {
            continue;
        }
        try {
            if (tok[0] == "DEMANDDRAW") {
                if (!veh.empty() || typeStream) throw std::runtime_error("expected a single demand draw schedule before vehicles");
                if (replay) prepareDemandDraw(tok, nVeh);
                continue;
            }
            if (tok[0] == "TYPEORDER") {
                if (!opt.sumoOrder) continue;
                if (replay && !replay->samples.empty()) throw std::runtime_error("conflicting type draw schedules");
                if (!veh.empty() || tok.size() == 1) throw std::runtime_error("expected type draws before vehicles");
                if (!typeStream) {
                    typeStream.emplace(opt.sumoSeed);
                    typeDraws.assign(nVeh, -1);
                }
                for (size_t j = 1; j < tok.size(); ++j) {
                    const double draw = double((*typeStream)()) / 4294967296.0;
                    if (tok[j] == "-") continue;  // flow definition or preloaded future departure
                    const size_t index = sceneInteger<size_t>(tok[j], "type draw vehicle slot");
                    if (index >= nVeh || typeDraws[index] >= 0) throw std::runtime_error("invalid or duplicate type draw slot");
                    typeDraws[index] = draw;
                }
                continue;
            }
            const double draw = !typeDraws.empty() && tok[0] == "VEH" ? typeDraws.at(veh.size()) : -1;
            loadRecord(tok, lineNumber, draw);
        } catch (const std::exception& e) {
            throw std::runtime_error(file + ":" + std::to_string(lineNumber) + ": " + tok[0] + " " +
                                     (tok.size() > 1 ? tok[1] + ": " : "") + e.what());
        }
    }
    std::vector<double>().swap(typeDraws);
    if (replay) std::vector<OrderedRandom::Sample>().swap(replay->samples);
    if (net.edges.empty()) {
        throw std::runtime_error(file + ":" + std::to_string(std::max<size_t>(1, lineNumber)) + ": missing network EDGE records");
    }
    // MSEdge::closeBuilding: every edge has a lane changer with continuous or sublane changes
    net.allEdgesChangeLanes = opt.laneChangeDuration > 0 || opt.lateralResolution > 0;
    net.lateralResolution = opt.lateralResolution;
    try {
        net.finish(lineNumber);
        loadPersonLines(lineNumber);
    } catch (const std::exception& e) {
        throw std::runtime_error(file + ":" + std::to_string(lineNumber) + ": " + e.what());
    }
    generateFlows();
    if (replay) {
        replay->streams.byLane.reserve(net.lanes.size());
        for (size_t i = 0; i < net.lanes.size(); ++i) replay->streams.append();
    }
    // Append explicit vehicles in read order, then due repetitions in flow
    // registration order. A flow can expand here or in the scene converter.
    std::vector<int> order(veh.size());
    for (size_t i = 0; i < order.size(); ++i) {
        order[i] = (int)i;
    }
    auto departStep = [](Time d) { return d <= 0 ? d / DELTA_T : (d + DELTA_T - 1) / DELTA_T; };
    std::stable_sort(order.begin(), order.end(), [&](int a, int b) {
        const Time sa = departStep(veh[a].depart), sb = departStep(veh[b].depart);
        return sa != sb ? sa < sb : veh[a].flowOrder < veh[b].flowOrder;
    });
    if (replay && !replay->buildOrder.empty()) {
        std::vector<int> newSlot(order.size());
        for (size_t i = 0; i < order.size(); ++i) newSlot[order[i]] = int(i);
        for (int& index : replay->buildOrder) index = newSlot.at(index);
    }
    // the permutation is applied in place, cycle by cycle (no second copy of all vehicles: peak memory)
    for (size_t i = 0; i < order.size(); ++i) {
        if (order[i] < 0 || order[i] == (int)i) {
            continue;
        }
        Veh tv = std::move(veh[i]);
        Kin tk = std::move(kin[i]);
        size_t j = i;
        while (true) {
            const size_t k = (size_t)order[j];
            order[j] = -1;
            if (k == i) {
                veh[j] = std::move(tv);
                kin[j] = std::move(tk);
                break;
            }
            veh[j] = std::move(veh[k]);
            kin[j] = std::move(kin[k]);
            j = k;
        }
    }
    // A publication needs the distinction between named and vehicle-private
    // routes even when neither snapshots nor a TraCI client are enabled.
    if (!opt.interactive() && !opt.state.scheduled() && opt.netUpdatesFile.empty())
        std::unordered_map<std::string, int>().swap(routeIdx);
    // MSNet::addStoppingPlace: named stopping places (train stops count as bus stops)
    for (int b = 0; b < (int)busStops.size(); ++b) {
        if (!busStops[b].name.empty()) {
            namedStops[{busStops[b].category, busStops[b].name}].push_back(b);
        }
    }
    for (auto& item : namedStops) {
        std::sort(item.second.begin(), item.second.end(),
                  [&](int a, int b) { return busStops[a].loadOrder < busStops[b].loadOrder; });
    }
    // trains splitting or joining at stops: the vehicle indices of the other parts, and an own type for the
    // trains whose length changes (MSBaseVehicle::getSingularType)
    {
        std::unordered_map<std::string, int> ids;
        std::set<std::string> joinTargets;
        for (const Veh& x : veh) {
            for (const Stop& s : x.stops) {
                if (!s.split.empty() || !s.join.empty()) {
                    haveJoinSplit = true;
                    joinTargets.insert(s.join);
                }
            }
        }
        if (haveJoinSplit) {
            for (int v = 0; v < (int)veh.size(); ++v) {
                ids[veh[v].id] = v;
            }
            for (int v = 0; v < (int)veh.size(); ++v) {
                bool own = joinTargets.count(veh[v].id) > 0;
                for (Stop& s : veh[v].stops) {
                    if (!s.split.empty()) {
                        auto it = ids.find(s.split);
                        s.splitVeh = it == ids.end() ? -1 : it->second;
                        own = true;
                    }
                    if (!s.join.empty()) {
                        auto it = ids.find(s.join);
                        s.joinVeh = it == ids.end() ? -1 : it->second;
                        own = true;
                    }
                }
                if (own) {
                    types.push_back(types[kin[v].type]);
                    kin[v].type = (int)types.size() - 1;
                }
            }
        }
    }
    // person trips may build a vehicle each (MSStageTrip::reroute): reserved, so that the vehicles never move
    size_t tripVehicles = 0;
    for (const Person& p : persons) {
        for (const PStage& s : p.plan) {
            tripVehicles += s.kind == PStage::TRIP && (!s.tripVTypes.empty() || (s.tripModes & (VC_PASSENGER | VC_BICYCLE)) != 0);
        }
    }
    if (tripVehicles > 0) {
        veh.reserve(veh.size() + tripVehicles);
        kin.reserve(kin.size() + tripVehicles);
    }
    for (size_t v = 0; v < veh.size(); ++v) {
        if (veh[v].routingMode < 0) {
            veh[v].routingMode = (int8_t)opt.routingMode;  // MSBaseVehicle::initDevices: getStringParam
        }
        veh[v].randomSeed = sumoMurmur3(veh[v].id, opt.sumoSeed);
        if (veh[v].departTriggered) {
            // MSRouteHandler::closeVehicle: waits on its first edge (MSEdge::addWaiting), not active
            triggeredWaiting[routes[veh[v].route][veh[v].routeIdx]].push_back((int)v);
            nTriggeredDepart++;
        }
        resolveArrival((int)v);
        if (veh[v].id == opt.trace) {
            traceVeh = (int)v;
        }
    }
    fileVehicles = veh.size();
    scheduledVehicles = fileVehicles - nTriggeredDepart;
    // On restart resolve lane IDs once, against the restored graph.
    if (!opt.editsFile.empty() && opt.state.load.empty()) {
        loadEdits(opt.editsFile);
    }
    if (!opt.netUpdatesFile.empty()) loadNetworkUpdates();
    initSpeedSigns();
    initRerouters();
    initRouting();
    if (replay) std::vector<int>().swap(replay->buildOrder);
    updateMaxBrakeDist();
    lanes.assign(net.lanes.size(), LaneRT());
    edgesRT.assign(net.edges.size(), EdgeRT());
    edgeDelayed.assign(net.edges.size(), 0);
    approaching.assign(net.links.size(), {});
    bruttoSnap.assign(net.lanes.size(), 0);
    bruttoSnapMark.assign(net.lanes.size(), 0);
    kinSnap.assign(veh.size(), Kin());
    // car-following model state (MSCFModel::createVehicleVariables)
    for (const VType& t : types) {
        cfHaveVars |= t.startupDelay > 0 || cfNeedsVars(t);
    }
    if (cfHaveVars) {
        cfVars.reserve(veh.capacity());
        cfVars.resize(veh.size());
        for (int v = 0; v < (int)veh.size(); ++v) {
            initCarFollowVars(v);
        }
    }
    // MSGlobals::gSublane (MSFrame::setMSGlobals)
    sublane = opt.laneChangeDuration > 0 || opt.lateralResolution > 0;
    latRes = opt.lateralResolution;
    const bool drift = std::any_of(types.begin(), types.end(), [](const VType& t) { return t.lcSigma > 0; });
    if (sublane || drift) {
        lat.reserve(veh.capacity());
        lat.resize(veh.size());
        latSnap.resize(veh.size());
        if (latRes > 0) {
            sl.reserve(veh.capacity());
            sl.resize(veh.size());
            for (int v = 0; v < (int)veh.size(); ++v) {
                sl[v].impatience = vt(v).lcImpatience;
            }
        }
        lcManeuverSnap.assign(veh.size(), 0);
        lcStratBlockedSnap.assign(veh.size(), 0);
        lcSpeedLatSnap.assign(veh.size(), 0);
    }
    lcSnapStage.assign(veh.size(), -1);
    lcStateSnap.assign(veh.size(), 0);
    lcLeftSpaceSnap.assign(veh.size(), 0);
    lcMessages.assign(net.edges.size(), {});
    lcApproaches.resize(net.edges.size());
    lcEventsPerEdge.assign(net.edges.size(), {});
    lcShadowPerEdge.assign(net.edges.size(), {});
    // MSFrame::setMSGlobals, MSVehicleType::check: action steps longer than the step length switch to the ballistic
    // update unless the update method was given
    if (!opt.ballisticSet) {
        bool longActionSteps = opt.defaultActionStepLengthSet;
        // MSVehicleType::check runs on declaration, including distribution
        // members not sampled by any of the vehicles in this run.
        for (const auto& t : types) longActionSteps |= typeActionStepLength(t) != DELTA_T;
        if (longActionSteps) {
            BALLISTIC = true;
        }
    }
    now = TIME2STEPS(opt.begin);
    initTLS();
    if (opt.embedded || !programSchedules.empty()) {
        initialPrograms.reserve(net.tls.size());
        for (const auto& signal : net.tls) initialPrograms.push_back(signal);
    }
    if (!programSchedules.empty()) initProgramSchedules();
    if (opt.sumoMode && !opt.noWarnings) {
        // MSVehicleType checks the requested headway once per declared type.
        // Per-vehicle type copies share its ID and must not repeat the warning.
        for (size_t i = 0; i < types.size(); ++i) {
            const VType& t = types[i];
            if (TS > t.tau && typeIdx.at(t.id) == static_cast<int>(i)) {
                std::fprintf(stderr, "Warning: Value of tau=%.*f in vehicle type '%s' lower than simulation step size may cause collisions.\n",
                             DELTA_T % 10 ? 3 : 2, t.tau, t.id.c_str());
            }
        }
    }
    initRail();
    initOvertakeLocations();
    initParkingAreas();
    // SUMO's active-lane order (MSEdgeControl::myActiveLanes): lane changing with --sumo-order, the parking
    // area states seen by parking searches
    trackActiveList = opt.sumoOrder || (opt.sumoMode && !opt.lcColor) || (hasParkingAreas() && hasRerouters());
    computeEdgeLevels();
    initPersons();
    initPersonPreferences();
    if (opt.interactive()) {
        for (const Veh& x : veh) {
            if (x.fromFlow()) ++remainingFlowVehicles[x.id.substr(0, x.id.rfind('.'))];
        }
    }
    loadRoutesStep();  // NLBuilder::init preloads the routes (MSNet::loadRoutes) before the first step
}

// ---------------------------------------------------------------------------
// phases
// ---------------------------------------------------------------------------
// A group is consumed in its original order. The caller supplies only
// independent lane tasks. Planning has joined before execution reuses
// the same scratch space.
template<class LaneAt, class Run>
static void byRandomStream(Sim& s, int first, int end, LaneAt laneAt, Run run) {
    auto& groups = s.replay->groups;
    for (auto& group : groups) group.clear();
    for (int i = first; i < end; ++i) {
        groups[s.replay->streams.byLane.at(laneAt(i))].push_back(i);
    }
    std::array<int, OrderedRandom::streamCount> active;
    int count = 0;
    for (int g = 0; g < int(groups.size()); ++g)
        if (!groups[g].empty()) active[count++] = g;
    s.pool.parallel_for(count, [&](int slot) {
        for (int i : groups[active[slot]]) run(i);
    }, 1);
}

void Sim::planMovements() {
    const auto& planningOrder = replay ? activeList : activeLanes;
    // vehicles that may board persons are planned afterwards, serially in lane order (boarding changes
    // persons and the waiting lists)
    const bool boarding = !waiting4Vehicle.empty();
    if (boarding && planDeferred.size() < planningOrder.size()) {
        planDeferred.resize(planningOrder.size());
    }
    pool.setTag(ThreadPool::T_PLAN);
    auto plan = [&](int i) {
        const int lane = planningOrder[i];
        const LaneRT& L = lanes[lane];
        double cumulatedVehLength = 0;
        int leader = -1;
        int p = (int)L.partials.size() - 1;
        if (boarding) {
            planDeferred[i].clear();
        }
        if (latRes > 0) {
            // leaders per sublane (MSLane::planMovements, updateLeaderInfo)
            LeaderInfo leaders(*this, net.lanes[lane].width);
            thread_local std::vector<Reservation> reserved;
            maneuverReservations(lane, reserved);
            int r = (int)reserved.size() - 1;
            for (int j = (int)L.vehs.size() - 1; j >= 0; --j) {
                const int v = L.vehs[j];
                for (;;) {
                    const double partialPos = p >= 0 ? positionOnLane(L.partials[p], lane) : -DBL_MAX;
                    const double reservedPos = r >= 0 ? reserved[r].back + vt(reserved[r].veh).length : -DBL_MAX;
                    if (partialPos <= kin[v].pos && reservedPos <= kin[v].pos) {
                        break;
                    }
                    const int ahead = partialPos > reservedPos ? L.partials[p--] : reserved[r--].veh;
                    leaders.addLeader(ahead, false, latOffset(ahead, lane));
                }
                if (boarding && mayBoard(v)) {
                    planDeferred[i].push_back({v, -1, cumulatedVehLength, std::make_shared<LeaderInfo>(leaders)});
                } else {
                    planMove(v, -1, cumulatedVehLength, &leaders);
                }
                cumulatedVehLength += vt(v).lengthWithGap();
                leaders.addLeader(v, false, 0);
            }
            return;
        }
        for (int j = (int)L.vehs.size() - 1; j >= 0; --j) {
            const int v = L.vehs[j];
            // partial occupants ahead of v (MSLane::updateLeaderInfo)
            while (p >= 0 && positionOnLane(L.partials[p], lane) > kin[v].pos) {
                leader = L.partials[p];
                --p;
            }
            if (boarding && mayBoard(v)) {
                planDeferred[i].push_back({v, leader, cumulatedVehLength, nullptr});
            } else {
                planMove(v, leader, cumulatedVehLength);
            }
            cumulatedVehLength += vt(v).lengthWithGap();
            leader = v;
        }
    };
    if (replay && pool.parallelEnabled()) {
        // Conflict decisions draw from the current lane's stream. Preserve
        // active-list order within each stream even if workers finish out of order.
        byRandomStream(*this, 0, int(planningOrder.size()), [&](int i) { return planningOrder[i]; }, plan);
    } else {
        pool.parallel_for((int)planningOrder.size(), plan, 4);
    }
    if (boarding) {
        for (size_t i = 0; i < planningOrder.size(); ++i) {
            for (const DeferredPlan& d : planDeferred[i]) {
                planMove(d.veh, d.leader, d.lengthsInFront, d.ahead.get());
            }
        }
    }
}

// MSEdgeControl::setJunctionApproaches. Every per-link list is sorted by vehicle; a vehicle with a
// looped route keeps its first registration (emplace). The links are split into ranges of ids
// (partitions): chunks of the running vehicles write their registrations into one bucket per
// partition, then each partition builds the lists of its links from the buckets (chunk order) and
// sorts them. No locks, and each link list is written by one thread.
void Sim::setJunctionApproaches() {
    // MSLane::setJunctionApproaches visits vehicles in the opposite order
    // to planning. Consume all-way-stop ties before dispatching link buckets.
    if (replay) {
        for (int lane : activeList) for (int v : lanes[lane].vehs) {
            if (!veh[v].actionStep) continue;
            for (auto& item : veh[v].lf)
                if (item.link >= 0 && net.links[item.link].state == LS_ALLWAY_STOP)
                    item.arrivalTime += replay->tie(lane);
        }
    }
    for (int l : approachMoved) {
        approaching[l].clear();
    }
    approachMoved.clear();
    const int nLinks = (int)approaching.size();
    // The table has chunks × partitions vectors, each cleared and read
    // every step. Bound it while keeping several tasks per worker.
    const int partitions = std::min(pool.size() * 4, 128);
    const int nChunks = partitions + 1;
    const int nParts = std::max(1, std::min(nLinks, partitions));
    if (approachParts != nParts || approachNLinks != nLinks) {
        // partition layout changed (thread count or network edit): start from empty lists
        for (std::vector<Approach>& a : approaching) {
            a.clear();
        }
        approachTouchedOf.assign(nParts, {});
        approachParts = nParts;
        approachNLinks = nLinks;
    }
    if ((int)approachBuckets.size() != nChunks * nParts) {
        approachBuckets.assign((size_t)nChunks * nParts, {});
    }
    auto partOf = [&](int link) { return (int)((long long)link * nParts / nLinks); };
    pool.setTag(ThreadPool::T_APPROACH);
    pool.parallel_for(nChunks, [&](int c) {
        std::vector<ApproachRec>* buckets = &approachBuckets[(size_t)c * nParts];
        for (int p = 0; p < nParts; ++p) {
            buckets[p].clear();
        }
        const size_t from = running.size() * c / nChunks;
        const size_t to = running.size() * (c + 1) / nChunks;
        for (size_t i = from; i < to; ++i) {
            const int v = running[i];
            const Veh& x = veh[v];
#if defined(__GNUC__) || defined(__clang__)
            // Link registrations follow vehicle order, while each plan
            // lives in a separate allocation. All plans are immutable here.
            constexpr size_t lookahead = 4;
            if (i + lookahead < to) {
                const auto& next = veh[running[i + lookahead]].lf;
                if (!next.empty()) __builtin_prefetch(next.data());
            }
#endif
            if (x.status != VehStatus::RUNNING) {
                continue;
            }
            const double len = vt(v).length;
            for (const DriveItem& d : x.lf) {
                if (d.link < 0) {
                    continue;
                }
                ApproachRec& r = buckets[partOf(d.link)].emplace_back();
                r.link = d.link;
                Approach& ap = r.ap;
                ap.veh = v;
                ap.arrivalTime = d.arrivalTime;
                ap.leavingTime = leaveTime(d.link, d.arrivalTime, d.arrivalSpeed, d.leaveSpeed(), len);
                ap.arrivalSpeed = d.arrivalSpeed;
                ap.leaveSpeed = d.leaveSpeed();
                ap.willPass = d.setRequest;
                ap.arrivalSpeedBraking = d.arrivalSpeedBraking;
                // (registered at the last action: MSVehicle::setApproachingForAllLinks)
                ap.waitingTime = d.link == x.actionHaveStoppedFor ? TIME_MAX : x.actionWaitingTime;
                ap.dist = d.distance;
                ap.speed = x.actionSpeed;
                ap.lane = kin[v].lane;
                ap.latOffset = x.actionPosLat;
            }
            if (x.actionShadowDir != 0) {
                // MSVehicle::setApproachingForAllLinks: the parallel links of the shadow lane
                for (const DriveItem& d : x.lf) {
                    if (d.link < 0) {
                        continue;
                    }
                    const int parallel = x.actionShadowDir < 0 ? net.links[d.link].parallelRight : net.links[d.link].parallelLeft;
                    if (parallel < 0) {
                        continue;
                    }
                    ApproachRec& r = buckets[partOf(parallel)].emplace_back();
                    r.link = parallel;
                    Approach& ap = r.ap;
                    ap.veh = v;
                    ap.arrivalTime = d.arrivalTime;
                    ap.leavingTime = leaveTime(parallel, d.arrivalTime, d.arrivalSpeed, d.leaveSpeed(), len);
                    ap.arrivalSpeed = d.arrivalSpeed;
                    ap.leaveSpeed = d.leaveSpeed();
                    ap.willPass = d.setRequest;
                    ap.arrivalSpeedBraking = d.arrivalSpeedBraking;
                    ap.waitingTime = d.link == x.actionHaveStoppedFor ? TIME_MAX : x.actionWaitingTime;
                    ap.dist = d.distance;
                    ap.speed = x.actionSpeed;
                    ap.lane = kin[v].lane;
                    ap.latOffset = x.actionShadowLatOffset;
                }
            }
        }
    }, 1);
    pool.parallel_for(nParts, [&](int p) {
        std::vector<int>& touched = approachTouchedOf[p];
        for (int l : touched) {
            approaching[l].clear();
        }
        touched.clear();
        for (int c = 0; c < nChunks; ++c) {
            for (const ApproachRec& r : approachBuckets[(size_t)c * nParts + p]) {
                std::vector<Approach>& a = approaching[r.link];
                if (a.empty()) {
                    touched.push_back(r.link);
                }
                a.push_back(r.ap);
            }
        }
        for (int l : touched) {
            std::vector<Approach>& a = approaching[l];
            // Consecutive chunks often produce strictly increasing IDs.
            // Equality still needs stable de-duplication on looped routes.
            if (a.size() > 1 && std::adjacent_find(a.begin(), a.end(), [](const Approach& x, const Approach& y) {
                    return x.veh >= y.veh;
                }) != a.end()) {
                // a vehicle's own registrations keep their drive-item order (appended by one chunk)
                std::stable_sort(a.begin(), a.end(), [](const Approach& x, const Approach& y) { return x.veh < y.veh; });
                a.erase(std::unique(a.begin(), a.end(), [](const Approach& x, const Approach& y) { return x.veh == y.veh; }), a.end());
            }
        }
    }, 1);
}

static Time teleportLimit(const Sim& s, int v) {
    const double specific = v >= 0 ? s.vt(v).timeToTeleport : -DMAX;
    return TIME2STEPS(specific != -DMAX ? specific : s.opt.timeToTeleport);
}

// Determine barriers before any lane moves. The common road path only
// consults immutable approach registrations. A zipper, opposing traffic
// or a red continuation can instead read a foe's just-updated state.
static bool orderedBarrier(const Sim& s, int lane) {
    if (s.net.lanes[lane].bidi >= 0) return true;
    // Walkers have finished their step before vehicle planning. On an
    // ordinary shared road they are read-only obstacles until integration.
    // Keep crossing conflicts and passenger operations in sweep order.
    const bool people = !s.persons.empty();
    if (people && (s.net.lanes[lane].crossing || s.net.lanes[lane].walkingArea)) return true;
    for (int v : s.lanes[lane].vehs) {
        const auto& x = s.veh[v];
        if (people && (!x.stops.empty() || (x.extra.p &&
                (!x.extra.p->riders.empty() || x.extra.p->ridersStopped ||
                 !x.extra.p->cargo.empty() || x.extra.p->cargoStopped)))) return true;
        // A plan rebuilt after a move may use the destination stream.
        // EIDM updates its correlated errors on the global generator.
        if (s.replay && (s.vt(v).lcContRight < 1 || s.vt(v).cfm == CFM::EIDM)) return true;
        const Time limit = teleportLimit(s, v);
        // Waiting can advance by one step or reset, and a teleport
        // withdraws registrations that later lanes must no longer see.
        if (limit > 0 && x.waitingTime > limit - DELTA_T) return true;
        for (const auto& d : x.lf) {
            if (d.link < 0) continue;
            const auto& link = s.net.links[d.link];
            if (people && (link.havePedestrianCrossingFoe || link.walkingAreaFoe >= 0 ||
                    link.walkingAreaFoeExit >= 0 || (!s.approachingPersons.empty() &&
                    !s.approachingPersons[d.link].empty()))) return true;
            if (link.state == LS_ZIPPER || s.net.lanes[link.lane].bidi >= 0 ||
                    s.net.lastWasContState(d.link, LS_RED)) return true;
        }
    }
    return false;
}

template<class Execute>
static void executeOrdered(Sim& s, const std::vector<int>& order, Execute& execute) {
    const auto serial = [&](int i) {
        execute(i);
        const int v = s.lanes[s.activeLanes[i]].teleportVeh;
        if (s.opt.sumoOrder && v >= 0) s.removeApproaches(v);
    };
    constexpr int minParallelLanes = 16;
    // Ordinary routing devices read their vehicle's committed route
    // during this phase. Pre-insertion and periodic searches run at
    // separate step boundaries. Keep inline rerouters, per-turn updates
    // and shared boarding or parking state in the ordered sweep.
    if (!s.pool.parallelEnabled() || order.size() < minParallelLanes || s.haveJoinSplit || s.railActive || s.sublane ||
            s.opt.disconnectedTimeout >= 0 || s.hasParkingAreas() || s.hasRerouters() ||
            s.rtTurnTT || (!s.persons.empty() && s.running.size() < size_t(s.opt.parallelMinVehicles))) {
        for (int i : order) serial(i);
        return;
    }
    const int count = int(order.size());
    std::vector<char> barrier(count);
    s.pool.setTag(ThreadPool::T_OTHER);
    s.pool.parallel_for(count, [&](int i) {
        barrier[i] = orderedBarrier(s, s.activeLanes[order[i]]);
    }, 32);
    s.pool.setTag(ThreadPool::T_EXEC);
    auto run = [&](int first, int end) {
        if (end - first < minParallelLanes) {
            for (int j = first; j < end; ++j) serial(order[j]);
        } else if (s.replay) {
            byRandomStream(s, first, end, [&](int j) { return s.activeLanes[order[j]]; },
                           [&](int j) { execute(order[j]); });
        } else {
            s.pool.parallel_for(end - first, [&](int j) { execute(order[first + j]); }, 2);
        }
    };
    int first = 0;
    for (int i = 0; i < count; ++i) {
        if (!barrier[i]) continue;
        run(first, i);
        serial(order[i]);
        first = i + 1;
    }
    run(first, count);
}

void Sim::executeMovements() {
    snapshotBrutto(activeLanes);
    const int n = (int)activeLanes.size();
    laneDet.resize(n);
    laneStop.resize(n);
    laneEd.resize(n);
    if (sensors.active()) sensors.moves.resize(n);
    laneAlight.resize(n);
    if (railActive) {
        dwEvents.resize(n);
        railResolvedDeadlocks.resize(n);
    }
    pool.setTag(ThreadPool::T_EXEC);
    // Reference draws on a parking search share the vehicle's current
    // lane stream. These scenes run serially in executeOrdered, so keep
    // their original position relative to the same vehicle's speed draw.
    deferReroutes = !(replay && (hasParkingAreas() || hasRerouters()));
    if (hasParkingAreas()) {
        if (laneExecOrder.size() != net.lanes.size()) {
            laneExecOrder.assign(net.lanes.size(), -1);
            laneExecStep.assign(net.lanes.size(), -1);
        }
        // SUMO's lane order of executeMovements (MSEdgeControl::myActiveLanes) with --sumo-order
        const std::vector<int>& order = trackActiveList ? activeList : activeLanes;
        for (int i = 0; i < (int)order.size(); ++i) {
            laneExecOrder[order[i]] = i;
            laneExecStep[order[i]] = (int)step;
        }
    }
    auto execLane = [&](int i) {
        const int lane = activeLanes[i];
        LaneRT& L = lanes[lane];
        execTaskLane = lane;
        execTaskOrder = hasParkingAreas() && laneExecStep[lane] == (int)step ? laneExecOrder[lane] : i;
        execTaskSeq = 0;
        std::vector<DetEvent>& det = laneDet[i];
        std::vector<StopEvent>& stopEv = laneStop[i];
        det.clear();
        stopEv.clear();
        laneEd[i].clear();
        auto* samples = sensors.active() ? &sensors.moves[i] : nullptr;
        if (samples) samples->clear();
        L.outbox.clear();
        L.arrived.clear();
        L.arrivedLaneVehicles.clear();
        L.parked.clear();
        L.stay.clear();
        L.teleportVeh = -1;
        int firstNotStopped = -1;
        for (int j = (int)L.vehs.size() - 1; j >= 0; --j) {
            const int v = L.vehs[j];
            veh[v].emergencyStop = false;
            executeMove(v, det, stopEv, edFile != nullptr ? &laneEd[i] : nullptr, samples, railActive ? &dwEvents[i] : nullptr);
            if (veh[v].extra.p != nullptr && (!veh[v].extra.p->riders.empty() || veh[v].extra.p->ridersStopped
                                              || !veh[v].extra.p->cargo.empty() || veh[v].extra.p->cargoStopped)) {
                // MSDevice_Transportable::notifyMove (a move reminder); the lane holds the vehicles that did not leave yet
                const int laneVehicles = (int)(L.vehs.size() + L.partials.size() - L.outbox.size() - L.arrived.size() - L.parked.size());
                ridersNotifyMove(v, laneVehicles, laneAlight[i]);
            }
            // MSBaseVehicle::isJumping: a stop with jump ended in this step and the vehicle is still on its edge
            const bool jumps = veh[v].jumpPending && curEdge(v) == veh[v].exr().jumpEdge;
            veh[v].jumpPending = false;
            if (hasArrivedInternal(v)) {
                L.arrivedLaneVehicles.push_back((int)(L.vehs.size() + L.partials.size() - L.outbox.size() - L.arrived.size()
                                                      - L.parked.size()));
                L.arrived.push_back(v);
            } else if (kin[v].lane != lane) {
                L.outbox.push_back(v);
            } else if (isParking(v)) {
                L.parked.push_back(v);
            } else if (jumps) {
                veh[v].jumping = true;  // MSLane::executeMovements: to the vehicle transfer
                L.parked.push_back(v);
            } else {
                // MSLane::executeMovements releases collision stops after
                // processing this step. Transfers are reduced in lane order.
                if (opt.collisionStopTime && isStopped(v) && hasCollisionStop(v) && veh[v].stops.front().duration <= 0) {
                    if (opt.collisionAction == "teleport") {
                        L.parked.push_back(v);
                        continue;
                    }
                    resumeFromStopping(v, stopEv);
                }
                if (firstNotStopped < 0 && !isStopped(v)) {
                    firstNotStopped = v;
                }
                L.stay.push_back(v);
            }
        }
        std::reverse(L.stay.begin(), L.stay.end());
        // teleport check (MSLane::executeMovements)
        // (a type may have its own limits: SUMOVTypeParameter::getTimeToTeleport)
        const double typeLimitBidi = firstNotStopped >= 0 ? vt(firstNotStopped).timeToTeleportBidi : -DMAX;
        const Time ttt = teleportLimit(*this, firstNotStopped);
        const Time tttb = TIME2STEPS(typeLimitBidi != -DMAX ? typeLimitBidi : opt.timeToTeleportBidi);
        // MSLane::executeMovements checks all lanes on the route edge.
        // A disconnected successor replaces the normal timeout, even when
        // the disconnected limit is longer, or explicitly zero.
        const int next = opt.disconnectedTimeout >= 0 && firstNotStopped >= 0 ? routeEdge(firstNotStopped, 1) : -1;
        const bool disconnected = next >= 0 && !net.allowedLanes(curEdge(firstNotStopped), next, veh[firstNotStopped].vclass);
        const Time limit = disconnected ? opt.disconnectedTimeout : ttt;
        const bool overdue = firstNotStopped >= 0 && (disconnected || limit > 0) &&
            veh[firstNotStopped].waitingTime > limit &&
            (!netUpdates || updates::jamWaiting(*this, firstNotStopped, true) > limit);
        const bool r1 = !disconnected && overdue;
        const bool r3 = disconnected && overdue;
        const bool r4 = !r1 && !disconnected && firstNotStopped >= 0 && tttb > 0 && net.lanes[lane].bidi >= 0
                        && veh[firstNotStopped].waitingTime > tttb;
        // trains in a rail signal deadlock
        bool r5 = false;
        if (!r1 && !r3 && !r4 && firstNotStopped >= 0 && opt.timeToTeleportRSDeadlock > 0 && !railSignals.empty()
                && veh[firstNotStopped].waitingTime > TIME2STEPS(opt.timeToTeleportRSDeadlock)) {
            int constraint;
            std::set<int> seen;
            std::vector<std::pair<int, RailWaitRelation>> circle;
            if (railHaveDeadlock(firstNotStopped, constraint, seen, &circle)) {
                // MSRailSignalControl::haveDeadlock: a constraint of the circle is deactivated instead (after the phase)
                railResolvedDeadlocks[i].push_back({constraint >= 0 && opt.removeConstraint ? constraint : -1, seen, circle});
                r5 = constraint < 0 || !opt.removeConstraint;
            }
        }
        if ((r1 || r3 || r4 || r5) && !(netUpdates && updateHolds(firstNotStopped))) {
            const int v = firstNotStopped;
            const bool wrongLane = !appropriate(lane, v);
            const int link = succLinkSec(v, 1, lane, bestContinuation(v));
            const bool minorLink = !wrongLane && link >= 0 && !net.links[link].havePriority();
            L.teleportVeh = v;
            L.teleportBlocked = L.stay.back() != v;
            L.teleportLimit = r3 ? 'd' : r4 ? 'b' : r5 ? 'r' : 0;
            L.teleportReason = wrongLane ? 'w' : (minorLink ? 'y' : 'j');
        }
    };
    if (haveJoinSplit || (opt.sumoOrder && trackActiveList)) {
        // SUMO's active-lane order is required for shared movement
        // decisions, including zipper merges and train joins or splits.
        auto& order = executionOrder;
        order.clear();
        order.reserve(n);
        if (trackActiveList) {
            auto& slot = executionSlot;
            if (slot.size() != net.lanes.size()) slot.assign(net.lanes.size(), -1);
            for (int i = 0; i < n; ++i) slot[activeLanes[i]] = i;
            for (int lane : activeList) {
                int& i = slot.at(lane);
                if (i < 0) continue;
                order.push_back(i);
                i = -1;
            }
            for (int i = 0; i < n; ++i) {
                int& remaining = slot[activeLanes[i]];
                if (remaining < 0) continue;
                order.push_back(i);
                remaining = -1;
            }
        } else {
            for (int i = 0; i < n; ++i) {
                order.push_back(i);
            }
        }
        executeOrdered(*this, order, execLane);
    } else {
        pool.parallel_for(n, execLane, 2);
    }
    // Vehicle type is read by other movement tasks. Apply all the
    // recorded normal-lane entries only after those tasks have joined.
    if (!typeCalibration.empty()) {
        for (int v : running) {
            for (int lane : veh[v].enteredNormal) applyTypeInterval(v, lane);
            if (!edFile) veh[v].enteredNormal.clear();
        }
    }
    // Collect rare TraCI warnings on workers, but emit in stable order after the join.
    if (!brakeWarnings.empty()) {
        std::sort(brakeWarnings.begin(), brakeWarnings.end(), [](const BrakeWarning& a, const BrakeWarning& b) {
            return a.vehicle < b.vehicle;
        });
        const auto time = formatSumoTime(STEPS2TIME(now));
        for (const auto& w : brakeWarnings) {
            std::fprintf(stderr, "Warning: Vehicle '%s' performs emergency braking on lane '%s' with "
                         "decel=%.2f, wished=%.2f, severity=%.2f, time=%s.\n", veh[w.vehicle].id.c_str(),
                         net.lanes[w.lane].id.c_str(), w.decel, w.wished, w.severity, time.c_str());
        }
        brakeWarnings.clear();
    }
    deferReroutes = false;
    execTaskOrder = -1;  // (the main thread also runs tasks)
    execTaskLane = -1;
}

// Gather tails in private buffers. A failed allocation cannot strand a
// lane lock. Visiting the chunks in order also makes the first occurrence
// of each lane independent of worker timing in saved states.
void Sim::rebuildPartials() {
    for (int l : partialLanes) {
        lanes[l].partials.clear();
    }
    partialLanes.clear();
    if (laneTouched.size() != lanes.size()) laneTouched.assign(lanes.size(), 0);
    partialsOfChunk.resize(pool.size() * 8 + 1);
    const int nChunks = (int)partialsOfChunk.size();
    pool.setTag(ThreadPool::T_PARTIALS);
    pool.parallel_for(nChunks, [&](int c) {
        auto& mine = partialsOfChunk[c];
        mine.clear();
        const size_t from = running.size() * c / nChunks;
        const size_t to = running.size() * (c + 1) / nChunks;
        for (size_t i = from; i < to; ++i) {
            const int v = running[i];
            const Kin& k = kin[v];
            auto add = [&](int l) { mine.push_back({l, v}); };
            for (int j = 0; j < k.nFurther(); ++j) {
                add(k.further[j]);
            }
            if (k.shadowLane >= 0) {
                // MSAbstractLaneChangeModel::updateShadowLane: the shadow and its further lanes are partially occupied
                add(k.shadowLane);
                for (int j = 0; j < k.nShadowFurther(); ++j) {
                    add(k.shadowFurther[j]);
                }
            }
        }
    }, 1);
    for (const auto& mine : partialsOfChunk) {
        for (const auto& [lane, vehicle] : mine) {
            if (!laneTouched[lane]) {
                partialLanes.push_back(lane);
                laneTouched[lane] = 1;
            }
            lanes[lane].partials.push_back(vehicle);
        }
    }
    pool.parallel_for((int)partialLanes.size(), [&](int i) {
        const int l = partialLanes[i];
        laneTouched[l] = 0;
        std::vector<int>& p = lanes[l].partials;
        if (p.size() > 1) {
            // MSLane::vehicle_natural_position_sorter
            std::sort(p.begin(), p.end(), [&](int a, int b) {
                const double pa = backPositionOnLane(a, l);
                const double pb = backPositionOnLane(b, l);
                return pa != pb ? pa < pb : kin[a].posLat != kin[b].posLat ? kin[a].posLat < kin[b].posLat : a < b;
            });
        }
    }, 64);
}

// SUMO places newly active lane changers before the current list, and
// appends all other lanes. Mark each lane once and defer just the former.
static bool activateOrDefer(Sim& s, int l) {
    if (s.amActive[l]) return false;
    s.amActive[l] = 1;
    if (s.net.edges[s.net.lanes[l].edge].hasLaneChanger) return true;
    s.activeList.push_back(l);
    return false;
}

void Sim::activeAdd(int l) {
    if (activateOrDefer(*this, l)) activeList.insert(activeList.begin(), l);
}

static void activateLanes(Sim& s, std::vector<int>& ordered) {
    if (ordered.size() == 1) {
        s.activeAdd(ordered.front());
        ordered.clear();
        return;
    }
    // Compact the front insertions into the already consumed prefix.
    // Prepending in reverse once preserves repeated push-front order.
    size_t prepend = 0;
    for (int lane : ordered) {
        if (activateOrDefer(s, lane)) ordered[prepend++] = lane;
    }
    ordered.resize(prepend);
    if (prepend) s.activeList.insert(s.activeList.begin(), ordered.rbegin(), ordered.rend());
    ordered.clear();
}

void Sim::integrate() {
    // Movement workers have joined. Consume each detector buffer in
    // lane order without concatenating the buffers on the owner thread.
    if (!loops.empty()) {
        for (auto& events : laneDet) {
            if (!events.empty()) applyDetEvents(events);
        }
    }
    if (sensors.active()) sensors.collect(*this);
    if (edFile != nullptr) {
        for (size_t i = 0; i < activeLanes.size(); ++i) {
            for (const EdSample& e : laneEd[i]) {
                edSampled[e.lane] += e.sampled;
                edDist[e.lane] += e.dist;
                edWait[e.lane] += e.wait;
            }
        }
    }
    std::vector<StopEvent> stopEv;
    if (!busStops.empty()) {
        for (const auto& events : laneStop) {
            if (!events.empty()) stopEv.insert(stopEv.end(), events.begin(), events.end());
        }
    }
    std::stable_sort(stopEv.begin(), stopEv.end(), [](const StopEvent& a, const StopEvent& b) { return a.veh < b.veh; });
    for (const StopEvent& ev : stopEv) {
        if (ev.enter) {
            busStopEnter(ev.busStop, ev.veh, ev.pos, veh[ev.veh].stops.empty() ? false : veh[ev.veh].stops.front().parking, ev.length);
        } else {
            busStopLeave(ev.busStop, ev.veh);
        }
    }
    // removals (MSLane::updateLengthSum): lane-local sums and lists in parallel, the vehicles leaving
    // the network (arrivals, parking, teleports) and the moves to other lanes in lane order
    pool.setTag(ThreadPool::T_INTEGRATE);
    pool.parallel_for((int)activeLanes.size(), [&](int i) {
        LaneRT& L = lanes[activeLanes[i]];
        double removed = 0, removedNetto = 0;
        auto remove = [&](int v) {
            removed += vt(v).lengthWithGap();
            removedNetto += vt(v).length;
        };
        for (int v : L.outbox) {
            remove(v);
        }
        for (int v : L.arrived) {
            remove(v);
        }
        for (int v : L.parked) {
            remove(v);
        }
        if (L.teleportVeh >= 0) {
            remove(L.teleportVeh);
            L.stay.erase(std::find(L.stay.begin(), L.stay.end(), L.teleportVeh));
        }
        L.vehs.swap(L.stay);
        L.brutto -= removed;
        L.netto -= removedNetto;
        if (L.vehs.empty()) {
            L.brutto = 0;
            L.netto = 0;
        }
        int emergency = 0;
        for (int v : L.vehs) {
            emergency += veh[v].emergencyStop ? 1 : 0;
        }
        L.nEmergency = emergency;
    }, 16);
    std::vector<int> incomingLanes;
    std::vector<int> arrivedForOutput;
    for (int li = 0; li < (int)activeLanes.size(); ++li) {
        const int lane = activeLanes[li];
        LaneRT& L = lanes[lane];
        if (li < (int)laneAlight.size() && !laneAlight[li].empty()) {
            applyAlightings(laneAlight[li]);  // the persons that left a vehicle of this lane continue
            laneAlight[li].clear();
        }
        nEmergencyStops += L.nEmergency;
        for (int v : L.outbox) {
            // An occupied, newly restricted lane may drain normally.
            // Recheck the suffix once the car leaves it, even if the
            // editor issues no further commands. All workers have joined.
            if (netUpdates && netUpdates->live.enabled && !net.lanes[lane].allows(veh[v].vclass)) {
                updates::noteRoute(*this, v);
                netUpdates->live.accessChanged = true;
            }
            if (edFile != nullptr) {
                // every normal edge entered in this move, also those crossed within the step
                for (int lane : veh[v].enteredNormal) ++edEntered[lane];
            }
            std::vector<int>& in = lanes[kin[v].lane].incoming;
            if (in.empty()) {
                incomingLanes.push_back(kin[v].lane);
            }
            in.push_back(v);
            markEdgeDelayed(kin[v].lane);
        }
        for (size_t arrivalIndex = 0; arrivalIndex < L.arrived.size(); ++arrivalIndex) {
            const int v = L.arrived[arrivalIndex];
            if (edFile != nullptr) {
                // lanes entered in the arrival step count as entered as well
                for (int lane : veh[v].enteredNormal) ++edEntered[lane];
            }
            Veh& x = veh[v];
            x.status = VehStatus::ARRIVED;
            x.arrivalTime = STEPS2TIME(now);
            const int arrivalLane = kin[v].lane;
            if (sensors.active()) sensors.crossing(*this, v, arrivalLane, Crossing::Arrive);
            removeFromNet(v);
            // (the riders leave while the lane still holds the vehicle: MSVehicle::onRemovalFromNet)
            alightLane = arrivalLane;
            alightLaneVehicles = arrivalIndex < L.arrivedLaneVehicles.size() ? L.arrivedLaneVehicles[arrivalIndex] : 0;
            ridersVehicleArrived(v);
            alightLane = -1;
            if (opt.sumoMode) {
                arrivedForOutput.push_back(v);
            } else {
                writeTripinfo(v);
                releaseVehicle(v);
            }
            nArrived++;
        }
        for (int v : L.parked) {
            const bool collision = hasCollisionStop(v) && isStopped(v);
            if (collision) {
                // The generated stop has no bus stop or parking facility.
                std::vector<StopEvent> none;
                resumeFromStopping(v, none);
            }
            if (sensors.active()) sensors.crossing(*this, v, kin[v].lane, collision ? Crossing::Teleport : Crossing::Leave);
            transferAdd(v, !collision && !veh[v].jumping, collision ? "collision" : "jump");
        }
        if (L.teleportVeh >= 0) {
            const int v = L.teleportVeh;
            if (sensors.active()) sensors.crossing(*this, v, kin[v].lane, Crossing::Teleport);
            const char* cause = L.teleportBlocked ? "blocked" : L.teleportReason == 'w' ? "wrong lane"
                                : L.teleportReason == 'y' ? "yield" : "jam";
            if (opt.sumoMode && !opt.noWarnings) {
                const char* limit = L.teleportLimit == 'd' ? ", disconnected" : L.teleportLimit == 'b' ? ", bidi"
                                    : L.teleportLimit == 'r' ? ", railSignal" : "";
                std::fprintf(stderr, "Warning: Teleporting vehicle '%s'; waited too long (%s%s), lane='%s', time=%s.\n",
                             veh[v].id.c_str(), cause, limit, net.lanes[lane].id.c_str(), formatSumoTime(STEPS2TIME(now)).c_str());
            }
            if (L.teleportReason == 'w') {
                nTeleWrongLane++;
            } else if (L.teleportReason == 'y') {
                nTeleYield++;
            } else {
                nTeleJam++;
            }
            if (opt.removeGridlocked) {
                // --time-to-teleport.remove: onRemovalFromNet(NOTIFICATION_TELEPORT_ARRIVED)
                // MSDevice_Tripinfo::notifyLeave includes the arrival position
                // even when the vehicle is removed before the last edge.
                ++nTeleported;
                ++veh[v].nTeleports;
                writeTransferEvent(v, "removed", cause);
                veh[v].routeLength += veh[v].arrivalPos;
                removeFromNet(v, DWR_TELEPORT_ARRIVED);
                veh[v].lf.clear();
                veh[v].status = VehStatus::ARRIVED;
                veh[v].arrivalTime = STEPS2TIME(now);
                writeTripinfo(v, false, true);
                ridersVehicleArrived(v);
                releaseVehicle(v);
                nArrived++;
            } else {
                transferAdd(v, false, cause);
            }
        }
    }
    // MSVehicleControl::removePending reports ordinary arrivals by numerical
    // vehicle ID, after alighting. Keep the native CSV traversal unchanged.
    std::sort(arrivedForOutput.begin(), arrivedForOutput.end());
    for (int v : arrivedForOutput) {
        writeTripinfo(v);
        releaseVehicle(v);
    }
    // Only newly occupied lanes need the lexical ID order of
    // MSLane::integrateNewVehicles. Merge buffers remain lane-local.
    if (trackActiveList) {
        activeRemoveEmpty();
        std::vector<int> activating;
        activating.reserve(incomingLanes.size());
        for (int lane : incomingLanes) {
            if (lanes[lane].vehs.empty()) activating.push_back(lane);
        }
        std::sort(activating.begin(), activating.end(), [&](int a, int b) { return net.lanes[a].id < net.lanes[b].id; });
        activateLanes(*this, activating);
    }
    // each lane takes its new vehicles behind its own, sorted by the position of their backs, then by vehicle
    // index (MSLane::vehicle_position_sorter): the order decides which of two overlapping vehicles follows
    pool.parallel_for((int)incomingLanes.size(), [&](int i) {
        LaneRT& L = lanes[incomingLanes[i]];
        std::vector<int>& in = L.incoming;
        std::sort(in.begin(), in.end(), [&](int a, int b) {
            const double pa = backPositionOnLane(a, incomingLanes[i]);
            const double pb = backPositionOnLane(b, incomingLanes[i]);
            return pa != pb ? pa < pb : a < b;
        });
        int emergency = 0;
        for (auto it = in.rbegin(); it != in.rend(); ++it) {  // the summation order of SUMO's buffer
            L.brutto += vt(*it).lengthWithGap();
            L.netto += vt(*it).length;
            emergency += veh[*it].emergencyStop ? 1 : 0;
        }
        in.insert(in.end(), L.vehs.begin(), L.vehs.end());
        L.vehs.swap(in);
        in.clear();
        L.nEmergency = emergency;
    }, 16);
    if (latRes > 0) {
        // MSLane::integrateNewVehicles of all lanes that moved (MSLane::executeMovements in sublane mode):
        // vehicle_natural_position_sorter (vehicles may pass each other within a lane)
        std::vector<int> toSort(activeLanes.begin(), activeLanes.end());
        toSort.insert(toSort.end(), incomingLanes.begin(), incomingLanes.end());
        std::sort(toSort.begin(), toSort.end());
        toSort.erase(std::unique(toSort.begin(), toSort.end()), toSort.end());
        pool.parallel_for((int)toSort.size(), [&](int i) {
            const int lane = toSort[i];
            std::vector<int>& vs = lanes[lane].vehs;
            std::stable_sort(vs.begin(), vs.end(), [&](int a, int b) {
                const double pa = backPositionOnLane(a, lane);
                const double pb = backPositionOnLane(b, lane);
                return pa != pb ? pa < pb : kin[a].posLat < kin[b].posLat;
            });
        }, 16);
    }
    for (int lane : incomingLanes) {
        nEmergencyStops += lanes[lane].nEmergency;
    }
    compactRunning();
    rebuildPartials();
}

void Sim::activePatch() {
    changedState.erase(std::remove_if(changedState.begin(), changedState.end(),
        [&](int l) { return amActive[l] || lanes[l].vehs.empty(); }), changedState.end());
    // Repeated notifications become no-ops when the first one sets amActive.
    std::sort(changedState.begin(), changedState.end());
    activateLanes(*this, changedState);
}

void Sim::activeRemoveEmpty() {
    size_t keep = 0;
    for (int l : activeList) {
        if (lanes[l].vehs.empty()) {
            amActive[l] = 0;
        } else {
            activeList[keep++] = l;
        }
    }
    activeList.resize(keep);
}

void Sim::updateActiveLanes() {
    collectOccupiedLanes(activeLanes);
}

// the lanes with vehicles (the lanes of the running vehicles) in id order. Many vehicles per lane: a
// parallel scan of the lane lists; few: the lanes of the running vehicles, sorted (same result)
void Sim::collectOccupiedLanes(std::vector<int>& out) {
    const int nLanes = (int)lanes.size();
    if ((long long)nLanes > 4LL * pool.size() * (long long)running.size()) {
        out.clear();
        for (int v : running) {
            const int l = kin[v].lane;
            if (l >= 0 && !laneActive[l] && !lanes[l].vehs.empty()) {
                laneActive[l] = 1;
                out.push_back(l);
            }
        }
        for (int l : out) {
            laneActive[l] = 0;
        }
        std::sort(out.begin(), out.end());
        return;
    }
    const int nChunks = std::max(1, std::min(nLanes / 512, pool.size() * 8));
    // The lane and vehicle scans alternate with different block counts.
    // Shrinking here would free buffers needed by the next scan.
    if (int(scanChunks.size()) < nChunks) scanChunks.resize(nChunks);
    pool.setTag(ThreadPool::T_OTHER);
    pool.parallel_for(nChunks, [&](int c) {
        std::vector<int>& mine = scanChunks[c];
        mine.clear();
        const int to = (int)((long long)nLanes * (c + 1) / nChunks);
        for (int l = (int)((long long)nLanes * c / nChunks); l < to; ++l) {
            if (!lanes[l].vehs.empty()) {
                mine.push_back(l);
            }
        }
    }, 1);
    out.clear();
    for (int c = 0; c < nChunks; ++c) {
        const auto& mine = scanChunks[c];
        out.insert(out.end(), mine.begin(), mine.end());
    }
}

// drops the vehicles that left the network from the running list (order kept)
void Sim::compactRunning() {
    const int n = (int)running.size();
    const int nChunks = std::max(1, std::min(n / 1024, pool.size() * 8));
    if (int(scanChunks.size()) < nChunks) scanChunks.resize(nChunks);
    pool.setTag(ThreadPool::T_OTHER);
    pool.parallel_for(nChunks, [&](int c) {
        std::vector<int>& mine = scanChunks[c];
        mine.clear();
        const int to = (int)((long long)n * (c + 1) / nChunks);
        for (int i = (int)((long long)n * c / nChunks); i < to; ++i) {
            if (veh[running[i]].status == VehStatus::RUNNING) {
                mine.push_back(running[i]);
            }
        }
    }, 1);
    running.clear();
    for (int c = 0; c < nChunks; ++c) {
        const auto& mine = scanChunks[c];
        running.insert(running.end(), mine.begin(), mine.end());
    }
}

void Sim::stepOnce() {
    // Preserve chunk definitions, ordering and reduction paths. Only the executor changes.
    pool.setSerial(running.size() < static_cast<size_t>(opt.parallelMinVehicles)
                   && nPersonsRunning < opt.parallelMinVehicles);
    double t0 = nowSec();
    while (nextScheduledEdit < scheduledEdits.size() && scheduledEdits[nextScheduledEdit].first <= now) {
        pendingEdits.push_back(scheduledEdits[nextScheduledEdit++].second);
    }
    applyEdits(true);
    if (netUpdates) processNetworkUpdates();
    tlsStep();
    if (nextProgramEvent < now + DELTA_T) stepProgramSchedules();
    for (auto& item : arrivalLoops) item.second.clear();
    if (!accessEvents.empty()) {
        processAccessEnds(now);  // MSPersonStage_Access::ProceedCmd: overdue begin-of-step events come first
    }
    if (pedNonInteracting) {
        niStep();  // MSPModel_NonInteracting::MoveToNextEdge, begin-of-step events
    } else {
        movePedestrians();  // MSPModel_Striping::MovePedestrians, a begin-of-step event after the traffic lights
    }
    if (!accessEvents.empty()) {
        processAccessEnds(now + DELTA_T);  // (events within the step: after the pedestrians' move at the step time)
    }
    periodicReroutes();  // MSDevice_Routing, begin-of-step events
    if (railActive) {
        railBeginStep();  // MSRailSignalControl::updateSignals
    }
    if (trackActiveList) {
        activePatch();
        activeRemoveEmpty();
    }
    double t1 = nowSec();
    updateActiveLanes();
    if (hasParkingAreas()) {
        paSnapshot();
    }
    planMovements();
    double t2 = nowSec();
    setJunctionApproaches();
    if (railActive) {
        railApproaches();
    }
    double t3 = nowSec();
    executeMovements();
    applyDeferredReroutes();
    if (railActive) {
        applyDriveWayEvents(dwEvents);
        processRailNewRoutes();  // rerouters
        // (in SUMO's lane order of executeMovements: the first lane's train starts the reported circle)
        std::vector<int> dlOrder;
        bool anyDeadlock = false;
        for (const std::vector<RailDeadlockFound>& r : railResolvedDeadlocks) {
            anyDeadlock |= !r.empty();
        }
        if (anyDeadlock && trackActiveList) {
            std::unordered_map<int, int> idx;
            for (int i = 0; i < (int)activeLanes.size() && i < (int)railResolvedDeadlocks.size(); ++i) {
                idx[activeLanes[i]] = i;
            }
            for (int lane : activeList) {
                auto it = idx.find(lane);
                if (it != idx.end()) {
                    dlOrder.push_back(it->second);
                    idx.erase(it);
                }
            }
            for (int i = 0; i < (int)railResolvedDeadlocks.size(); ++i) {
                if (std::find(dlOrder.begin(), dlOrder.end(), i) == dlOrder.end()) {
                    dlOrder.push_back(i);
                }
            }
        } else {
            for (int i = 0; i < (int)railResolvedDeadlocks.size(); ++i) {
                dlOrder.push_back(i);
            }
        }
        for (int task : dlOrder) {
            std::vector<RailDeadlockFound>& r = railResolvedDeadlocks[task];
            for (const RailDeadlockFound& d : r) {
                if (railWrittenDeadlocks.insert(d.seen).second) {
                    if (d.resolved >= 0) {
                        railConstraints[d.resolved].active = false;
                    }
                    if (opt.deadlockOutput) {
                        writeDeadlock(d);
                    }
                }
            }
            r.clear();
        }
    }
    double t4 = nowSec();
    integrate();
    noticeClosings();
    // A clean scan stays valid on lanes whose occupants did not change.
    // Allow a sparse follow-up only for discrete, lane-local road checks.
    const bool localChecks = !sublane && !railActive && !haveJoinSplit && !opt.checkJunctions &&
                             !opt.collisionStopTime && opt.collisionAction != "none";
    const int beforeMoveCheck = nCollisions;
    const auto* occupied = detectCollisions("move");  // MSNet::STAGE_MOVEMENTS
    double t5 = nowSec();
    changedForCollision.clear();
    auto* changed = localChecks && nCollisions == beforeMoveCheck ? &changedForCollision : nullptr;
    changeLanes(occupied, changed);
    const int beforeCheck = nCollisions;
    detectCollisions("laneChange", changed);  // MSNet::STAGE_LANECHANGE
    personCheckWaiting();
    double t6 = nowSec();
    railWaitRelations.clear();  // (those of the insertion are kept for the next step)
    const int beforeInsert = nInserted;
    const int firstDeparture = int(running.size());
    insertVehicles();
    const double placed = nowSec();
    // Failed departures leave road occupancy intact. A previous collision
    // can expose a new pair or require a repeated warning. In that case,
    // and for non-local detectors, retain the full scan.
    const bool local = localChecks && nCollisions == beforeCheck &&
                       int(running.size()) - firstDeparture == nInserted - beforeInsert;
    if (local) {
        changedForCollision.clear();
        for (int i = firstDeparture; i < int(running.size()); ++i) {
            const auto& k = kin[running[i]];
            changedForCollision.push_back(k.lane);
            changedForCollision.insert(changedForCollision.end(), k.further.begin(), k.further.end());
        }
    }
    detectCollisions("insertion", local ? &changedForCollision : nullptr);
    const double checked = nowSec();
    checkTransfers();
    if (hasParkingAreas()) {
        paEndStep();  // MSParkingArea::updateOccupancy (end-of-step events)
    }
    rebuildPartials();
    if (!delaySignals.empty() || !signalAreas.empty()) sampleDelays();
    adaptEdgeWeights();  // MSRoutingEngine::adaptEdgeEfforts, an end-of-step event
    double t7 = nowSec();
    // MSFCDExport samples on the absolute device clock, including empty frames.
    const bool sampleFcd = (fcdFile || xmlFcd.file || pfcdFile) && opt.fcdDue(now);
    if (sampleFcd && fcdEvents.is_open()) {
        // A FIFO reader that sees this frame can read all of its transfer
        // events from the companion file, including same-step reinsertion.
        fcdEvents.flush();
        if (!fcdEvents) throw std::runtime_error("cannot flush FCD events");
    }
    if (sampleFcd && fcdFile) writeFcd();
    if (sampleFcd && xmlFcd.file) writeXmlFcd();
    // Project the actual file order on the reporting clock only. The simulation
    // preloads the demand and need not change its routing or insertion order.
    if (!xmlLoads.empty()) {
        while (xmlLoadCursor + 1 < xmlLoads.size() && xmlLoads[xmlLoadCursor + 1].at <= now) ++xmlLoadCursor;
        xmlLoaded = xmlLoads[xmlLoadCursor].vehicles + xmlFlowLoaded;
        // Random person counts are only known after the engine samples PFLOW.
        if (!randomPersonFlows) personsLoaded = xmlLoads[xmlLoadCursor].people;
    }
    if (xmlPersonSummary.file && (opt.xmlSummaryPeriod <= 0 || (now - TIME2STEPS(opt.begin)) % opt.xmlSummaryPeriod == 0))
        writeXmlPersonSummary();
    if (xmlSummary.file && (opt.xmlSummaryPeriod <= 0 || (now - TIME2STEPS(opt.begin)) % opt.xmlSummaryPeriod == 0)) writeXmlSummary();
    if (sampleFcd && pfcdFile) writePersonFcd();
    if (lcFile != nullptr || xmlChanges.file) {
        flushLaneChanges();
    }
    const Time next = now + DELTA_T;
    if (sensors.hasOutputs()) sensors.flush(*this, next);
    if (edFile && opt.edgedataPeriod > 0 && next % TIME2STEPS(opt.edgedataPeriod) == 0) {
        writeEdgeData(STEPS2TIME(next - TIME2STEPS(opt.edgedataPeriod)), STEPS2TIME(next));
        edLastEnd = next;
    }
    if (sumFile && opt.summaryPeriod > 0 && now % TIME2STEPS(opt.summaryPeriod) == 0) {
        writeSummaryRow();
    }
    tTLS += t1 - t0;
    tPlan += t2 - t1;
    tApproach += t3 - t2;
    tExec += t4 - t3;
    tIntegrate += t5 - t4;
    tLC += t6 - t5;
    tInsert += t7 - t6;
    tAdmission += placed - t6;
    tInsertionCheck += checked - placed;
    tAfterInsertion += t7 - checked;
    tOther += nowSec() - t7;
}

// output files: a missing output directory is an error, not a crash
static FILE* openOutputFile(const std::string& path) {
    FILE* f = std::fopen(path.c_str(), "w");
    if (f == nullptr) {
        throw std::runtime_error("cannot write " + path);
    }
    return f;
}

// a stdio stream writing through zlib (fast compression: the outputs are written by the main thread)
#ifdef __APPLE__
static int gzStreamWrite(void* cookie, const char* data, int n) {
    if (n <= 0) {
        return 0;
    }
    const int w = gzwrite(static_cast<gzFile>(cookie), data, (unsigned)n);
    return w > 0 ? w : -1;
}
static int gzStreamClose(void* cookie) {
    return gzclose(static_cast<gzFile>(cookie)) == Z_OK ? 0 : -1;
}
#else
static ssize_t gzStreamWrite(void* cookie, const char* data, size_t n) {
    if (n == 0) {
        return 0;
    }
    const int w = gzwrite(static_cast<gzFile>(cookie), data, (unsigned)n);
    return w > 0 ? w : -1;
}
static int gzStreamClose(void* cookie) {
    return gzclose(static_cast<gzFile>(cookie)) == Z_OK ? 0 : -1;
}
#endif

static FILE* openGzipOutputFile(const std::string& path) {
    gzFile gz = gzopen(path.c_str(), "wb2");
    if (gz == nullptr) {
        throw std::runtime_error("cannot write " + path);
    }
    gzbuffer(gz, 1 << 18);
#ifdef __APPLE__
    FILE* f = funopen(gz, nullptr, gzStreamWrite, nullptr, gzStreamClose);
#else
    cookie_io_functions_t io = {nullptr, gzStreamWrite, nullptr, gzStreamClose};
    FILE* f = fopencookie(gz, "w", io);
#endif
    if (f == nullptr) {
        gzclose(gz);
        throw std::runtime_error("cannot write " + path);
    }
    std::setvbuf(f, nullptr, _IOFBF, 1 << 16);
    return f;
}

FILE* openNamedOutput(const std::string& path) {
    if (path.size() >= 3 && path.compare(path.size() - 3, 3, ".gz") == 0) return openGzipOutputFile(path);
    return openOutputFile(path);
}

FILE* Sim::openOutput(const std::string& name, bool compressible) const {
    if (compressible && opt.gzip) {
        return openGzipOutputFile(opt.outPrefix + name + ".gz");
    }
    return openOutputFile(opt.outPrefix + name);
}

// the lane changes of the step (they are not collected until the end: memory)
void Sim::flushLaneChanges() {
    for (const LaneChangeEvent& e : lcEvents) {
        if (xmlChanges.file) writeXmlChange(e);
        if (lcFile) std::fprintf(lcFile, "%.*f,%s,%s,%s,%.2f,%.2f,%d\n", sumoPrecision(), e.time, veh[e.veh].id.c_str(), net.lanes[e.from].id.c_str(),
                     net.lanes[e.to].id.c_str(), e.pos, e.speed, e.reason);
    }
    nLaneChangesTotal += lcEvents.size();
    lcEvents.clear();
}

// MSMeanData_Net, simplified: a vehicle counts for the lane its front is on
// after the move (whole steps), entering counts every normal lane entered
void Sim::writeEdgeData(double begin, double end) {
    for (int e = 0; e < (int)net.edges.size(); ++e) {
        const Edge& edge = net.edges[e];
        if (edge.internal) {
            continue;
        }
        double sampled = 0, dist = 0, wait = 0;
        int entered = 0;
        for (int l : edge.lanes) {
            sampled += edSampled[l];
            dist += edDist[l];
            wait += edWait[l];
            entered += edEntered[l];
            edSampled[l] = edDist[l] = edWait[l] = 0;
            edEntered[l] = 0;
        }
        if (sampled > 0 || entered > 0) {
            std::fprintf(edFile, "%.*f,%.*f,%s,%d,%.4f,%.4f,%.4f\n",
                         reportTimePrecision(TIME2STEPS(begin)), begin, reportTimePrecision(TIME2STEPS(end)), end,
                         edge.id.c_str(), entered, sampled, dist, wait);
        }
    }
}

// MSNet::writeSummaryOutput
void Sim::writeSummaryRow() {
    int halting = 0, moving = 0;
    double speedSum = 0;
    for (int v : running) {
        if (veh[v].status != VehStatus::RUNNING) {
            continue;
        }
        const double speed = kin[v].speed;
        halting += speed < HALTING_SPEED;
        if (!isStopped(v)) {
            moving++;
            speedSum += speed;
        }
    }
    std::fprintf(sumFile, "%.*f,%d,%zu,%zu,%d,%d,%d,%.4f\n", reportTimePrecision(now), STEPS2TIME(now), nInserted, running.size() + transfer.size(),
                 pending.size(), nArrived, nTeleported, halting, moving > 0 ? speedSum / moving : -1.0);
}

// MSLane::getMaximumBrakeDist for all lanes
void Sim::updateMaxBrakeDist(Lane& lane) const noexcept {
    const double maxSpeed = lane.speed * maxSpeedFactor;
    lane.maxBrakeDist = std::min(maxSpeed * maxSpeed * 0.5 / minDecel + maxMinGap, 1000.0);
}

void Sim::updateMaxBrakeDist() {
    for (Lane& lane : net.lanes) updateMaxBrakeDist(lane);
}

// MSVehicleControl::vehicleDeparted (first insertion only)
void Sim::vehicleDeparted(int v) {
    const VType& t = vt(v);
    const double sf = std::max(maxSpeedFactor, veh[v].speedFactor);
    const double gap = std::max(maxMinGap, t.minGap);
    const double dec = std::min(minDecel, t.decel);
    if (sf != maxSpeedFactor || gap != maxMinGap || dec != minDecel) {
        maxSpeedFactor = sf;
        maxMinGap = gap;
        minDecel = dec;
        updateMaxBrakeDist();
    }
}

std::vector<int> Sim::fcdVehicles(const geom::Boundary* window, std::vector<FramePoint>* points) {
    // Like SUMO, include vehicles parked at a stop, but never a teleport in transit.
    std::vector<int> vs(running.begin(), running.end());
    for (int v : transfer) {
        if (veh[v].status == VehStatus::PARKING) vs.push_back(v);
    }
    if (window) {
        if (points && frameSegments.size() != veh.size())
            throw std::logic_error("frame positions require initialized vehicle segments");
        // Match the scalar position, including parked vehicles. Avoid
        // sorting, computing headings or encoding names outside the view.
        const auto inside = [&](const Pos& p) {
            return window->xmin <= p.x && p.x <= window->xmax &&
                   window->ymin <= p.y && p.y <= window->ymax;
        };
        if (vs.size() >= 1024 && (pool.parallelEnabled() || points)) {
            if (points) points->resize(vs.size());
            std::vector<char> visible(vs.size());
            pool.setTag(ThreadPool::T_OTHER);
            pool.parallel_for(int(vs.size()), [&](int i) {
                const int v = vs[i];
                if (!points) {
                    visible[i] = inside(visiblePosition(v));
                    return;
                }
                // The embedding session invalidates points on commands
                // and full publications. A lane translation increments
                // the segment only on the affected vehicle slots.
                auto& sample = (*points)[i];
                if (sample.slot != v || sample.segment != frameSegments[v])
                    sample = {v, frameSegments[v], visiblePosition(v)};
                visible[i] = inside(sample.point);
            }, 64);
            size_t count = 0;
            for (size_t i = 0; i < vs.size(); ++i)
                if (visible[i]) vs[count++] = vs[i];
            vs.resize(count);
        } else {
            vs.erase(std::remove_if(vs.begin(), vs.end(), [&](int v) { return !inside(visiblePosition(v)); }), vs.end());
        }
    }
    const auto byId = [&](int a, int b) { return veh[a].id < veh[b].id; };
    // Static demand IDs survive road swaps. Once client departures are
    // appended, avoid rebuilding the entire rank table on every update.
    constexpr size_t sparseRatio = 8;
    if ((opt.interactive() && veh.size() != fileVehicles) || vs.size() * sparseRatio < veh.size()) {
        std::sort(vs.begin(), vs.end(), byId);
        return vs;
    }
    if (fcdRank.size() != veh.size()) {
        fcdSlots.resize(veh.size());
        std::iota(fcdSlots.begin(), fcdSlots.end(), 0);
        std::sort(fcdSlots.begin(), fcdSlots.end(), byId);
        fcdRank.resize(veh.size());
        for (size_t i = 0; i < veh.size(); ++i) fcdRank[fcdSlots[i]] = static_cast<int>(i);
        std::fill(fcdSlots.begin(), fcdSlots.end(), -1);
    }
    for (int v : vs) fcdSlots[fcdRank[v]] = v;
    size_t count = 0;
    for (int& v : fcdSlots) {
        if (v < 0) continue;
        vs[count++] = v;
        v = -1;
    }
    if (count != vs.size()) throw std::logic_error("duplicate FCD vehicle slot");
    return vs;
}

void Sim::writeFcd() {
    const auto vs = fcdVehicles();
    if (vs.empty()) return;
    const char* destination = opt.fcdStdout ? "FCD to stdout" : "fcd.csv";
    static const int precision = getenv("PSIM2_FCD_PRECISION") != nullptr ? std::atoi(getenv("PSIM2_FCD_PRECISION")) : 2;
    std::string time;
    appendFixed(time, STEPS2TIME(now), sumoPrecision());
    time += ',';
    // Keep the batch bounded even when the consumer is a slow FIFO reader.
    std::string buffer;
    buffer.reserve(fcdBatchBytes);
    auto send = [&] {
        if (fcdQueue) {
            fcdQueue->append(buffer);
            buffer.clear();
        } else {
            flushFcd(fcdFile, buffer, destination);
        }
    };
    for (int v : vs) {
        const Kin& k = kin[v];
        buffer += time;
        buffer += veh[v].id;
        buffer += ',';
        buffer += net.lanes[k.lane].id;
        buffer += ',';
        appendFixed(buffer, k.pos, precision);
        buffer += ',';
        appendFixed(buffer, k.speed, precision);
        if (sublane) {
            buffer += ',';
            appendFixed(buffer, k.posLat, precision);
        }
        buffer += '\n';
        if (buffer.size() >= fcdBatchBytes) send();
    }
    send();
    if (!fcdQueue && opt.fcdStdout && std::fflush(fcdFile) != 0)
        throw std::runtime_error("cannot flush FCD to stdout");
}

std::string formatSumoTime(double seconds) {
    long long ms = (long long)(seconds * 1000. + (seconds >= 0 ? 0.5 : -0.5));
    const bool neg = ms < 0;
    // MSFrame::checkOptions uses millisecond precision for non-centisecond steps.
    if (DELTA_T % 10) {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%s%lld.%03lld", neg ? "-" : "", std::llabs(ms) / 1000, std::llabs(ms) % 1000);
        return buf;
    }
    ms = (std::llabs(ms) + 5) / 10;
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%s%lld.%02lld", neg ? "-" : "", ms / 100, ms % 100);
    return buf;
}

// unfinished: a vehicle still on the way at the end (--tripinfo-output.write-unfinished, arrival -1)
// an arrived (or removed) vehicle keeps only what the outputs at the end need (memory of long simulations)
void Sim::releaseVehicle(int v) {
    if (netUpdates && netUpdates->live.enabled) {
        updates::noteRoute(*this, v);
        netUpdates->waiting.erase(v);
        netUpdates->live.trips.erase(v);
    }
    if (!opt.xmlSummaryPath.empty() || opt.state.scheduled() || opt.interactive()) {
        if (veh[v].departTime < 0) ++xmlDiscarded;
        else xmlTravelTime += now - TIME2STEPS(veh[v].departTime);
    }
    if (opt.interactive()) {
        if (veh[v].status == VehStatus::ARRIVED) arrivedEvents.push_back(v);
        loadedVehicles.erase(veh[v].id);
    }
    if (opt.interactive() || opt.state.scheduled()) waitIntervals.erase(v);
    Veh& x = veh[v];
    std::vector<DriveItem>().swap(x.lf);
    x.nextDriveItem = 0;
    std::vector<std::vector<LaneQ>>().swap(x.bestLanes);
    x.lastBestLanesEdge = x.lastBestLanesInternalLane = -1;
    std::vector<LCAdvice>().swap(x.lc.advices);
    std::vector<Stop>().swap(x.stops);
    if (x.extra.p != nullptr) {
        if (x.extra.p->stopLog.empty()) {
            x.extra.p.reset();
        } else {
            std::vector<StopRecord> log = std::move(x.extra.p->stopLog);
            *x.extra.p = VehExtra();
            x.extra.p->stopLog = std::move(log);
        }
    }
}

void Sim::writeTripinfo(int v, bool unfinished, bool teleported) {
    const Veh& x = veh[v];
    if (!unfinished && xmlRoutes.file && recordRoute(v)) writeXmlRoute(v, false);
    if ((opt.sumoMode && !xmlTrip.file && !tripStatsEnabled()) || !x.tripinfoDevice) {
        return;
    }
    // MSDevice_Tripinfo::generateOutput: the duration up to the simulation end, the route length up to the position
    const double end = STEPS2TIME(now + DELTA_T);
    const double duration = unfinished ? end - x.departTime : x.arrivalTime - x.departTime;
    const double routeLength = unfinished ? x.routeLength + std::max(0.0, kin[v].pos) : x.routeLength;
    // a stop going on at the end: SUMO also counts the step in which it was reached (notifyMove) and, while
    // parking, the time up to the simulation end (updateParkingStopTime)
    const double stopTime = x.stopTime + (!unfinished || !isStopped(v) ? 0. : (x.status == VehStatus::PARKING ? 2 * TS : TS));
    if (tripStatsEnabled()) {
        auto& totals = vehicleStats[x.vclass == VC_BICYCLE];
        ++totals.count;
        totals.distance += routeLength;
        const Time driving = TIME2STEPS(duration - stopTime);
        if (driving > 0) totals.speed += routeLength / STEPS2TIME(driving);
        totals.duration += TIME2STEPS(duration);
        totals.waiting += TIME2STEPS(x.tripWaiting);
        totals.loss += TIME2STEPS(x.timeLoss);
        totals.delay += TIME2STEPS(x.departTime) - x.depart;
    }
    if (xmlTrip.file) writeXmlTrip(v, unfinished, teleported, duration, routeLength, stopTime);
    if (opt.sumoMode) return;
    tripRows.push_back(csvRow("%s,%s,%s,%d,%.2f,%s,%s,%.2f,%s,%s,%d,%d,%d,%s,%d\n", x.id.c_str(), formatSumoTime(x.departTime).c_str(),
                  formatSumoTime(STEPS2TIME(x.depart) == x.departTime ? 0.0 : x.departTime - STEPS2TIME(x.depart)).c_str(),
                  x.departLaneActual, x.departSpeedActual, unfinished ? "-1.00" : formatSumoTime(x.arrivalTime).c_str(),
                  formatSumoTime(duration).c_str(), routeLength, formatSumoTime(x.timeLoss).c_str(),
                  formatSumoTime(x.tripWaiting).c_str(), x.waitingCount, x.nLaneChanges, x.nTeleports, formatSumoTime(stopTime).c_str(),
                  x.nReroutes));
}

void Sim::writeUnfinishedTrips() {
    if (opt.tripinfoUnfinished) {
        for (int v = 0; v < (int)veh.size(); ++v) {
            const VehStatus st = veh[v].status;
            if (st == VehStatus::RUNNING || st == VehStatus::PARKING || st == VehStatus::TELEPORTING) {
                writeTripinfo(v, true);
            }
        }
    }
}

Sim::~Sim() {
    // Normal completion checks every stream. On a failed beginRun or
    // simulation step, join the writer before releasing any borrowed FILE.
    fcdQueue.reset();
    if (fcdFile && !opt.fcdStdout) std::fclose(fcdFile);
    for (FILE* f : {pfcdFile, edFile, sumFile, lcFile}) {
        if (f) std::fclose(f);
    }
}

void Sim::beginRun() {
    // The plan may still need an input many steps after outputs are opened.
    updates::validatePaths(*this);
    sensors.open(*this);
    xmlTrip.open(opt.xmlTripPath, "tripinfos", "tripinfo_file.xsd");
    xmlFcd.open(opt.xmlFcdPath, "fcd-export", "fcd_file.xsd");
    xmlSummary.open(opt.xmlSummaryPath, "summary", "summary_file.xsd");
    if (opt.fcd || opt.fcdStdout) {
        fcdFile = opt.fcdStdout ? stdout : openOutput("fcd.csv", true);
        std::fprintf(fcdFile, sublane ? "time,id,lane,pos,speed,posLat\n" : "time,id,lane,pos,speed\n");
        if ((opt.fcdStdout || opt.fcdBuffered) && std::fflush(fcdFile) != 0)
            throw std::runtime_error(opt.fcdStdout ? "cannot write FCD header to stdout" : "cannot write FCD header");
        if (opt.fcdBuffered) fcdQueue = std::make_unique<FcdQueue>(fcdFile);
        if (!persons.empty()) {
            pfcdFile = openOutput("personfcd.csv", true);
            std::fprintf(pfcdFile, "time,id,edge,pos,x,y,angle,speed\n");
        }
    }
    xmlRoutes.open(opt.xmlRoutePath, "routes", "routes_file.xsd");
    xmlStops.open(opt.xmlStopPath, "stops", "stopinfo_file.xsd");
    xmlChanges.open(opt.xmlChangePath, "lanechanges", nullptr);
    xmlPersonSummary.open(opt.xmlPersonSummaryPath, "personSummary", "person_summary_file.xsd");
    xmlStatistics.open(opt.xmlStatisticsPath, "statistics", "statistic_file.xsd");
    if (xmlPersonSummary.file || xmlStatistics.file) {
        personsLoaded = static_cast<int>(std::count_if(persons.begin(), persons.end(),
                                                       [](const Person& p) { return !p.container; }));
    }
    if (opt.lcOutput && !opt.sumoMode) {
        lcFile = openOutput("lanechange.csv", true);
        std::fprintf(lcFile, "time,id,from,to,pos,speed,reason\n");
    }
    laneActive.assign(net.lanes.size(), 0);
    amActive.assign(net.lanes.size(), 0);
    if (opt.edgedataPeriod > 0) {
        edFile = openOutput("edgedata.csv");
        std::fprintf(edFile, "begin,end,edge,entered,sampledSeconds,travelledDistance,waitingTime\n");
        edSampled.assign(net.lanes.size(), 0);
        edDist.assign(net.lanes.size(), 0);
        edWait.assign(net.lanes.size(), 0);
        edEntered.assign(net.lanes.size(), 0);
    }
    if (!opt.state.load.empty()) {
        loadState(opt.state.load);
        if (!opt.editsFile.empty()) {
            loadEdits(opt.editsFile, true);
        }
        // CLI transformations apply once, never to a later TraCI reset.
        opt.state.offsetSet = false;
        opt.state.remove.clear();
    }
    // A restored run may have disabled the native summary. Decide
    // whether to open it only after the effective period is known.
    if (opt.summaryPeriod > 0) {
        sumFile = openOutput("summary.csv");
        std::fprintf(sumFile, "time,inserted,running,waiting,arrived,teleports,halting,meanSpeed\n");
    }
    // A failed restore must not replace an earlier receipt or event log.
    if (netUpdates || opt.fcdEvents) openUpdateLogs();
    runStarted = nowSec();
}

// now is the beginning of the next step between calls. Output inside stepOnce uses the step just executed.
bool Sim::advance() {
    if (opt.state.scheduled()) scheduledState();
    stepOnce();
    peakRunning = std::max(peakRunning, running.size());
    vehicleSteps += running.size();
    const bool noVehicles = nextToLoad >= scheduledVehicles && clientDepartures.empty()
                            && pending.size() + running.size() + transfer.size() == (size_t)nVehWaiting.load();
    const bool noPersons = waiting4Departure.empty() && nWalking == 0 && waitingUntil.empty() && !haveNewWaiting
                           && accessEvents.empty();
    const bool done = noVehicles && (personsDone() || noPersons);
    // MSNet::simulationState only aborts remaining waits at NO_FURTHER_VEHICLES.
    // A requested signal history is meaningful even on an empty road.
    // With no explicit horizon, retain the normal end-of-demand rule.
    const bool observeLights = !sensors.signals.empty() || !sensors.switches.empty();
    const bool exhausted = done && (opt.end < 0 || (!opt.sumoMode && !observeLights));
    now += DELTA_T;
    ++step;
    // The last wait ends at the next step boundary, after the final summaries.
    if (!opt.interactive() && exhausted && !personsDone()) abortAnyWaitingForVehicle();
    if (opt.interactive() || opt.state.scheduled()) observeWaiting();
    return exhausted || (opt.end >= 0 && now >= TIME2STEPS(opt.end));
}

void Sim::run() {
    beginRun();
    while (!advance()) {}
    finishRun();
}

void Sim::finishRun() {
    if (netUpdates) finishNetworkUpdates();
    if (fcdEvents.is_open()) {
        fcdEvents.close();
        if (fcdEvents.fail()) throw std::runtime_error("cannot finish FCD events");
    }
    if (sensors.hasOutputs()) sensors.flush(*this, now, true);
    if (xmlSummary.file && opt.xmlSummaryPeriod > 0 && (now - TIME2STEPS(opt.begin)) % opt.xmlSummaryPeriod != 0) writeXmlSummary();
    // MSNet::closeSimulation closes unfinished people before statistics
    // and any partial final summary. Keep their plans for both XML writers.
    const bool finishRoutes = xmlRoutes.file && opt.routeUnfinished;
    int closedAtEnd = 0;
    if (finishRoutes || opt.tripinfoUnfinished) {
        closedAtEnd = static_cast<int>(reportedPersons.size());
        reportedPersons.clear();
    }
    if (xmlPersonSummary.file && opt.xmlSummaryPeriod > 0 && (now - TIME2STEPS(opt.begin)) % opt.xmlSummaryPeriod != 0)
        writeXmlPersonSummary(closedAtEnd);
    const Time simulationEnd = now;
    // Native final reports use the index and timestamp of the last executed step.
    if (step > 0) { --step; now -= DELTA_T; }
    bool queueFailed = false;
    if (fcdQueue) {
        const double beforeDrain = nowSec();
        queueFailed = !fcdQueue->finish();
        fcdQueue.reset();
        tOther += nowSec() - beforeDrain;
    }
    const double wall = nowSec() - runStarted;
    if (fcdFile != nullptr) {
        const bool failed = queueFailed || std::ferror(fcdFile) != 0;
        const int closed = opt.fcdStdout ? std::fflush(fcdFile) : std::fclose(fcdFile);
        fcdFile = nullptr;
        if (failed || closed) throw std::runtime_error(opt.fcdStdout ? "cannot finish FCD on stdout" : "cannot finish fcd.csv");
    }
    if (pfcdFile != nullptr) {
        finishNativeOutput(pfcdFile, "personfcd.csv");
    }
    if (edFile != nullptr) {
        // MSMeanData at the end of the simulation: the last interval ends with the period or --end
        if (edLastEnd <= now) {
            Time end = edLastEnd + TIME2STEPS(opt.edgedataPeriod);
            if (opt.end >= 0) {
                end = std::min(end, TIME2STEPS(opt.end));
            }
            writeEdgeData(STEPS2TIME(edLastEnd), STEPS2TIME(end));
        }
        finishNativeOutput(edFile, "edgedata.csv");
    }
    if (sumFile != nullptr) {
        finishNativeOutput(sumFile, "summary.csv");
    }
    if ((xmlTrip.file || tripStatsEnabled()) && opt.sumoMode) {
        // MSNet closes unfinished persons with their routes, then writes
        // unfinished vehicle tripinfo. Without route closure, vehicles go first.
        if (!finishRoutes) writeUnfinishedTrips();
        if (opt.tripinfoUnfinished || finishRoutes) {
            for (size_t pi = 0; pi < persons.size(); ++pi) {
                if (persons[pi].departed && !persons[pi].terminated && (opt.tripinfoUnfinished || !persons[pi].container)) {
                    writeXmlPersonTrip(static_cast<int>(pi), simulationEnd);
                }
            }
        }
        if (finishRoutes) writeUnfinishedTrips();
    }
    if (xmlStatistics.file) {
        writeXmlStatistics(simulationEnd);
        xmlStatistics.close();
    }
    finishVehicleOutputs();
    xmlTrip.close();
    xmlFcd.close();
    xmlSummary.close();
    xmlPersonSummary.close();
    if (opt.sumoMode) return;
    writeOutputs();
    FILE* f = openOutput("summary.txt");
    // Triggered vehicles and runtime requests enter through other queues
    // than nextToLoad. Count each pending actor exactly once.
    const size_t waiting = std::count_if(veh.begin(), veh.end(),
        [](const Veh& x) { return x.status == VehStatus::PENDING; });
    std::fprintf(f, "steps %d\nsimEnd %.3f\nwall %.6f\nthreads %d\nvehicles %zu\ninserted %d\narrived %d\nrunning %zu\n"
                 "waiting %zu\nteleported %d\nteleJam %d\nteleYield %d\nteleWrongLane %d\ncollisions %d\nemergencyStops %d\n"
                 "maxRunning %zu\nvehSteps %.0f\nlaneChanges %zu\nlcLevels %zu\nlcColors %zu\nlcEdges %zu\nlcStages %lld\n"
                 "tTLS %.6f\ntPlan %.6f\ntApproach %.6f\ntExec %.6f\ntIntegrate %.6f\ntLC %.6f\ntInsert %.6f\ntOther %.6f\n",
                 step + 1, STEPS2TIME(now), wall, pool.size(), veh.size(), nInserted, nArrived, running.size() + transfer.size(),
                 waiting, nTeleported, nTeleJam, nTeleYield, nTeleWrongLane, nCollisions, nEmergencyStops,
                 peakRunning, vehicleSteps, (size_t)nLaneChangesTotal, edgesByLevel.size(), edgesByColor.size(), lcEdges.size(), nLCStages, tTLS, tPlan, tApproach, tExec, tIntegrate, tLC, tInsert, tOther);
    std::fprintf(f, "tLcSched %.6f\ntLcSerial %.6f\ntLcPartials %.6f\nlcPartialRebuilds %lld\nlcStageEdges %lld\n", tLcSched, tLcSerial,
                 tLcPartials, nLcPartialRebuilds, lcStageEdges);
    std::fprintf(f, "tAdmission %.6f\ntInsertionCheck %.6f\ntAfterInsertion %.6f\n"
                 "reusedInsertionChecks %d\ninsertionLanesChecked %lld\n",
                 tAdmission, tInsertionCheck, tAfterInsertion, reusedInsertionChecks, insertionLanesChecked);
    std::fprintf(f, "reusedLaneChangeChecks %d\nlaneChangeLanesChecked %lld\n",
                 reusedLaneChangeChecks, laneChangeLanesChecked);
    std::fprintf(f, "sharedDepartureSearches %lld\n", sharedDepartureSearches);
    std::fprintf(f, "lcScheduleConflicts %lld\nmaxSpanEdges %d\nfurtherOverflow %lld\n", nLcScheduleConflicts.load(), lcMaxSpanEdges.load(),
                 nFurtherOverflow);
    if (!railSignals.empty()) {
        std::fprintf(f, "driveWays %zu\nrailSignalUpdates %lld\nrailSignalSpeculative %lld\nrailSignalReevaluated %lld\n", driveWays.size(),
                     nRsUpdates, nRsSpeculative, nRsReevaluated);
    }
    // parallel regions: wall time, working time of all threads, waiting = wall * threads - busy
    for (int t = 0; t < ThreadPool::T_NUM; ++t) {
        const ThreadPool::Stat& st = pool.stat(t);
        if (st.calls + st.serialCalls > 0) {
            std::fprintf(f, "pool.%s calls=%lld serial=%lld wall=%.6f busy=%.6f wait=%.6f serialWall=%.6f\n",
                         ThreadPool::tagName(t), st.calls, st.serialCalls, st.wall, st.busy,
                         st.wall * pool.size() - st.busy, st.serialWall);
        }
    }
    finishNativeOutput(f, "summary.txt");
}

void Sim::writeOutputs() {
    if (opt.railsignalBlockOutput) {
        writeRailSignalBlocks(false);
    }
    if (opt.railsignalVehicleOutput) {
        writeRailSignalBlocks(true);
    }
    if (opt.deadlockOutput) {
        FILE* dl = openOutput("deadlocks.xml");
        std::fprintf(dl, "<additional>\n");
        for (const std::string& r : deadlockRows) {
            std::fputs(r.c_str(), dl);
        }
        std::fprintf(dl, "</additional>\n");
        finishNativeOutput(dl, "deadlocks.xml");
    }
    if (opt.stopOutput) {
        FILE* so = openOutput("stopinfo.csv");
        std::fprintf(so, "id,busStop,lane,pos,parking,started,ended\n");
        for (const Veh& x : veh) {
            for (const StopRecord& r : x.exr().stopLog) {
                std::fprintf(so, "%s,%s,%s,%.2f,%d,%.*f,%.*f\n", x.id.c_str(), r.busStop >= 0 ? busStops[r.busStop].id.c_str() : "",
                             net.lanes[r.lane].id.c_str(), r.pos, (int)r.parking,
                             sumoPrecision(), STEPS2TIME(r.started), sumoPrecision(), STEPS2TIME(r.ended));
            }
        }
        finishNativeOutput(so, "stopinfo.csv");
    }
    if (!persons.empty()) {
        // persons still walking at the end (MSTransportableControl::eraseAll with tripinfo-output.write-unfinished)
        FILE* pf = openOutput("personinfo.csv");
        std::fprintf(pf, "id,stage,depart,departPos,arrival,arrivalPos,duration,routeLength,timeLoss,maxSpeed,waitingTime\n");
        std::vector<std::string> prow = personRows;
        std::sort(prow.begin(), prow.end());
        for (const std::string& r : prow) {
            std::fputs(r.c_str(), pf);
        }
        finishNativeOutput(pf, "personinfo.csv");
    }
    writeUnfinishedTrips();
    FILE* f = openOutput("tripinfo.csv");
    std::fprintf(f, "id,depart,departDelay,departLane,departSpeed,arrival,duration,routeLength,timeLoss,waitingTime,waitingCount,laneChanges,teleports,stopTime,rerouteNo\n");
    std::sort(tripRows.begin(), tripRows.end());  // in place (no copy of all rows)
    for (const std::string& r : tripRows) {
        std::fputs(r.c_str(), f);
    }
    finishNativeOutput(f, "tripinfo.csv");
    {
        FILE* c = openOutput("collisions.csv");
        std::fprintf(c, "time,stage,lane,collider,victim,gap\n");
        for (const std::string& r : collisionRows) {
            std::fputs(r.c_str(), c);
        }
        finishNativeOutput(c, "collisions.csv");
    }
    if (lcFile != nullptr) {
        flushLaneChanges();
        finishNativeOutput(lcFile, "lanechange.csv");
    }
}

}  // namespace ps
