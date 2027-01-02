// Road-cost queries are separate from dispatch. No synthetic vehicle slots,
// route templates or departure events are installed in the simulation.
#pragma once
#include "city_input.hpp"
#include "road_batch.hpp"
#include <iomanip>
#include <map>
#include <tuple>

namespace ps::city {
using Waypoints = std::vector<std::pair<int, double>>;

inline Waypoints queryPoints(const Sim& s, const psim2_trip& r, const VType& type) {
    const bool service = r.kind == PSIM2_BUS;
    demand(service || r.kind == PSIM2_DRIVE, "road-queries-only");
    demand(!r.edge_count && !r.line && !r.depart_lane && !r.depart_speed &&
           r.depart_ms == -1, "unexpected-dispatch-fields");
    demand(!isRailway(type.vclass) && type.vclass != VC_PEDESTRIAN, "road-vehicle-required");
    demand(service ? type.vclass == VC_BUS && r.stops && r.stop_count >= 2 && r.stop_count <= 256
                   : !r.stop_count, "invalid-query-stops");
    Waypoints stops;
    for (size_t i = 0; i < r.stop_count; ++i) {
        const auto& stop = s.busStops.at(platform(s, r.stops[i]));
        const auto& lane = s.net.lanes.at(stop.lane);
        demand(lane.allows(type.vclass), "bus-cannot-use-stop");
        stops.emplace_back(lane.edge, stop.endPos);
    }
    const int first = service && !r.origin ? stops.front().first : road(s, r.origin);
    const int last = service && !r.destination ? stops.back().first : road(s, r.destination);
    position(s, first, r.origin_pos);
    position(s, last, r.destination_pos);
    const double from = r.origin_pos < 0 ? basePosition(s, first, type) : r.origin_pos;
    const double to = r.destination_pos < 0 ? s.net.edges.at(last).length : r.destination_pos;
    if (service && !r.origin) demand(from < stops.front().second, "stop-before-departure");
    if (service && !r.destination) demand(to >= stops.back().second, "stop-after-arrival");
    stops.insert(stops.begin(), {first, from});
    stops.emplace_back(last, to);
    return stops;
}

struct RouteEstimate {
    Sim::RouteProfile driver;
    Waypoints points;
    std::vector<int> path;
    double effort = 0;
    int searches = 0;
};

inline void estimate(const Sim& s, RouteEstimate& request) {
    auto& ws = Sim::routingScratch();
    ws.staticEffort = false;
    ws.prohibited = nullptr;
    ws.timeOverflow = false;
    const double now = STEPS2TIME(s.now);
    if (request.searches) {
        // The road tree chose the edges. Partial first/last positions
        // still belong to this individual request, as in routeComputePos.
        if (request.path.empty()) return;
        request.effort = s.routeCostsPos(request.path, request.driver, ws,
                                          request.points.front().second, request.points.back().second, now);
        if (!std::isfinite(request.effort) || request.effort < -NUMERICAL_EPS)
            throw std::runtime_error("non-finite or negative route cost");
        return;
    }
    std::vector<int> leg;
    for (size_t i = 1; i < request.points.size(); ++i) {
        const auto [from, start] = request.points[i - 1];
        const auto [to, end] = request.points[i];
        // Two consecutive calls at the identical stop require a new
        // occurrence on the route, not an instantaneous second arrival.
        const bool loop = i > 1 && i + 1 < request.points.size() && from == to && start == end;
        ws.queryTime = now + request.effort;
        leg.clear();
        ++request.searches;
        if (!s.routeComputePos(from, loop ? s.net.edges[from].length : start, to, loop ? 0. : end,
                               request.driver, leg, ws) || leg.empty()) {
            request.path.clear();
            return;
        }
        request.effort += s.routeCostsPos(leg, request.driver, ws, start, end, ws.queryTime);
        if (!std::isfinite(request.effort) || request.effort < -NUMERICAL_EPS)
            throw std::runtime_error("non-finite or negative route cost");
        request.path.insert(request.path.end(), leg.begin() + (i == 1 ? 0 : 1), leg.end());
    }
}

inline std::string planRoutes(const Sim& s, ThreadPool& pool, size_t count, const psim2_trip* rows) {
    using updates::json;
    // Never share costs across time, graphs or randomised drivers.
    using Key = std::tuple<int, uint32_t, Waypoints>;
    std::map<Key, size_t> common;
    std::vector<RouteEstimate> jobs;
    std::vector<size_t> index(count);
    std::vector<std::string> errors(count);
    for (size_t i = 0; i < count; ++i) {
        const auto& row = rows[i];
        try {
            demand(label(row.id), "invalid-id");
            const int type = resolve(s.typeIdx, row.type, "unknown-type");
            const auto& t = s.types.at(type);
            auto points = queryPoints(s, row, t);
            const uint32_t seed = s.opt.weightsRandomFactor == 1. ? 0u : sumoMurmur3(row.id, s.opt.sumoSeed);
            const auto [where, added] = common.try_emplace(Key{type, seed, points}, jobs.size());
            index[i] = where->second;
            if (!added) continue;
            const double factor = t.speedFactorMean;
            Sim::RouteProfile profile{SVCPermissions(t.vclass), type, s.opt.routingMode, seed, factor,
                                      std::min(t.maxSpeed, t.desiredMaxSpeed * factor)};
            jobs.push_back({profile, std::move(points), {}});
        } catch (const InvalidTrip& error) {
            errors[i] = error.what();
        }
    }
    ThreadPool::Batch batch(pool, jobs.size(), s.opt.parallelMinVehicles, ThreadPool::T_ROUTE);
    size_t simple = 0;
    RoadBatch trees;
    if (jobs.size() >= 8 && s.opt.weightsRandomFactor == 1.) {
        // The duplicate table is already sorted by type, cost seed and
        // waypoints (origin edge before its offset). Unique origins should
        // not allocate a second lookup entry or pay for a second barrier.
        RouteEstimate* prior = nullptr;
        auto share = [&](RouteEstimate& job) {
            trees.add(s, job.points.front().first, job.points.back().first, job.driver, false, job.path);
            job.searches = 1;
            ++simple;
        };
        for (const auto& entry : common) {
            auto& job = jobs[entry.second];
            // Keep multi-stop services and backward same-edge loops on
            // their individual arrival clocks and occurrence rules.
            const int from = job.points.front().first, to = job.points.back().first;
            if (job.points.size() != 2 || from == to) continue;
            if (prior && from == prior->points.front().first && job.driver.type == prior->driver.type) {
                if (!prior->searches) share(*prior);
                share(job);
            }
            prior = &job;
        }
        trees.run(s, pool);
    }
    pool.parallel_for(int(jobs.size()), [&](int i) { estimate(s, jobs[i]); }, 4);
    size_t searches = 0;
    for (const auto& job : jobs) searches += job.searches;
    std::ostringstream out;
    out.exceptions(std::ios::failbit | std::ios::badbit);
    out << std::setprecision(17) << "{\"timeMs\":" << s.now << ",\"revision\":" << s.net.version
        << ",\"epoch\":" << s.frameEpoch << ",\"queries\":" << jobs.size()
        << ",\"legs\":" << searches << ",\"sharedLegs\":" << simple - trees.size() << ",\"rows\":[";
    for (size_t i = 0; i < count; ++i) {
        out << (i ? "," : "") << "{\"id\":" << json(rows[i].id ? rows[i].id : "");
        if (!errors[i].empty()) {
            out << ",\"status\":\"rejected\",\"reason\":" << json(errors[i]) << '}';
            continue;
        }
        const auto& job = jobs.at(index[i]);
        if (job.path.empty()) {
            out << ",\"status\":\"unreachable\",\"edges\":[]}";
            continue;
        }
        out << ",\"status\":\"routed\",\"costSeconds\":" << std::max(0., job.effort) << ",\"edges\":[";
        for (size_t j = 0; j < job.path.size(); ++j)
            out << (j ? "," : "") << json(s.net.edges.at(job.path[j]).id);
        out << "]}";
    }
    out << "]}";
    return out.str();
}
}  // namespace ps::city
