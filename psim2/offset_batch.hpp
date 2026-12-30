// Rigid XY translations on ordinary discrete lanes. Longitudinal positions,
// stop distances, permissions, connection geometry and right-of-way stay fixed.
#pragma once

#include "net_update.hpp"
#include "scene.hpp"
#include <algorithm>
#include <cmath>

namespace ps::updates {

struct OffsetBatch {
    std::vector<std::pair<int, Shape>> shapes;
    std::map<std::string, LaneOffset> anchors;
    std::vector<int> moved;
    std::optional<ConstructionContacts> contacts;
    size_t heads = 0;
    double largest = 0;

    void prepare(const Sim& s, const NetworkHistory& history, const NetworkRequest& request) {
        if (request.offsets.empty()) throw std::runtime_error("missing lane offsets");
        if (!(request.maxDisplacement > 0 && request.maxDisplacement <= 100))
            throw std::runtime_error("invalid maximum displacement");
        if (s.sublane || s.railActive || s.hasParkingAreas() || !s.persons.empty() || s.opt.checkJunctions ||
                s.edFile || s.hasRerouters() || s.rtActive || s.rtAdapt)
            throw std::runtime_error("lane offsets require discrete road traffic without spatial conflicts or devices");

        std::set<int> seen;
        for (const auto& [id, shift] : request.offsets) {
            const int i = sceneId(s.net.laneIdx, id, "lane");
            if (!seen.insert(i).second) throw std::runtime_error("duplicate lane offset: " + id);
            const auto& lane = s.net.lanes.at(i);
            if (!lane.isNormal() || lane.bidi >= 0 || lane.dead || isRailway(lane.permissions) ||
                    s.net.edges[lane.edge].bidi >= 0 || lane.shape.size() < 2)
                throw std::runtime_error("not an ordinary road lane: " + id);
            if (observed(s, i)) throw std::runtime_error("monitored lane or platform: " + id);

            const auto it = history.laneOffsets.find(id);
            const bool first = it == history.laneOffsets.end();
            const Pos previous = first ? Pos{} : it->second.offset;
            const double distance = std::hypot(shift.x - previous.x, shift.y - previous.y);
            if (!std::isfinite(distance) || distance > request.maxDisplacement + 1e-6)
                throw std::runtime_error("lane displacement exceeds limit: " + id);
            if (shift == previous) continue;
            const Shape& origin = first ? lane.shape : it->second.original;
            Shape translated = origin;
            if (shift != Pos{}) {
                for (Pos& point : translated) {
                    point = point + shift;
                    if (!std::isfinite(point.x) || !std::isfinite(point.y))
                        throw std::runtime_error("invalid translated geometry: " + id);
                }
                anchors.emplace(id, LaneOffset{origin, shift});
            }
            shapes.emplace_back(i, std::move(translated));
            largest = std::max(largest, distance);
            const auto& occupancy = s.lanes.at(i);
            heads += occupancy.vehs.size();
            moved.insert(moved.end(), occupancy.vehs.begin(), occupancy.vehs.end());
            moved.insert(moved.end(), occupancy.partials.begin(), occupancy.partials.end());
        }
        std::sort(moved.begin(), moved.end());
        moved.erase(std::unique(moved.begin(), moved.end()), moved.end());
        if (moved.size() < heads) throw std::logic_error("inconsistent lane occupancy");
        if (!shapes.empty() && !history.constructionContacts.empty()) {
            // Preserve only pairs still close longitudinally. Junction
            // conflicts are excluded above, so this test is independent
            // of XY geometry and can run before any shape is exchanged.
            contacts = history.constructionContacts;
            retireConstructionContacts(s, *contacts);
        }
    }

    void apply(Sim& s, NetworkHistory& history) noexcept {
        // No geometry is changed before all targets and the receipt succeed.
        for (auto& [i, shape] : shapes) {
            auto& lane = s.net.lanes[i];
            history.laneOffsets.erase(lane.id);
            lane.shape.swap(shape);
        }
        history.laneOffsets.merge(anchors);
        if (contacts) history.constructionContacts.swap(*contacts);
        for (int v : moved) s.breakVehicleFrame(v);
    }

private:
    static bool observed(const Sim& s, int lane) {
        if (!s.laneLoops.at(lane).empty()) return true;
        const auto& byLane = s.sensors.loopsByLane;
        if (size_t(lane) < byLane.size() && !byLane[lane].empty()) return true;
        for (const auto& stop : s.busStops) if (stop.lane == lane) return true;
        for (const auto& report : s.sensors.means) {
            if (std::find(report.edges.begin(), report.edges.end(), s.net.lanes[lane].edge) != report.edges.end())
                return true;
        }
        for (const auto& entry : s.signalAreas) {
            for (const auto& segment : entry.second.view.segments)
                if (segment.first == lane) return true;
        }
        for (const auto& detector : s.net.signalLoops)
            if (detector.second.lane == lane) return true;
        return false;
    }
};

}  // namespace ps::updates
