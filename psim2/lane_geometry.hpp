// Owner-only construction edits. The declared lane length, connection
// geometry, right-of-way and longitudinal vehicle coordinates stay fixed.
#pragma once

#include "net_update.hpp"
#include "scene.hpp"
#include <algorithm>
#include <cmath>

namespace ps::updates {

// Compare points at the same fraction of lane length, including every
// corner on both polylines. Between consecutive corners the difference
// is affine and its norm is convex, so neither curve can hide a larger
// displacement between the samples. Both sweeps take linear time.
class LaneCurve {
public:
    explicit LaneCurve(const Shape& shape) : points(shape), fraction(shape.size()) {
        if (points.size() < 2) throw std::runtime_error("a lane curve needs at least two points");
        for (size_t i = 1; i < points.size(); ++i) {
            fraction[i] = fraction[i - 1] + points[i - 1].distanceTo2D(points[i]);
            if (!std::isfinite(fraction[i]) || fraction[i] <= fraction[i - 1])
                throw std::runtime_error("invalid or repeated lane curve point");
        }
        length = fraction.back();
        if (length < POSITION_EPS) throw std::runtime_error("lane curve too short");
        for (size_t i = 1; i < points.size(); ++i) {
            fraction[i] /= length;
            if (fraction[i] <= fraction[i - 1]) throw std::runtime_error("unrepresentable lane curve segment");
        }
    }

    double scale(double declared) const {
        const double factor = length / declared;
        if (!(factor > 0 && std::isfinite(factor))) throw std::runtime_error("invalid lane curve scale");
        return factor;
    }

    double maximumShift(const LaneCurve& other) const {
        return std::max(cornerShift(other), other.cornerShift(*this));
    }

private:
    const Shape& points;
    std::vector<double> fraction;
    double length = 0;

    double cornerShift(const LaneCurve& other) const {
        double largest = 0;
        size_t j = 1;
        for (size_t i = 1; i + 1 < points.size(); ++i) {
            const double t = fraction[i];
            while (other.fraction[j] < t) ++j;
            const double f = (t - other.fraction[j - 1]) / (other.fraction[j] - other.fraction[j - 1]);
            const Pos p = other.points[j - 1] + (other.points[j] - other.points[j - 1]) * f;
            const double shift = points[i].distanceTo2D(p);
            if (!std::isfinite(shift)) throw std::runtime_error("invalid lane curve displacement");
            largest = std::max(largest, shift);
        }
        return largest;
    }
};

struct GeometryBatch {
    struct Change { int lane; Shape points; double factor; };
    std::vector<Change> shapes;
    std::map<std::string, LaneOffset> anchors;
    std::map<std::string, Shape> originals;
    std::vector<int> moved;
    std::optional<ConstructionContacts> contacts;
    size_t heads = 0;
    double largest = 0;

    void prepare(const Sim& s, const NetworkHistory& history, const NetworkRequest& request) {
        if (request.isOffsets() ? request.offsets.empty() : request.shapes.empty())
            throw std::runtime_error("missing lane geometry edits");
        if (!(request.maxDisplacement > 0 && request.maxDisplacement <= 100))
            throw std::runtime_error("invalid maximum displacement");
        if (s.sublane || s.railActive || s.hasParkingAreas() || !s.persons.empty() || s.opt.checkJunctions ||
                s.edFile || s.hasRerouters() || s.rtActive || s.rtAdapt)
            throw std::runtime_error("lane geometry edits require discrete road traffic without spatial conflicts or devices");

        std::set<int> seen;
        auto findLane = [&](const std::string& id) {
            const int i = sceneId(s.net.laneIdx, id, "lane");
            if (!seen.insert(i).second) throw std::runtime_error("duplicate lane geometry edit: " + id);
            const auto& lane = s.net.lanes.at(i);
            if (!lane.isNormal() || lane.bidi >= 0 || lane.dead || isRailway(lane.permissions) ||
                    s.net.edges[lane.edge].bidi >= 0 || lane.shape.size() < 2)
                throw std::runtime_error("not an ordinary road lane: " + id);
            if (observed(s, i)) throw std::runtime_error("monitored lane or platform: " + id);
            return i;
        };
        if (request.isOffsets()) {
            for (const auto& [id, shift] : request.offsets)
                translate(s, history, findLane(id), shift, request.maxDisplacement);
        } else {
            for (const auto& [id, points] : request.shapes)
                reshape(s, history, findLane(id), points, request.maxDisplacement);
        }
        for (const auto& change : shapes) {
            const auto& occupancy = s.lanes.at(change.lane);
            heads += occupancy.vehs.size();
            moved.insert(moved.end(), occupancy.vehs.begin(), occupancy.vehs.end());
            moved.insert(moved.end(), occupancy.partials.begin(), occupancy.partials.end());
        }
        std::sort(moved.begin(), moved.end());
        moved.erase(std::unique(moved.begin(), moved.end()), moved.end());
        if (moved.size() < heads) throw std::logic_error("inconsistent lane occupancy");
        if (!shapes.empty() && !history.constructionContacts.empty()) {
            // Junction checks are excluded above. Only longitudinal gaps
            // can need an exception, independently of the new XY points.
            contacts = history.constructionContacts;
            retireConstructionContacts(s, *contacts);
        }
    }

    void apply(Sim& s, NetworkHistory& history) noexcept {
        // No geometry is changed before all targets and the receipt succeed.
        for (auto& [i, shape, factor] : shapes) {
            auto& lane = s.net.lanes[i];
            history.laneOffsets.erase(lane.id);
            history.originalShape.erase(lane.id);
            lane.shape.swap(shape);
            lane.lengthGeometryFactor = factor;
        }
        history.laneOffsets.merge(anchors);
        history.originalShape.merge(originals);
        if (contacts) history.constructionContacts.swap(*contacts);
        for (int v : moved) s.breakVehicleFrame(v);
    }

private:
    void checkShift(double distance, double limit, const std::string& id) {
        if (!std::isfinite(distance) || distance > limit + 1e-6)
            throw std::runtime_error("lane displacement exceeds limit: " + id);
        largest = std::max(largest, distance);
    }

    void translate(const Sim& s, const NetworkHistory& history, int i, Pos shift, double limit) {
        const auto& lane = s.net.lanes.at(i);
        const auto& id = lane.id;
        if (history.originalShape.count(id)) throw std::runtime_error("restore lane curve before translating: " + id);
        const auto it = history.laneOffsets.find(id);
        const bool first = it == history.laneOffsets.end();
        const Pos previous = first ? Pos{} : it->second.offset;
        checkShift(std::hypot(shift.x - previous.x, shift.y - previous.y), limit, id);
        if (shift == previous) return;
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
        shapes.push_back({i, std::move(translated), lane.lengthGeometryFactor});
    }

    void reshape(const Sim& s, const NetworkHistory& history, int i, const Shape& points, double limit) {
        const auto& lane = s.net.lanes.at(i);
        const auto& id = lane.id;
        if (history.laneOffsets.count(id)) throw std::runtime_error("reset lane offset before reshaping: " + id);
        if (!lane.z.empty()) throw std::runtime_error("lane reshape requires a flat road: " + id);
        const auto saved = history.originalShape.find(id);
        const auto& origin = saved == history.originalShape.end() ? lane.shape : saved->second;
        const auto& next = points.empty() ? origin : points;
        if (next == lane.shape) return;
        if (next.front() != lane.shape.front() || next.back() != lane.shape.back())
            throw std::runtime_error("lane reshape must keep both endpoints: " + id);
        const LaneCurve before(lane.shape), after(next);
        checkShift(before.maximumShift(after), limit, id);
        const double factor = after.scale(lane.length);
        // A lateral offset uses the local tangent. Its direction can
        // change even where the two centrelines meet exactly.
        for (int v : s.lanes.at(i).vehs) {
            const auto& k = s.kin.at(v);
            if (k.posLat == 0 && k.pos >= 0 && k.pos <= lane.length) continue;
            const auto p = geom::positionAtOffset(next, k.pos * factor, (s.net.lefthand ? 1 : -1) * k.posLat);
            checkShift(s.vehPosition(v).distanceTo2D(p), limit, id);
        }
        if (next != origin) originals.emplace(id, origin);
        shapes.push_back({i, next, factor});
    }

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
