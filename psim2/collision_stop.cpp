// Timed vehicle collision stops, adapted from Eclipse SUMO 1.28.0
// MSLane::handleCollision and MSVehicle::handleCollisionStop (DLR, EPL-2.0).
#include "model.hpp"

namespace ps {

// Called by the serial collision reducer after all workers have finished
// reading positions. The car may be pushed back onto its preceding lanes.
void Sim::scheduleCollisionStop(int v, double target) {
    auto& x = veh[v];
    auto& k = kin[v];
    const auto& type = vt(v);
    Stop stop;
    stop.collision = true;
    stop.lane = k.lane;
    stop.routeIdx = x.routeIdx;
    stop.startPos = stop.endPos = target;
    stop.endGiven = true;
    stop.duration = opt.collisionStopTime;
    const double offset = isInternal(k.lane) ? net.edges[curEdge(v)].length : 0;
    const double distance = target + offset - k.pos;
    if (distance + POSITION_EPS < cf::brakeGap(k.speed, type.decel, 0) &&
            distance < cf::brakeGap(k.speed, type.emergencyDecel, 0)) {
        const double safe = cf::maximumSafeStopSpeed(type, distance, type.decel, k.speed, false, 0, true);
        k.speed = std::min(k.speed, safe + ACCEL2SPEED(type.emergencyDecel));
        k.pos = std::min(k.pos, target);
        if (k.pos < type.length) computeFurtherLanes(v);
    }
    x.stops.insert(x.stops.begin(), std::move(stop));
    x.lastBestLanesEdge = x.lastBestLanesInternalLane = -1;
}

// Keep the first stop on each car in a pile-up. A new participant can
// still hit one that is already stopping. Warn mode grants both drivers
// five seconds to clear the contact after they resume.
bool Sim::handleCollisionStop(int collider, int victim) {
    if (collider == victim || veh[collider].status != VehStatus::RUNNING ||
            veh[victim].status != VehStatus::RUNNING) return false;
    if (veh[collider].exr().collisionImmuneUntil > now || veh[victim].exr().collisionImmuneUntil > now)
        return false;
    const bool hit = hasCollisionStop(collider) || veh[collider].exr().collisionImmuneUntil == now;
    const bool struck = hasCollisionStop(victim) || veh[victim].exr().collisionImmuneUntil == now;
    if (hit && struck) return false;
    const double angle = std::abs(geom::deg(geom::angleDiff(vehAngle(victim), vehAngle(collider))));
    double behind = kin[collider].speed;
    double ahead = kin[victim].speed;
    if (angle < 45) behind = std::min(behind, ahead);
    else if (angle < 135) {
        behind *= 0.5;
        ahead *= 0.5;
    } else behind = ahead = 0;
    const auto& lead = kin[victim];
    const auto& follow = kin[collider];
    const double leadPos = std::min(net.lanes[lead.lane].length,
        lead.pos + cf::brakeGap(ahead, vt(victim).emergencyDecel, 0));
    const double followPos = std::min(follow.pos + cf::brakeGap(behind, vt(collider).emergencyDecel, 0),
        std::max({0., leadPos - 0.75 * vt(victim).length, follow.pos - SPEED2DIST(follow.speed)}));
    if (!struck) scheduleCollisionStop(victim, leadPos);
    if (!hit) scheduleCollisionStop(collider, followPos);
    return true;
}

}  // namespace ps
