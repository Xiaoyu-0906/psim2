// MSVehicle::hasValidRouteStart and MSEdge::getDepartLane (SUMO 1.28.0).
#pragma once
#include "model.hpp"

namespace ps {
inline double basePosition(const Sim& s, int edge, const VType& type) {
    return std::min(type.length + POSITION_EPS, s.net.edges.at(edge).length);
}

// A fixed lane must currently permit the vehicle. With automatic
// placement, routing mode 8 may plan through a temporary closure.
inline bool mayDepartFrom(const Network& net, const Veh& v, int edge) {
    if (v.departLane < 0) return net.edgeAllows(edge, v.vclass, v.ignoreTransientPermissions());
    const auto& lanes = net.edges[edge].lanes;
    return size_t(v.departLane) < lanes.size() && net.lanes[lanes[v.departLane]].allows(v.vclass);
}
}  // namespace ps
