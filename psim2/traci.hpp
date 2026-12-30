// Single-client TraCI session. The simulation thread owns the connection and all mutable client state.
#pragma once
#include <deque>
#include <map>
#include "model.hpp"
#include "traci_codec.hpp"

namespace ps {
// Both the scalar queries and the local frame reader use SUMO's
// clockwise heading in degrees, zero pointing north.
inline double traciVehicleAngle(const Sim& s, int v) {
    const double a = s.veh[v].status == VehStatus::PARKING ? s.vehAngleParked(v) : s.vehAngle(v);
    return std::fmod(450. - geom::deg(a), 360.);
}
inline int traciSignalType(const SignalProgram& p) {
    if (p.type == "delay_based") return tc::TRAFFICLIGHT_TYPE_DELAYBASED;
    return p.type == "actuated" ? tc::TRAFFICLIGHT_TYPE_ACTUATED : tc::TRAFFICLIGHT_TYPE_STATIC;
}
// Bound positive client values for time and step arithmetic. A zero speed
// factor is a separate request to stop a running vehicle.
constexpr double MIN_CLIENT_SPEED = 1e-2;        // m/s, a lane speed of exactly 0 is allowed
constexpr double MAX_CLIENT_SPEED = 1e4;         // m/s
constexpr double MIN_CLIENT_ACCEL = 1e-3;        // m/s^2, an acceleration of exactly 0 is allowed
constexpr double MAX_CLIENT_ACCEL = 1e4;         // m/s^2
constexpr double MAX_CLIENT_TAU = 1e4;           // s
constexpr double MIN_CLIENT_SPEED_FACTOR = 1e-2;
constexpr double MAX_CLIENT_SPEED_FACTOR = 1e3;

class TraciSession {
public:
    explicit TraciSession(Sim& sim);
    static constexpr int maxMessage = 64 * 1024 * 1024;
    wire::Writer dispatch(wire::Reader commands);
    void serve(int fd);
private:
    using Sub = Subscription;
    Sim& s;
    bool closed = false;
    std::vector<std::string>& routeNames = s.client.routeNames;
    wire::Writer getLinks(int lane, int vehicle = -1) const;
    wire::Writer getStops(int v, bool full, int limit) const;
    wire::Writer getStopParameter(int v, wire::Reader& in) const;
    void setStop(int v, int var, wire::Reader& in);
    void setStopParameter(int v, wire::Reader& in);
    void addRoute(const std::string& id, wire::Reader& in);
    void addVehicle(const std::string& id, wire::Reader& in);
    void makePrivateRoute(int v);
    void changeRoute(int v, int var, wire::Reader& in);
    static void prepareRouter(Sim& sim, int v, Sim::RouteWS& query);
    std::vector<Sub>& subscriptions = s.client.subscriptions;
    std::map<std::pair<int,std::string>, TraciProgram>& inactivePrograms = s.client.inactivePrograms;
    wire::Writer get(int domain, int var, const std::string& id) const;
    wire::Writer getVehicle(int v, int var, wire::Reader* args = nullptr) const;
    void setVehicle(int v, int var, wire::Reader& in);
    void set(int domain, int var, const std::string& id, wire::Reader& in);
    void command(int cmd, wire::Reader& in, wire::Writer& reply);
    wire::Writer subscription(const Sub& sub) const;
    TraciProgram activeProgram(int index) const;
    void activate(int index, const TraciProgram& program);
};
void runTraci(Sim& s);
}  // namespace ps
