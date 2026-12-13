// Single-client TraCI session. The simulation thread owns the connection and all mutable client state.
#pragma once
#include <deque>
#include <map>
#include "model.hpp"
#include "traci_codec.hpp"

namespace ps {
struct TraciProgram {
    std::string id;
    int type = tc::TRAFFICLIGHT_TYPE_STATIC;
    std::vector<Phase> phases;
    std::vector<std::pair<std::string,std::string>> params;
    TLSRT runtime;
};

class TraciSession {
public:
    explicit TraciSession(Sim& sim);
    static constexpr int maxMessage = 64 * 1024 * 1024;
    wire::Writer dispatch(wire::Reader commands);
    void serve(int fd);
private:
    struct Sub { int domain; std::string id; double begin, end; std::vector<int> vars; };
    Sim& s;
    bool closed = false;
    std::vector<std::string> routeNames;
    wire::Writer getStops(int v, bool full, int limit) const;
    wire::Writer getStopParameter(int v, wire::Reader& in) const;
    void setStop(int v, int var, wire::Reader& in);
    void setStopParameter(int v, wire::Reader& in);
    void addRoute(const std::string& id, wire::Reader& in);
    void addVehicle(const std::string& id, wire::Reader& in);
    void makePrivateRoute(int v);
    void changeRoute(int v, int var, wire::Reader& in);
    std::vector<Sub> subscriptions;
    std::map<std::pair<int,std::string>, TraciProgram> inactivePrograms;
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
