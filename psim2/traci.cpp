// TraCI API 22 (Eclipse SUMO 1.28). Single-client POSIX loopback transport.
// Server diagnostics follow TraCIServer::writeStatusCmd (EPL-2.0).
#include "traci.hpp"
#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <netinet/tcp.h>
#include <sys/socket.h>
#include <unistd.h>

namespace ps {
using wire::Error;
using wire::Reader;
using wire::Writer;

namespace {
struct Socket {
    explicit Socket(int value) : fd(value) {}
    ~Socket() { if (fd >= 0) ::close(fd); }
    Socket(const Socket&) = delete;
    Socket& operator=(const Socket&) = delete;
    int fd;
};

struct TransportError : std::runtime_error { using std::runtime_error::runtime_error; };

TransportError socketError(const std::string& op) {
    return TransportError(op + ": " + std::strerror(errno));
}

bool receive(int fd, uint8_t* dst, size_t length, bool allowEof = false) {
    size_t pos = 0;
    while (pos < length) {
        const ssize_t n = recv(fd, dst + pos, length - pos, 0);
        if (n < 0 && errno == EINTR) continue;
        if (n < 0) throw socketError("TraCI recv");
        if (!n) {
            if (allowEof && !pos) return false;
            throw Error("Incomplete TraCI message");
        }
        pos += static_cast<size_t>(n);
    }
    return true;
}

void transmit(int fd, const Writer& payload) {
    Writer msg;
    msg.integer(static_cast<int>(payload.data.size()) + 4);
    msg.append(payload);
    size_t pos = 0;
    while (pos < msg.data.size()) {
#ifdef MSG_NOSIGNAL
        constexpr int flags = MSG_NOSIGNAL;
#else
        constexpr int flags = 0;
#endif
        const ssize_t n = send(fd, msg.data.data() + pos, msg.data.size() - pos, flags);
        if (n < 0 && errno == EINTR) continue;
        if (n <= 0) throw socketError("TraCI send");
        pos += static_cast<size_t>(n);
    }
}

void status(Writer& out, int cmd, int code = tc::RTYPE_OK, const std::string& msg = {}) {
    Writer w;
    w.byte(code);
    w.string(msg);
    out.command(cmd, w);
}

bool getDomain(int cmd) {
    return cmd == tc::CMD_GET_ROUTE_VARIABLE || cmd == tc::CMD_GET_INDUCTIONLOOP_VARIABLE ||
           cmd == tc::CMD_GET_VEHICLE_VARIABLE || cmd == tc::CMD_GET_SIM_VARIABLE ||
           cmd == tc::CMD_GET_TL_VARIABLE || cmd == tc::CMD_GET_LANE_VARIABLE || cmd == tc::CMD_GET_EDGE_VARIABLE;
}
}  // namespace

TraciSession::TraciSession(Sim& sim) : s(sim) {
    if (s.client.initialized) return;
    s.client.initialized = true;
    routeNames.resize(s.routes.size());
    for (const auto& p : s.routeIdx) routeNames[p.second] = p.first;
    for (int i = 0; i < (int)s.net.tls.size(); ++i) {
        for (const SignalProgram& def : s.net.tls[i].alternatives) {
            if (def.phases.empty()) continue;
            TraciProgram p;
            p.id = def.programID;
            p.type = def.type == "actuated" ? tc::TRAFFICLIGHT_TYPE_ACTUATED : tc::TRAFFICLIGHT_TYPE_STATIC;
            p.phases = def.phases;
            p.params = def.params;
            Time cycle = 0;
            for (const Phase& phase : p.phases) cycle += phase.duration;
            Time offset = ((s.now - def.offset) % cycle + cycle) % cycle;
            while (offset >= p.phases[p.runtime.step].duration) offset -= p.phases[p.runtime.step++].duration;
            p.runtime.lastSwitch.assign(p.phases.size(), s.now);
            p.runtime.lastEnd.assign(p.phases.size(), s.now);
            p.runtime.nextSwitch = s.now + p.phases[p.runtime.step].duration - offset;
            inactivePrograms.emplace(std::make_pair(i,p.id), std::move(p));
        }
    }
}

// @traci simulation,vehicle,edge,lane,trafficlight,inductionloop subscribe unsubscribe getSubscriptionResults getAllSubscriptionResults
Writer TraciSession::subscription(const Sub& sub) const {
    Writer body, reply;
    body.string(sub.id);
    body.byte(static_cast<int>(sub.vars.size()));
    for (int v : sub.vars) {
        body.byte(v);
        auto value = get(sub.domain, v, sub.id);
        body.byte(tc::RTYPE_OK);
        body.append(value);
    }
    reply.command(sub.domain + 0x40, body);  // GET 0xax -> subscription reply 0xex
    return reply;
}

// @traci control getVersion close setOrder simulationStep
void TraciSession::command(int cmd, Reader& in, Writer& out) {
    Writer w;
    if (cmd == tc::CMD_GETVERSION) {
        in.end();
        w.integer(tc::TRACI_VERSION);
        w.string("psim2 (SUMO 1.28.0)");
        status(out, cmd);
        out.command(cmd, w);
    } else if (cmd == tc::CMD_CLOSE) {
        in.end();
        closed = true;
        status(out, cmd);
    } else if (cmd == tc::CMD_SETORDER) {
        in.integer();
        in.end();
        status(out, cmd);
    } else if (cmd == tc::CMD_SIMSTEP) {
        double target = in.real();
        in.end();
        if (std::abs(target) > 9e15) throw Error("TraCI target time outside supported range");
        Time until = target == 0 ? s.now + DELTA_T : TIME2STEPS(target);
        s.departedEvents.clear();
        s.arrivedEvents.clear();
        s.loadedEvents.clear();
        s.teleportStarts = s.teleportEnds = 0;
        while (s.now < until) s.advance();
        int count = 0;
        const double now = STEPS2TIME(s.now);
        for (auto it = subscriptions.begin(); it != subscriptions.end();) {
            if ((it->end != tc::INVALID_DOUBLE_VALUE && now > it->end) ||
                (it->domain == tc::CMD_GET_VEHICLE_VARIABLE && !s.loadedVehicles.count(it->id))) {
                it = subscriptions.erase(it);
                continue;
            }
            if (it->begin <= now) {
                w.append(subscription(*it));
                ++count;
            }
            ++it;
        }
        status(out, cmd);
        out.integer(count);
        out.append(w);
    } else if (getDomain(cmd)) {
        int var = in.byte();
        const std::string id = in.string();
        w.byte(var);
        w.string(id);
        if (cmd == tc::CMD_GET_VEHICLE_VARIABLE && in.left()) {
            const auto it = s.loadedVehicles.find(id);
            if (it == s.loadedVehicles.end()) throw Error("Vehicle '" + id + "' is not known.");
            w.append(getVehicle(it->second, var, &in));
        } else {
            w.append(get(cmd, var, id));
        }
        in.end();
        status(out, cmd);
        out.command(cmd + 0x10, w);
    // @traci simulation saveState loadState
    } else if (cmd == tc::CMD_SET_SIM_VARIABLE) {
        const int var = in.byte();
        const auto id = in.string();
        if (!id.empty() || (var != tc::CMD_SAVE_SIMSTATE && var != tc::CMD_LOAD_SIMSTATE))
            throw Error("Unsupported simulation command");
        const auto path = in.typedString();
        in.end();
        try {
            if (var == tc::CMD_SAVE_SIMSTATE) s.saveState(path);
            else {
                s.loadState(path);
                // libsumo::Simulation::loadState clears the event and
                // subscription views at this command boundary.
                s.loadedEvents.clear();
                s.departedEvents.clear();
                s.arrivedEvents.clear();
                s.teleportStarts = s.teleportEnds = 0;
                subscriptions.clear();
            }
        } catch (const std::exception& e) {
            throw Error(e.what());
        }
        status(out, cmd);
    } else if (cmd == tc::CMD_SET_TL_VARIABLE || cmd == tc::CMD_SET_LANE_VARIABLE ||
               cmd == tc::CMD_SET_EDGE_VARIABLE ||
               cmd == tc::CMD_SET_ROUTE_VARIABLE || cmd == tc::CMD_SET_VEHICLE_VARIABLE) {
        int var = in.byte();
        auto id = in.string();
        set(cmd, var, id, in);
        status(out, cmd);
    } else if (getDomain(cmd - 0x30)) {
        Sub sub;
        sub.domain = cmd - 0x30;
        sub.begin = in.real();
        sub.end = in.real();
        sub.id = in.string();
        const int n = in.byte();
        for (int i = 0; i < n; ++i) sub.vars.push_back(in.byte());
        in.end();
        auto sameObject = [&](const Sub& other) { return sub.domain == other.domain && sub.id == other.id; };
        if (!n) {
            auto first = std::remove_if(subscriptions.begin(), subscriptions.end(), sameObject);
            if (first == subscriptions.end()) throw Error("The subscription to remove was not found.");
            subscriptions.erase(first, subscriptions.end());
        } else {
            w = subscription(sub);
            if (sub.end != tc::INVALID_DOUBLE_VALUE && sub.end < STEPS2TIME(s.now)) throw Error("Subscription has ended.");
            auto it = std::find_if(subscriptions.begin(), subscriptions.end(), [&](const Sub& other) {
                return sameObject(other) && other.begin == sub.begin && other.end == sub.end;
            });
            if (it == subscriptions.end()) subscriptions.push_back(std::move(sub));
            else for (int v : sub.vars) {
                if (std::find(it->vars.begin(), it->vars.end(), v) == it->vars.end()) it->vars.push_back(v);
            }
        }
        status(out, cmd);
        out.append(w);
    } else {
        throw Error("TraCI command " + std::to_string(cmd) + " is not implemented by psim2");
    }
}

Writer TraciSession::dispatch(Reader commands) {
    if (closed || !commands.left() || commands.left() > maxMessage - 4) throw Error("Invalid TraCI request");
    Writer reply;
    while (commands.left() && !closed) {
        auto body = commands.command();
        const int cmd = body.byte();
        try {
            command(cmd, body, reply);
        } catch (const Error& e) {
            if (!s.opt.embedded) {
                std::fprintf(stderr, "Error: Answered with error to command 0x%02x: %s\n",
                             static_cast<unsigned>(cmd), e.what());
            }
            status(reply, cmd, tc::RTYPE_ERR, e.what());
        }
    }
    return reply;
}

void TraciSession::serve(int fd) {
    while (!closed) {
        uint8_t header[4];
        if (!receive(fd, header, 4, true)) break;
        const int size = Reader(header, 4).integer();
        if (size <= 4 || size > maxMessage) throw Error("Invalid TraCI message size");
        wire::Bytes packet(static_cast<size_t>(size - 4));
        receive(fd, packet.data(), packet.size());
        Writer reply = dispatch(Reader(packet));
        transmit(fd, reply);
    }
}

void runTraci(Sim& s) {
    Socket server(s.opt.listenFd >= 0 ? s.opt.listenFd : socket(AF_INET, SOCK_STREAM, 0));
    if (server.fd < 0) throw socketError("TraCI socket");
    const int one = 1;
    if (s.opt.listenFd < 0) {
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(s.opt.remotePort));
        const auto endpoint = "TraCI listen on 127.0.0.1:" + std::to_string(s.opt.remotePort);
#ifdef __APPLE__
        // Darwin allows SO_REUSEADDR on a specific address over a reserved wildcard.
        // The reservation never listens. Keep it until the loopback bind is complete.
        Socket reserved(socket(AF_INET, SOCK_STREAM, 0));
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
        if (reserved.fd < 0 || setsockopt(reserved.fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) ||
            bind(reserved.fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr))) {
            throw socketError(endpoint);
        }
#endif
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        if (setsockopt(server.fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) ||
            bind(server.fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) || listen(server.fd, 1)) {
            throw socketError(endpoint);
        }
    }
    int fd;
    do { fd = accept(server.fd, nullptr, nullptr); } while (fd < 0 && errno == EINTR);
    Socket client(fd);
    if (fd < 0) throw socketError("TraCI accept");
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#ifdef SO_NOSIGPIPE
    setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
    s.beginRun();
    // A client that breaks the framing or the connection fails between two commands, where the
    // simulation state is consistent. Finish the requested outputs before reporting it, as sumo does.
    std::string failure;
    try {
        TraciSession(s).serve(fd);
    } catch (const Error& e) {
        failure = e.what();
    } catch (const TransportError& e) {
        failure = e.what();
    }
    s.finishRun();
    if (!failure.empty()) throw std::runtime_error(failure);
}
}  // namespace ps
