// Exercise the C entry points without Python. The caller owns all snapshots.
#include "../experimental/inprocess/psim2.h"
#include "traci_codec.hpp"

#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <future>
#include <iterator>
#include <limits>

namespace {
using namespace ps;

void require(bool ok, const char* text) {
    if (!ok) throw std::runtime_error(text);
}
void check(const char* error) {
    if (error) throw std::runtime_error(error);
}
void send(int cmd, const wire::Writer& payload) {
    wire::Writer packet;
    packet.command(cmd, payload);
    const uint8_t* data = nullptr;
    size_t size = 0;
    check(psim2_exchange(packet.data.data(), packet.data.size(), &data, &size));
    wire::Reader response(data, size);
    auto status = response.command();
    require(status.byte() == cmd && status.byte() == tc::RTYPE_OK && status.string().empty(), "TraCI command failed");
    status.end();
    if (cmd == tc::CMD_SIMSTEP) require(response.integer() == 0, "unexpected subscriptions");
    response.end();
}
void advance(double seconds) {
    wire::Writer body;
    body.real(seconds);
    send(tc::CMD_SIMSTEP, body);
}
void checkpoint(int operation, const std::string& file) {
    wire::Writer body;
    body.byte(operation);
    body.string("");
    body.typedString(file);
    send(tc::CMD_SET_SIM_VARIABLE, body);
}
uint64_t read64(wire::Reader& in) {
    const auto hi = uint32_t(in.integer());
    return (uint64_t(hi) << 32) | uint32_t(in.integer());
}
struct Frame {
    uint64_t epoch;
    wire::Bytes rows;
};
Frame frame(uint64_t time, uint64_t revision, const double* bounds = nullptr) {
    const uint8_t* bytes = nullptr;
    size_t size = 0;
    if (bounds) check(psim2_vehicle_frame_ex(bounds, &bytes, &size));
    else check(psim2_vehicle_frame(&bytes, &size));
    wire::Reader in(bytes, size);
    require(read64(in) == time && read64(in) == revision, "wrong snapshot clock");
    Frame f{read64(in), {}};
    const int n = in.count();
    require(f.epoch && (n > 0) == (time > 0), "unexpected visible vehicle count");
    f.rows.assign(bytes + size - in.left(), bytes + size);
    for (int i = 0; i < n; ++i) {
        require(in.integer() >= 0, "invalid slot");
        read64(in);
        for (int field = 0; field < 5; ++field) in.real();
        const int id = in.count(), lane = in.count(), type = in.count();
        require(id && lane && type, "missing grid labels");
        in.take(size_t(id) + lane + type);
    }
    in.end();
    return f;
}
void receipt(const char* json, const char* status) {
    require(json && std::string(json).find(std::string("\"status\":\"") + status + "\"") != std::string::npos,
            "unexpected publication receipt");
}
void makeNetwork(const char* scene, const std::string& target) {
    std::ifstream input(scene);
    std::ofstream out(target);
    bool copying = false;
    for (std::string row; std::getline(input, row);) {
        if (row.rfind("ROUTE ", 0) == 0) break;
        if (row.rfind("NETVERSION ", 0) == 0) copying = true;
        if (!copying) continue;
        out << row << '\n';
        if (row.rfind("NETVERSION ", 0) == 0)
            out << "EDGE spare normal u v -1 -\n"
                   "LANE spare_0 spare 0 10 10 3.2 8589934591 8589934591 8589934591 0,700;10,700\n";
        if (row.rfind("JUNC A0 ", 0) == 0)
            out << "JUNC u dead_end - -\nJUNC v dead_end spare_0 -\n";
    }
    out.close();
    require(copying && out, "candidate creation failed");
}
}  // namespace

int main(int argc, char** argv) try {
    require(argc == 3, "pass grid3x3/scene.psim2 and a private output directory");
    const std::string prefix = std::string(argv[2]) + "/";
    const std::string cut = prefix + "cut.xml.gz", network = prefix + "spare.network";
    makeNetwork(argv[1], network);
    const char* args[] = {argv[1], "--sumo-mode", "--threads", "4", "--parallel-min-vehicles", "0",
                          "--summary-period", "0", "--out", prefix.c_str()};
    uint64_t epoch = 0;
    for (int trial = 0; trial < 6; ++trial) {
        check(psim2_start(int(std::size(args)), args));
        const auto initial = frame(0, 0);
        require(initial.epoch != epoch, "recycled observer epoch");
        auto blocked = std::async(std::launch::async, [] {
            long long n = -1;
            uint64_t ticket = 0;
            if (!psim2_reserve_network(&ticket)) return false;
            if (!psim2_discard_network_preparation()) return false;
            for (int i = 0; i < 20; ++i) {
                if (!psim2_network_revision(&n)) return false;
            }
            return true;
        });
        uint64_t obsolete = 0, ticket = 0;
        check(psim2_reserve_network(&obsolete));
        check(psim2_discard_network_preparation());
        check(psim2_discard_network_preparation());
        check(psim2_reserve_network(&ticket));
        check(psim2_build_network(obsolete, "superseded"));
        auto staged = std::async(std::launch::async, [ticket, network] {
            check(psim2_build_network(ticket, network.c_str()));
        });
        advance(28);
        require(blocked.get(), "non-owner read the session");
        staged.get();
        check(psim2_drop_network(obsolete));
        const auto before = frame(28000, 0);
        const double grid[] = {-5., -5., 410., 410.};
        require(frame(28000, 0, grid).rows == before.rows, "clipped grid differs");
        const double invalid[] = {10., 0., 0., 5.};
        const uint8_t* data = nullptr;
        size_t length = 0;
        require(psim2_vehicle_frame_ex(invalid, &data, &length) != nullptr, "inverted bounds accepted");
        checkpoint(tc::CMD_SAVE_SIMSTATE, cut);
        const char* r = nullptr;
        check(psim2_publish_network_ex(network.c_str(), "", 0, 1, 1, 10, 0, &r));
        receipt(r, "preview");
        require(std::string(r).find("\"preloaded\":true") != std::string::npos, "missed background graph");
        check(psim2_publish_network_ex(network.c_str(), "", 0, 0, 1, 10, 0, &r));
        receipt(r, "published");
        require(before.rows == frame(28000, 1).rows, "detached road displaced traffic");
        check(psim2_publish_network("absent", "", 0, 0, 1, 10, &r));
        receipt(r, "rejected");
        const char* ids[] = {"spare_0", "A1B1_0"};
        const char* allow[] = {"none", "passenger,bus"};
        check(psim2_lane_permissions(1, 0, 2, ids, allow, &r));
        receipt(r, "published");
        const double speeds[] = {3, 6};
        check(psim2_lane_limits(2, 0, 2, ids, speeds, &r));
        receipt(r, "published");
        advance(34);
        frame(34000, 3);
        check(psim2_restore_lane_overrides(3, 1, 2, ids, &r));
        receipt(r, "preview");
        frame(34000, 3);
        check(psim2_restore_lane_overrides(2, 0, 2, ids, &r));
        receipt(r, "rejected");
        check(psim2_restore_lane_overrides(3, 0, 2, ids, &r));
        receipt(r, "published");
        frame(34000, 4);
        require(psim2_lane_rules(4, 0, 2, ids, speeds, nullptr, &r), "missing class list accepted");
        require(psim2_lane_rules(4, 0, 2, ids, nullptr, allow, &r), "missing speeds accepted");
        check(psim2_lane_rules(4, 1, 2, ids, speeds, allow, &r));
        receipt(r, "preview");
        frame(34000, 4);
        check(psim2_lane_rules(4, 0, 2, ids, speeds, allow, &r));
        receipt(r, "published");
        frame(34000, 5);
        check(psim2_publish_network_policy(network.c_str(), "", 5, 1, 1, 10, 1, 1, &r));
        receipt(r, "preview");
        const auto stable = frame(34000, 5);
        const double xy[] = {0.5, -1.25}, zero[] = {0, 0};
        const double invalidXY[] = {std::numeric_limits<double>::quiet_NaN(), 0};
        const char* nullID[] = {nullptr};
        require(psim2_lane_offsets(5, 1, 1, nullptr, xy, 2, &r), "missing lane IDs accepted");
        require(psim2_lane_offsets(5, 1, 1, ids, nullptr, 2, &r), "missing displacements accepted");
        require(psim2_lane_offsets(5, 1, 1, nullID, xy, 2, &r), "null lane ID accepted");
        require(psim2_lane_offsets(5, 1, 1, ids, xy, 2, nullptr), "missing receipt accepted");
        require(psim2_lane_offsets(5, 2, 1, ids, xy, 2, &r), "invalid preview accepted");
        require(psim2_lane_offsets(5, 1, 1, ids, xy, invalidXY[0], &r), "NaN displacement bound accepted");
        check(psim2_lane_offsets(5, 0, 1, ids, invalidXY, 2, &r));
        receipt(r, "rejected");
        check(psim2_lane_offsets(5, 1, 1, ids, xy, 1.5, &r));
        receipt(r, "preview");
        require(stable.rows == frame(34000, 5).rows, "offset preview displaced traffic");
        check(psim2_lane_offsets(5, 0, 1, ids, xy, 1.5, &r));
        receipt(r, "published");
        check(psim2_lane_offsets(5, 0, 1, ids, zero, 2, &r));
        receipt(r, "rejected");
        const auto moved = prefix + "shifted.xml.gz";
        checkpoint(tc::CMD_SAVE_SIMSTATE, moved);
        check(psim2_lane_offsets(6, 0, 1, ids, zero, 2, &r));
        receipt(r, "published");
        require(stable.rows == frame(34000, 7).rows, "detached lane changed traffic");
        checkpoint(tc::CMD_LOAD_SIMSTATE, moved);
        require(stable.rows == frame(34000, 6).rows, "offset checkpoint changed traffic");
        check(psim2_lane_offsets(6, 0, 1, ids, zero, 1.25, &r));
        receipt(r, "rejected");
        check(psim2_lane_offsets(6, 0, 1, ids, zero, 2, &r));
        receipt(r, "published");
        frame(34000, 7);
        const size_t sizes[] = {3}, reset[] = {0};
        const double curve[] = {0, 700, 5, 702, 10, 700};
        require(psim2_lane_shapes(7, 0, 1, ids, nullptr, 3, curve, 2, &r), "missing point counts accepted");
        require(psim2_lane_shapes(7, 0, 1, ids, sizes, 3, nullptr, 2, &r), "missing points accepted");
        require(psim2_lane_shapes(7, 0, 1, ids, sizes, 2, curve, 2, &r), "short curve buffer accepted");
        require(psim2_lane_shapes(7, 0, 1, ids, reset, 3, curve, 2, &r), "surplus points accepted");
        check(psim2_lane_shapes(7, 1, 1, ids, sizes, 3, curve, 2, &r));
        receipt(r, "preview");
        check(psim2_lane_shapes(7, 0, 1, ids, sizes, 3, curve, 2, &r));
        receipt(r, "published");
        check(psim2_lane_shapes(8, 0, 1, ids, reset, 0, nullptr, 1.5, &r));
        receipt(r, "rejected");
        check(psim2_lane_shapes(8, 0, 1, ids, reset, 0, nullptr, 2, &r));
        receipt(r, "published");
        require(frame(34000, 9).rows == stable.rows, "curve on spare road changed traffic");
        checkpoint(tc::CMD_LOAD_SIMSTATE, cut);
        const auto restored = frame(28000, 0);
        require(restored.epoch != before.epoch && restored.rows == before.rows, "rewind mismatch");
        epoch = restored.epoch;
        check(psim2_reserve_network(&ticket));
        require(psim2_build_network(ticket, argv[1]) != nullptr, "accepted demand in an isolated graph");
        frame(28000, 0);
        check(psim2_reserve_network(&ticket));
        check(psim2_finish());
        check(psim2_build_network(ticket, "expired ticket"));
        long long revision = -1;
        require(psim2_network_revision(&revision) != nullptr, "closed session remained visible");
    }
    std::cout << "6 embedded runs, owner checks, road edits, frames and resets passed\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    psim2_finish();
    return 1;
}
