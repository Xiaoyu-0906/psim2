// Exercise the C entry points without Python. The caller owns all snapshots.
#include "../experimental/inprocess/psim2.h"
#include "traci_codec.hpp"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <future>
#include <iterator>
#include <limits>
#include <utility>
#include <vector>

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
// A single packet can contain read-only lane commands followed by a
// rewind to the same clock and map version. Inspect the entire packet.
void inspectMap(const std::string& rewind) {
    wire::Writer packet;
    for (int field : {tc::VAR_LENGTH, tc::VAR_SHAPE}) {
        wire::Writer request;
        request.byte(field);
        request.string("A1B1_0");
        packet.command(tc::CMD_GET_LANE_VARIABLE, request);
    }
    if (!rewind.empty()) {
        wire::Writer load;
        load.byte(tc::CMD_LOAD_SIMSTATE);
        load.string("");
        load.typedString(rewind);
        packet.command(tc::CMD_SET_SIM_VARIABLE, load);
    }
    const uint8_t* data = nullptr;
    size_t size = 0;
    check(psim2_exchange(packet.data.data(), packet.data.size(), &data, &size));
    wire::Reader reply(data, size);
    for (int i = 0; i < (rewind.empty() ? 2 : 3); ++i) {
        auto status = reply.command();
        const auto cmd = i == 2 ? tc::CMD_SET_SIM_VARIABLE : tc::CMD_GET_LANE_VARIABLE;
        require(status.byte() == cmd && status.byte() == tc::RTYPE_OK, "map packet failed");
        if (i < 2) require(reply.command().byte() == cmd + 0x10, "no lane response");
    }
    reply.end();
}
uint64_t read64(wire::Reader& in) {
    const auto hi = uint32_t(in.integer());
    return (uint64_t(hi) << 32) | uint32_t(in.integer());
}
struct Frame {
    uint64_t epoch;
    wire::Bytes rows;
};
Frame frame(uint64_t time, uint64_t revision, const double* bounds = nullptr, int expected = -1) {
    const uint8_t* bytes = nullptr;
    size_t size = 0;
    if (bounds) check(psim2_vehicle_frame_ex(bounds, &bytes, &size));
    else check(psim2_vehicle_frame(&bytes, &size));
    wire::Reader in(bytes, size);
    require(read64(in) == time && read64(in) == revision, "wrong snapshot clock");
    Frame f{read64(in), {}};
    const int n = in.count();
    require(f.epoch && (expected >= 0 ? n == expected : (n > 0) == (time > 0)), "unexpected visible vehicle count");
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

// Every lane has its own leader chain. Two separate groups exceed
// the displacement bound in the rejected version. The first error,
// partial counts, later success and continued traffic must all agree.
void checkQueueMigration(const std::string& prefix) {
    constexpr int roads = 64, perRoad = 20, count = roads * perRoad;
    const std::string scene = prefix + "queues.psim2";
    const std::string moved = prefix + "move.network", invalid = prefix + "too-far.network";
    auto write = [&](const std::string& name, int shift) {
        std::ofstream out(name);
        if (!shift) out << "STEP 1\nTYPE car passenger length=5 sigma=0\n";
        out << "NETVERSION 1 20\nNOINTERNAL 1\n";
        for (int i = 0; i < roads; ++i) {
            const auto edge = "e" + std::to_string(i);
            const int y = 20 * i + (shift > 1 && (i == 5 || i == 52) ? 4 : std::min(shift, 1));
            out << "EDGE " << edge << " normal x" << i << " y" << i << " -1 -\n"
                << "LANE " << edge << "_0 " << edge << " 0 10 400 3.2 8589934591 8589934591 8589934591 0,"
                << y << ";400," << y << '\n';
        }
        for (int i = 0; i < roads; ++i) {
            out << "JUNC x" << i << " dead_end - -\nJUNC y" << i << " dead_end e" << i << "_0 -\n";
        }
        if (!shift) {
            for (int i = 0; i < roads; ++i) out << "ROUTE r" << i << " e" << i << '\n';
            for (int i = 0; i < count; ++i)
                out << "VEH v" << i << " car r" << i / perRoad << " 0 0 0 " << 10 + i % perRoad * 14
                    << " max - current current\n";
        }
        out.close();
        require(bool(out), "could not write queue input");
    };
    write(scene, 0);
    write(moved, 1);
    write(invalid, 2);
    auto run = [&](const char* workers) {
        const char* args[] = {scene.c_str(), "--sumo-mode", "--threads", workers, "--out", prefix.c_str()};
        check(psim2_start(int(std::size(args)), args));
        advance(2);
        const auto before = frame(2000, 0, nullptr, count);
        const char* result = nullptr;
        check(psim2_publish_network_policy(invalid.c_str(), "", 0, 0, 1, 2, 0, 1, &result));
        receipt(result, "rejected");
        std::string replies(result);
        require(replies.find("head displacement exceeds") != std::string::npos &&
                replies.find("v119\"") != std::string::npos, "incorrect first rejected vehicle");
        require(before.rows == frame(2000, 0, nullptr, count).rows, "failed edit changed traffic");
        const auto checkpointFile = prefix + "queues.xml.gz";
        checkpoint(tc::CMD_SAVE_SIMSTATE, checkpointFile);
        checkpoint(tc::CMD_LOAD_SIMSTATE, checkpointFile);
        uint64_t ticket = 0;
        check(psim2_reserve_network(&ticket));
        check(psim2_build_network(ticket, moved.c_str()));
        check(psim2_publish_network_policy(moved.c_str(), "", 0, 1, 1, 2, 0, 1, &result));
        receipt(result, "preview");
        replies += result;
        const auto observed = frame(2000, 0, nullptr, count);
        require(observed.epoch != before.epoch && observed.rows == before.rows, "initial view after rewind");
        check(psim2_publish_network_policy(moved.c_str(), "", 0, 0, 1, 2, 0, 1, &result));
        receipt(result, "published");
        require(std::string(result).find("\"preloaded\":true") != std::string::npos, "first frame lost preview");
        replies += result;
        require(std::string(result).find("\"changedHeadCount\":1280") != std::string::npos, "incomplete queue");
        advance(4);
        const auto after = frame(4000, 1, nullptr, count);
        wire::Reader first(after.rows);
        require(first.integer() >= 0 && read64(first) == 1, "first projection lost its segment");
        check(psim2_finish());
        return std::make_pair(replies, after.rows);
    };
    const auto serial = run("1");
    require(serial == run("6"), "migration depends on worker count");
}

// Exercise the query, admission and event APIs without a Python client.
// Two edits displace and reinsert every vehicle, overflowing the bounded
// history. Even same-step reentries must remain distinct observations.
void checkRoadWork(const std::string& prefix) {
    constexpr int count = 1100;
    const auto scene = prefix + "city.psim2", first = prefix + "city.network", second = prefix + "next.network";
    std::vector<std::string> edges, ids;
    for (int i = 0; i < count; ++i) {
        edges.push_back("edge" + std::to_string(i));
        ids.push_back("driver" + std::to_string(i));
    }
    for (const auto& name : {scene, first, second}) {
        std::ofstream out(name);
        if (name == scene) out << "STEP 1\nTYPE car passenger length=5 sigma=0\n";
        out << "NETVERSION 1 20\nNOINTERNAL 1\n";
        for (int i = 0; i < count; ++i) {
            const auto& edge = edges[i];
            const int y = 8 * i + (name == second);
            out << "EDGE " << edge << " normal x" << i << " y" << i << " -1 -\n"
                << "LANE " << edge << "_0 " << edge << " 0 10 400 3.2 8589934591 8589934591 8589934591 0,"
                << y << ";400," << y << '\n';
        }
        for (int i = 0; i < count; ++i)
            out << "JUNC x" << i << " dead_end - -\nJUNC y" << i << " dead_end " << edges[i] << "_0 -\n";
        out.close();
        require(bool(out), "failed to prepare city");
    }
    std::vector<psim2_trip> trips(count);
    for (int i = 0; i < count; ++i) {
        auto& row = trips[i];
        row.kind = PSIM2_DRIVE;
        row.id = ids[i].c_str();
        row.type = "car";
        row.origin = row.destination = edges[i].c_str();
        row.depart_ms = -1;
        row.origin_pos = 25.;
        row.destination_pos = 390.;
    }
    auto run = [&](const char* workers) {
        const char* args[] = {scene.c_str(), "--sumo-mode", "--threads", workers, "--out", prefix.c_str()};
        check(psim2_start(int(std::size(args)), args));
        const char* result = nullptr;
        auto publish = [&](const std::string& road, int version) {
            check(psim2_publish_network_policy(road.c_str(), "", version, 0, 1, 10., 0, 2, &result));
            receipt(result, "published");
        };
        publish(first, 0);
        int64_t time;
        long long revision;
        uint64_t epoch;
        check(psim2_mobility_clock(&time, &revision, &epoch));
        require(!time && revision == 1 && epoch, "invalid initial clock");
        check(psim2_road_work_state(0, &result));
        const std::string originalStatus(result);
        require(originalStatus.find("lastAccess") == std::string::npos, "default status includes counters");
        check(psim2_road_work_state_ex(0, &result));
        require(originalStatus == result, "legacy road status changed");
        check(psim2_road_work_state_ex(3, &result));
        require(std::string(result).find("\"lastAccess\":null") != std::string::npos &&
                std::string(result).find("\"roadKeys\":{") != std::string::npos, "missing road diagnostics");
        require(psim2_road_work_state(2, &result) && psim2_road_work_state_ex(4, &result) &&
                psim2_road_work_state_ex(1, nullptr), "accepted invalid road status arguments");
        require(psim2_plan_routes(0, count, trips.data(), &result), "accepted obsolete query");
        check(psim2_plan_routes(1, count, trips.data(), &result));
        require(std::string(result).find("\"queries\":1100") != std::string::npos, "missing route jobs");
        check(psim2_mobility_frame(6, &result));
        require(std::string(result).find("\"vehicles\":[]") != std::string::npos, "route query spawned actors");
        check(psim2_submit_trips(1, count, trips.data(), &result));
        require(std::string(result).find("\"slot\":1099") != std::string::npos, "incomplete demand");
        advance(1);
        frame(1000, 1, nullptr, count);
        publish(second, 1);
        advance(2);
        frame(2000, 2, nullptr, count);
        publish(first, 2);
        advance(3);
        const auto visible = frame(3000, 3, nullptr, count);
        check(psim2_transfer_events(0, epoch, &result));
        const std::string events(result);
        require(events.find("\"latest\":4400,\"missed\":304") != std::string::npos &&
                events.find("\"sequence\":305,") != std::string::npos &&
                events.find("\"sequence\":4400,") != std::string::npos, "incorrect transfer overrun");
        check(psim2_transfer_events(4400, epoch, &result));
        require(std::string(result).find("\"missed\":0,\"events\":[]") != std::string::npos, "replayed event");
        check(psim2_mobility_frame(25, &result));
        require(std::string(result).find("\"lampHints\":") != std::string::npos, "missing context");
        const int picked[] = {1099, 5};
        check(psim2_mobility_details(3000, 3, epoch, 9, 2, picked, 0, nullptr, &result));
        const std::string selected(result);
        require(selected.find("\"id\":\"driver1099\"") < selected.find("\"id\":\"driver5\"") &&
                selected.find("\"id\":\"driver5\"") != std::string::npos &&
                selected.find("\"id\":\"driver6\"") == std::string::npos, "wrong detail order");
        require(psim2_mobility_details(3000, 3, epoch, 9, 1, nullptr, 0, nullptr, &result),
                "accepted missing selected slots");
        require(psim2_mobility_details(3000, 2, epoch, 9, 2, picked, 0, nullptr, &result),
                "accepted stale detail revision");
        require(psim2_mobility_details(3000, 3, epoch, 9, 2, picked, SIZE_MAX, picked, &result),
                "accepted excess detail count");
        check(psim2_finish());
        return std::make_pair(visible.rows, events.substr(events.find("\"latest\"")));
    };
    const auto serial = run("1");
    require(serial == run("6"), "parallel road-work events or positions differ");
}

// Exercise worker-side visibility and variable-length encoding in
// native sanitizer builds, without any Python adapter or timing assumptions.
void checkLargeFrame(const std::string& prefix) {
    constexpr int count = 1280;
    const auto file = prefix + "dense.psim2", cut = prefix + "dense.xml.gz";
    std::ofstream out(file);
    out << "STEP 1\nTYPE car passenger length=5 sigma=0\nNETVERSION 1 20\nNOINTERNAL 1\n"
           "EDGE a normal x y -1 -\n"
           "LANE a_0 a 0 10 20000 3.2 8589934591 8589934591 8589934591 0,0;20000,0\n"
           "JUNC x dead_end - -\nJUNC y dead_end a_0 -\nROUTE r a\n";
    for (int i = 0; i < count; ++i)
        out << "VEH vehicle" << i << " car r 0 0 0 " << 10 + i * 14 << " max - current current\n";
    out.close();
    require(bool(out), "could not create dense frame input");
    const char* args[] = {file.c_str(), "--sumo-mode", "--threads", "6", "--out", prefix.c_str()};
    check(psim2_start(int(std::size(args)), args));
    advance(2);
    const double flat[] = {0, -0.5, 20000, 0.5}, shifted[] = {0, 1.5, 20000, 2.5};
    const auto base = frame(2000, 0, nullptr, count);
    require(frame(2000, 0, flat, count).rows == base.rows, "clipped dense frame");
    checkpoint(tc::CMD_SAVE_SIMSTATE, cut);
    const char* ids[] = {"a_0"};
    const char* result = nullptr;
    for (int i = 0; i < 6; ++i) {
        const bool raised = i % 2 == 0;
        const double xy[] = {0, raised ? 2. : 0.};
        frame(2000, i, raised ? flat : shifted, count);
        check(psim2_lane_offsets(i, 0, 1, ids, xy, 2, &result));
        receipt(result, "published");
        frame(2000, i + 1, raised ? flat : shifted, 0);
        const auto visible = frame(2000, i + 1, raised ? shifted : flat, count);
        require(visible.rows == frame(2000, i + 1, nullptr, count).rows, "cached dense coordinates");
    }
    checkpoint(tc::CMD_LOAD_SIMSTATE, cut);
    const auto restored = frame(2000, 0, flat, count);
    require(restored.epoch != base.epoch && restored.rows == base.rows, "dense frame rewind");
    check(psim2_finish());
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
            const uint8_t* result = nullptr;
            size_t size = 0;
            if (!psim2_lane_geometry(0, nullptr, &result, &size)) return false;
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
        const bool rewind = trial % 2 == 1;
        inspectMap(rewind ? cut : "");
        check(psim2_publish_network_ex(network.c_str(), "", 0, 0, 1, 10, 0, &r));
        receipt(r, "published");
        require((std::string(r).find("\"preloaded\":true") != std::string::npos) == !rewind,
                "incorrect preview retention after map query");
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
        const auto reloaded = frame(34000, 6);
        require(stable.rows == reloaded.rows && stable.epoch != reloaded.epoch, "offset checkpoint state");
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
        const char* duplicate[] = {"spare_0", "spare_0"};
        require(psim2_lane_geometry(1, nullptr, &data, &length), "null geometry array accepted");
        require(psim2_lane_geometry(2, duplicate, &data, &length), "duplicate geometry accepted");
        require(psim2_lane_geometry(2, ids, nullptr, &length), "missing geometry result accepted");
        require(psim2_lane_geometry(2, ids, &data, nullptr), "missing geometry length accepted");
        check(psim2_lane_geometry(0, nullptr, &data, &length));
        wire::Reader shape(data, length);
        require(read64(shape) == 34000 && read64(shape) == 8 && read64(shape) == reloaded.epoch &&
                read64(shape) == 1, "geometry clock");
        require(shape.integer() == 1 && shape.string() == "spare_0", "missing active geometry");
        require(shape.real() == 10 && shape.real() > 0 && shape.integer() == 3, "wrong lane dimensions");
        for (double coordinate : curve) require(shape.real() == coordinate, "wrong shape points");
        shape.end();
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
        require(psim2_lane_geometry(0, nullptr, &data, &length), "closed map remained visible");
    }
    checkLargeFrame(prefix);
    checkQueueMigration(prefix);
    checkRoadWork(prefix);
    std::cout << "1100 route queries and 4400 bounded transfer events passed\n";
    std::cout << "64 parallel queues and ordered rejection passed\n";
    std::cout << "6 embedded grid runs and 1280-vehicle parallel frame checks passed\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    psim2_finish();
    return 1;
}
