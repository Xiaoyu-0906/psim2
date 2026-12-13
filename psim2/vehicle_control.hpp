// Vehicle state controlled between steps. Time lines and mode bits follow
// Eclipse SUMO 1.28.0 MSVehicle::Influencer (EPL-2.0).
#pragma once
#include "common.hpp"
#include <array>
#include <map>

namespace ps {

struct VehicleControl {
    enum SpeedBit {
        SAFE_SPEED = 1, MAX_ACCEL = 2, MAX_DECEL = 4, PRIORITY = 8, RED_LIGHT = 16,
        IGNORE_JUNCTION_LEADER = 32, IGNORE_SPEED_LIMIT = 64
    };
    int speedMode = 31;
    int laneMode = 1621;
    Time speedBegin = 0, speedEnd = -1, laneEnd = -1;
    double speedFrom = 0, speedTo = 0;
    int targetLane = -1;
    std::array<int,4> color{255,255,0,255};
    std::map<std::string,std::string> parameters;
    int privateType = -1;
    bool privateRoute = false;
    bool privateStopFields = false;

    // MSVehicle::Influencer::considerSpeedLimit: clearing the safe speed bit
    // also lifts the speed limit, as does the explicit bit 6.
    bool considerSpeedLimit() const {
        return !(speedMode & IGNORE_SPEED_LIMIT) && (speedMode & SAFE_SPEED);
    }

    double speed(Time now, double original, double safe, double minimum, double maximum) const {
        if (now < speedBegin || now > speedEnd) return original;
        // The command applies to the step about to run, including its end time.
        const double part = std::min(1., double(now - speedBegin + DELTA_T) /
            std::max(DELTA_T, speedEnd - speedBegin));
        double result = speedFrom - (speedFrom - speedTo) * part;
        if (speedMode & SAFE_SPEED) result = std::min(result, safe);
        if (speedMode & MAX_ACCEL) result = std::min(result, maximum);
        if (speedMode & MAX_DECEL) result = std::max(result, minimum);
        return result;
    }

    int laneDecision(Time now, int lane, int count, int state) const {
        const int request = targetLane < 0 || targetLane >= count || now > laneEnd ? 0 :
            targetLane < lane ? LCA_RIGHT : targetLane > lane ? LCA_LEFT : LCA_STAY;
        constexpr int wishes = LCA_WANTS_LANECHANGE | LCA_STAY;
        if (state & wishes) {
            const int shift = state & LCA_STRATEGIC ? 0 : state & LCA_COOPERATIVE ? 2 :
                              state & LCA_SPEEDGAIN ? 4 : state & LCA_KEEPRIGHT ? 6 : 10;
            const int rule = (laneMode >> shift) & 3;
            if (rule == 2) return state;
            if (rule == 0 || (rule == 1 && request && (state & wishes & ~request))) {
                state &= ~(wishes | LCA_URGENT);
                if (!request) state &= ~(LCA_CHANGE_REASONS & ~LCA_TRACI);
            }
        }
        if (!request) return state;
        const int priority = (laneMode >> 8) & 3;
        if (priority == 0 || (priority == 1 && !(state & LCA_OVERLAPPING)))
            state &= ~(LCA_BLOCKED | LCA_OVERLAPPING);
        if (request != LCA_STAY && priority != 3) state |= LCA_URGENT;
        return state | LCA_TRACI | request;
    }
};
}  // namespace ps
