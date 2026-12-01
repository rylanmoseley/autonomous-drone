#pragma once
#include <vector>
#include <cstddef>
#include <cstdint>
#include "common_types.h"

struct __attribute__((packed)) Pose {
    double x, y, z;
    double roll, pitch, yaw;
    double timestamp;
    double confidence;
};

struct __attribute__((packed)) FlightCommand {
    double target_x, target_y, target_z;
    double target_yaw;
    bool enable;
    bool estop;
    bool idle{false}; // Leave FCU output alone while waiting in the armed state.
};

struct __attribute__((packed)) Telemetry {
    Pose current_pose;
    int battery_level;
    bool error_state;
};
