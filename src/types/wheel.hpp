#pragma once
#include <units.h>

#include "driver/dc_motor.hpp"
#include "driver/encoder.hpp"
#include "pid_gain.hpp"
#include "types/vector2d/pose2d.hpp"

using namespace units::length;

struct WheelPositions {
    Pose2D position;
    // ホイール半径
    meter_t radius;
};

struct MeasuringWheel {
    const WheelPositions positions;
    Encoder* encoder;
};

struct MotorWheel {
    const WheelPositions positions;
    Encoder* encoder;
    DCMotor* dc_motor;
    PIDGain pid_gain;
};
