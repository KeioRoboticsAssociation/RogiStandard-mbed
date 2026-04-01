#pragma once
#include <units.h>

#include "types/wheel.hpp"

using namespace units::length;
using namespace units::literals;

struct Wheels {
    MotorWheel motor_front;
    MotorWheel motor_rear_left;
    MotorWheel motor_rear_right;
    MeasuringWheel measuring_front;
    MeasuringWheel measuring_rear_left;
    MeasuringWheel measuring_rear_right;
    MeasuringWheel measuring_x;
    MeasuringWheel measuring_y;
};

namespace WheelSettings {
// 機体中心からホイールまでの距離
constexpr meter_t TREAD_RADIUS = 210_mm;
// ホイールの半径
constexpr meter_t WHEEL_RADIUS = 30_mm;

const WheelPositions front{
    .position =
        {
            TREAD_RADIUS,
            0_mm,
            90_deg,
        },
    .radius = WHEEL_RADIUS,
};
const WheelPositions rear_left{
    .position =
        {
            -TREAD_RADIUS / 2.0f,
            TREAD_RADIUS * M_SQRT3 / 2.0f,
            90_deg + 120_deg,
        },
    .radius = WHEEL_RADIUS,
};
const WheelPositions rear_right{
    .position =
        {
            -TREAD_RADIUS / 2.0f,
            -TREAD_RADIUS * M_SQRT3 / 2.0f,
            90_deg + 240_deg,
        },
    .radius = WHEEL_RADIUS,
};
const WheelPositions measuring_x{
    .position =
        {
            0_mm,
            0_mm,
            0_deg,
        },
    .radius = WHEEL_RADIUS,
};
const WheelPositions measuring_y{
    .position =
        {
            0_mm,
            0_mm,
            90_deg,
        },
    .radius = WHEEL_RADIUS,
};
}  // namespace WheelSettings
