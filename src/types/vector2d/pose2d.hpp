#pragma once
#include <units.h>

using namespace units::length;
using namespace units::angle;

class Pose2D {
public:
    meter_t x;
    meter_t y;
    radian_t theta;

    Pose2D() = default;
    Pose2D(meter_t x, meter_t y, radian_t theta) : x(x), y(y), theta(theta) {}

    inline void operator+=(const Pose2D& rhs) {
        x += rhs.x;
        y += rhs.y;
        theta += rhs.theta;
    }

    inline void operator-=(const Pose2D& rhs) {
        x -= rhs.x;
        y -= rhs.y;
        theta -= rhs.theta;
    }
};

inline Pose2D operator+(const Pose2D& lhs, const Pose2D& rhs) {
    return Pose2D(lhs.x + rhs.x, lhs.y + rhs.y, lhs.theta + rhs.theta);
}
inline Pose2D operator-(const Pose2D& lhs, const Pose2D& rhs) {
    return Pose2D(lhs.x - rhs.x, lhs.y - rhs.y, lhs.theta - rhs.theta);
}
inline Pose2D operator*(const Pose2D& lhs, const float& rhs) {
    return Pose2D(lhs.x * rhs, lhs.y * rhs, lhs.theta * rhs);
}
inline Pose2D operator/(const Pose2D& lhs, const float& rhs) {
    return Pose2D(lhs.x / rhs, lhs.y / rhs, lhs.theta / rhs);
}
constexpr bool operator==(const Pose2D& lhs, const Pose2D& rhs) {
    return lhs.x == rhs.x && lhs.y == rhs.y && lhs.theta == rhs.theta;
}
constexpr bool operator!=(const Pose2D& lhs, const Pose2D& rhs) {
    return lhs.x != rhs.x || lhs.y != rhs.y || lhs.theta != rhs.theta;
}
