#pragma once
#include <units.h>

using namespace units::velocity;
using namespace units::angular_velocity;

class Twist2D {
public:
    meters_per_second_t x;
    meters_per_second_t y;
    radians_per_second_t theta;

    Twist2D() = default;
    Twist2D(float x, float y, float theta) : x(x), y(y), theta(theta) {}
    Twist2D(double x, double y, double theta) : x(x), y(y), theta(theta) {}
    Twist2D(
        meters_per_second_t x, meters_per_second_t y, radians_per_second_t theta
    )
        : x(x),
          y(y),
          theta(theta) {}
};

inline Twist2D operator+(const Twist2D& lhs, const Twist2D& rhs) {
    return Twist2D(lhs.x + rhs.x, lhs.y + rhs.y, lhs.theta + rhs.theta);
}
inline Twist2D operator-(const Twist2D& lhs, const Twist2D& rhs) {
    return Twist2D(lhs.x - rhs.x, lhs.y - rhs.y, lhs.theta - rhs.theta);
}
inline Twist2D operator*(const Twist2D& lhs, const float& rhs) {
    return Twist2D(lhs.x * rhs, lhs.y * rhs, lhs.theta * rhs);
}
inline Twist2D operator/(const Twist2D& lhs, const float& rhs) {
    return Twist2D(lhs.x / rhs, lhs.y / rhs, lhs.theta / rhs);
}
inline bool operator==(const Twist2D& lhs, const Twist2D& rhs) {
    return lhs.x == rhs.x && lhs.y == rhs.y && lhs.theta == rhs.theta;
}
inline bool operator!=(const Twist2D& lhs, const Twist2D& rhs) {
    return lhs.x != rhs.x || lhs.y != rhs.y || lhs.theta != rhs.theta;
}
