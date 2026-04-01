#pragma once

#include "types/pid_gain.hpp"
#include "types/vector2d/pose2d.hpp"

class PositionPIDController {
public:
    PositionPIDController() : gain_({0.0f, 0.0f, 0.0f, 0}) {};
    PositionPIDController(PIDGain pid_gain) : gain_(pid_gain) {};

    // 偏差を与えると操作量を返す。
    Pose2D calculate(Pose2D error) {
        Pose2D output = error * gain_.kp +
                        integral_ * (gain_.ki / gain_.frequency) +
                        (error - prev_error_) * gain_.kd * gain_.frequency;
        prev_error_ = error;
        integral_ += error;

        return output;
    };

    void reset_integral() { integral_ = Pose2D{}; };

    void setFrequency(int frequency) { gain_.frequency = frequency; };

    int getFrequency() { return gain_.frequency; };

    void setGain(float kp, float ki, float kd) {
        gain_.kp = kp;
        gain_.ki = ki;
        gain_.kd = kd;
    };

    void setGain(PIDGain pid_gain) { gain_ = pid_gain; };

private:
    Pose2D integral_ = Pose2D{};
    Pose2D prev_error_ = Pose2D{};
    PIDGain gain_;
};
