#pragma once
#include "driver/encoder.hpp"
#include "duty_pid_controller.hpp"
#include "types/pid_gain.hpp"

class DutyController {
public:
    DutyController()
        : encoder_(nullptr),
          pid_controller_(),
          target_rps_(0.0f),
          last_rotation_(0.0f),
          last_duty_(0.0f) {}

    DutyController(Encoder* encoder, PIDGain pid_gain)
        : encoder_(encoder),
          pid_controller_(pid_gain),
          target_rps_(0.0f),
          last_rotation_(0.0f),
          last_duty_(0.0f) {}

    // 各車輪の速度比率を乱す可能性があるため、デューティ比の上限・下限の制限は上位クラスで行う
    // rpsからduty比への変換を行わずにpidしているのでゲインの調整が面倒かもしれない
    // duty比ごとの回転速度を計測、変換式を求めてそれを適用してからpidに入れるほうが良いかも
    float updateDuty() {
        float current_rps = getCurrentRps();
        float output = pid_controller_.calculate(target_rps_ - current_rps);
        float duty = last_duty_ + output / pid_controller_.getFrequency();

        last_duty_ = duty;

        return duty;
    }

    void setTargetRps(float target_rps) { target_rps_ = target_rps; }

    float getCurrentRps() {
        float current_rotation = encoder_->getRotations();
        float current_rps = (current_rotation - last_rotation_) *
                            pid_controller_.getFrequency();

        last_rotation_ = current_rotation;

        return current_rps;
    }

private:
    Encoder* encoder_;
    DutyPIDController pid_controller_;
    float target_rps_;
    float last_rotation_;
    float last_duty_;
};
