#pragma once

#include "types/pid_gain.hpp"

class DutyPIDController {
public:
    DutyPIDController() : gain_({0.0f, 0.0f, 0.0f, 0}) {};

    DutyPIDController(
        PIDGain pid_gain, float min_duty = 0.0f, float max_duty = 1.0f
    )
        : gain_(pid_gain),
          min_duty_(min_duty),
          max_duty_(max_duty) {};

    // 偏差を与えると操作量を返す。
    float calculate(float error) {
        float p_term = error * gain_.kp;
        float i_term = (integral_ + error) * gain_.ki / gain_.frequency;
        float d_term = (error - prev_error_) * gain_.kd * gain_.frequency;

        float output = p_term + i_term + d_term;

        prev_error_ = error;

        // アンチワインドアップ
        // 操作量が上下限を超え、かつ、より出力を飽和させる方向への誤差が与えられた場合、積分値の更新を停止する
        // 参考: https://qiita.com/griffin921/items/aa19944b3947655359d9
        if ((output < min_duty_ && error < 0.0f) ||
            (max_duty_ < output && 0.0f < error)) {
            return output;
        }

        integral_ += error;
        return output;
    };

    void reset_integral() { integral_ = float{}; };

    void setFrequency(int frequency) { gain_.frequency = frequency; };

    int getFrequency() { return gain_.frequency; };

    void setGain(float kp, float ki, float kd) {
        gain_.kp = kp;
        gain_.ki = ki;
        gain_.kd = kd;
    };

    void setGain(PIDGain pid_gain) { gain_ = pid_gain; };

private:
    float integral_ = float{};
    float prev_error_ = float{};
    PIDGain gain_;
    float min_duty_;
    float max_duty_;
};
