#pragma once
#include <mbed.h>

#include <cmath>

class DCMotor {
public:
    DCMotor(
        PinName pwm_pin,
        PinName dir_pin,
        bool reverse = false,
        float pwm_freq = 16000 /* Hz */
    )
        : pwm_(pwm_pin),
          dir_(dir_pin),
          reverse_(reverse),
          last_duty_(0.0f) {
        // PWM周期を設定
        pwm_.period(1.0 / pwm_freq);
        // デューティ比を初期化
        stop();
    }

    // duty比を設定
    void setDuty(float duty) {
        last_duty_ = duty;

        if (reverse_) {
            // 逆回転の場合はデューティ比を反転
            duty = -duty;
        }

        // デューティ比を設定
        pwm_.write(fabs(duty));
        // 回転方向を設定
        dir_.write(duty > 0 ? FORWARD_DIR_STATE : REVERSE_DIR_STATE);
    }

    // duty比を取得
    float getDuty() const { return last_duty_; }

    void stop() { setDuty(0.0); }

private:
    PwmOut pwm_;
    DigitalOut dir_;
    // 回転方向
    bool reverse_;
    float last_duty_;

    // モータードライバーの仕様に合わせて定義（例：0が正転、1が逆転）
    static constexpr int FORWARD_DIR_STATE = 0;
    static constexpr int REVERSE_DIR_STATE = 1;
};
