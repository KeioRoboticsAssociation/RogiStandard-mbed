#pragma once
#include <mbed.h>
#include <units.h>

#include <cmath>

using namespace units::angle;
using namespace units::literals;

class Servo {
public:
    Servo(
        PinName pwm_pin,
        chrono::microseconds min_pulse_width,
        chrono::microseconds max_pulse_width,
        chrono::milliseconds pwm_period = 20ms
    )
        : pwm_(pwm_pin),
          min_pulse_width_(min_pulse_width),
          max_pulse_width_(max_pulse_width) {
        pwm_.period_ms(pwm_period.count());
    }

    // @param pulse_width chrono::microseconds 目標のパルス幅[us]。
    void setPulseWidth(chrono::microseconds pulse_width) {
        assert(
            min_pulse_width_ <= pulse_width && pulse_width <= max_pulse_width_
        );
        pwm_.pulsewidth_us(pulse_width.count());
    }

    // @param angles Radian 目標の角度
    void setAngles(radian_t angles) {
        assert(-90_deg <= angles && angles <= 90_deg);

        chrono::microseconds pulse_range = max_pulse_width_ - min_pulse_width_;
        float offset_pulse_width_float = degree_t(angles + 90_deg).value() *
                                         (float)pulse_range.count() / 180.f;
        int offset_pulse_width =
            static_cast<int>(std::round(offset_pulse_width_float));

        chrono::microseconds pulse_width =
            min_pulse_width_ + chrono::microseconds(offset_pulse_width);

        setPulseWidth(pulse_width);
    }

private:
    PwmOut pwm_;
    chrono::microseconds min_pulse_width_;
    chrono::microseconds max_pulse_width_;
};
