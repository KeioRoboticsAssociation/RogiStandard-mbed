#pragma once
#include "control/position_controller/position_controller.hpp"
#include "driver/servo_motor.hpp"
#include "section/Isection.hpp"

using namespace units::literals;

class Section1 : public ISection {
public:
    Section1(
        std::unique_ptr<PositionController<5, 3>>& position_controller,
        Servo& servo,
        Pose2D target_position
    )
        : position_controller_(position_controller),
          servo_(servo),
          target_position_(target_position) {};

    void action() override {
        position_controller_->setTargetPosition(target_position_);

        Timer servo_timer;
        bool is_servo_up = false;

        servo_.setAngles(0_deg);
        servo_timer.start();

        while (!isTargetPositionReached()) {
            if (servo_timer.elapsed_time() >= 1s) {
                // サーボを上下
                if (is_servo_up) {
                    servo_.setAngles(0_deg);
                } else {
                    servo_.setAngles(45_deg);
                }

                is_servo_up = !is_servo_up;
                servo_timer.reset();
            }

            // limit switchやtofなどで壁を検知して自己位置を更新したり

            ThisThread::sleep_for(10ms);
        }
    }

private:
    std::unique_ptr<PositionController<5, 3>>& position_controller_;
    Servo& servo_;
    Pose2D target_position_;

    bool isTargetPositionReached() {
        Pose2D current_position = position_controller_->getCurrentPosition();
        Pose2D error = target_position_ - current_position;

        return (
            (-0.1_m <= error.x && error.x <= 0.1_m) &&
            (-0.1_m <= error.y && error.y <= 0.1_m) &&
            (-5_deg <= error.theta && error.theta <= 5_deg)
        );
    }
};
