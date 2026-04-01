#pragma once
#include <units.h>

#include "control/wheel_matrix.hpp"
#include "duty_controller.hpp"
#include "types/pid_gain.hpp"
#include "types/vector2d/twist2d.hpp"
#include "types/wheel.hpp"

using namespace units::velocity;

// N: 駆動輪の数
template <int N>
class MotorController {
public:
    MotorController(
        array<MotorWheel, N>& motor_wheels,
        meters_per_second_t max_speed,
        float max_duty = 1.0f
    )
        : max_duty_(max_duty) {
        array<WheelPositions, N> wheel_positions;

        for (int i = 0; i < N; i++) {
            wheel_positions[i] = motor_wheels[i].positions;
            DCMotor* dc_motor = motor_wheels[i].dc_motor;
            PIDGain pid_gain = motor_wheels[i].pid_gain;

            dc_motors_[i] = dc_motor;
            duty_controllers_[i] =
                DutyController(motor_wheels[i].encoder, pid_gain);
        }

        wheel_matrix_ = getWheelMatrix<N>(wheel_positions);
    }

    void setTargetTwist(Twist2D target_twist) {
        array<float, N> duty = getTargetMotorDuty(target_twist);
        for (int i = 0; i < N; i++) {
            dc_motors_[i]->setDuty(duty[i]);
        }
    }

private:
    Eigen::Matrix<float, N, 3> wheel_matrix_;
    array<DCMotor*, N> dc_motors_;
    array<DutyController, N> duty_controllers_;
    float max_duty_;

    array<float, N> getTargetMotorDuty(Twist2D target_body_twist) {
        // 単位は[rev/s]
        Eigen::Vector<float, N> target_motor_velocity =
            bodyVelocityToMotorSpeeds(target_body_twist);

        array<float, N> motor_duty;
        float max_motor_duty = max_duty_;

        for (int i = 0; i < N; i++) {
            duty_controllers_[i].setTargetRps(target_motor_velocity(i));
            motor_duty[i] = duty_controllers_[i].updateDuty();

            // max_dutyを超えるduty比がある場合、その最大値で全てのduty比を割って比率を保ったまま減衰。
            if (fabs(motor_duty[i]) > max_motor_duty) {
                max_motor_duty = fabs(motor_duty[i]);
            }
        }

        for (int i = 0; i < N; i++) {
            motor_duty[i] = motor_duty[i] / max_motor_duty;
        }

        return motor_duty;
    }

    Eigen::Vector<float, N> bodyVelocityToMotorSpeeds(const Twist2D velocity) {
        Eigen::Vector<float, 3> velocity_vector;
        velocity_vector << velocity.x.value(), velocity.y.value(),
            velocity.theta.value();

        Eigen::Vector<float, N> motor_speeds = wheel_matrix_ * velocity_vector;

        // 速度が最大速度を超えた場合、減衰させる
        if (motor_speeds.minCoeff() < -1.0f || 1.0f < motor_speeds.maxCoeff()) {
            motor_speeds.col(0) /=
                max(abs(motor_speeds.maxCoeff()), abs(motor_speeds.minCoeff()));
        }

        return motor_speeds;
    }
};
