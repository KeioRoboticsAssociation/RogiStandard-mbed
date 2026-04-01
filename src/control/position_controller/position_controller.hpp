#pragma once
#include <mbed.h>
#include <units.h>

#include "cmsis_os2.h"
#include "control/motor_controller/motor_controller.hpp"
#include "control/odometry/Iodometry.hpp"
#include "control/position_controller/position_pid_controller.hpp"
#include "types/vector2d/pose2d.hpp"
#include "types/wheel.hpp"

using namespace units::velocity;
using namespace units::literals;

template <int N, int M>
class PositionController {
public:
    PositionController(
        IOdometry<N>& odometry,
        std::array<MotorWheel, M>& motor_wheels,
        PIDGain& pid_gain,
        meters_per_second_t max_speed,
        chrono::microseconds odometry_update_interval = 5ms
    )
        : thread_(osPriorityRealtime),  // 高い優先度で実行
          pid_controller_(pid_gain),
          odometry_(odometry),
          motor_controller_(motor_wheels, max_speed),
          target_position_(0_m, 0_m, 0_rad) {
        ticker_.attach(
            [this]() { this->setExecutionFlag(); }, odometry_update_interval
        );
        thread_.start([this]() { this->execution(); });
    };

    void setCurrentPosition(Pose2D current_position) {
        odometry_.setCurrentPosition(current_position);
    }

    void setTargetPosition(Pose2D target_position) {
        mutex_.lock();
        target_position_ = target_position;
        mutex_.unlock();
    }

    Pose2D getCurrentPosition() { return odometry_.getCurrentPosition(); }

private:
    Ticker ticker_;
    Thread thread_;
    EventFlags execution_flag_;
    static constexpr uint32_t EXECUTION_SIGNAL = 1;

    PositionPIDController pid_controller_;
    IOdometry<N>& odometry_;
    MotorController<M> motor_controller_;

    Mutex mutex_;
    Pose2D target_position_;

    Pose2D getError() {
        mutex_.lock();
        Pose2D target_position = target_position_;
        mutex_.unlock();

        Pose2D current_position = odometry_.getCurrentPosition();

        return target_position - current_position;
    }

    Twist2D getTargetBodyVelocity(Pose2D error) {
        Pose2D result = pid_controller_.calculate(error);
        // 返ってくるのは操作量 = 速度なので型変換
        return Twist2D{
            result.x.value(),
            result.y.value(),
            result.theta.value(),
        };
    }

    void setExecutionFlag() { execution_flag_.set(EXECUTION_SIGNAL); }

    void execution() {
        while (true) {
            // wait_any()はブロッキング
            // thread_のスレッドを停止させてsignalを待つのでビジーウェイトは発生しない
            execution_flag_.wait_any(EXECUTION_SIGNAL);

            odometry_.updatePosition();

            Twist2D target_velocity = getTargetBodyVelocity(getError());
            motor_controller_.setTargetTwist(target_velocity);
        }
    }
};
