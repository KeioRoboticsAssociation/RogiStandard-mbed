#pragma once
#include <Eigen/Dense>

#include "control/odometry/Iodometry.hpp"
#include "driver/encoder.hpp"
#include "driver/imu.hpp"
#include "units.h"

using namespace units::literals;

// ヨーだけImuに任せたオドメトリ
template <int N>
class ImuWheelOdometry : public IOdometry<N> {
    static_assert(N > 2, "N must be greater than 2.");

public:
    ImuWheelOdometry(array<MeasuringWheel, N>& measuring_wheels, Imu& imu)
        : imu_(imu),
          position_(0_m, 0_m, 0_rad) {
        array<WheelPositions, N> wheel_positions;
        for (int i = 0; i < N; i++) {
            wheel_positions[i] = measuring_wheels[i].positions;
            encoders_[i] = measuring_wheels[i].encoder;
        }

        wheel_vectors_inv_ = this->getWheelMatrixInv(wheel_positions);
        setCurrentPosition({0_m, 0_m, 0_deg});
        last_encoder_counts_.fill(0);
    }

    Pose2D getCurrentPosition() override {
        mutex_.lock();
        Pose2D position = position_;
        mutex_.unlock();

        return position;
    }

    void setCurrentPosition(Pose2D current_position) override {
        mutex_.lock();
        position_ = current_position;

        // ヨーはcurrent_position.thetaを0として計算
        imu_.resetYaw();
        yaw_offset_ = current_position.theta.value();
        mutex_.unlock();
    }

    void updatePosition() override {
        array<int, N> encoder_counts;
        for (int i = 0; i < N; i++) {
            encoder_counts[i] = encoders_[i]->getCount();
        }

        Eigen::Vector<float, N> encoder_rotations;
        for (int i = 0; i < N; i++) {
            float encoder_rotation = encoders_[i]->countToRotations(
                encoder_counts[i] - last_encoder_counts_[i]
            );
            last_encoder_counts_[i] = encoder_counts[i];

            encoder_rotations(i) = encoder_rotation;
        }

        Eigen::Vector3f wheel_delta = wheel_vectors_inv_ * encoder_rotations;
        float delta_x = wheel_delta(0);
        float delta_y = wheel_delta(1);
        float delta_theta =
            imu_.getYaw() + yaw_offset_ - position_.theta.value();

        // ロボット座標系からフィールド座標系へ座標変換(中点法を使用)
        float theta = position_.theta.value();
        float delta_x_abs = delta_x * cos(theta + delta_theta / 2) -
                            delta_y * sin(theta + delta_theta / 2);
        float delta_y_abs = delta_x * sin(theta + delta_theta / 2) +
                            delta_y * cos(theta + delta_theta / 2);

        mutex_.lock();
        position_.x += meter_t(delta_x_abs);
        position_.y += meter_t(delta_y_abs);
        position_.theta += radian_t(delta_theta);
        mutex_.unlock();
    }

private:
    // 上位クラスでtickerを用いることを想定しているため、Mutexを使用し排他制御する。
    Mutex mutex_;
    array<Encoder*, N> encoders_;
    array<int, N> last_encoder_counts_;
    Eigen::Matrix<float, 3, N> wheel_vectors_inv_;
    Imu& imu_;
    float yaw_offset_;
    Pose2D position_;
};
