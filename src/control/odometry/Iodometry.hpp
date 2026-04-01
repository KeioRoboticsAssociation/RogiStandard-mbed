#pragma once
#include <units.h>

#include <Eigen/Dense>

#include "Eigen/Core"
#include "control/wheel_matrix.hpp"
#include "types/vector2d/pose2d.hpp"

// Odometryの抽象クラス
// Imu, LimitSwitch, TOFなどで拡張した具象クラスをつくる。
template <int N>
class IOdometry {
    static_assert(N >= 3, "2輪測定輪は実装してないよ!");

public:
    virtual Pose2D getCurrentPosition() = 0;
    virtual void setCurrentPosition(Pose2D current_position) = 0;
    virtual void updatePosition() = 0;

protected:
    static Eigen::Matrix<float, 3, N> getWheelMatrixInv(
        const array<WheelPositions, N>& wheel_position
    ) {
        Eigen::Matrix<float, N, 3> wheel_matrix =
            getWheelMatrix<N>(wheel_position);

        // 逆行列 (N>=4であるためMoore-Penroseの疑似逆行列)
        Eigen::Matrix<float, 3, N> wheel_matrix_inv;

        wheel_matrix_inv = (wheel_matrix.transpose() * wheel_matrix).inverse() *
                           wheel_matrix.transpose();

        return wheel_matrix_inv;
    }
};

template <>
class IOdometry<3> {
public:
    virtual Pose2D getCurrentPosition() = 0;
    virtual void setCurrentPosition(Pose2D current_position) = 0;
    virtual void updatePosition() = 0;

protected:
    static Eigen::Matrix<float, 3, 3> getWheelMatrixInv(
        const array<WheelPositions, 3>& wheel_position
    ) {
        Eigen::Matrix<float, 3, 3> wheel_matrix =
            getWheelMatrix<3>(wheel_position);

        Eigen::Matrix<float, 3, 3> wheel_matrix_inv;

        wheel_matrix_inv = wheel_matrix.inverse();

        return wheel_matrix_inv;
    }
};
