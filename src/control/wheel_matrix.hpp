#pragma once
#include <units.h>

#include <Eigen/Dense>

#include "types/vector2d/pose2d.hpp"
#include "types/wheel.hpp"

using namespace units::length;

// 機体速度から各車輪の回転速度(RPS)を求めるための変換行列を計算する
// 参考: https://kra.kibe.la/notes/8128#2-入力からホイール出力まで逆運動学
//
//  計算式:
//  [ v_1 ]             [ cos(θ_1)   sin(θ_1)   L_1 ]   [ v_x ]
//  [ v_2 ] = (1/2πr) * [ cos(θ_2)   sin(θ_2)   L_2 ] * [ v_y ]
//  [ ... ]             [   ...        ...      ... ]   [  ω  ]
//  [ v_N ]             [ cos(θ_N)   sin(θ_N)   L_N ]
//
//  - v_i : 第i車輪の目標回転速度 [rev/s]
//  - r   : 車輪半径 [m]
//  - L_i : 重心から車輪への回転モーメント距離成分 (x*sinθ - y*cosθ)
//  - v_x, v_y : 機体の並進速度 [m/s]
//  - ω   : 機体の角速度 [rad/s]
template <int N>
Eigen::Matrix<float, N, 3> getWheelMatrix(
    const array<WheelPositions, N>& wheel_positions
) {
    Eigen::Matrix<float, N, 3> matrix;

    for (int i = 0; i < N; i++) {
        Pose2D wheel_pos = wheel_positions[i].position;
        meter_t wheel_radius = wheel_positions[i].radius;

        matrix(i, 0) = cos(wheel_pos.theta.value());
        matrix(i, 1) = sin(wheel_pos.theta.value());
        matrix(i, 2) =
            (wheel_pos.x.value() * matrix(i, 1) -
             wheel_pos.y.value() * matrix(i, 0));

        float wheel_circumference = 2 * (float)M_PI * wheel_radius.value();
        matrix.row(i) /= wheel_circumference;
    }

    return matrix;
}
