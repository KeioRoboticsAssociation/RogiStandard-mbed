#pragma once
#include <mbed.h>
#include <units.h>

#include <atomic>

using namespace units::angle;

// 参考: https://keiorogiken.wordpress.com/2017/12/08/ロータリーエンコーダの話/
// A相がinterrupt_in, B相がdigital_in
class Encoder {
public:
    Encoder(
        PinName interrupt_in_pin,
        PinName digital_in_pin,
        int resolution = 2048,
        bool reverse = false,
        bool is_dual = false
    )
        : digital_in_(digital_in_pin),
          interrupt_in_(interrupt_in_pin),
          count_(0) {
        converted_resolution_ = resolution * (is_dual ? 2 : 1);

        // !reverse: A相の立ち上がり時にB相がOFF -> count++
        //  reverse: A相の立ち上がり時にB相がON  -> count--
        // A相: ＿|￣|＿|￣|＿|￣|＿|￣|＿
        // B相: ＿＿|￣|＿|￣|＿|￣|＿|￣|
        //      (逆回転) ←  →（正回転）
        const int b_sign_when_a_rise = !reverse ? 0 : 1;
        const int b_sign_when_a_fall = !reverse ? 1 : 0;

        interrupt_in_.rise([this, b_sign_when_a_rise]() {
            updateCount(b_sign_when_a_rise);
        });

        // is_dual: 2逓倍でカウントし、分解能を2倍にできる
        // (頑張れば4逓倍にできる)
        if (is_dual) {
            interrupt_in_.fall([this, b_sign_when_a_fall]() {
                updateCount(b_sign_when_a_fall);
            });
        }
    }

    // カウント数を取得
    int getCount() { return count_; }

    // 角度を取得
    radian_t getAngles() { return radian_t(getRotations() * 2 * M_PI); }

    // 回転数を取得
    float getRotations() { return (float)count_ / converted_resolution_; }

    // カウント数を回転数に変換
    float countToRotations(int count) {
        return (float)count / converted_resolution_;
    }

    // カウント数を角度に変換
    radian_t countToAngles(int count) {
        return radian_t(countToRotations(count) * 2 * M_PI);
    }

    // 回転数をカウント数に変換
    int rotationsToCount(float rotations) {
        return (int)(converted_resolution_ * rotations);
    }

    void reset() { count_ = 0; }

private:
    DigitalIn digital_in_;
    InterruptIn interrupt_in_;

    // 1回転あたりのカウント数
    int converted_resolution_;
    std::atomic<int> count_;

    void updateCount(int sgn) {
        if (digital_in_.read() == sgn) {
            count_++;
        } else {
            count_--;
        }
    }
};
