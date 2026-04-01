#pragma once

struct PIDGain {
    float kp;       // Pゲイン
    float ki;       // Iゲイン
    float kd;       // Dゲイン
    int frequency;  // 制御頻度
};
