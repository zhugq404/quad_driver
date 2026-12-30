/**
 * @file mixer.h
 * @brief 四轴混控（X 型布局）
 *
 * 电机编号（俯视，机头朝上）：
 *
 *        M1 前左 CW        M2 前右 CCW
 *              ╲          ╱
 *               ╲        ╱
 *                ┌──────┐
 *                │      │
 *                └──────┘
 *               ╱        ╲
 *              ╱          ╲
 *        M3 后左 CCW       M4 后右 CW
 *
 * 控制量符号约定（与遥控摇杆一致）：
 *   roll  > 0 → 向右横滚（右侧下降）
 *   pitch > 0 → 抬头
 *   yaw   > 0 → 向右偏航
 *
 * 注意：陀螺仪的轴向与安装方向有关，若实际测试发现方向相反，
 *       用 IMU::setAxisFlip() 翻转对应轴，或对调该电机的两根线。
 */
#pragma once

#include <Arduino.h>
#include "config.h"

struct MixOutput {
    float m1, m2, m3, m4;
};

inline MixOutput mixQuad(float throttle, float roll, float pitch, float yaw) {
    MixOutput o;

    // 基础油门 + 各轴分配
    o.m1 = throttle + pitch + roll - yaw;   // 前左  CW
    o.m2 = throttle + pitch - roll + yaw;   // 前右  CCW
    o.m3 = throttle - pitch + roll + yaw;   // 后左  CCW
    o.m4 = throttle - pitch - roll - yaw;   // 后右  CW

    // 统一限幅到 [0,1]
    o.m1 = constrain(o.m1, 0.0f, 1.0f);
    o.m2 = constrain(o.m2, 0.0f, 1.0f);
    o.m3 = constrain(o.m3, 0.0f, 1.0f);
    o.m4 = constrain(o.m4, 0.0f, 1.0f);

    return o;
}
// 注：部分内容可能由AI生成
