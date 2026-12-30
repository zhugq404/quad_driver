/**
 * @file motor.h
 * @brief DRV8833 双通道电机驱动
 *
 * 采用"单方向 PWM"接法：IN1 = PWM，IN2 = GND。
 * 优点：每个电机只占用 1 个 GPIO（4 个电机共 4 个）。
 * 代价：不支持电气制动与反转（四轴不需要）。
 */
#pragma once

#include <Arduino.h>
#include "config.h"

/// 单个电机
class Motor {
public:
    /**
     * @param pin      连接 DRV8833 xIN1 的 GPIO
     * @param ledcCh   LEDC 通道号（旧版 core 使用，可为 0..15）
     */
    Motor(int pin, int ledcCh) : pin_(pin), ch_(ledcCh) {}

    void begin();
    void end();

    /// 写入占空比，ratio 会被限制到 [0,1]
    void write(float ratio);

    /// 立即停转（输出 0%）
    void stop() { write(0.0f); }

    float ratio() const { return ratio_; }
    int   pin()   const { return pin_; }

private:
    int   pin_;
    int   ch_;
    float ratio_ = 0.0f;
};

/// 四个电机的统一管理
class MotorGroup {
public:
    MotorGroup()
        : fl_(PIN_M1, 0), fr_(PIN_M2, 1), rl_(PIN_M3, 2), rr_(PIN_M4, 3) {}

    void begin();
    void stopAll();

    /// 直接写入四个电机占空比（0..1），内部做限幅
    void write(float fl, float fr, float rl, float rr);

    /// 按索引读取（0=FL 1=FR 2=RL 3=RR），用于逐个点动测试
    void writeOne(int index, float ratio);
    Motor& at(int index);

private:
    Motor fl_, fr_, rl_, rr_;
};
// 注：部分内容可能由AI生成
