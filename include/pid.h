/**
 * @file pid.h
 * @brief 通用 PID（带积分限幅、微分先行、输出限幅）
 *
 * 微分先行（derivative on measurement）：对测量值求导而不是对误差求导，
 * 设定值突变时不会产生"微分冲击"，对四轴这种快速给定变化很关键。
 */
#pragma once

#include <Arduino.h>

class PID {
public:
    PID(float kp, float ki, float kd, float outMin, float outMax,
        float dFilterGamma = 0.0f)
        : kp_(kp), ki_(ki), kd_(kd),
          outMin_(outMin), outMax_(outMax),
          dGamma_(dFilterGamma) {}

    void setTunings(float kp, float ki, float kd) {
        kp_ = kp; ki_ = ki; kd_ = kd;
    }

    void setOutputLimits(float outMin, float outMax) {
        outMin_ = outMin;
        outMax_ = outMax;
    }

    /// 积分限幅：防止长时间悬停后积分饱和导致"起飞后猛冲"
    void setIntegralLimit(float limit) { integralLimit_ = limit; }

    float update(float setpoint, float measured, float dt) {
        if (dt <= 0.0f) return output_;

        const float error = setpoint - measured;

        // ---- 积分 ----
        integral_ += error * dt;
        if (integralLimit_ > 0.0f) {
            if (integral_ >  integralLimit_) integral_ =  integralLimit_;
            if (integral_ < -integralLimit_) integral_ = -integralLimit_;
        }

        // ---- 微分（对测量值求导，负号）----
        float dMeas = -(measured - prevMeasured_) / dt;
        if (dGamma_ > 0.0f && dGamma_ < 1.0f) {
            // 一阶低通，抑制传感器噪声
            dFiltered_ = dGamma_ * dFiltered_ + (1.0f - dGamma_) * dMeas;
        } else {
            dFiltered_ = dMeas;
        }
        prevMeasured_ = measured;

        // ---- 合成 ----
        float out = kp_ * error + ki_ * integral_ + kd_ * dFiltered_;
        out = constrain(out, outMin_, outMax_);

        output_ = out;
        return out;
    }

    void reset() {
        integral_ = 0;
        prevMeasured_ = 0;
        dFiltered_ = 0;
        output_ = 0;
    }

    float output() const { return output_; }
    float integral() const { return integral_; }

private:
    float kp_, ki_, kd_;
    float outMin_, outMax_;
    float dGamma_;

    float integral_ = 0;
    float prevMeasured_ = 0;
    float dFiltered_ = 0;
    float output_ = 0;
    float integralLimit_ = 0;   // 0 表示不限幅
};
// 注：部分内容可能由AI生成
