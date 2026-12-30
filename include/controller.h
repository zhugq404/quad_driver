/**
 * @file controller.h
 * @brief 串级 PID 姿态控制器（角度环 + 角速度环）
 *
 * 结构：
 *
 *   目标角度 ──►(外环 PID)──► 目标角速度 ──►(内环 PID)──► 混控量
 *                    ▲                            ▲
 *                    │                            │
 *               互补滤波角度                    陀螺仪
 *
 * 整定顺序（重要）：
 *   1. 先只开内环：把外环输出固定为 0，手转机身应感到阻力
 *   2. 内环加 D，抑制超调
 *   3. 再开外环：松手后 1 秒内回平
 *   4. 最后加外环 I，消除悬停静差
 */
#pragma once

#include <Arduino.h>
#include "pid.h"
#include "mixer.h"

class Controller {
public:
    Controller()
        : pidRollRate_(0.025f, 0.006f, 0.0015f, -1.0f, 1.0f, 0.70f),
          pidPitchRate_(0.025f, 0.006f, 0.0015f, -1.0f, 1.0f, 0.70f),
          pidYawRate_(0.030f, 0.010f, 0.0000f, -1.0f, 1.0f, 0.70f),
          pidRollAngle_(3.0f, 0.02f, 0.0f, -200.0f, 200.0f, 0.0f),
          pidPitchAngle_(3.0f, 0.02f, 0.0f, -200.0f, 200.0f, 0.0f) {
        // 积分限幅：防止长时间偏置后积分饱和（表现为落地回中慢 / 起飞猛冲）
        // 数值需结合实测整定，这里给的是保守初始值。
        pidRollRate_.setIntegralLimit(50.0f);
        pidPitchRate_.setIntegralLimit(50.0f);
        pidYawRate_.setIntegralLimit(50.0f);
        pidRollAngle_.setIntegralLimit(1000.0f);
        pidPitchAngle_.setIntegralLimit(1000.0f);
    }

    void begin() { reset(); }

    void reset() {
        pidRollRate_.reset();
        pidPitchRate_.reset();
        pidYawRate_.reset();
        pidRollAngle_.reset();
        pidPitchAngle_.reset();
    }

    /// 最大倾角，新手模式 25°，标准模式 45°
    void setMaxAngle(float deg) { maxAngle_ = deg; }

    /**
     * @param throttle  0..1
     * @param rollCmd   -1..1  右为正
     * @param pitchCmd  -1..1  前推为正
     * @param yawCmd    -1..1  右为正
     * @param rollDeg   当前横滚角（度）
     * @param pitchDeg  当前俯仰角（度）
     * @param gyroX/Y/Z 陀螺仪角速度（deg/s），轴向需与 roll/pitch/yaw 对应
     */
    MixOutput update(float throttle, float rollCmd, float pitchCmd, float yawCmd,
                     float rollDeg, float pitchDeg,
                     float gyroRoll, float gyroPitch, float gyroYaw,
                     float dt) {
        // ---- 外环：角度 -> 目标角速度 ----
        const float rollRateSp  = pidRollAngle_.update(rollCmd  * maxAngle_, rollDeg,  dt);
        const float pitchRateSp = pidPitchAngle_.update(pitchCmd * maxAngle_, pitchDeg, dt);
        // 偏航不做角度环（yaw 会漂移），直接把摇杆量映射成目标角速度
        const float yawRateSp   = yawCmd * maxYawRate_;

        // ---- 内环：角速度 -> 混控量 ----
        // 纠正量必须限幅：PID 一旦饱和，纠正量会盖过油门，四个电机各自满速 →
        // 表现就是"解锁后电机乱转、机身直接翻过去"。留一部分余量给飞行员。
        const float rollOut  = constrain(pidRollRate_.update(rollRateSp,  gyroRoll,  dt),
                                         -MIX_CORR_MAX, MIX_CORR_MAX);
        const float pitchOut = constrain(pidPitchRate_.update(pitchRateSp, gyroPitch, dt),
                                         -MIX_CORR_MAX, MIX_CORR_MAX);
        const float yawOut   = constrain(pidYawRate_.update(yawRateSp,    gyroYaw,   dt),
                                         -MIX_CORR_MAX * 0.6f, MIX_CORR_MAX * 0.6f);

        return mixQuad(throttle, rollOut, pitchOut, yawOut);
    }

private:
    PID pidRollRate_;
    PID pidPitchRate_;
    PID pidYawRate_;
    PID pidRollAngle_;
    PID pidPitchAngle_;

    float maxAngle_   = 25.0f;    // 新手模式默认 25°
    float maxYawRate_ = 120.0f;   // deg/s
};
// 注：部分内容可能由AI生成
