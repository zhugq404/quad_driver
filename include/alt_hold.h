/**
 * @file alt_hold.h
 * @brief 定高控制器（气压高度 + 升降速度串级，悬停油门自动学习）
 *
 * 用法：
 *   AltHold ah;
 *   ah.enable(true, baro.altitudeM(), 当前油门);              // 手动定高
 *   ah.enableWithTarget(TAKEOFF_ALT_M, TAKEOFF_HOVER);       // 一键起飞
 *   float thr = ah.update(摇杆油门, baro.altitudeM(), baroOk, dt);
 *
 * 逻辑（和主流飞控一样的两级串级）：
 *   摇杆居中      → 保持当前目标高度
 *   摇杆上推/下拉 → 目标高度按 ±ALT_HOLD_RATE_MAX m/s 增减
 *   高度误差 --(P)--> 目标升降速度 --(P)--> 油门增量
 *   高度误差积分  --> 自动学习"悬停油门"（不用手调，这是最容易翻车的一步）
 *   最后对油门做速率限制，防止陡升陡降
 *
 * ⚠️ 气压计噪声约 ±0.5m，所以高度做了低通、升降速度取微分后再低通。
 *    效果属于"玩具级定高"：能稳住高度趋势并自动补油门，但会有 ±0.3m 缓慢起伏。
 */
#pragma once

#include <Arduino.h>
#include <math.h>

#include "config.h"

class AltHold {
public:
    bool  enabled() const { return enabled_; }
    float target()  const { return target_; }        ///< 目标高度（m）
    float altitude() const { return altFilt_; }      ///< 滤波后高度（m）
    float rate()    const { return rateFilt_; }      ///< 滤波后升降速度（m/s）
    float hoverThrottle() const { return hover_; }   ///< 学到的悬停油门

    /// 设定目标高度；allowGround=true 时允许 0 米（自动降落用）
    void setTarget(float m, bool allowGround = false) {
        const float lo = allowGround ? 0.0f : ALT_HOLD_MIN_M;
        target_ = constrain(m, lo, ALT_HOLD_MAX_M);
    }

    /// 开/关定高。打开时把"当前高度"当目标、"当前油门"当悬停油门初值
    void enable(bool on, float altM, float curThrottle) {
        enabled_ = on;
        if (!on) return;
        firstAlt_ = true;
        altFilt_  = altM;
        lastAlt_  = altM;
        rateFilt_ = 0.0f;
        target_   = constrain(altM, ALT_HOLD_MIN_M, ALT_HOLD_MAX_M);
        hover_    = constrain(curThrottle, ALT_HOLD_HOVER_MIN, ALT_HOLD_HOVER_MAX);
        out_      = constrain(curThrottle, 0.0f, 1.0f);
    }

    /// 指定目标高度和悬停油门初值（一键起飞 / 自动降落用）
    void enableWithTarget(float targetAlt, float hoverGuess, float curAlt) {
        enabled_  = true;
        firstAlt_ = true;
        altFilt_  = curAlt;
        lastAlt_  = curAlt;
        rateFilt_ = 0.0f;
        target_   = constrain(targetAlt, ALT_HOLD_MIN_M, ALT_HOLD_MAX_M);
        hover_    = constrain(hoverGuess, ALT_HOLD_HOVER_MIN, ALT_HOLD_HOVER_MAX);
        out_      = 0.0f;          // 从 0 开始，靠速率限制平滑加上去
    }

    /// 返回最终油门指令 0..1（未开定高时原样返回摇杆油门）
    float update(float pilotThrottle, float altM, bool baroOk, float dt) {
        if (!enabled_) return pilotThrottle;
        if (!baroOk) { enabled_ = false; return pilotThrottle; }
        if (dt <= 0.0f || dt > 0.1f) dt = LOOP_DT;

        // ---- 1. 高度低通 ----
        if (firstAlt_) {
            altFilt_ = altM;
            lastAlt_ = altM;
            firstAlt_ = false;
        } else {
            const float a = 0.25f / (0.25f + dt);      // τ=0.25s
            altFilt_ += a * (altM - altFilt_);
        }

        // ---- 2. 升降速度：对滤波高度求导再低通 ----
        const float rawRate = (altFilt_ - lastAlt_) / dt;
        lastAlt_ = altFilt_;
        const float ra = 0.35f / (0.35f + dt);         // τ=0.35s
        rateFilt_ += ra * (rawRate - rateFilt_);

        // ---- 3. 摇杆：死区外按速度指令修改目标高度 ----
        float s = pilotThrottle - 0.5f;
        if (fabsf(s) < ALT_HOLD_STICK_DZ) s = 0.0f;
        if (s != 0.0f) {
            const float rateCmd = (s / (0.5f - ALT_HOLD_STICK_DZ)) * ALT_HOLD_RATE_MAX;
            target_ = constrain(target_ + rateCmd * dt, ALT_HOLD_MIN_M, ALT_HOLD_MAX_M);
        }

        // ---- 4. 高度误差 -> 目标升降速度（外环 P）----
        const float altErr = target_ - altFilt_;
        const float rateSp = constrain(altErr * ALT_HOLD_ALT_KP,
                                       -ALT_HOLD_RATE_MAX, ALT_HOLD_RATE_MAX);

        // ---- 5. 速度环 P + 高度环 I（自动学悬停油门）----
        hover_ += ALT_HOLD_KI * altErr * dt;
        hover_ = constrain(hover_, ALT_HOLD_HOVER_MIN, ALT_HOLD_HOVER_MAX);

        float out = hover_ + ALT_HOLD_RATE_KP * (rateSp - rateFilt_);

        // ---- 6. 油门变化速率限制 ----
        const float maxStep = ALT_HOLD_SLEW * dt;
        if      (out > out_ + maxStep) out = out_ + maxStep;
        else if (out < out_ - maxStep) out = out_ - maxStep;

        out_ = constrain(out, 0.0f, 1.0f);
        return out_;
    }

private:
    bool  enabled_  = false;
    bool  firstAlt_ = true;
    float altFilt_  = 0.0f;
    float lastAlt_  = 0.0f;
    float rateFilt_ = 0.0f;
    float target_   = 0.0f;
    float hover_    = 0.5f;
    float out_      = 0.0f;
};
// 注：部分内容可能由AI生成
