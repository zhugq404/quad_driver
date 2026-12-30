/**
 * @file battery.h
 * @brief 电池电压检测（ESP32 eFuse 校准 ADC）
 *
 * 硬件：电池正极 --100kΩ--+--100kΩ-- GND
 *                           |
 *                       GPIO34 (ADC1_CH6)
 *
 * ⚠️ ESP32 的 ADC 有两个坑，这里都处理了：
 *   1) 裸 analogRead() 的原始值非线性（低端偏差最大），必须用芯片出厂时
 *      烧在 eFuse 里的校准参数换算成毫伏 —— 即 esp_adc_cal_characterize()。
 *      这也是别的例程里"要初始化 eFuse/校准表"的原因。
 *   2) 分压上端悬空（没接电池）时，下端 100k 会把引脚拉到 0V，读出来就是
 *      0.00V。若把它当成"电池耗尽"，就会一直报警并拒绝解锁 —— 所以这里
 *      低于 VBAT_SENSE_ABSENT_V 一律判定为"未接检测线"，放行。
 */
#pragma once

#include <Arduino.h>
#include "config.h"

class Battery {
public:
    enum class State : uint8_t {
        Ok = 0,
        Warn,       ///< 低于 VBAT_WARN，蜂鸣器报警
        Critical,   ///< 低于 VBAT_LAND，强制降落
        Dead,       ///< 低于 VBAT_MIN，立即停桨
    };

    void begin();

    /// 建议 10Hz 调用（内部做滑动平均）
    void update();

    float voltage() const { return voltage_; }      ///< 电池电压（伏）
    State state()  const { return state_; }

    /**
     * 检测线是否有效。
     * false = 分压上端没接/读数低于 VBAT_SENSE_ABSENT_V：
     *         此时不报警、不阻止解锁，页面显示 --。
     */
    bool senseOk() const { return senseOk_; }

    /// 是否能安全起飞（未接检测线时视为可以）
    bool flightOk() const {
        return !senseOk_ || (state_ != State::Critical && state_ != State::Dead);
    }

    // ---- 诊断用（串口 bat 命令会打印）----
    uint16_t rawCount() const { return raw_; }      ///< ADC 原始值 0..4095
    uint16_t pinMilliVolts() const { return pinMv_; }  ///< 分压中点电压（mV）
    /// 校准来源：EFUSE_VREF / EFUSE_TP / DEFAULT_VREF / LINEAR_FALLBACK
    const char* calName() const { return calName_; }

    static const char* stateName(State s);

private:
    float voltage_ = 0;
    State state_   = State::Ok;
    bool  first_   = true;
    bool  senseOk_ = false;

    uint16_t raw_ = 0;
    uint16_t pinMv_ = 0;
    bool  calOk_ = false;
    const char* calName_ = "NONE";
};
// 注：部分内容可能由AI生成
