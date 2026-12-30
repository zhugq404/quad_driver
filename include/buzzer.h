/**
 * @file buzzer.h
 * @brief 有源蜂鸣器（非阻塞驱动）
 *
 * 用法：
 *   buzzer.beep(200);                 // 响 200ms
 *   buzzer.beepPattern(3, 100, 80);   // 响 3 声，每声 100ms，间隔 80ms
 *   buzzer.update();                  // 主循环里调用
 */
#pragma once

#include <Arduino.h>
#include "config.h"

class Buzzer {
public:
    void begin();
    /// 必须在主循环中高频调用，用来推进鸣叫时序
    void update();

    void beep(uint16_t ms);
    void beepPattern(uint8_t times, uint16_t onMs, uint16_t offMs);

    /// 持续报警（直到 stop()），用于低电压
    void alarmOn();
    void stop();

    /// 是否有鸣叫时序正在进行
    bool isBusy() const { return active_; }
    /// 是否正在执行低压持续报警（与普通短鸣区分，便于电压恢复时停响）
    bool isAlarming() const { return active_ && alarm_; }

private:
    bool     active_ = false;
    bool     alarm_  = false;
    uint8_t  timesLeft_ = 0;
    uint16_t onMs_ = 0, offMs_ = 0;
    uint32_t nextToggleMs_ = 0;
    bool     outputOn_ = false;

    void writeOutput(bool on);
};
// 注：部分内容可能由AI生成
