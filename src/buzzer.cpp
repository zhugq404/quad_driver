#include "buzzer.h"

void Buzzer::begin() {
    pinMode(PIN_BUZZER, OUTPUT);
    writeOutput(false);
}

void Buzzer::writeOutput(bool on) {
    outputOn_ = on;
    // 有源蜂鸣器：高电平发声（若模块是低电平触发，把这里取反）
    digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
}

void Buzzer::beep(uint16_t ms) {
    active_ = true;
    alarm_ = false;
    timesLeft_ = 1;
    onMs_ = ms;
    offMs_ = 0;
    writeOutput(true);
    nextToggleMs_ = millis() + ms;
}

void Buzzer::beepPattern(uint8_t times, uint16_t onMs, uint16_t offMs) {
    active_ = true;
    alarm_ = false;
    timesLeft_ = times;
    onMs_ = onMs;
    offMs_ = offMs;
    writeOutput(true);
    nextToggleMs_ = millis() + onMs;
}

void Buzzer::alarmOn() {
    // 已经在持续报警时不要重置时序，否则会被调用方反复"续命"导致只响不切换
    if (active_ && alarm_) return;
    active_ = true;
    alarm_ = true;
    writeOutput(true);
    nextToggleMs_ = millis() + 100;
}

void Buzzer::stop() {
    active_ = false;
    alarm_ = false;
    timesLeft_ = 0;
    writeOutput(false);
}

void Buzzer::update() {
    if (!active_) return;

    const uint32_t now = millis();
    if ((int32_t)(now - nextToggleMs_) < 0) return;

    if (alarm_) {
        // 持续报警：100ms 开 / 100ms 关
        writeOutput(!outputOn_);
        nextToggleMs_ = now + 100;
        return;
    }

    if (outputOn_) {
        // 刚结束一个"响"
        writeOutput(false);
        if (timesLeft_ > 0) timesLeft_--;

        if (timesLeft_ == 0) {
            active_ = false;
            return;
        }
        nextToggleMs_ = now + offMs_;
    } else {
        writeOutput(true);
        nextToggleMs_ = now + onMs_;
    }
}
// 注：部分内容可能由AI生成
