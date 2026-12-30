#include "motor.h"

// ---------------------------------------------------------------------------
// ESP32 Arduino Core 3.x 改了 LEDC API：
//   旧版(<3.0): ledcSetup(ch, freq, bits) + ledcAttachPin(pin, ch) + ledcWrite(ch, duty)
//   新版(>=3.0): ledcAttach(pin, freq, bits)                 + ledcWrite(pin, duty)
// 这里做一层兼容，保证两版 core 都能编译。
// ---------------------------------------------------------------------------
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  #define QUAD_LEDC_NEW_API 1
#else
  #define QUAD_LEDC_NEW_API 0
#endif

void Motor::begin() {
#if QUAD_LEDC_NEW_API
    // 新版：绑定引脚并分配一个空闲通道
    ledcAttach(pin_, PWM_FREQ_HZ, PWM_RES_BITS);
#else
    ledcSetup(ch_, PWM_FREQ_HZ, PWM_RES_BITS);
    ledcAttachPin(pin_, ch_);
#endif
    write(0.0f);
}

void Motor::end() {
#if QUAD_LEDC_NEW_API
    ledcDetach(pin_);
#else
    ledcDetachPin(pin_);
#endif
}

void Motor::write(float ratio) {
    if (ratio < 0.0f) ratio = 0.0f;
    if (ratio > 1.0f) ratio = 1.0f;
    ratio_ = ratio;

    const uint32_t duty =
        (uint32_t)(ratio * (float)PWM_DUTY_MAX + 0.5f);

#if QUAD_LEDC_NEW_API
    ledcWrite(pin_, duty);
#else
    ledcWrite(ch_, duty);
#endif
}

// ---------------------------------------------------------------------------
// MotorGroup
// ---------------------------------------------------------------------------
void MotorGroup::begin() {
    fl_.begin();
    fr_.begin();
    rl_.begin();
    rr_.begin();
    stopAll();
}

void MotorGroup::stopAll() {
    fl_.stop();
    fr_.stop();
    rl_.stop();
    rr_.stop();
}

void MotorGroup::write(float fl, float fr, float rl, float rr) {
    fl_.write(fl);
    fr_.write(fr);
    rl_.write(rl);
    rr_.write(rr);
}

void MotorGroup::writeOne(int index, float ratio) {
    switch (index) {
        case 0: fl_.write(ratio); break;
        case 1: fr_.write(ratio); break;
        case 2: rl_.write(ratio); break;
        case 3: rr_.write(ratio); break;
        default: break;
    }
}

Motor& MotorGroup::at(int index) {
    switch (index) {
        case 0:  return fl_;
        case 1:  return fr_;
        case 2:  return rl_;
        default: return rr_;
    }
}
// 注：部分内容可能由AI生成
