#include "battery.h"

// ESP32 出厂校准 API（就是这个"eFuse 初始化"）
#include "driver/adc.h"
#include "esp_adc_cal.h"

namespace {

esp_adc_cal_characteristics_t s_chars;
bool s_ready = false;

/**
 * GPIO 号 -> ADC1 通道号。
 * ⚠️ 注意 ESP32 的对应关系不是线性的：
 *   GPIO36/37/38/39 = ADC1_CH0..CH3
 *   GPIO32/33/34/35 = ADC1_CH4..CH7
 */
adc1_channel_t channelOf(int gpio) {
    switch (gpio) {
        case 36: return ADC1_CHANNEL_0;
        case 37: return ADC1_CHANNEL_1;
        case 38: return ADC1_CHANNEL_2;
        case 39: return ADC1_CHANNEL_3;
        case 32: return ADC1_CHANNEL_4;
        case 33: return ADC1_CHANNEL_5;
        case 34: return ADC1_CHANNEL_6;
        case 35: return ADC1_CHANNEL_7;
        default: return ADC1_CHANNEL_MAX;
    }
}

}  // namespace

void Battery::begin() {
    const adc1_channel_t ch = channelOf(PIN_VBAT_SENSE);
    if (ch == ADC1_CHANNEL_MAX) {
        calName_ = "引脚不支持ADC";
        Serial.printf("[BAT] GPIO%d 不是 ADC1 引脚，电池检测不可用\r\n", PIN_VBAT_SENSE);
        return;
    }

    adc1_config_width(ADC_WIDTH_BIT_12);
    adc1_config_channel_atten(ch, ADC_ATTEN_DB_11);   // 量程约 0~3.1V

    // ★ 关键一步：取芯片 eFuse 里的出厂校准参数，把原始值换算成毫伏。
    //   不做这一步，低端非线性误差可达 10% 以上（读数偏小）。
    //   最后一个参数 1100 是"eFuse 里没烧 Vref 时用的默认参考电压(mV)"。
    const esp_adc_cal_value_t t = esp_adc_cal_characterize(
        ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_12, 1100, &s_chars);

    switch (t) {
        case ESP_ADC_CAL_VAL_EFUSE_VREF:   calName_ = "eFuse-Vref";   break;
        case ESP_ADC_CAL_VAL_EFUSE_TP:     calName_ = "eFuse-Curve";  break;
        case ESP_ADC_CAL_VAL_DEFAULT_VREF: calName_ = "默认参考电压"; break;
        default:                           calName_ = "线性近似";     break;
    }
    calOk_ = (t == ESP_ADC_CAL_VAL_EFUSE_VREF ||
              t == ESP_ADC_CAL_VAL_EFUSE_TP ||
              t == ESP_ADC_CAL_VAL_DEFAULT_VREF);

    s_ready = true;
    first_   = true;
    senseOk_ = false;

    Serial.printf("[BAT] ADC 校准方式：%s，GPIO%d = ADC1_CH%d\r\n",
                  calName_, PIN_VBAT_SENSE, (int)ch);
}

void Battery::update() {
    if (!s_ready) return;
    const adc1_channel_t ch = channelOf(PIN_VBAT_SENSE);
    if (ch == ADC1_CHANNEL_MAX) return;

    // 16 次原始值取平均：先在"原始域"平均再查表，比先换算再平均更准
    uint32_t sum = 0;
    for (int i = 0; i < 16; ++i) {
        const int raw = adc1_get_raw(ch);
        if (raw >= 0) sum += (uint32_t)raw;
    }
    raw_ = (uint16_t)(sum / 16);

    const uint32_t mv = calOk_
        ? esp_adc_cal_raw_to_voltage(raw_, &s_chars)
        : (uint32_t)raw_ * 3300u / 4095u;    // 兜底：线性近似
    pinMv_ = (uint16_t)mv;

    const float v = (mv / 1000.0f) * VBAT_DIVIDER * VBAT_TRIM;

    // ---- 是否接了检测线 ----
    // 分压上端悬空时，下端 100k 会把引脚拉到 0V。若不识别这种情况，
    // 就会被当成"电池耗尽"：一直报警 + 拒绝解锁。
    senseOk_ = (v >= VBAT_SENSE_ABSENT_V);

    if (first_) {
        voltage_ = v;
        first_ = false;
    } else {
        // 一阶低通，抑制电机电流引起的瞬时跌落
        voltage_ = voltage_ + 0.2f * (v - voltage_);
    }

    if (!senseOk_) {
        state_ = State::Ok;      // 未接检测线：不报警、不阻止解锁
        return;
    }

    // ---- 分档（Ok < Warn < Critical < Dead）----
    State raw;
    if      (voltage_ < VBAT_MIN)  raw = State::Dead;
    else if (voltage_ < VBAT_LAND) raw = State::Critical;
    else if (voltage_ < VBAT_WARN) raw = State::Warn;
    else                           raw = State::Ok;

    // 迟滞：变差立即生效；变好需要高出一个余量，避免阈值附近抖动
    if (raw > state_) {
        state_ = raw;
    } else if (raw < state_) {
        const float recover = (state_ == State::Dead)     ? VBAT_MIN
                            : (state_ == State::Critical) ? VBAT_LAND
                                                          : VBAT_WARN;
        if (voltage_ > recover + 0.06f) state_ = raw;
    }
}

const char* Battery::stateName(State s) {
    switch (s) {
        case State::Ok:       return "OK";
        case State::Warn:     return "WARN";
        case State::Critical: return "CRITICAL";
        default:              return "DEAD";
    }
}
// 注：部分内容可能由AI生成
