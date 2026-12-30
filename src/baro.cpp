#include "baro.h"
#include <math.h>

// ============================ BMP280 寄存器 ============================
static constexpr uint8_t REG_RESET           = 0xE0;
static constexpr uint8_t REG_ID              = 0xD0;
static constexpr uint8_t REG_CTRL_MEAS       = 0xF4;
static constexpr uint8_t REG_CONFIG          = 0xF5;
static constexpr uint8_t REG_PRESS_MSB       = 0xF7;
static constexpr uint8_t REG_CALIB           = 0x88;

// BMP280 固定 ID；BME280 为 0x60/0x61（本驱动不支持）
static constexpr uint8_t BMP_ID              = 0x58;
static constexpr uint8_t BME_ID_A            = 0x60;
static constexpr uint8_t BME_ID_B            = 0x61;

bool Baro::writeReg(uint8_t reg, uint8_t value) {
    wire_->beginTransmission(addr_);
    wire_->write(reg);
    wire_->write(value);
    return wire_->endTransmission() == 0;
}

bool Baro::readRegs(uint8_t reg, uint8_t* buf, size_t n) {
    wire_->beginTransmission(addr_);
    wire_->write(reg);
    if (wire_->endTransmission(false) != 0) return false;
    if (wire_->requestFrom((int)addr_, (int)n, (int)true) != n) return false;
    for (size_t i = 0; i < n; ++i) buf[i] = wire_->read();
    return true;
}

// ============================ 初始化 ============================
bool Baro::begin(TwoWire& wire) {
    wire_ = &wire;

    // SDO 接地 = 0x76，SDO 接 VCC = 0x77 —— 两个地址都探测一遍
    static const uint8_t kAddrs[2] = {0x76, 0x77};
    detectedId_ = 0;
    bool found = false;

    for (uint8_t i = 0; i < 2 && !found; ++i) {
        addr_ = kAddrs[i];
        uint8_t id = 0;
        if (readRegs(REG_ID, &id, 1)) {
            detectedId_ = id;
            if (id == BMP_ID) {
                found = true;
            } else if (id == BME_ID_A || id == BME_ID_B) {
                return false;               // 是 BME280，本驱动不支持
            }
        }
    }

    if (!found) {
        addr_ = 0x76;                       // 复位为默认地址，便于诊断打印
        return false;
    }

    writeReg(REG_RESET, 0xB6);              // 软复位
    delay(20);

    if (!readCalibration()) return false;

    // ctrl_meas: 温度 x2 采样，压力 x16 采样，正常模式
    // 0x57 = osrs_t=010(×2) | osrs_p=101(×16) | mode=11(正常)
    writeReg(REG_CTRL_MEAS, 0x57);

    // config(0xF5): t_sb=000(0.5ms) | filter=111(×16) | spi3w_en=0
    writeReg(REG_CONFIG, 0x1C);

    delay(50);

    // 一次性诊断打印：确认芯片 ID / 原始值 / 换算结果是否正常
    // （坐标系：Bosch 的 int64 输出是 Q24.8 定点，必须除以 256 才是 Pa）
    uint8_t raw[6];
    if (readRegs(REG_PRESS_MSB, raw, 6)) {
        const int32_t rp = ((int32_t)raw[0] << 12) | ((int32_t)raw[1] << 4) | (raw[2] >> 4);
        const int32_t rt = ((int32_t)raw[3] << 12) | ((int32_t)raw[4] << 4) | (raw[5] >> 4);
        const float tc = compensateTemperature(rt);
        const float pc = compensatePressure(rp);
        Serial.printf("[BMP%02X] rawP=%ld rawT=%ld -> P=%.0f Pa  T=%.2f C\r\n",
                      (unsigned)addr_, (long)rp, (long)rt, pc, tc);
    }

    ready_ = true;
    return true;
}

bool Baro::readCalibration() {
    uint8_t buf[24];
    if (!readRegs(REG_CALIB, buf, 24)) return false;

    dig_T1_ = (uint16_t)(buf[0]  | (buf[1]  << 8));
    dig_T2_ = (int16_t) (buf[2]  | (buf[3]  << 8));
    dig_T3_ = (int16_t) (buf[4]  | (buf[5]  << 8));
    dig_P1_ = (uint16_t)(buf[6]  | (buf[7]  << 8));
    dig_P2_ = (int16_t) (buf[8]  | (buf[9]  << 8));
    dig_P3_ = (int16_t) (buf[10] | (buf[11] << 8));
    dig_P4_ = (int16_t) (buf[12] | (buf[13] << 8));
    dig_P5_ = (int16_t) (buf[14] | (buf[15] << 8));
    dig_P6_ = (int16_t) (buf[16] | (buf[17] << 8));
    dig_P7_ = (int16_t) (buf[18] | (buf[19] << 8));
    dig_P8_ = (int16_t) (buf[20] | (buf[21] << 8));
    dig_P9_ = (int16_t) (buf[22] | (buf[23] << 8));

    return true;
}

// ============================ 数据更新 ============================
bool Baro::update() {
    uint8_t buf[6];
    if (!readRegs(REG_PRESS_MSB, buf, 6)) return false;

    const int32_t rawP = ((int32_t)buf[0] << 12) | ((int32_t)buf[1] << 4) | (buf[2] >> 4);
    const int32_t rawT = ((int32_t)buf[3] << 12) | ((int32_t)buf[4] << 4) | (buf[5] >> 4);

    temperatureC_ = compensateTemperature(rawT);
    pressurePa_   = compensatePressure(rawP);

    if (pressurePa_ > 0.0f && groundPressure_ > 0.0f) {
        // 国际标准大气公式
        const float ratio = pressurePa_ / groundPressure_;
        altitude_ = 44330.0f * (1.0f - powf(ratio, 1.0f / 5.255f));
    }
    return true;
}

void Baro::setGroundLevel(uint8_t samples, uint8_t gapMs) {
    // 连续采样取平均，降低噪声（开机用 32 次；解锁时用 8 次，避免阻塞遥控循环太久）
    if (samples < 1) samples = 1;
    double sum = 0;
    int n = 0;
    for (uint8_t i = 0; i < samples; ++i) {
        if (update()) {
            sum += pressurePa_;
            n++;
        }
        if (gapMs) delay(gapMs);
    }
    if (n > 0) groundPressure_ = (float)(sum / n);
    altitude_ = 0;
}

// ============================ 博世官方补偿算法 ============================
float Baro::compensateTemperature(int32_t rawT) {
    int32_t var1, var2;
    var1 = ((((rawT >> 3) - ((int32_t)dig_T1_ << 1))) * ((int32_t)dig_T2_)) >> 11;
    var2 = (((((rawT >> 4) - ((int32_t)dig_T1_)) * ((rawT >> 4) - ((int32_t)dig_T1_))) >> 12)
            * ((int32_t)dig_T3_)) >> 14;
    tFine_ = var1 + var2;
    return ((tFine_ * 5 + 128) >> 8) / 100.0f;
}

float Baro::compensatePressure(int32_t rawP) {
    int64_t var1, var2, p;

    var1 = (int64_t)tFine_ - 128000;
    var2 = var1 * var1 * (int64_t)dig_P6_;
    var2 = var2 + ((var1 * (int64_t)dig_P5_) << 17);
    var2 = var2 + (((int64_t)dig_P4_) << 35);
    var1 = ((var1 * var1 * (int64_t)dig_P3_) >> 8) + ((var1 * (int64_t)dig_P2_) << 12);
    var1 = (((((int64_t)1) << 47) + var1)) * (int64_t)dig_P1_ >> 33;

    if (var1 == 0) return 0;   // 避免除零

    p = 1048576 - rawP;
    p = (((p << 31) - var2) * 3125) / var1;
    var1 = (((int64_t)dig_P9_ * (p >> 13) * (p >> 13)) >> 25);
    var2 = (((int64_t)dig_P8_) * p) >> 19;
    p = ((p + var1 + var2) >> 8) + (((int64_t)dig_P7_) << 4);

    // 博世官方 int64 算法的输出是 Q24.8 定点数（24 位整数 + 8 位小数），
    // 必须除以 256 才是 Pa。少了这一步气压会大 256 倍（读成 26 MPa 而非 102 kPa）。
    return (float)p / 256.0f;
}
// 注：部分内容可能由AI生成
