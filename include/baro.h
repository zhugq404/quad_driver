/**
 * @file baro.h
 * @brief BMP280 气压计驱动（裸寄存器实现）
 *
 * 用途：提供相对高度（相对起飞点），用于定高。
 * 注意：气压高度噪声约 ±0.5m，玩具级只做辅助，不做主要高度来源。
 * 地址：SDO 接地 = 0x76，SDO 接 VCC = 0x77，驱动会自动探测两种。
 */
#pragma once

#include <Arduino.h>
#include <Wire.h>

class Baro {
public:
    bool begin(TwoWire& wire = Wire);

    /// 读取一次并更新高度，建议 50~100Hz 调用
    bool update();

    /// 相对起飞点的高度（米）
    float altitudeM() const { return altitude_; }

    /// 以当前气压作为零高度基准，起飞前调用一次
    /// @param samples 采样次数（默认 32，开机时用；解锁时用 8 以缩短阻塞）
    /// @param gapMs   每次采样间隔（ms）
    void setGroundLevel(uint8_t samples = 32, uint8_t gapMs = 10);

    float pressurePa() const { return pressurePa_; }
    float temperatureC() const { return temperatureC_; }
    bool isReady() const { return ready_; }

    /// 实际使用的 I2C 地址（0x76 / 0x77），未初始化时为 0
    uint8_t address() const { return addr_; }
    /// 探测到的芯片 ID（BMP280 = 0x58；0x60/0x61 表示是 BME280，本驱动不支持）
    uint8_t detectedId() const { return detectedId_; }

private:
    bool readRegs(uint8_t reg, uint8_t* buf, size_t n);
    bool writeReg(uint8_t reg, uint8_t value);
    bool readCalibration();
    float compensateTemperature(int32_t rawT);
    float compensatePressure(int32_t rawP);

    TwoWire* wire_ = nullptr;
    bool ready_ = false;
    uint8_t addr_ = 0x76;        ///< 实际探测到的地址
    uint8_t detectedId_ = 0;     ///< 诊断用：读到的芯片 ID

    // 校准参数
    uint16_t dig_T1_ = 0;
    int16_t  dig_T2_ = 0, dig_T3_ = 0;
    uint16_t dig_P1_ = 0;
    int16_t  dig_P2_ = 0, dig_P3_ = 0, dig_P4_ = 0, dig_P5_ = 0;
    int16_t  dig_P6_ = 0, dig_P7_ = 0, dig_P8_ = 0, dig_P9_ = 0;

    int32_t tFine_ = 0;
    float temperatureC_ = 0;
    float pressurePa_ = 101325.0f;
    float groundPressure_ = 101325.0f;
    float altitude_ = 0;
};
// 注：部分内容可能由AI生成
