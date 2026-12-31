/**
 * @file imu.h
 * @brief MPU6050 六轴传感器驱动（裸寄存器实现，不依赖第三方库）
 *
 * 数据处理：
 *   - 量程：陀螺 ±500 dps，加速度 ±4g
 *   - DLPF 44Hz，采样 500Hz
 *   - 互补滤波融合加速度计与陀螺仪，得到 roll / pitch；yaw 由陀螺积分
 *   - 上电校准时同时标定陀螺零偏与加速度计零位
 *
 * 姿态约定（全工程统一）：roll>0=右滚、pitch>0=抬头、yaw>0=右偏航
 *
 * 安装方向：
 *   默认按"芯片面朝上、芯片 X 指向机头、Y 指向右侧"安装。
 *   若装法不同，两种解决办法：
 *     ① 用网页/串口的"方向校准"向导自动学习（结果存 NVS，掉电不丢）
 *     ② 直接修改 config.h 里的 IMU_FLIP_*
 */
#pragma once

#include <Arduino.h>
#include <Wire.h>

#include "config.h"

class IMU {
public:
    /**
     * 轴向映射：机体轴 -> 芯片轴
     *   px/py/pz：机体 X/Y/Z 分别取自芯片的哪个轴（0=x, 1=y, 2=z）
     *   sx/sy/sz：对应符号（+1 / -1）
     * 默认 {0,1,2 / +,+,+} 即"芯片 X 对机头、Y 对右侧、Z 朝上"。
     */
    struct AxisMap {
        uint8_t px, py, pz;
        int8_t  sx, sy, sz;

        AxisMap(uint8_t x = 0, uint8_t y = 1, uint8_t z = 2,
                int8_t a = 1, int8_t b = 1, int8_t c = 1)
            : px(x), py(y), pz(z), sx(a), sy(b), sz(c) {}
    };

    bool begin(TwoWire& wire = Wire);

    /// 读取一次数据并更新融合结果，建议 500Hz 调用
    bool update();

    /// 静止校准：陀螺零偏 + 加速度计零位 + 水平基准。调用前必须让飞机静止平放
    bool calibrateGyro(uint16_t samples = 1000);

    // ---- 融合后的姿态（度）----
    float roll()  const { return roll_; }
    float pitch() const { return pitch_; }
    float yaw()   const { return yaw_; }

    // ---- 原始物理量（已做轴向映射 + 零位修正）----
    float gyroX() const { return gx_; }   ///< deg/s
    float gyroY() const { return gy_; }
    float gyroZ() const { return gz_; }
    float accelX() const { return ax_; }  ///< m/s^2
    float accelY() const { return ay_; }
    float accelZ() const { return az_; }
    float temperatureC() const { return tempC_; }

    /**
     * 直接读取"芯片坐标系"下的加速度（m/s^2，不做映射、不做零位修正）。
     * 自动识别安装方向时用得到。
     */
    bool readRawAccel(float out[3]);

    // ===================== 轴向映射 =====================
    void setAxisMap(const AxisMap& m);

    const AxisMap& axisMap() const { return map_; }

    /// 当前映射的文字说明（静态缓冲，便于直接 printf）
    const char* axisMapName() const;

    /**
     * 由两个姿态的原始加速度推导轴向映射：
     *   aLevel  —— 飞机平放（机头朝前、机身水平、芯片面朝上）时的原始加速度
     *   aNoseUp —— 机头朝正上方竖直举起时的原始加速度
     * 成功返回 true；失败返回 false 并把原因写入 *err。
     * 只依赖"重力方向"和"右手系"，与安装方式无关，24 种装法都能解出来。
     */
    static bool deriveAxisMap(const float aLevel[3], const float aNoseUp[3],
                              AxisMap& out, const char** err);

    /// 依次切换到下一个常见轴向组合（串口 k 键；贴反时快速试）
    void cycleAxisMap();

    /// 恢复 config.h 里的默认轴向
    void resetAxisMapToDefault();

    /// 从 Flash(NVS) 载入上次保存的轴向；返回是否成功载入
    bool loadAxisMap();

    /// 把当前轴向保存到 Flash(NVS)
    void saveAxisMap() const;

    bool isReady() const { return ready_; }

    // ---- 标定得到的零位偏置（诊断用）----
    /// 陀螺零偏（芯片坐标系，校准后应接近 0；|值| > 5°/s 说明校准失效或未校准）
    float gyroBiasX() const { return gyroBiasX_; }
    float gyroBiasY() const { return gyroBiasY_; }
    float gyroBiasZ() const { return gyroBiasZ_; }

    float accelOffsetX() const { return axOff_; }   ///< m/s^2
    float accelOffsetY() const { return ayOff_; }
    float accelOffsetZ() const { return azOff_; }

    /// 累计读取失败次数，用于判断 I2C 是否掉线
    uint32_t errorCount() const { return errCount_; }

private:
    bool writeReg(uint8_t reg, uint8_t value);
    bool readRegs(uint8_t reg, uint8_t* buf, size_t n);

    TwoWire* wire_ = nullptr;
    bool ready_ = false;
    uint32_t errCount_ = 0;

    float roll_ = 0, pitch_ = 0, yaw_ = 0;
    float gx_ = 0, gy_ = 0, gz_ = 0;
    float ax_ = 0, ay_ = 0, az_ = 0;
    float tempC_ = 0;

    // 陀螺零偏：保存在"芯片坐标系"原始值（不受轴向映射影响），
    // 因此切换轴向组合后无需重新校准陀螺。
    float gyroBiasX_ = 0, gyroBiasY_ = 0, gyroBiasZ_ = 0;

    // 加速度计零位偏置：保存在"机体坐标系"，仅在平放且轴向正确时标定
    float axOff_ = 0, ayOff_ = 0, azOff_ = 0;

    uint32_t lastUs_ = 0;
    AxisMap map_;
};
// 注：部分内容可能由AI生成
