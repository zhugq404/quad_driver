#include "imu.h"
#include <Preferences.h>
#include <math.h>

// ============================ MPU6050 寄存器 ============================
static constexpr uint8_t MPU_ADDR            = 0x68;
static constexpr uint8_t REG_SMPLRT_DIV      = 0x19;
static constexpr uint8_t REG_CONFIG          = 0x1A;
static constexpr uint8_t REG_GYRO_CONFIG     = 0x1B;
static constexpr uint8_t REG_ACCEL_CONFIG    = 0x1C;
static constexpr uint8_t REG_ACCEL_XOUT_H    = 0x3B;
static constexpr uint8_t REG_PWR_MGMT_1      = 0x6B;
static constexpr uint8_t REG_WHO_AM_I        = 0x75;

// 量程换算系数
static constexpr float GYRO_LSB_PER_DPS  = 65.5f;    // ±500 dps
static constexpr float ACCEL_LSB_PER_G   = 8192.0f;  // ±4g
static constexpr float G_TO_MS2          = 9.80665f;

// NVS
static constexpr const char* NVS_NS   = "imu";
static constexpr uint8_t     NVS_VER  = 1;

// 轴向映射的文字说明缓冲（axisMapName 返回它）
static char g_mapName[64] = "x+ y+ z+";

static void formatMapName(const IMU::AxisMap& m) {
    // 例： "x+ y- z-" 或 "y+ x- z+(置换)"
    const char ax[3] = {'x', 'y', 'z'};
    snprintf(g_mapName, sizeof(g_mapName), "%c%c %c%c %c%c",
             ax[m.px], m.sx > 0 ? '+' : '-',
             ax[m.py], m.sy > 0 ? '+' : '-',
             ax[m.pz], m.sz > 0 ? '+' : '-');
}

// ============================ 基础读写 ============================
bool IMU::writeReg(uint8_t reg, uint8_t value) {
    wire_->beginTransmission(MPU_ADDR);
    wire_->write(reg);
    wire_->write(value);
    return wire_->endTransmission() == 0;
}

bool IMU::readRegs(uint8_t reg, uint8_t* buf, size_t n) {
    wire_->beginTransmission(MPU_ADDR);
    wire_->write(reg);
    if (wire_->endTransmission(false) != 0) {      // repeated start
        errCount_++;
        return false;
    }
    const size_t got = wire_->requestFrom((int)MPU_ADDR, (int)n, (int)true);
    if (got != n) {
        errCount_++;
        return false;
    }
    for (size_t i = 0; i < n; ++i) buf[i] = wire_->read();
    return true;
}

// ============================ 初始化 ============================
bool IMU::begin(TwoWire& wire) {
    wire_ = &wire;
    resetAxisMapToDefault();

    uint8_t id = 0;
    if (!readRegs(REG_WHO_AM_I, &id, 1)) return false;
    // MPU6050 返回 0x68；部分兼容片返回 0x98
    if (id != 0x68 && id != 0x98) return false;

    writeReg(REG_PWR_MGMT_1, 0x80);   // 软复位
    delay(100);
    writeReg(REG_PWR_MGMT_1, 0x01);   // 唤醒，时钟源用陀螺 PLL（比内部 RC 稳）
    delay(10);

    writeReg(REG_CONFIG,       0x03); // DLPF 44Hz，兼顾噪声与延迟
    writeReg(REG_SMPLRT_DIV,   0x01); // 1kHz / (1+1) = 500Hz
    writeReg(REG_GYRO_CONFIG,  0x08); // ±500 dps
    writeReg(REG_ACCEL_CONFIG, 0x08); // ±4g

    delay(50);

    // 预热一次，确认能读出数据
    uint8_t buf[14];
    if (!readRegs(REG_ACCEL_XOUT_H, buf, 14)) return false;

    lastUs_ = micros();
    ready_ = true;
    return true;
}

// ============================ 数据更新 ============================
bool IMU::update() {
    uint8_t buf[14];
    if (!readRegs(REG_ACCEL_XOUT_H, buf, 14)) return false;

    const int16_t rawAx = (int16_t)((buf[0] << 8) | buf[1]);
    const int16_t rawAy = (int16_t)((buf[2] << 8) | buf[3]);
    const int16_t rawAz = (int16_t)((buf[4] << 8) | buf[5]);
    const int16_t rawT  = (int16_t)((buf[6] << 8) | buf[7]);
    const int16_t rawGx = (int16_t)((buf[8] << 8) | buf[9]);
    const int16_t rawGy = (int16_t)((buf[10] << 8) | buf[11]);
    const int16_t rawGz = (int16_t)((buf[12] << 8) | buf[13]);

    // 芯片坐标系下的物理量（陀螺先减"芯片坐标系"零偏）
    float c[3], w[3];
    c[0] = ((float)rawAx / ACCEL_LSB_PER_G) * G_TO_MS2;
    c[1] = ((float)rawAy / ACCEL_LSB_PER_G) * G_TO_MS2;
    c[2] = ((float)rawAz / ACCEL_LSB_PER_G) * G_TO_MS2;

    w[0] = ((float)rawGx / GYRO_LSB_PER_DPS) - gyroBiasX_;
    w[1] = ((float)rawGy / GYRO_LSB_PER_DPS) - gyroBiasY_;
    w[2] = ((float)rawGz / GYRO_LSB_PER_DPS) - gyroBiasZ_;

    // MPU6050 内部温度：T = TEMP_OUT / 340 + 36.53 (°C)
    // （MPU6500/MPU9250 的公式是 TEMP_OUT / 333.87 + 21，别混用）
    tempC_ = ((float)rawT / 340.0f) + 36.53f;

    // 轴向映射：芯片坐标系 -> 机体坐标系（x=前 y=右 z=上）
    ax_ = map_.sx * c[map_.px];   ay_ = map_.sy * c[map_.py];   az_ = map_.sz * c[map_.pz];
    gx_ = map_.sx * w[map_.px];   gy_ = map_.sy * w[map_.py];   gz_ = map_.sz * w[map_.pz];

    // 加速度计零位修正（标定后消除芯片固有偏置，未标定时为 0）
    ax_ -= axOff_;  ay_ -= ayOff_;  az_ -= azOff_;

    // ★ 符号约定统一（关键）：
    //   芯片坐标系下的恒等式（与安装方向无关）：
    //       d/dt[atan2(ay,az)]   = +gx
    //       d/dt[atan2(-ax,|·|)] = +gy
    //   而本工程约定 roll>0=右滚、pitch>0=抬头、yaw>0=右偏航，
    //   恰好是上述"教科书公式"的镜像 ⇒ 三轴陀螺取反：
    //       gx/gy 与下面的取反公式配套，保证互补滤波自洽；
    //       gz 取反把"逆时针为正"改为"顺时针（右偏航）为正"。
    gx_ = -gx_;  gy_ = -gy_;  gz_ = -gz_;

    // ---------------- 互补滤波 ----------------
    const uint32_t nowUs = micros();
    float dt = (nowUs - lastUs_) * 1e-6f;
    lastUs_ = nowUs;
    if (dt <= 0.0f || dt > 0.1f) dt = LOOP_DT;

    // 加速度计直接算出的倾角（长期准，短期噪声大）
    // 教科书公式 atan2(ay,az) / atan2(-ax,·) 的"正方向"是左滚 / 低头，
    // 本工程约定 roll>0=右滚、pitch>0=抬头 ⇒ 取反，与上面的陀螺符号配套。
    const float accelRoll  = atan2f(-ay_, az_) * RAD_TO_DEG;
    const float accelPitch = atan2f(ax_, sqrtf(ay_ * ay_ + az_ * az_)) * RAD_TO_DEG;

    // 陀螺积分（短期准，长期漂移）—— 与上面的加速度计角度同号
    roll_  += gx_ * dt;
    pitch_ += gy_ * dt;
    yaw_   += gz_ * dt;

    // 加速度计只在接近 1g（无剧烈机动加速度 / 振动）时才用于修正，
    // 否则高速运动时的"假倾角"会污染融合结果
    const float aMag = sqrtf(ax_ * ax_ + ay_ * ay_ + az_ * az_);
    const bool  accelTrust = (aMag > 0.6f * G_TO_MS2) && (aMag < 1.4f * G_TO_MS2);

    // 互补滤波权重 alpha = τ/(τ+dt)：500Hz 下 ≈0.998（每帧仅 0.2% 加速度计）
    const float alpha = COMP_FILTER_TAU / (COMP_FILTER_TAU + dt);
    if (accelTrust) {
        roll_  = alpha * roll_  + (1.0f - alpha) * accelRoll;
        pitch_ = alpha * pitch_ + (1.0f - alpha) * accelPitch;
    }

    // 角度归一化到 ±180°
    if (roll_  > 180.0f) roll_  -= 360.0f;
    if (roll_  < -180.0f) roll_ += 360.0f;
    if (pitch_ > 180.0f) pitch_ -= 360.0f;
    if (pitch_ < -180.0f) pitch_ += 360.0f;

    return true;
}

// ============================ 芯片坐标系原始加速度 ============================
bool IMU::readRawAccel(float out[3]) {
    uint8_t buf[6];
    if (!readRegs(REG_ACCEL_XOUT_H, buf, 6)) return false;
    out[0] = ((float)(int16_t)((buf[0] << 8) | buf[1]) / ACCEL_LSB_PER_G) * G_TO_MS2;
    out[1] = ((float)(int16_t)((buf[2] << 8) | buf[3]) / ACCEL_LSB_PER_G) * G_TO_MS2;
    out[2] = ((float)(int16_t)((buf[4] << 8) | buf[5]) / ACCEL_LSB_PER_G) * G_TO_MS2;
    return true;
}

// ============================ 零位校准（陀螺 + 加速度计）============================
bool IMU::calibrateGyro(uint16_t samples) {
    if (!ready_) return false;

    double sx = 0, sy = 0, sz = 0;         // 陀螺（芯片系）
    double sax = 0, say = 0, saz = 0;      // 加速度计（已映射到机体系）

    for (uint16_t i = 0; i < samples; ++i) {
        uint8_t buf[14];
        if (!readRegs(REG_ACCEL_XOUT_H, buf, 14)) return false;

        const int16_t rawAx = (int16_t)((buf[0]  << 8) | buf[1]);
        const int16_t rawAy = (int16_t)((buf[2]  << 8) | buf[3]);
        const int16_t rawAz = (int16_t)((buf[4]  << 8) | buf[5]);
        const int16_t rawGx = (int16_t)((buf[8]  << 8) | buf[9]);
        const int16_t rawGy = (int16_t)((buf[10] << 8) | buf[11]);
        const int16_t rawGz = (int16_t)((buf[12] << 8) | buf[13]);

        sx += (float)rawGx / GYRO_LSB_PER_DPS;
        sy += (float)rawGy / GYRO_LSB_PER_DPS;
        sz += (float)rawGz / GYRO_LSB_PER_DPS;

        const float c[3] = {
            ((float)rawAx / ACCEL_LSB_PER_G) * G_TO_MS2,
            ((float)rawAy / ACCEL_LSB_PER_G) * G_TO_MS2,
            ((float)rawAz / ACCEL_LSB_PER_G) * G_TO_MS2,
        };
        sax += map_.sx * c[map_.px];
        say += map_.sy * c[map_.py];
        saz += map_.sz * c[map_.pz];

        delay(2);   // 传感器 500Hz 更新，用 2ms 采样避免读到重复帧
    }

    // 陀螺零偏保存为"芯片坐标系"原始值（不乘映射），切换轴向组合后无需重新校准
    gyroBiasX_ = (float)(sx / samples);
    gyroBiasY_ = (float)(sy / samples);
    gyroBiasZ_ = (float)(sz / samples);

    // 加速度计零位：只有"平放且轴向正确"（机体 Z 读到 +g）时才可信。
    // 若轴向还是反的（Z 读到 -g），不标定，避免把偏差当成零位。
    const float meanAx = (float)(sax / samples);
    const float meanAy = (float)(say / samples);
    const float meanAz = (float)(saz / samples);
    if (meanAz > 0.5f * G_TO_MS2) {
        axOff_ = meanAx;
        ayOff_ = meanAy;
        azOff_ = meanAz - G_TO_MS2;
    } else {
        axOff_ = 0.0f;
        ayOff_ = 0.0f;
        azOff_ = 0.0f;
    }

    // 姿势自检：本工程把"校准当时的姿态"当作水平 0°，
    // 所以如果校准时飞机是歪的，零位里就带了一个假倾斜（飞机会一直想纠正它）。
    const float aRoll  = atan2f(-meanAy, meanAz) * RAD_TO_DEG;
    const float aPitch = atan2f(meanAx, sqrtf(meanAy * meanAy + meanAz * meanAz)) * RAD_TO_DEG;
    if (fabsf(aRoll) > 8.0f || fabsf(aPitch) > 8.0f) {
        Serial.printf("[校准] 警告：校准时机身不水平 (roll %+.1f° pitch %+.1f°)，零位会带偏差\n",
                      aRoll, aPitch);
        Serial.println("[校准] 请把飞机放在真正水平的台面上、静止 3 秒后重做 ca");
    }
    if (fabsf(gyroBiasX_) > 5.0f || fabsf(gyroBiasY_) > 5.0f || fabsf(gyroBiasZ_) > 5.0f) {
        Serial.printf("[校准] 警告：陀螺零偏偏大 (%.1f / %.1f / %.1f °/s)，可能校准时在动\n",
                      gyroBiasX_, gyroBiasY_, gyroBiasZ_);
        Serial.println("[校准] 请静止后重做 ca");
    }

    // 校准后把当前姿态作为"水平 0 度"基准
    roll_ = 0.0f;
    pitch_ = 0.0f;
    yaw_ = 0.0f;

    return true;
}

// ============================ 轴向映射 ============================
void IMU::setAxisMap(const AxisMap& m) {
    map_ = m;
    formatMapName(map_);
    // 零位偏置是"机体坐标系"下的量，换了映射就失效 ⇒ 清零
    axOff_ = ayOff_ = azOff_ = 0.0f;
    roll_ = 0.0f; pitch_ = 0.0f; yaw_ = 0.0f;
}

void IMU::resetAxisMapToDefault() {
    AxisMap m;
    m.px = 0; m.py = 1; m.pz = 2;
    m.sx = (int8_t)(IMU_FLIP_X >= 0 ? 1 : -1);
    m.sy = (int8_t)(IMU_FLIP_Y >= 0 ? 1 : -1);
    m.sz = (int8_t)(IMU_FLIP_Z >= 0 ? 1 : -1);
    setAxisMap(m);
}

const char* IMU::axisMapName() const {
    return g_mapName;
}

void IMU::cycleAxisMap() {
    // 常见的 8 种装法（都是刚体旋转，行列式 +1）
    static const AxisMap presets[] = {
        {0, 1, 2,  1,  1,  1},   // 标准：芯片面朝上，X 指机头
        {0, 1, 2,  1, -1, -1},   // 绕 X 转 180°（芯片面朝下，X 仍指机头）
        {0, 1, 2, -1,  1, -1},   // 绕 Y 转 180°
        {0, 1, 2, -1, -1,  1},   // 绕 Z 转 180°（机头朝反）
        {1, 0, 2,  1, -1,  1},   // 水平内转 90°
        {1, 0, 2, -1,  1,  1},   // 水平内转 -90°
        {0, 2, 1,  1,  1, -1},   // 立起来装（Y<->Z）
        {2, 1, 0,  1,  1,  1},   // 立起来装（X<->Z）
    };
    constexpr uint8_t N = sizeof(presets) / sizeof(presets[0]);

    static uint8_t idx = 0;
    // 若当前映射正好等于某个预设，就跳到下一个
    for (uint8_t i = 0; i < N; ++i) {
        if (presets[i].px == map_.px && presets[i].py == map_.py && presets[i].pz == map_.pz &&
            presets[i].sx == map_.sx && presets[i].sy == map_.sy && presets[i].sz == map_.sz) {
            idx = (uint8_t)((i + 1) % N);
            setAxisMap(presets[idx]);
            return;
        }
    }
    idx = 0;
    setAxisMap(presets[0]);
}

// 由两个姿态推导映射：平放(重力沿机体 -Z) + 机头朝上(重力沿机体 -X)
bool IMU::deriveAxisMap(const float aLevel[3], const float aNoseUp[3],
                        AxisMap& out, const char** err) {
    auto dominant = [](const float v[3], float& mag) -> int {
        int k = 0;
        for (int i = 1; i < 3; ++i) {
            if (fabsf(v[i]) > fabsf(v[k])) k = i;
        }
        mag = fabsf(v[k]);
        return k;
    };
    auto norm = [](const float v[3]) -> float {
        return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    };

    const float nL = norm(aLevel);
    const float nN = norm(aNoseUp);

    if (nL < 0.6f * G_TO_MS2 || nL > 1.5f * G_TO_MS2) {
        *err = "第1步不合格：读取到的加速度不像 1g，请重新水平静置";
        return false;
    }
    if (nN < 0.6f * G_TO_MS2 || nN > 1.5f * G_TO_MS2) {
        *err = "第2步不合格：读取到的加速度不像 1g，请机头朝上竖直举稳";
        return false;
    }

    float dL = 0, dN = 0;
    const int pz = dominant(aLevel, dL);
    const int px = dominant(aNoseUp, dN);

    if (dL < 0.75f * nL) {
        *err = "第1步不合格：机身没有放水平（重力没落在单一轴上）";
        return false;
    }
    if (dN < 0.75f * nN) {
        *err = "第2步不合格：机头没竖直朝上（重力没落在单一轴上）";
        return false;
    }
    if (px == pz) {
        *err = "两步姿态相同：第2步要把机头朝正上方举起来（不是原地转圈）";
        return false;
    }

    out.px = (uint8_t)px;
    out.sx = (int8_t)(aNoseUp[px] > 0 ? 1 : -1);   // 机头方向 = 重力方向
    out.pz = (uint8_t)pz;
    out.sz = (int8_t)(aLevel[pz] > 0 ? 1 : -1);    // 机背方向 = 重力方向
    out.py = (uint8_t)(3 - px - pz);               // 剩下的那个轴

    // 保持右手系（行列式 +1）：sy = 排列奇偶 * sx * sz
    const int perm[3] = {px, out.py, pz};
    int inv = 0;
    for (int i = 0; i < 3; ++i)
        for (int j = i + 1; j < 3; ++j)
            if (perm[i] > perm[j]) ++inv;
    const int parity = (inv % 2 == 0) ? 1 : -1;
    out.sy = (int8_t)(parity * out.sx * out.sz);
    return true;
}

// ============================ NVS 持久化 ============================
void IMU::saveAxisMap() const {
    Preferences p;
    if (!p.begin(NVS_NS, false)) return;
    p.putUChar("ver", NVS_VER);
    p.putUChar("px", map_.px);
    p.putUChar("py", map_.py);
    p.putUChar("pz", map_.pz);
    p.putChar("sx", map_.sx);
    p.putChar("sy", map_.sy);
    p.putChar("sz", map_.sz);
    p.end();
}

bool IMU::loadAxisMap() {
    Preferences p;
    if (!p.begin(NVS_NS, true)) return false;
    const uint8_t ver = p.getUChar("ver", 0);
    AxisMap m;
    if (ver == NVS_VER) {
        m.px = p.getUChar("px", 0);
        m.py = p.getUChar("py", 1);
        m.pz = p.getUChar("pz", 2);
        m.sx = (int8_t)p.getChar("sx", 1);
        m.sy = (int8_t)p.getChar("sy", 1);
        m.sz = (int8_t)p.getChar("sz", 1);
    }
    p.end();
    if (ver != NVS_VER) return false;

    // 合法性检查：必须是三个不同轴的排列，且行列式 +1
    if (m.px > 2 || m.py > 2 || m.pz > 2) return false;
    if (m.px == m.py || m.px == m.pz || m.py == m.pz) return false;
    const int perm[3] = {m.px, m.py, m.pz};
    int inv = 0;
    for (int i = 0; i < 3; ++i)
        for (int j = i + 1; j < 3; ++j)
            if (perm[i] > perm[j]) ++inv;
    const int det = ((inv % 2 == 0) ? 1 : -1) * m.sx * m.sy * m.sz;
    if (det != 1) return false;

    setAxisMap(m);
    return true;
}
// 注：部分内容可能由AI生成
