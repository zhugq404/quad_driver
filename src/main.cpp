/**
 * @file main.cpp
 * @brief ESP32 四轴 —— 硬件驱动自检程序
 *
 * 本程序用于验证全部硬件驱动是否工作正常，不涉及实际飞行。
 * 上电后通过串口（115200）输入命令逐项测试。
 *
 * 串口命令：
 *   1  逐个点动四个电机（每个转 0.6 秒）
 *   2  四个电机同时转 2 秒（25% 油门）
 *   3  IMU 数据流（50Hz 打印，再按 3 停止）
 *   4  气压计数据（50Hz 打印，再按 4 停止）
 *   5  电池电压连续打印
 *   6  蜂鸣器测试（三短一长）
 *   7  一键全项自检
 *   8  PID 台架测试（电机不转，观察输出）
 *   9  进入/退出飞行模式（手机解锁后飞行）
 *   k  切换 IMU 轴向组合（传感器贴反时修正姿态方向）
 *   0  全部停止
 *   ?  打印帮助
 *
 * ⚠️ 测试电机前必须拆除桨叶！
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <math.h>
#include <stdarg.h>     // va_list（调试面板的格式化输出用）
#include <esp_system.h> // esp_reset_reason()：排查"电机一转就重启"

#include "config.h"
#include "motor.h"
#include "imu.h"
#include "baro.h"
#include "battery.h"
#include "buzzer.h"
#include "pid.h"
#include "mixer.h"
#include "controller.h"
#include "alt_hold.h"
#include "rc_link.h"

// ============================ 全局对象 ============================
static MotorGroup motors;
static IMU        imu;
static Baro       baro;
static Battery    battery;
static Buzzer     buzzer;
static Controller controller;
static AltHold    altHold;
static RcLink     rc;

static bool imuOk   = false;
static bool baroOk  = false;
static bool armed   = false;   ///< 是否已解锁（仅 Fly 模式有效）

// ---------------------------- 附加飞行功能 ----------------------------
/// 无头模式：解锁瞬间的机头方向作为"前方"，摇杆方向与飞机朝向解耦
static bool  headless      = false;
static float headlessYawRef = 0.0f;

/// 一键起飞 / 自动降落
enum class AutoAction : uint8_t { None, Takeoff, Land };
static AutoAction autoAction = AutoAction::None;
static uint32_t   autoStartMs = 0;
static uint32_t   autoLandDurationMs = 0;   ///< 自动降落的兜底时长（气压计判不出落地时用）

/// 定高常开：解锁后只要把油门推过 ALT_AUTO_ON_THR，就自动转入定高
static bool     altAutoOn = true;    ///< 是否允许"自动进入定高"（手动关定高会置 false）
static uint32_t altExitMs = 0;       ///< 定高状态下油门杆拉到底的起始时刻
static uint32_t ahOnMs    = 0;       ///< 定高本次开启的时刻（拉到底退出要在 3 秒后才允许）

/// 单杆模式：只用左摇杆（上=升 下=降 左右=转向），自动保持水平，右摇杆不参与
static bool soloMode = true;

// ============================ 运行模式 ============================
enum class Mode : uint8_t {
    Idle,
    MotorSweep,
    MotorAll,
    ImuStream,
    BaroStream,
    BatteryStream,
    PidBench,
    PinTest,      ///< 单脚 100% 输出，用万用表量电压（查"某个脚不出 PWM"）
    Fly,          ///< 实际飞行：遥控 -> 串级 PID -> 混控 -> 电机
};

static Mode mode = Mode::Idle;

// 电机逐个点动的状态
static int      sweepIndex   = 0;
static uint32_t sweepStartMs = 0;
static bool     sweepRunning = false;

// 引脚输出测试（pin 命令）当前测到第几个
static int      pinTestIdx   = -1;

// ============================ 时基 ============================
static uint32_t lastLoopUs   = 0;
static uint32_t lastBatteryMs = 0;
static uint32_t lastBaroMs    = 0;
static uint32_t lastPrintMs   = 0;

// ======================= 传感器健康计数（看门狗用） =======================
static uint32_t lastSensorCheckMs = 0;
static uint32_t imuFail_  = 0;   ///< IMU 连续读取失败次数（≈500Hz 计数）
static uint32_t baroFail_ = 0;   ///< 气压计连续读取失败次数（≈50Hz 计数）

static constexpr uint32_t LOOP_DT_US = (uint32_t)(LOOP_DT * 1e6f);

// ============================ 辅助函数 ============================
static void printHelp() {
    Serial.println();
    Serial.println("=============== 四轴驱动自检 ===============");
    Serial.println(" 1  逐个点动四个电机（必须拆桨！）");
    Serial.println(" 2  四个电机同时转 2 秒");
    Serial.println(" 3  IMU 数据流 开/关");
    Serial.println(" 4  气压计数据 开/关");
    Serial.println(" 5  电池电压 开/关");
    Serial.println(" 6  蜂鸣器测试");
    Serial.println(" 7  一键全项自检");
    Serial.println(" 8  PID 台架测试（电机不转）");
    Serial.println(" 9  进入/退出 飞行模式（手机解锁后飞行）");
    Serial.println("----- 飞行功能（手机上都有按钮）-----");
    Serial.println(" a  定高 开/关（油门杆居中=保持高度，推杆=升降）");
    Serial.println(" u  无头模式 开/关（锁定解锁时的机头方向为前方）");
    Serial.println(" o  一键起飞（自动升到 1 米并定高悬停）");
    Serial.println(" d  自动降落（自动降到地面并停桨）");
    Serial.println(" g x.x  设定目标高度（米，例：g1.5；定高未开则自动打开）");
    Serial.println(" b  电池电压诊断（ADC 原始值 / 毫伏 / 校准方式）");
    Serial.println(" w  引脚输出测试（四个电机脚依次 100%，万用表量 3.3V）");
    Serial.println(" k  切换 IMU 轴向映射（贴反时快速试）");
    Serial.println("----- 校准（手机上也能做：连 WiFi 后网页点『调试』）-----");
    Serial.println(" c  水平校准（陀螺零偏 + 加速度计零位，需静止平放）");
    Serial.println(" l  方向校准 1/2：平放（记录重力方向）");
    Serial.println(" n  方向校准 2/2：机头朝上（自动算出轴向并存 Flash）");
    Serial.println(" p  查看状态（轴向/姿态/电压/气压）");
    Serial.println(" r  恢复默认轴向");
    Serial.println(" v  自检方向校准算法（不需要真摆放）");
    Serial.println(" 0  全部停止");
    Serial.println(" ?  帮助");
    Serial.println("============================================");
}

static void printDriverStatus() {
    Serial.println();
    Serial.println("---------- 硬件初始化结果 ----------");
    Serial.printf("  I2C (SDA=%d SCL=%d) : OK\r\n", PIN_I2C_SDA, PIN_I2C_SCL);
    Serial.printf("  MPU6050            : %s\r\n", imuOk ? "OK" : "FAIL");
    if (baroOk) {
        Serial.printf("  BMP280             : OK (I2C 地址 0x%02X)\r\n", baro.address());
    } else if (baro.detectedId() != 0) {
        Serial.printf("  BMP280             : FAIL (探测到芯片 ID 0x%02X，非 BMP280 0x58)\r\n",
                      baro.detectedId());
    } else {
        Serial.printf("  BMP280             : FAIL (I2C 无应答，检查接线/供电)\r\n");
    }
    Serial.printf("  DRV8833 x2         : 4 路 PWM 已配置\r\n");
    Serial.printf("  电池检测脚          : GPIO%d (ADC, 校准 %s)\r\n",
                  PIN_VBAT_SENSE, battery.calName());
    Serial.printf("  蜂鸣器             : GPIO%d\r\n", PIN_BUZZER);
    if (imuOk) {
        Serial.printf("  IMU 温度           : %.1f C\r\n", imu.temperatureC());
        Serial.printf("  IMU 轴向映射        : %s\r\n", imu.axisMapName());
        Serial.printf("  IMU 加速度零位      : %+.3f / %+.3f / %+.3f m/s2\r\n",
                      imu.accelOffsetX(), imu.accelOffsetY(), imu.accelOffsetZ());
    }
    Serial.println("------------------------------------");
}

/// 上锁：停桨、关定高、清空控制器状态（积分/微分）
static void disarm() {
    armed = false;
    controller.reset();
    altHold.enable(false, 0.0f, 0.0f);
    autoAction = AutoAction::None;
    altExitMs  = 0;
    ahOnMs     = 0;
    altAutoOn  = true;      ///< 下次解锁仍然"定高常开"
    // 关键：上锁后自动回到"待机"模式。
    // 否则模式会一直停在 Fly，而校准 / 定高 / 一键起飞都要求"非飞行模式"，
    // 表现就是"解锁一次再上锁，就得回串口敲 0 或 9 才能再操作"。
    if (mode == Mode::Fly) mode = Mode::Idle;
}

/// 解锁：清控制器；重新标定地面气压（定高零点在这里确定）；无头模式记下机头方向
static void armNow() {
    armed = true;
    controller.reset();
    altHold.enable(false, 0.0f, 0.0f);   // 定高先关：等推油门起飞那一刻自动进入
    altAutoOn = true;
    altExitMs = 0;
    ahOnMs    = 0;
    if (baroOk) baro.setGroundLevel(8, 8);  // 8x8ms=64ms，别卡住遥控循环，此时电机还没转，是安全时刻
    if (headless) headlessYawRef = imu.yaw();
    Serial.println(soloMode
        ? "[解锁] 单杆模式：左摇杆 上=升 下=降 左右=转向；推过 35% 自动进入定高"
        : "[解锁] 电机待命：油门往上推就起飞，推过 35% 自动进入定高；右摇杆控制前后左右");
}

static void stopAllOutputs() {
    motors.stopAll();
    disarm();
    sweepRunning = false;
}

/// 切换运行模式；离开飞行模式时自动上锁
static void setMode(Mode m) {
    if (mode == Mode::Fly && m != Mode::Fly) disarm();
    mode = m;
}

// ===========================================================================
// 调试命令（网页"调试"面板 与 串口 共用）
//   ca   水平校准：陀螺零偏 + 加速度计零位 + 水平基准
//   lvl  方向校准第1步：平放，记录重力方向
//   nose 方向校准第2步：机头朝正上方举起，自动解出轴向并保存到 Flash
//   ps   查看状态
//   rst  恢复默认轴向
// ===========================================================================

/// 同时输出到串口和手机调试面板（不换行）
static void say(const char* s) {
    Serial.println(s);
    rc.sendLog(s);
}

/// 带格式的输出（同上）
static void sayf(const char* fmt, ...) {
    char b[192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    say(b);
}

/// 采集一段时间的"芯片坐标系"原始加速度均值（用于方向校准）
static bool sampleRawAccel(float out[3]) {
    const int N = 200;                       // 200 次 × 2ms ≈ 0.4s
    double s[3] = {0, 0, 0};
    for (int i = 0; i < N; ++i) {
        float v[3];
        if (!imu.readRawAccel(v)) return false;
        s[0] += v[0];  s[1] += v[1];  s[2] += v[2];
        delay(2);
        if ((i % 40) == 0) rc.update();      // 顺便保持遥控链路
    }
    for (int k = 0; k < 3; ++k) out[k] = (float)(s[k] / N);
    return true;
}

/// 校准前置检查：必须已上锁且不在飞行模式
static bool canCalibrate() {
    if (!imuOk) {
        say("[错误] IMU 未初始化，无法校准");
        return false;
    }
    if (armed || mode == Mode::Fly) {
        say("[错误] 请先上锁并退出飞行模式（串口按 0 停止 / 9 退出）");
        return false;
    }
    return true;
}

/// ca —— 水平校准
static void actCalibrate() {
    if (!canCalibrate()) {
        rc.sendNotice("请先上锁");
        return;
    }
    say("[校准] 陀螺零偏 + 加速度计零位 + 水平基准，保持静止平放…");
    rc.sendNotice("校准中，请保持静止平放…");
    rc.update();
    if (imu.calibrateGyro(800)) {
        controller.reset();
        sayf("[校准] 完成！加速度零位 %+.3f / %+.3f / %+.3f m/s2",
             imu.accelOffsetX(), imu.accelOffsetY(), imu.accelOffsetZ());
        sayf("[校准] 当前姿态 roll=%+.1f°  pitch=%+.1f°  yaw=%+.1f°",
             imu.roll(), imu.pitch(), imu.yaw());
        rc.sendNotice("水平校准完成");
    } else {
        say("[校准] 失败：I2C 读取错误");
        rc.sendNotice("水平校准失败");
    }
}

/// lvl —— 方向校准第1步：平放
static bool axisLevelOk = false;
static float axisLevelAccel[3];
static void actAxisLevel() {
    if (!canCalibrate()) return;
    say("【方向校准 1/2】正在记录【平放】姿态（0.4 秒，请勿移动）…");
    rc.update();
    if (!sampleRawAccel(axisLevelAccel)) {
        say("[错误] I2C 读取失败");
        return;
    }
    sayf("  芯片坐标系重力向量 = %+.2f / %+.2f / %+.2f m/s2",
         axisLevelAccel[0], axisLevelAccel[1], axisLevelAccel[2]);
    const float n = sqrtf(axisLevelAccel[0]*axisLevelAccel[0] +
                          axisLevelAccel[1]*axisLevelAccel[1] +
                          axisLevelAccel[2]*axisLevelAccel[2]);
    if (n < 0.6f * 9.8f || n > 1.5f * 9.8f) {
        say("[错误] 模长不像 1g，请把飞机静止放平后重试");
        axisLevelOk = false;
        return;
    }
    axisLevelOk = true;
    say("  OK。请把【机头朝正上方竖直举起】，稳住后点『方向校准·机头朝上』(nose)");
    rc.sendNotice("已记录平放，请机头朝上");
}

/// nose —— 方向校准第2步：机头朝上，解算并保存
static void actAxisNoseUp() {
    if (!canCalibrate()) return;
    if (!axisLevelOk) {
        say("[错误] 请先做第1步：把飞机平放后点『方向校准·平放』(lvl)");
        rc.sendNotice("请先做平放那一步");
        return;
    }
    say("【方向校准 2/2】正在记录【机头朝上】姿态（0.4 秒，请勿移动）…");
    rc.update();
    float aNose[3];
    if (!sampleRawAccel(aNose)) {
        say("[错误] I2C 读取失败");
        return;
    }
    sayf("  芯片坐标系重力向量 = %+.2f / %+.2f / %+.2f m/s2",
         aNose[0], aNose[1], aNose[2]);

    IMU::AxisMap m;
    const char* err = "";
    if (!IMU::deriveAxisMap(axisLevelAccel, aNose, m, &err)) {
        sayf("[错误] %s", err);
        rc.sendNotice("方向校准失败，请看调试面板");
        return;
    }
    imu.setAxisMap(m);
    imu.saveAxisMap();                    // 存 Flash，掉电不丢
    controller.reset();
    sayf("[校准] 成功！轴向映射 = %s （已存 Flash）", imu.axisMapName());
    say("【请验证】把飞机平放，机头抬起 → 俯仰应变为【正】；右侧压低 → 横滚应变为【正】");
    say("【下一步】平放好后点『水平校准』(ca) 消除零位（必做）");
    rc.sendNotice("方向校准完成，请再做水平校准");
}

/// rst —— 恢复默认轴向
static void actResetAxis() {
    imu.resetAxisMapToDefault();
    controller.reset();
    sayf("[轴向] 已恢复默认：%s", imu.axisMapName());
    rc.sendNotice("已恢复默认轴向");
}

/// ps —— 查看状态
static void actPrintStatus() {
    say("---------- 状态 ----------");
    if (imuOk) {
        sayf("轴向映射  : %s", imu.axisMapName());
        sayf("姿态      : roll=%+.1f°  pitch=%+.1f°  yaw=%+.1f°", imu.roll(), imu.pitch(), imu.yaw());
        sayf("陀螺      : %+.1f / %+.1f / %+.1f °/s", imu.gyroX(), imu.gyroY(), imu.gyroZ());
        sayf("加速度    : %+.2f / %+.2f / %+.2f m/s2  (平放应 0/0/+9.8)",
             imu.accelX(), imu.accelY(), imu.accelZ());
        sayf("加速度零位: %+.3f / %+.3f / %+.3f m/s2",
             imu.accelOffsetX(), imu.accelOffsetY(), imu.accelOffsetZ());
        sayf("陀螺零偏  : %+.1f / %+.1f / %+.1f °/s  (静止放平应≈0；偏大就重做 ca)",
             imu.gyroBiasX(), imu.gyroBiasY(), imu.gyroBiasZ());
        sayf("温度      : %.1f C", imu.temperatureC());
    } else {
        say("IMU       : 未初始化");
    }
    if (battery.senseOk()) {
        sayf("电池      : %.2f V (%s)", battery.voltage(), Battery::stateName(battery.state()));
    } else {
        sayf("电池      : 未接检测线（ADC %u/4095, 中点 %u mV）→ 不报警、可解锁",
             battery.rawCount(), battery.pinMilliVolts());
    }
    if (baroOk) {
        sayf("气压/高度 : %.0f Pa / %+.2f m", baro.pressurePa(), baro.altitudeM());
    }
    sayf("运行模式  : %s", mode == Mode::Fly ? "飞行" : "非飞行");
    sayf("电机状态  : %s", armed ? "已解锁" : "已上锁");
    sayf("传感器    : IMU %s (连错 %u)  BMP280 %s (连错 %u)",
         imuOk ? "OK" : "失联", (unsigned)imuFail_,
         baroOk ? "OK" : "失联", (unsigned)baroFail_);
    sayf("定高/无头 : %s / %s", 
         altHold.enabled() ? "开" : "关", headless ? "开" : "关");
    sayf("单杆模式  : %s", soloMode ? "开（只用左摇杆）" : "关（两个摇杆都参与）");
    if (altHold.enabled()) {
        sayf("  目标高度: %.2f m  当前 %.2f m  升降 %+.2f m/s  悬停油门 %.2f",
             altHold.target(), altHold.altitude(), altHold.rate(), altHold.hoverThrottle());
    }
    if (autoAction != AutoAction::None) {
        sayf("  自动动作: %s", autoAction == AutoAction::Takeoff ? "起飞中" : "降落中");
    }
}

/// tmap —— 自检：把 24 种安装方向喂给 deriveAxisMap，看能否正确还原
/// （不需要物理摆放就能验证"方向校准"的算法是否正确）
static void actTestAxisMap() {
    static const int perms[6][3] = {{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};
    static const int signs[8][3] = {{1,1,1},{1,1,-1},{1,-1,1},{1,-1,-1},
                                    {-1,1,1},{-1,1,-1},{-1,-1,1},{-1,-1,-1}};
    const float g = 9.80665f;
    int n = 0, pass = 0, bad = 0;

    for (int pi = 0; pi < 6; ++pi) {
        for (int si = 0; si < 8; ++si) {
            const int* p = perms[pi];
            const int* s = signs[si];
            const int inv = (p[0] > p[1]) + (p[0] > p[2]) + (p[1] > p[2]);
            const int parity = (inv % 2 == 0) ? 1 : -1;
            if (parity * s[0] * s[1] * s[2] != 1) continue;   // 只取真实刚体旋转

            ++n;
            // 模拟：平放时"上"= 机体 +Z；机头朝上时"上"= 机体 +X
            float rl[3] = {0, 0, 0}, rn[3] = {0, 0, 0};
            rl[p[2]] = g * s[2];
            rn[p[0]] = g * s[0];
            rl[(p[2] + 1) % 3] += 0.03f * g;   // 加点噪声，顺带验证阈值
            rn[(p[0] + 2) % 3] += 0.03f * g;

            IMU::AxisMap m;
            const char* err = "";
            if (IMU::deriveAxisMap(rl, rn, m, &err) &&
                m.px == p[0] && m.sx == s[0] &&
                m.py == p[1] && m.sy == s[1] &&
                m.pz == p[2] && m.sz == s[2]) {
                ++pass;
            } else {
                ++bad;
                char got[32];
                snprintf(got, sizeof(got), "%c%c %c%c %c%c",
                         "xyz"[m.px], m.sx > 0 ? '+' : '-',
                         "xyz"[m.py], m.sy > 0 ? '+' : '-',
                         "xyz"[m.pz], m.sz > 0 ? '+' : '-');
                sayf("  [FAIL] 期望 %c%c %c%c %c%c，得到 %s",
                     "xyz"[p[0]], s[0] > 0 ? '+' : '-',
                     "xyz"[p[1]], s[1] > 0 ? '+' : '-',
                     "xyz"[p[2]], s[2] > 0 ? '+' : '-', got);
            }
        }
    }
    sayf("[自检] 方向校准算法：%d 种装法，通过 %d，失败 %d", n, pass, bad);

    // 反向用例：两步姿态相同、姿态斜着不正，都应被拒绝
    int rejPass = 0, rejBad = 0;
    {
        const float a[3] = {0.10f, 0.20f, g};          // 两次都平放
        IMU::AxisMap m; const char* e = "";
        if (IMU::deriveAxisMap(a, a, m, &e)) ++rejBad; else ++rejPass;
    }
    {
        const float a1[3] = {0.6f * g, 0.6f * g, 0.6f * g};   // 第一步歪着
        const float a2[3] = {g, 0.05f, 0.05f};
        IMU::AxisMap m; const char* e = "";
        if (IMU::deriveAxisMap(a1, a2, m, &e)) ++rejBad; else ++rejPass;
    }
    {
        const float a1[3] = {0.05f, 0.05f, g};
        const float a2[3] = {0.7f * g, 0.7f * g, 0.1f * g};   // 第二步歪着
        IMU::AxisMap m; const char* e = "";
        if (IMU::deriveAxisMap(a1, a2, m, &e)) ++rejBad; else ++rejPass;
    }
    sayf("[自检] 异常姿态应被拒绝：通过 %d / 3", rejPass);
    if (rejBad) sayf("       有 %d 个异常姿态没被挡住", rejBad);
    if (pass == n && bad == 0 && rejBad == 0) say("[自检] 结论：方向校准算法 OK");
    else say("[自检] 结论：方向校准算法有问题，请反馈");
}

// ===========================================================================
// 飞行功能（定高 / 一键起飞 / 自动降落 / 无头模式 / 电池诊断）
// ===========================================================================

/// 定高开关
static void actAltHold(bool on) {
    if (on && !baroOk) { say("[定高] 气压计未就绪，无法开启"); return; }
    if (on && !armed)  { say("[定高] 请先解锁再开定高"); return; }
    altHold.enable(on, baro.altitudeM(), rc.command().throttle);
    altExitMs = 0;
    ahOnMs    = on ? millis() : 0;
    if (on) {
        altAutoOn = true;
        sayf("[定高] 已开启，目标 %.2f 米；油门杆居中=保持高度，推杆=升降", altHold.target());
    } else {
        // 手动关掉定高就尊重用户：本次解锁期间不再自动进入
        altAutoOn = false;
        say("[定高] 已关闭，油门恢复手动（本次解锁不再自动定高，重新解锁可恢复）");
    }
}

/// 控制端随时设定目标高度（定高未开则自动打开）
static void actSetTargetAlt(float m) {
    if (!baroOk) { say("[定高] 气压计未就绪，无法设定高度"); return; }
    if (!altHold.enabled()) {
        if (!armed) { say("[定高] 请先解锁再设定高度"); return; }
        altHold.enable(true, baro.altitudeM(), rc.command().throttle);
        ahOnMs = millis();
        say("[定高] 已自动开启");
    }
    altHold.setTarget(m);
    sayf("[定高] 目标高度 %.2f 米", altHold.target());
}

/// 无头模式开关
static void actHeadless(bool on) {
    headless = on;
    if (on) {
        headlessYawRef = imu.yaw();
        sayf("[无头] 已开启：以当前机头方向(%.0f°)为前方，摇杆前后左右与机头朝向无关",
             headlessYawRef);
    } else {
        say("[无头] 已关闭：恢复机头跟随");
    }
}

/// 一键起飞：解锁 -> 自动升到 TAKEOFF_ALT_M -> 定高悬停
static void actTakeoff() {
    if (autoAction == AutoAction::Takeoff) { say("[自动] 正在起飞中"); return; }
    if (!imuOk || !baroOk) { say("[自动] 起飞需要 IMU 和气压计都就绪（串口 p 查看）"); return; }
    if (!battery.flightOk()) { say("[自动] 电池电压过低，拒绝起飞"); return; }
    if (!rc.isAlive()) { say("[自动] 遥控未连接，拒绝起飞"); return; }
    // 必须让手机上的"解锁"开关保持打开：这是飞行中的"人还在"信号，
    // 一旦开关断开（关页面/断 WiFi），飞机会立刻停桨。
    if (!rc.command().armed) {
        say("[自动] 请先在手机上点『解锁』，再点『一键起飞』");
        return;
    }
    if (fabsf(imu.roll()) > 12.0f || fabsf(imu.pitch()) > 12.0f) {
        say("[自动] 起飞前请把飞机放平（当前倾角过大）");
        return;
    }

    if (mode != Mode::Fly) setMode(Mode::Fly);
    armNow();
    altHold.enableWithTarget(TAKEOFF_ALT_M, TAKEOFF_HOVER, baro.altitudeM());
    ahOnMs = millis();
    autoAction  = AutoAction::Takeoff;
    autoStartMs = millis();
    buzzer.beep(200);
    sayf("[自动] 一键起飞：目标 %.1f 米，正在自动加油门", TAKEOFF_ALT_M);
}

/// 自动降落：定高转目标 0 米 -> 判断落地 -> 停桨
static void actAutoLand() {
    if (!armed) { say("[自动] 当前未解锁，不需要降落"); return; }
    if (autoAction == AutoAction::Land) { say("[自动] 正在降落中"); return; }

    const float a = baroOk ? baro.altitudeM() : 1.0f;
    // 按约 0.5m/s 估算降落时长，作为"气压计判断不出来"时的兜底
    autoLandDurationMs = (uint32_t)(1000.0f + (a / 0.5f) * 1000.0f);

    if (!altHold.enabled()) altHold.enable(true, a, rc.command().throttle);
    altHold.setTarget(0.0f, true);        ///< 允许目标高度为 0（贴地）

    autoAction  = AutoAction::Land;
    autoStartMs = millis();
    say("[自动] 自动降落中，请确认下方无人");
}

/// 电池检测诊断（排查"一直 0V / 一直报耗尽"）
static void actBatteryDiag() {
    battery.update();
    Serial.println();
    Serial.println("---------- 电池检测诊断 ----------");
    Serial.printf("  GPIO%d 原始值    : %u / 4095\r\n", PIN_VBAT_SENSE, battery.rawCount());
    Serial.printf("  分压中点电压     : %u mV\r\n", battery.pinMilliVolts());
    Serial.printf("  换算电池电压     : %.3f V  (中点 x %.2f x %.3f)\r\n",
                  battery.voltage(), VBAT_DIVIDER, VBAT_TRIM);
    Serial.printf("  ADC 校准方式     : %s\r\n", battery.calName());
    Serial.printf("  检测线           : %s\r\n",
                  battery.senseOk() ? "已接" : "未接（中点<0.8V，已自动放行不报警）");
    Serial.printf("  电池状态         : %s\r\n", Battery::stateName(battery.state()));
    Serial.println("  排查顺序：");
    Serial.println("   1. 万用表量 GPIO34 对 GND：应在 1.5~2.1V（1S 电池）；");
    Serial.println("      若表量到 1.9V 而这里\"分压中点\"是 0mV → 线没插到 GPIO34 上。");
    Serial.println("   2. 若表量到 0V → 分压上端(100k)没接到电池正极，或下端(100k)悬空。");
    Serial.println("   3. 读数偏小/偏大 → 改 config.h 的 VBAT_TRIM（实测值 ÷ 显示值）。");
    Serial.println("----------------------------------");
}

/// 引脚输出测试：四个电机脚依次输出 100%（每脚 2.5 秒）
/// 万用表直流档量该脚对 GND：正常 ≈3.3V，0V 说明这个脚没输出
/// （换脚后第一件事就该跑这个，确认新脚真的有 PWM）
static void actPinTest() {
    stopAllOutputs();
    setMode(Mode::PinTest);
    sweepStartMs = millis();
    pinTestIdx   = -1;
    say("[测试] 引脚输出测试：四个电机脚依次 100% 输出，每脚 2.5 秒（务必拆桨）");
    say("[测试] 万用表直流档量 该脚-对-GND：正常 ≈3.3V，0V = 该脚无输出");
}

/// 调试命令入口（不分大小写、忽略空格）
static void runDebugCommand(const char* in) {
    char cmd[24];
    size_t j = 0;
    for (const char* p = in; *p && j < sizeof(cmd) - 1; ++p) {
        if (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') continue;
        cmd[j++] = (char)tolower((unsigned char)*p);
    }
    cmd[j] = '\0';
    if (j == 0) return;

    if (!strcmp(cmd, "ca"))        { actCalibrate();   return; }
    if (!strcmp(cmd, "lvl"))       { actAxisLevel();   return; }
    if (!strcmp(cmd, "nose"))      { actAxisNoseUp();  return; }
    if (!strcmp(cmd, "rst"))       { actResetAxis();   return; }
    if (!strcmp(cmd, "ps"))        { actPrintStatus(); return; }
    if (!strcmp(cmd, "tmap"))      { actTestAxisMap(); return; }
    if (!strcmp(cmd, "bat"))       { actBatteryDiag(); return; }
    if (!strcmp(cmd, "ah"))        { actAltHold(!altHold.enabled()); return; }
    if (!strcmp(cmd, "ahon"))      { actAltHold(true);  return; }
    if (!strcmp(cmd, "ahoff"))     { actAltHold(false); return; }
    if (!strcmp(cmd, "hl"))        { actHeadless(!headless); return; }
    if (!strcmp(cmd, "to"))        { actTakeoff();     return; }
    if (!strcmp(cmd, "ld"))        { actAutoLand();    return; }
    if (!strcmp(cmd, "pin"))       { actPinTest();     return; }
    if (!strcmp(cmd, "solo") || !strcmp(cmd, "solo1") || !strcmp(cmd, "solo0")) {
        if      (!strcmp(cmd, "solo1")) soloMode = true;
        else if (!strcmp(cmd, "solo0")) soloMode = false;
        else                             soloMode = !soloMode;
        sayf("[单杆] %s：%s", soloMode ? "已开启" : "已关闭",
             soloMode ? "只用左摇杆 上=升 下=降 左右=转向，自动保持水平"
                      : "左右两个摇杆都参与（横滚/俯仰由右摇杆控制）");
        return;
    }
    if (cmd[0] == 'g' || !strncmp(cmd, "alt", 3)) {
        const char* num = (cmd[0] == 'g') ? cmd + 1 : cmd + 3;
        if (*num == '\0') { sayf("[定高] 当前目标 %.2f 米（用法：g1.5）", altHold.target()); return; }
        actSetTargetAlt(atof(num));
        return;
    }
    if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
        say("可用调试命令：");
        say("  ca    水平校准（陀螺零偏+加速度计零位+水平基准，需静止平放）");
        say("  lvl   方向校准 1/2：飞机平放，记录重力方向");
        say("  nose  方向校准 2/2：机头朝正上方举起，自动算出轴向并存 Flash");
        say("  ps    查看状态（轴向/姿态/电压/气压）");
        say("  rst   恢复默认轴向（config.h）");
        say("  tmap  自检方向校准算法（模拟 24 种装法，不需要真摆放）");
        say("  bat   电池检测诊断（ADC 原始值/毫伏/校准方式）");
        say("  ah    定高 开/关        hl  无头模式 开/关");
        say("  solo  单杆模式 开/关（默认开：只用左摇杆升降+转向）");
        say("  to    一键起飞          ld  自动降落");
        say("  g1.5  设定目标高度 1.5 米（定高未开则自动打开）");
        say("  pin   引脚输出测试：四个电机脚依次 100% 输出，用万用表量电压");
        return;
    }
    sayf("[错误] 未知命令：%s （输入 help 查看）", cmd);
}

static void handleCommand(char c) {
    switch (c) {
        case '1':
            stopAllOutputs();
            setMode(Mode::MotorSweep);
            sweepIndex = 0;
            sweepRunning = true;
            sweepStartMs = millis();
            Serial.println("[测试] 开始逐个点动电机（拆桨！）");
            break;

        case '2':
            stopAllOutputs();
            setMode(Mode::MotorAll);
            sweepStartMs = millis();
            Serial.println("[测试] 四电机同转 2 秒 @ 25%");
            break;

        case '3': {
            if (!imuOk) { Serial.println("[错误] IMU 未初始化"); break; }
            const Mode t = (mode == Mode::ImuStream) ? Mode::Idle : Mode::ImuStream;
            setMode(t);
            Serial.printf("[测试] IMU 数据流 %s\r\n", t == Mode::ImuStream ? "开" : "关");
            break;
        }

        case '4': {
            if (!baroOk) { Serial.println("[错误] 气压计未初始化"); break; }
            const Mode t = (mode == Mode::BaroStream) ? Mode::Idle : Mode::BaroStream;
            setMode(t);
            Serial.printf("[测试] 气压计数据流 %s\r\n", t == Mode::BaroStream ? "开" : "关");
            break;
        }

        case '5': {
            const Mode t = (mode == Mode::BatteryStream) ? Mode::Idle : Mode::BatteryStream;
            setMode(t);
            Serial.printf("[测试] 电池电压 %s\r\n", t == Mode::BatteryStream ? "开" : "关");
            break;
        }

        case '6':
            buzzer.beepPattern(3, 100, 80);
            Serial.println("[测试] 蜂鸣器：三短");
            break;

        case '7':
            Serial.println("[测试] 开始全项自检...");
            stopAllOutputs();
            setMode(Mode::MotorSweep);
            sweepIndex = 0;
            sweepRunning = true;
            sweepStartMs = millis();
            printDriverStatus();
            buzzer.beepPattern(2, 80, 60);
            break;

        case '8':
            stopAllOutputs();
            setMode(Mode::PidBench);
            controller.reset();
            Serial.println("[测试] PID 台架：电机不转，输出每 100ms 打印一次");
            Serial.println("       手动倾斜机身，观察 roll/pitch 输出变化");
            break;

        case 'k':
        case 'K':
            if (!imuOk) { Serial.println("[错误] IMU 未初始化"); break; }
            imu.cycleAxisMap();
            Serial.printf("[IMU] 轴向映射 = %s\r\n", imu.axisMapName());
            Serial.println("      平放时 roll/pitch 应≈0；抬头 pitch 变大；右滚 roll 变大");
            break;

        case 'a':
        case 'A':
            runDebugCommand("ah");         // 定高 开/关
            break;

        case 'u':
        case 'U':
            runDebugCommand("hl");         // 无头模式 开/关
            break;

        case 'o':
        case 'O':
            runDebugCommand("to");         // 一键起飞
            break;

        case 'd':
        case 'D':
            runDebugCommand("ld");         // 自动降落
            break;

        case 'b':
        case 'B':
            runDebugCommand("bat");        // 电池检测诊断
            break;

        case 'w':
        case 'W':
            runDebugCommand("pin");        // 引脚输出测试（万用表量电压）
            break;

        case 'c':
        case 'C':
            runDebugCommand("ca");         // 水平校准
            break;

        case 'l':
        case 'L':
            runDebugCommand("lvl");        // 方向校准 1/2
            break;

        case 'n':
        case 'N':
            runDebugCommand("nose");       // 方向校准 2/2
            break;

        case 'p':
        case 'P':
            runDebugCommand("ps");         // 查看状态
            break;

        case 'r':
        case 'R':
            runDebugCommand("rst");        // 恢复默认轴向
            break;

        case 'v':
        case 'V':
            runDebugCommand("tmap");       // 方向校准算法自检
            break;

        case '9':
        case 'f':
        case 'F':
            if (mode == Mode::Fly) {
                setMode(Mode::Idle);
                Serial.println("[模式] 已退出飞行模式");
            } else {
                stopAllOutputs();
                setMode(Mode::Fly);
                Serial.println("[模式] 进入飞行模式：手机连 WiFi 'Quad-RC'，点 ARM 解锁");
            }
            break;

        case '0':
            stopAllOutputs();
            setMode(Mode::Idle);
            Serial.println("[停止] 全部输出已关闭");
            break;

        case '?':
        case 'h':
        case 'H':
            printHelp();
            break;

        default:
            break;
    }
}

/// 打印本次复位原因。
/// 排查"解锁/推油门后突然不动了、页面重新连上"这类问题：如果是 brownout，
/// 说明电机启动瞬间把供电拉塌了（USB 供电带不动 / 电池内阻大），需要加电容或换电源。
static void printResetReason() {
    const char* s = "未知";
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON:   s = "上电复位（正常）"; break;
        case ESP_RST_EXT:       s = "外部复位脚"; break;
        case ESP_RST_SW:        s = "软件重启"; break;
        case ESP_RST_PANIC:     s = "程序崩溃 panic（看上面日志）"; break;
        case ESP_RST_INT_WDT:   s = "中断看门狗溢出"; break;
        case ESP_RST_TASK_WDT:  s = "任务看门狗溢出"; break;
        case ESP_RST_WDT:       s = "看门狗复位"; break;
        case ESP_RST_BROWNOUT:  s = "电压跌落 BROWN-OUT（供电不足！）"; break;
        case ESP_RST_SDIO:      s = "SDIO 复位"; break;
        case ESP_RST_DEEPSLEEP: s = "深度睡眠唤醒"; break;
        default: break;
    }
    Serial.printf("[BOOT] 复位原因：%s\r\n", s);
}

/// 扫描 I2C 总线并打印所有应答地址（排查传感器接线/地址用）
static void scanI2C() {
    Serial.print("[INFO] I2C 扫描: ");
    int found = 0;
    for (uint8_t a = 0x08; a < 0x78; ++a) {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0) {
            Serial.printf("0x%02X ", a);
            found++;
        }
    }
    if (found == 0) Serial.print("(未发现设备，检查 SDA/SCL 接线与上拉)");
    Serial.println();
}

// ============================ setup ============================
void setup() {
    Serial.begin(115200);
    delay(200);

    pinMode(2, OUTPUT);          // 板载 LED
    digitalWrite(2, LOW);

    Serial.println();
    Serial.println("############################################");
    Serial.println("#   ESP32 四轴硬件驱动自检程序  v0.1");
    Serial.println("############################################");
    printResetReason();

    // ---- I2C ----
    Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
    Wire.setTimeOut(10);         // 单位 ms，避免 I2C 卡死阻塞主循环
    scanI2C();

    // ---- 传感器 ----
    // 上电/复位瞬间传感器可能还没准备好，或 I2C 总线被瞬态拉死；
    // 只试一次就判"未初始化"太脆弱 → 失败就重建总线再试，最多 3 次。
    for (int i = 0; i < 3 && !imuOk; ++i) {
        if (i > 0) {
            Serial.printf("[INFO] MPU6050 重试第 %d 次…\r\n", i);
            delay(80);
            Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL, I2C_CLOCK_HZ);
            Wire.setTimeOut(10);
        }
        imuOk = imu.begin(Wire);
    }
    if (imuOk) {
        Serial.println("[OK]   MPU6050 初始化成功");
        // begin() 已按 config.h 的 IMU_FLIP_* 设为默认轴向；
        // 若 Flash 里存过"方向校准"的结果，优先用它（掉电不丢）
        if (imu.loadAxisMap()) {
            Serial.printf("[IMU]  使用 Flash 中保存的轴向映射：%s\r\n", imu.axisMapName());
        } else {
            Serial.printf("[IMU]  使用默认轴向映射：%s\r\n", imu.axisMapName());
        }
    } else {
        Serial.println("[FAIL] MPU6050 初始化失败，检查接线（SDA=21 SCL=22）");
    }

    for (int i = 0; i < 3 && !baroOk; ++i) {
        if (i > 0) {
            Serial.printf("[INFO] BMP280 重试第 %d 次…\r\n", i);
            delay(80);
        }
        baroOk = baro.begin(Wire);
    }
    if (baroOk) {
        Serial.println("[OK]   BMP280 初始化成功");
        baro.setGroundLevel();
    } else {
        Serial.println("[FAIL] BMP280 初始化失败（已试 0x76/0x77，检查接线与供电）");
    }

    // ---- 电机驱动 ----
    motors.begin();
    Serial.println("[OK]   DRV8833 x2 PWM 初始化完成（四个电机已置零）");

    // ---- 电池 / 蜂鸣器 ----
    battery.begin();
    buzzer.begin();

    // ---- 遥控链路 ----
    if (rc.begin("Quad-RC", "12345678")) {
        Serial.printf("[OK]   WiFi 热点已开启：Quad-RC / 12345678\r\n");
        Serial.printf("       手机浏览器打开 http://%s\r\n",
                      rc.apIp().toString().c_str());
    } else {
        Serial.println("[FAIL] WiFi 热点开启失败");
    }

    // ---- 陀螺零偏校准（必须静止平放）----
    if (imuOk) {
        Serial.println("[INFO] 校准陀螺仪零偏，请保持飞机静止平放...");
        buzzer.beep(300);
        if (imu.calibrateGyro(800)) {
            Serial.println("[OK]   陀螺仪校准完成");
        } else {
            Serial.println("[WARN] 陀螺仪校准中断，使用默认零偏");
        }
    }

    controller.begin();
    controller.setMaxAngle(25.0f);   // 新手模式

    lastLoopUs = micros();
    printDriverStatus();
    printHelp();
}

// ============================ 主循环 ============================
void loop() {
    // ---------- 固定周期触发（目标 500Hz，使用实测 dt）----------
    const uint32_t nowUs = micros();
    const uint32_t elapsedUs = nowUs - lastLoopUs;
    if (elapsedUs < LOOP_DT_US) return;
    lastLoopUs = nowUs;

    float dt = elapsedUs * 1e-6f;                 // 实测控制周期（秒）
    if (dt <= 0.0f || dt > 0.02f) dt = LOOP_DT;   // WiFi/串口偶发卡顿保护

    // ---------- 传感器 ----------
    if (imuOk) {
        if (!imu.update()) imuFail_++;   // 连续失败计数，交给看门狗重初始化
        else               imuFail_ = 0;
    }

    // ---------- 手机"调试"面板发来的命令 ----------
    // 把校准/调参做成"用户自己在手机上就能做"的事情：
    // 点一下按钮 → 飞机执行 → 结果回传显示在调试面板里
    {
        char dbgCmd[48];
        if (rc.consumeDebugCommand(dbgCmd, sizeof(dbgCmd))) {
            runDebugCommand(dbgCmd);
        }
    }

    // ---------- 电池 10Hz ----------
    if (millis() - lastBatteryMs >= 100) {
        lastBatteryMs = millis();
        battery.update();

        // 电池保护：Critical / Dead 持续报警，Warn 间歇提示，恢复后停响
        // ⚠️ 未接检测线（分压悬空，读数 <0.8V）时一律不报警、不拦截解锁，
        //    否则台架调试时会一直"电池耗尽"并无法解锁。
        const Battery::State st = battery.state();
        if (!battery.senseOk()) {
            if (buzzer.isAlarming()) buzzer.stop();
        } else if (st == Battery::State::Critical || st == Battery::State::Dead) {
            if (mode == Mode::MotorSweep || mode == Mode::MotorAll) {
                stopAllOutputs();
                setMode(Mode::Idle);
                Serial.println("[保护] 电池电压过低，电机已停转");
            }
            buzzer.alarmOn();
        } else if (st == Battery::State::Warn) {
            if (!buzzer.isBusy()) buzzer.beepPattern(1, 60, 1500);
        } else {
            if (buzzer.isAlarming()) buzzer.stop();   // 电压恢复：解除报警
        }
    }

    // ---------- 气压计 50Hz ----------
    if (baroOk && millis() - lastBaroMs >= 20) {
        lastBaroMs = millis();
        if (!baro.update()) baroFail_++;
        else               baroFail_ = 0;
    }

    // ---------- 传感器看门狗（1 秒一次）----------
    // 电机一转，I2C 容易被干扰；传感器掉线后自己重新初始化，
    // 不用再拔电重启（"IMU 未初始化"多数就是这么来的）
    if (millis() - lastSensorCheckMs >= 1000) {
        lastSensorCheckMs = millis();
        if (imuOk && imuFail_ > 200) {           // ≈0.4s 全是坏数据
            imuFail_ = 0;
            say("[修复] IMU 无响应，正在重新初始化…");
            imuOk = imu.begin(Wire);
            if (imuOk) {
                imu.loadAxisMap();
                imu.calibrateGyro(300);
                say("[修复] IMU 已恢复");
            } else {
                say("[告警] IMU 重新初始化失败：检查 SDA=21/SCL=22 与供电");
            }
        }
        if (baroOk && baroFail_ > 25) {          // ≈0.5s 全是坏数据
            baroFail_ = 0;
            say("[修复] 气压计无响应，正在重新初始化…");
            baroOk = baro.begin(Wire);
            if (baroOk) { baro.setGroundLevel(); say("[修复] 气压计已恢复，地面零点已重设"); }
            else        say("[告警] 气压计重新初始化失败（定高/一键起飞不可用）");
        }
    }

    // ---------- 遥控链路 ----------
    rc.update();

    // 手机端按"解锁"：自动进入飞行模式（不用再敲串口 9）
    if (mode == Mode::Idle && rc.isAlive() && rc.command().armed) {
        setMode(Mode::Fly);
        say("[模式] 收到手机解锁请求：进入飞行模式");
    }

    {
        Telemetry t;
        t.vbat     = battery.voltage();
        t.roll     = imu.roll();
        t.pitch    = imu.pitch();
        t.alt      = baro.altitudeM();
        t.st       = Battery::stateName(battery.state());
        t.sense    = battery.senseOk();
        t.mode     = (mode == Mode::Fly) ? (armed ? "FLY" : "FLY-IDLE") : "IDLE";
        t.altHold  = altHold.enabled();
        t.headless = headless;
        t.tgt      = altHold.target();
        t.curAlt   = altHold.enabled() ? altHold.altitude() : baro.altitudeM();
        t.autoAct  = (autoAction == AutoAction::Takeoff) ? "TAKEOFF"
                   : (autoAction == AutoAction::Land)    ? "LAND" : "";
        t.hover    = altHold.hoverThrottle();
        rc.sendTelemetry(t);
    }

    // ---------- 各模式行为 ----------
    switch (mode) {
        case Mode::MotorSweep: {
            // 每步打印"现在该谁转"，用来核对电机接线顺序（翻跟头 90% 是这里错了）
            static const char* kPos[4] = {
                "前左(M1/GPIO32)", "前右(M2/GPIO33)", "后左(M3/GPIO25)", "后右(M4/GPIO23)"};
            static int8_t printedIdx = -1;
            if (printedIdx != sweepIndex) {
                printedIdx = (int8_t)sweepIndex;
                sayf("[测试] 现在转动的是 【%s】 —— 请确认转的是这个角（机头朝前看）", kPos[sweepIndex]);
            }
            const uint32_t elapsed = millis() - sweepStartMs;
            if (elapsed < 600) {
                motors.writeOne(sweepIndex, 0.30f);
            } else if (elapsed < 800) {
                motors.stopAll();
            } else {
                sweepIndex++;
                sweepStartMs = millis();
                if (sweepIndex >= 4) {
                    sweepIndex = 0;
                    sweepRunning = false;
                    mode = Mode::Idle;
                    motors.stopAll();
                    Serial.println("[测试] 电机逐个点动完成");
                }
            }
            break;
        }

        case Mode::MotorAll: {
            const uint32_t elapsed = millis() - sweepStartMs;
            if (elapsed < 2000) {
                motors.write(0.25f, 0.25f, 0.25f, 0.25f);
            } else {
                motors.stopAll();
                mode = Mode::Idle;
                Serial.println("[测试] 四电机同转完成");
            }
            break;
        }

        case Mode::ImuStream: {
            if (millis() - lastPrintMs >= 20) {   // 50Hz
                lastPrintMs = millis();
                Serial.printf("roll=%7.2f pitch=%7.2f yaw=%7.2f | "
                              "gx=%7.1f gy=%7.1f gz=%7.1f | "
                              "ax=%6.2f ay=%6.2f az=%6.2f\r\n",
                              imu.roll(), imu.pitch(), imu.yaw(),
                              imu.gyroX(), imu.gyroY(), imu.gyroZ(),
                              imu.accelX(), imu.accelY(), imu.accelZ());
            }
            break;
        }

        case Mode::BaroStream: {
            if (millis() - lastPrintMs >= 50) {   // 20Hz
                lastPrintMs = millis();
                Serial.printf("alt=%6.2f m  P=%8.1f Pa  T=%5.2f C\r\n",
                              baro.altitudeM(), baro.pressurePa(),
                              baro.temperatureC());
            }
            break;
        }

        case Mode::BatteryStream: {
            if (millis() - lastPrintMs >= 200) {  // 5Hz
                lastPrintMs = millis();
                Serial.printf("VBAT=%5.3f V  state=%s\r\n",
                              battery.voltage(), Battery::stateName(battery.state()));
            }
            break;
        }

        case Mode::PidBench: {
            // 电机不转，只观察控制器输出
            const MixOutput o = controller.update(
                0.0f, 0.0f, 0.0f, 0.0f,
                imu.roll(), imu.pitch(),
                imu.gyroX(), imu.gyroY(), imu.gyroZ(),
                dt);

            if (millis() - lastPrintMs >= 100) {
                lastPrintMs = millis();
                Serial.printf("att r=%6.1f p=%6.1f | out %+.3f %+.3f %+.3f %+.3f\r\n",
                              imu.roll(), imu.pitch(),
                              o.m1, o.m2, o.m3, o.m4);
            }
            break;
        }

        case Mode::PinTest: {
            // 每个脚 100% 输出 2.5 秒，方便万用表量到稳定的 3.3V
            const int idx = (int)((millis() - sweepStartMs) / 2500);
            if (idx >= 4) {
                motors.stopAll();
                say("[测试] 引脚测试结束（某脚量到 0V = 该脚损坏/虚焊，换到 config.h 里别的脚）");
                setMode(Mode::Idle);
                break;
            }
            if (idx != pinTestIdx) {
                pinTestIdx = idx;
                motors.stopAll();
                static const char* const nm[4] = {"前左 FL", "前右 FR", "后左 RL", "后右 RR"};
                sayf("[引脚测试] %s = GPIO%d 输出 100%%，万用表量该脚对 GND 应 ≈3.3V",
                     nm[idx], motors.at(idx).pin());
            }
            motors.writeOne(idx, 1.0f);
            break;
        }

        case Mode::Fly: {
            const RcCommand& c = rc.command();
            const bool linkOk = rc.isAlive();
            const bool tiltOk = (fabsf(imu.roll())  < MAX_TILT_DEG) &&
                                (fabsf(imu.pitch()) < MAX_TILT_DEG);
            const bool battOk = battery.flightOk();   ///< 未接检测线时放行

            const bool autoBusy = (autoAction != AutoAction::None);

            // ---- 解锁 / 上锁 ----
            if (!linkOk) {
                if (armed) { disarm(); say("[保护] 遥控失联，已上锁"); }
            } else if (!c.armed) {
                // 手机上锁：随时可停桨（自动起飞/降落中途也立即取消，防止失控）
                if (armed)          { disarm(); say("[上锁] 已停桨"); }
                else if (autoBusy)  { autoAction = AutoAction::None; say("[上锁] 已取消自动动作"); }
                // 本来就没解锁、也没在自动动作里：直接回待机，
                // 这样网页上的校准 / 定高 / 一键起飞马上就能用
                else                { setMode(Mode::Idle); }
            } else if (!armed && !autoBusy) {
                if (c.throttle < MIN_ARM_THROTTLE && tiltOk && battOk) {
                    armNow();
                    buzzer.beep(150);
                } else if (!battOk) {
                    static uint32_t lastWarnMs = 0;
                    if (millis() - lastWarnMs > 1500) {
                        lastWarnMs = millis();
                        say("[等待] 电池电压过低，拒绝解锁");
                    }
                } else if (c.throttle >= MIN_ARM_THROTTLE) {
                    static uint32_t lastWarnMs = 0;   // 油门未回中，拒绝解锁
                    if (millis() - lastWarnMs > 500) {
                        lastWarnMs = millis();
                        say("[等待] 请先把油门摇杆拉到底再解锁");
                    }
                }
            }

            // ---- 飞行中保护：任一项不满足立即上锁 ----
            if (armed && (!linkOk || !tiltOk || !battOk)) {
                disarm();
                motors.stopAll();
                sayf("[保护] 强制上锁 (%s%s%s)",
                     !linkOk ? "遥控失联 " : "",
                     !tiltOk ? "倾角过大 " : "",
                     !battOk ? "低电压"    : "");
                buzzer.beepPattern(2, 80, 80);
            }

            // ---- 一键起飞 / 自动降落的收尾判断 ----
            if (autoBusy) {
                if (autoAction == AutoAction::Takeoff) {
                    if (altHold.altitude() > TAKEOFF_ALT_M * 0.85f) {
                        autoAction = AutoAction::None;
                        sayf("[自动] 已升到 %.2f 米，转入定高悬停（油门杆居中即保持）",
                             altHold.altitude());
                    } else if (millis() - autoStartMs > 15000) {
                        autoAction = AutoAction::None;
                        say("[自动] 起飞超时：检查电池/油门行程/桨叶方向");
                    }
                } else if (autoAction == AutoAction::Land) {
                    const bool lowEnough = baroOk && (altHold.altitude() < LAND_DONE_ALT_M);
                    const bool timeout   = (millis() - autoStartMs) > autoLandDurationMs;
                    if (millis() - autoStartMs > LAND_MIN_MS && (lowEnough || timeout)) {
                        disarm();
                        motors.stopAll();
                        autoAction = AutoAction::None;
                        say("[自动] 已落地，电机停转");
                        buzzer.beepPattern(2, 150, 150);
                    }
                }
            }

            // ---- 输出：定高 -> 无头变换 -> 串级 PID -> 混控 -> 电机 ----
            if (armed) {
                // 自动动作期间忽略油门杆，避免手抖干扰
                const float pilotThr = autoBusy ? 0.5f : c.throttle;

                // ★ 定高常开：解锁后只要把油门推过 ALT_AUTO_ON_THR 就自动进入定高，
                //   之后油门杆居中=保持高度，上推=升、下压=降。
                if (!autoBusy && !altHold.enabled() && altAutoOn && baroOk &&
                    pilotThr > ALT_AUTO_ON_THR) {
                    altHold.enable(true, baro.altitudeM(), pilotThr);
                    altExitMs = 0;
                    ahOnMs    = millis();
                    sayf("[定高] 自动进入定高，目标 %.2f 米；油门杆居中=保持高度", altHold.target());
                }

                float thr = altHold.enabled()
                          ? altHold.update(pilotThr, baro.altitudeM(), baroOk, dt)
                          : pilotThr;

                // 定高中把油门杆拉到底并保持 → 退出定高，恢复直接油门好落地停桨
                if (altHold.enabled()) {
                    // 必须开启满 3 秒才允许"拉到底退出"，
                    // 否则解锁时油门本来就在最底 → 一开定高就立刻退出（旧版 bug）
                    if (pilotThr < 0.05f && ahOnMs != 0 && millis() - ahOnMs > 3000) {
                        if (altExitMs == 0) altExitMs = millis();
                        else if (millis() - altExitMs > ALT_AUTO_EXIT_MS) {
                            altHold.enable(false, 0.0f, 0.0f);
                            altExitMs = 0;
                            say("[定高] 已退出（油门杆拉到底），恢复直接油门，可落地停桨");
                        }
                    } else {
                        altExitMs = 0;
                    }
                }

                // 无头模式：把"世界坐标"的摇杆指令旋转到机体坐标
                // 单杆模式：右摇杆不参与，自动保持水平，只留左摇杆的升降 + 转向
                float rollCmd  = soloMode ? 0.0f : c.roll;
                float pitchCmd = soloMode ? 0.0f : c.pitch;
                if (headless) {
                    const float d  = (imu.yaw() - headlessYawRef) * DEG_TO_RAD;
                    const float cd = cosf(d), sd = sinf(d);
                    rollCmd  =  c.pitch * sd + c.roll * cd;
                    pitchCmd =  c.pitch * cd - c.roll * sd;
                }

                // ★ 油门在门限以下 = 电机全停：解锁后不会因为姿态纠正自己转起来，
                //   同时也避免 PID 积分在静止时累积（这正是"解锁就翻跟头"的放大器）。
                if (!altHold.enabled() && pilotThr < MOTOR_START_THR) {
                    motors.stopAll();
                    controller.reset();
                } else {
                    if (thr < IDLE_THROTTLE) thr = IDLE_THROTTLE;
                    const MixOutput o = controller.update(
                        thr, rollCmd, pitchCmd, c.yaw,
                        imu.roll(), imu.pitch(),
                        imu.gyroX(), imu.gyroY(), imu.gyroZ(),
                        dt);
                    motors.write(o.m1, o.m2, o.m3, o.m4);
                }
            } else {
                motors.stopAll();
            }
            break;
        }

        case Mode::Idle:
        default:
            motors.stopAll();
            break;
    }

    // ---------- 蜂鸣器时序 ----------
    buzzer.update();

    // ---------- 串口命令 ----------
    // 缓冲整行后再分发
    static char     serLine[24];
    static uint8_t  serLineLen = 0;
    static uint32_t serLastCharMs = 0;
    // 整行解析：否则 "nose" 会先被当成 'n'（方向校准）再被当成 'o'（一键起飞），
    // 一边校准一边上桨起飞 —— 必须避免这种"字母误触发"。
    while (Serial.available()) {
        const int ci = Serial.read();
        if (ci <= 0) continue;
        if (ci == '\r' || ci == '\n') {
            if (serLineLen >= 1) {
                if (serLineLen == 1) {
                    handleCommand(serLine[0]);              // 单键命令
                } else {
                    serLine[serLineLen] = '\0';
                    runDebugCommand(serLine);               // 整行命令（ca / nose / solo…）
                }
            }
            serLineLen = 0;
        } else if (serLineLen < sizeof(serLine) - 1) {
            serLine[serLineLen++] = (char)ci;
        }
        serLastCharMs = millis();
    }
    // 单字符命令延时 30ms 执行：这样"只发一个 1 不加回车"照样有效，
    // 而正在输入 ca/nose/pin 这种单词时不会中途误触发。
    if (serLineLen == 1 && millis() - serLastCharMs > 30) {
        handleCommand(serLine[0]);
        serLineLen = 0;
    }
}
// 注：部分内容可能由AI生成
