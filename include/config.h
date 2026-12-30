/**
 * @file config.h
 * @brief 全局引脚与参数配置（与接线表一一对应，改接线只改这里）
 *
 * 接线约定（详见 README）：
 *   GPIO32 -> DRV8833 #1 AIN1   (M1 前左, CW)
 *   GPIO33 -> DRV8833 #1 BIN1   (M2 前右, CCW)
 *   GPIO25 -> DRV8833 #2 AIN1   (M3 后左, CCW)
 *   GPIO26 -> DRV8833 #2 BIN1   (M4 后右, CW)
 *   所有 AIN2/BIN2 -> GND（单方向模式）
 *   GPIO21/22 -> I2C (MPU6050 + BMP280 并联)
 *   GPIO34 -> 电池分压中点（仅输入脚）
 *   GPIO27 -> 有源蜂鸣器
 *   DRV8833 nSLEEP -> 3V3（必须）
 */
#pragma once

#include <Arduino.h>

// ============================ 电机 PWM ============================
// 选脚规则：必须是普通 IO（能输出），且避开 6~11(Flash)、34~39(只能输入)、
//           1/3(串口)、21/22(I2C)、以及启动绑带脚 0/2/12/15。
// 备选脚：13、14、16、17、18、19、23 —— 换脚只需改这里的数字 + 挪一根线。
constexpr int PIN_M1 = 32;   ///< 前左电机 CW
constexpr int PIN_M2 = 33;   ///< 前右电机 CCW
constexpr int PIN_M3 = 25;   ///< 后左电机 CCW
constexpr int PIN_M4 = 23;   ///< 后右电机 CW（原 26：实测该脚无输出，已换到 23）

/// PWM 频率：24kHz 高于人耳听觉上限，避免电机发出啸叫声
constexpr uint32_t PWM_FREQ_HZ   = 24000;
constexpr uint8_t  PWM_RES_BITS  = 10;                       ///< 0..1023
constexpr uint16_t PWM_DUTY_MAX  = (1u << PWM_RES_BITS) - 1;

// ============================ I2C ============================
constexpr int PIN_I2C_SDA = 21;
constexpr int PIN_I2C_SCL = 22;
constexpr uint32_t I2C_CLOCK_HZ = 400000;

// ============================ IMU 安装方向 ============================
// 标准装法：MPU6050 芯片面朝上、芯片 X 箭头指向机头 → 三项都填 +1。
// 若姿态方向不对（平放时 az 读成 -9.8 而非 +9.8，或抬头 pitch 反而变小），
// 用串口命令 k 逐个试出正确组合后把对应值抄到这里
// （必须保持行列式为 +1，即"翻转 0 个或 2 个轴"）。
constexpr int IMU_FLIP_X = 1;
constexpr int IMU_FLIP_Y = 1;
constexpr int IMU_FLIP_Z = 1;

// ============================ IMU 姿态融合 ============================
// 互补滤波时间常数（秒）：越大越信任陀螺、越小越信任加速度计。
// 1.0s 是玩具级四轴常用值：既抑制振动/机动加速度带来的假倾角，
// 又能缓慢纠正陀螺零漂。对应 500Hz 下每帧仅 0.2% 的加速度计权重。
constexpr float COMP_FILTER_TAU = 1.0f;

// ============================ 电池检测 ============================
constexpr int   PIN_VBAT_SENSE = 34;   ///< 输入专用脚，只能做 ADC
constexpr float VBAT_DIVIDER    = 2.0f; ///< 100k + 100k 分压

/// 换算修正系数：读数与万用表实测差得多时，用【实测值 ÷ 显示值】填这里
/// 例：实测 3.85V、页面显示 3.70V → 填 1.04
constexpr float VBAT_TRIM = 1.0f;

/// 分压中点低于此电压 → 判定为"没接检测线"（分压上端悬空）。
/// 之后不再报警、不阻止解锁，页面显示 --，方便台架测试。
/// 真电池供电时整机必然 ≤3.0V 就关机了，中点至少 1.5V，所以 0.8V 不会误判。
constexpr float VBAT_SENSE_ABSENT_V = 0.8f;

/// 电池保护阈值（1S LiPo）
constexpr float VBAT_WARN  = 3.40f;     ///< 蜂鸣器报警
constexpr float VBAT_LAND  = 3.20f;     ///< 强制降落
constexpr float VBAT_MIN   = 3.00f;     ///< 立即停桨

// ============================ 定高 / 自动动作 ============================
// 气压计噪声约 ±0.5m，下面增益是"能用"的保守初始值，需要实测微调。
constexpr float ALT_HOLD_MAX_M      = 3.0f;    ///< 定高允许的最高目标高度
constexpr float ALT_HOLD_MIN_M      = 0.15f;   ///< 允许的最低目标高度
constexpr float ALT_HOLD_RATE_MAX   = 1.0f;    ///< 升降速度上限 m/s（摇杆打满）
constexpr float ALT_HOLD_STICK_DZ   = 0.06f;   ///< 油门杆死区（±6%）
constexpr float ALT_HOLD_ALT_KP     = 0.8f;    ///< 高度环 P：高度误差 -> 目标升降速度
constexpr float ALT_HOLD_RATE_KP    = 0.22f;   ///< 速度环 P：速度误差 -> 油门增量
constexpr float ALT_HOLD_KI         = 0.12f;   ///< 高度环 I：自动学习悬停油门
constexpr float ALT_HOLD_HOVER_MIN  = 0.22f;   ///< 悬停油门下限
constexpr float ALT_HOLD_HOVER_MAX  = 0.80f;   ///< 悬停油门上限
constexpr float ALT_HOLD_SLEW       = 1.2f;    ///< 油门变化速率上限（每秒），防陡升陡降

constexpr float TAKEOFF_ALT_M       = 1.0f;    ///< 一键起飞的目标高度
constexpr float TAKEOFF_HOVER       = 0.50f;   ///< 一键起飞时的初始悬停油门估计
constexpr float LAND_DONE_ALT_M     = 0.12f;   ///< 自动降落判定"已落地"的高度
constexpr uint32_t LAND_MIN_MS      = 1200;    ///< 自动降落至少持续这么久才允许判定落地

// ---- 定高常开（解锁后自动生效）----
constexpr float    ALT_AUTO_ON_THR   = 0.35f;  ///< 油门推过这个值就自动进入定高（≈起飞那一刻）
constexpr float    MOTOR_START_THR   = 0.03f;  ///< 低于这个油门电机完全不转（解锁后不会自己窜）
constexpr uint32_t ALT_AUTO_EXIT_MS  = 1500;   ///< 定高中把油门杆拉到底超过这么久 → 退出定高准备落地
constexpr float    MIX_CORR_MAX      = 0.45f;  ///< 姿态纠正量上限（防止纠正量盖过油门导致翻飞）

// ============================ 蜂鸣器 ============================
constexpr int PIN_BUZZER = 27;

// ============================ 控制周期 ============================
constexpr float LOOP_HZ = 500.0f;
constexpr float LOOP_DT = 1.0f / LOOP_HZ;

// ============================ 安全参数 ============================
constexpr float MAX_TILT_DEG     = 45.0f;  ///< 倾斜保护阈值（超过即上锁停桨）
constexpr uint32_t RC_TIMEOUT_MS = 500;    ///< 遥控信号超时（超时视为失控）
constexpr float MIN_ARM_THROTTLE = 0.05f;  ///< 解锁时油门必须低于此值
constexpr float IDLE_THROTTLE    = 0.06f;  ///< 解锁后怠速油门，避免电机完全停转

// 电机转向在硬件上固定：M2/M4 的电机线对调（单向 PWM 无法电气反转，见 README）。
// 若某个电机转向不对，请对调该电机的两根线，而不是在这里改。
// 注：部分内容可能由AI生成
