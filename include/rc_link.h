/**
 * @file rc_link.h
 * @brief 手机遥控链路（WiFi AP + WebSocket + 网页虚拟摇杆 + 网页调试面板）
 *
 * 工作方式：
 *   1. 飞机开一个 WiFi 热点（默认 SSID: Quad-RC，密码 12345678）
 *   2. 手机连接后浏览器打开 http://192.168.4.1
 *   3. 网页上的虚拟摇杆通过 WebSocket 实时把指令发给飞机
 *   4. 网页上的"调试"面板可以发命令（陀螺校准 / 方向校准 / 查看状态…），
 *      飞机把文字结果回传显示在面板里 —— 用户自己就能完成调参校准
 *
 * 为什么用 WebSocket 而不是 UDP：浏览器不支持 UDP，WebSocket 是
 * 手机端能做到的延迟最低的方式（局域网内通常 5~20ms）。
 *
 * 后续要换 ESP-NOW 专用遥控器时，只需替换本文件实现，接口不变。
 */
#pragma once

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>

#include "config.h"

/// 遥控指令（归一化）
struct RcCommand {
    float throttle = 0.0f;   ///< 0..1
    float roll     = 0.0f;   ///< -1..1  右为正
    float pitch    = 0.0f;   ///< -1..1  前推为正
    float yaw      = 0.0f;   ///< -1..1  右为正
    bool  armed    = false;
    uint32_t lastUpdateMs = 0;
};

/// 回传给手机的状态（10Hz）
struct Telemetry {
    float vbat     = 0.0f;      ///< 电池电压（V）
    float roll     = 0.0f;      ///< 横滚角（度）
    float pitch    = 0.0f;      ///< 俯仰角（度）
    float alt      = 0.0f;      ///< 气压高度（m）
    float curAlt   = 0.0f;      ///< 定高滤波后高度（m）
    float tgt      = 0.0f;      ///< 定高目标高度（m）
    float hover    = 0.0f;      ///< 学到的悬停油门
    const char* st    = "OK";   ///< 电池状态
    const char* mode  = "IDLE"; ///< 运行模式
    const char* autoAct = "";   ///< 自动动作（TAKEOFF / LAND / 空）
    bool  sense    = true;      ///< 电池检测线是否有效
    bool  altHold  = false;
    bool  headless = false;
};

class RcLink {
public:
    bool begin(const char* ssid, const char* password);
    void update();

    /// 超过 RC_TIMEOUT_MS 没收到指令则认为失控
    bool isAlive() const;

    const RcCommand& command() const { return cmd_; }

    /// 下发遥测数据给手机（10Hz 足够）
    void sendTelemetry(const Telemetry& t);

    /// 下发一条文字提示（手机页面顶部的提示条）
    void sendNotice(const char* msg);

    /// 下发一段调试输出（手机页面调试面板的日志区）
    void sendLog(const char* text);

    /**
     * 取出手机发来的调试命令（取一次即清除）。
     * 返回 false 表示没有待处理命令；成功时把命令拷到 out。
     */
    bool consumeDebugCommand(char* out, size_t n);

    IPAddress apIp() const;

private:
    static void onWebSocketEvent(uint8_t num, WStype_t type,
                                 uint8_t* payload, size_t length);
    void handleRoot();
    void handleNotFound();

    static RcLink* self_;

    WebServer        server_{80};
    WebSocketsServer ws_{81};
    RcCommand        cmd_;
    bool             started_ = false;
    uint32_t         lastTelemetryMs_ = 0;

    // 网页调试面板待执行的命令
    bool             dbgPending_ = false;
    char             dbgCmd_[48] = {0};
};
// 注：部分内容可能由AI生成
