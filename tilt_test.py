# -*- coding: utf-8 -*-
"""ESP32 四轴工程 —— 姿态方向自动判定（倾斜测试）

用法:
    python tilt_test.py -p COM6 --sec 50

原理:
    复位 -> 打开 IMU 数据流(3) -> 录制 --sec 秒（期间按提示搬动飞机）
    -> 自动分析：
       A. 找出所有"静止平台段"，报告每段 roll / pitch / 加速度均值
          （平放=基准；机头朝上 ≈ pitch>0；右滚 ≈ roll>0）
       B. 校验互补滤波自洽性：corr(Δroll, gx·dt) 应 ≈ +1（否则陀螺与
          加速度计在滤波里"对着干"，姿态会不稳）
    -> 完整日志写 tilt.log

动作顺序（大致即可，脚本自动按"平台段"识别，不依赖精确计时）:
    ① 平放静止 5 秒
    ② 机头朝上抬起约 45° 并保持 8 秒
    ③ 放平 4 秒
    ④ 向右滚（右侧压低）约 45° 并保持 8 秒
    ⑤ 放平 4 秒
    ⑥ 水平俯视顺时针转约 90° 再逆时针转回  —— 验证偏航方向
    ⑦ 快速左右摆动/扭动约 10 秒          —— 验证陀螺一致性
"""
import argparse
import math
import re
import statistics
import sys
import time

import serial

LINE_RE = re.compile(
    r'roll=\s*(-?[\d.]+)\s+pitch=\s*(-?[\d.]+)\s+yaw=\s*(-?[\d.]+)\s*\|'
    r'\s*gx=\s*(-?[\d.]+)\s+gy=\s*(-?[\d.]+)\s+gz=\s*(-?[\d.]+)\s*\|'
    r'\s*ax=\s*(-?[\d.]+)\s+ay=\s*(-?[\d.]+)\s+az=\s*(-?[\d.]+)')

DT_NOMINAL = 1.0 / 50.0

# 录制期间的动作提示（时间按 --sec 等比缩放），最后一项是摆动自洽性检查
STEPS = [
    (5.0,  '① 平放静止（基准）'),
    (8.0,  '② 机头朝上抬起约 45°，保持不动'),
    (4.0,  '③ 放平'),
    (8.0,  '④ 向右滚（右侧压低）约 45°，保持不动'),
    (4.0,  '⑤ 放平'),
    (6.0,  '⑥ 水平俯视，顺时针转约 90°，再逆时针转回'),
    (12.0, '⑦ 快速左右摆动 / 小幅扭动'),
]


def corr(xs, ys):
    n = len(xs)
    if n < 4:
        return float('nan')
    mx = sum(xs) / n
    my = sum(ys) / n
    sxy = sum((a - mx) * (b - my) for a, b in zip(xs, ys))
    sxx = sum((a - mx) ** 2 for a in xs)
    syy = sum((b - my) ** 2 for b in ys)
    if sxx <= 0 or syy <= 0:
        return float('nan')
    return sxy / math.sqrt(sxx * syy)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', default='COM6')
    ap.add_argument('-b', '--baud', type=int, default=115200)
    ap.add_argument('--sec', type=float, default=50.0, help='录制秒数')
    ap.add_argument('--prep', type=float, default=5.0, help='开始录制前的准备倒计时秒数')
    ap.add_argument('-o', '--out', default='tilt.log')
    a = ap.parse_args()

    log = open(a.out, 'w', encoding='utf-8')

    def put(s):
        log.write(s + '\n')
        log.flush()

    try:
        ser = serial.Serial(a.port, a.baud, timeout=0.05)
    except Exception as e:
        print('[ERROR] 打开串口 %s 失败: %s' % (a.port, e))
        return 2

    # ---- 自动复位（DTR/RTS 时序）----
    try:
        ser.dtr = False
        ser.rts = True
        time.sleep(0.15)
        ser.rts = False
    except Exception:
        pass
    time.sleep(2.5)                       # 等启动完成
    ser.reset_input_buffer()
    ser.write(b'0\n')
    time.sleep(0.3)
    ser.write(b'3\n')                     # 打开 IMU 数据流
    time.sleep(0.5)

    total = sum(d for d, _ in STEPS)
    scale = a.sec / total
    print()
    print('=' * 58)
    print('即将录制 %.0f 秒。请把飞机拿在手里（电机不会转），按顺序做：' % a.sec)
    for i, (d, txt) in enumerate(STEPS):
        print('  %5.1f ~ %5.1f 秒 : %s'
              % (sum(x[0] for x in STEPS[:i]) * scale,
                 sum(x[0] for x in STEPS[:i + 1]) * scale, txt))
    print('=' * 58)
    for k in range(int(a.prep), 0, -1):
        print('  %2d 秒后开始录制…（现在把飞机平放，手别抖）' % k, end='\r')
        time.sleep(1.0)
    print('  开始录制！' + ' ' * 26)

    t0 = time.time()
    samples = []
    buf = ''
    step_t = [sum(x[0] for x in STEPS[:i]) * scale for i in range(len(STEPS) + 1)]
    step_i = -1
    while time.time() - t0 < a.sec:
        d = ser.read(8192)
        if not d:
            continue
        el = time.time() - t0
        si = 0
        while si + 1 < len(step_t) and el >= step_t[si + 1]:
            si += 1
        if si != step_i:
            step_i = si
            msg = '[%3.0f 秒] %s' % (el, STEPS[si][1])
            print('>>> ' + msg)
            put('# ' + msg)
        buf += d.decode('utf-8', 'replace')
        while '\n' in buf:
            ln, buf = buf.split('\n', 1)
            ln = ln.strip()
            if not ln:
                continue
            m = LINE_RE.search(ln)
            if m:
                ts = time.time() - t0
                samples.append((ts,) + tuple(float(g) for g in m.groups()))
                put('%.3f %s' % (ts, ln))
            elif '校准' in ln or '错误' in ln or 'IMU' in ln:
                put('# ' + ln)

    ser.write(b'0\n')
    time.sleep(0.2)
    ser.close()
    log.close()

    if len(samples) < 100:
        print('[ERROR] 只收到 %d 行 IMU 数据，检查串口/端口是否正确' % len(samples))
        return 3

    # ================= 数据分析 =================
    t = [s[0] for s in samples]
    roll = [s[1] for s in samples]
    pitch = [s[2] for s in samples]
    yaw = [s[3] for s in samples]
    gx, gy, gz = [s[4] for s in samples], [s[5] for s in samples], [s[6] for s in samples]
    ax, ay, az = [s[7] for s in samples], [s[8] for s in samples], [s[9] for s in samples]

    n = len(samples)
    print('样本 %d 行, 平均 %0.1f Hz' % (n, n / max(t[-1] - t[0], 1e-6)))

    # ---- 平滑（0.1s）----
    W = 5

    def smooth(xs):
        out = []
        for i in range(len(xs)):
            lo = max(0, i - W // 2)
            hi = min(len(xs), i + W // 2 + 1)
            out.append(sum(xs[lo:hi]) / (hi - lo))
        return out

    sroll, spitch = smooth(roll), smooth(pitch)
    sax, say, saz = smooth(ax), smooth(ay), smooth(az)

    # ---- 找静止平台段 ----
    QUIET = 0.6          # 0.1s 内角度变化小于 0.6° 视为静止
    MIN_LEN = 45         # 至少 0.9s
    quiet = [False] * n
    for i in range(W, n):
        act = abs(sroll[i] - sroll[i - W]) + abs(spitch[i] - spitch[i - W])
        if act < QUIET:
            quiet[i] = True

    runs = []
    i = 0
    while i < n:
        if quiet[i]:
            j = i
            while j + 1 < n and quiet[j + 1]:
                j += 1
            if j - i + 1 >= MIN_LEN:
                runs.append((i, j))
            i = j + 1
        else:
            i += 1

    def seg_stat(i, j):
        idx = range(i, j + 1)
        m = lambda xs: sum(xs[k] for k in idx) / (j - i + 1)
        return (m(roll), m(pitch), m(sroll), m(spitch),
                m(sax), m(say), m(saz), t[i], t[j] - t[i])

    print()
    print('--- 静止平台段（每段取均值）---')
    print('  段   起始(s) 时长(s)   roll(°)  pitch(°)     ax      ay      az')
    base = None
    stats = []
    for k, (i, j) in enumerate(runs):
        st = seg_stat(i, j)
        stats.append(st)
        if base is None:
            base = st
        tag = ' [基准]' if k == 0 else ''
        print('  %2d  %6.1f  %6.1f  %+8.2f %+8.2f  %+6.2f %+6.2f %+6.2f%s'
              % (k, st[7], st[8], st[0], st[1], st[4], st[5], st[6], tag))

    # -- 找出"俯仰偏离最大"和"横滚偏离最大"的平台段（排除基准段）--
    cand = stats[1:] if len(stats) > 1 else []
    pitch_guy = max(cand, key=lambda s: abs(s[1] - base[1])) if cand else None
    roll_guy = max(cand, key=lambda s: abs(s[0] - base[0])) if cand else None

    print()
    print('--- 陀螺 / 姿态 自洽性 ---')
    dts = [(t[i + 1] - t[i]) for i in range(n - 1)]
    dts = [min(max(d, 0.005), 0.1) for d in dts]

    def cong(dang, rate):
        xs, ys = [], []
        for i in range(n - 1):
            if abs(dang[i]) > 0.05:
                xs.append(dang[i])
                ys.append(rate[i + 1] * dts[i])
        return corr(xs, ys), len(xs)

    r_roll, n1 = cong([sroll[i + 1] - sroll[i] for i in range(n - 1)], gx)
    r_pit, n2 = cong([spitch[i + 1] - spitch[i] for i in range(n - 1)], gy)
    r_yaw, n3 = cong([yaw[i + 1] - yaw[i] for i in range(n - 1)], gz)

    def verdict(r):
        if math.isnan(r):
            return '数据不足'
        if r > 0.7:
            return 'OK 自洽'
        if r < -0.7:
            return '符号相反！陀螺与姿态角互相矛盾'
        return '相关性弱（动作幅度可能不足）'

    print('  roll : corr(dRoll,  gx*dt) = %+0.3f  (%d 点)  %s' % (r_roll, n1, verdict(r_roll)))
    print('  pitch: corr(dPitch, gy*dt) = %+0.3f  (%d 点)  %s' % (r_pit, n2, verdict(r_pit)))
    print('  yaw  : corr(dYaw,   gz*dt) = %+0.3f  (%d 点)  %s' % (r_yaw, n3, verdict(r_yaw)))

    print()
    print('--- 结论 ---')
    if pitch_guy:
        d = pitch_guy[1] - base[1]
        print('  俯仰最大偏离段(%.1fs 处): pitch = %+.1f°  → %s'
              % (pitch_guy[7], pitch_guy[1],
                 '抬头为正 正确' if d > 15 else ('低头为正 错误！' if d < -15 else '偏离太小，动作不到位')))
    if roll_guy:
        d = roll_guy[0] - base[0]
        print('  横滚最大偏离段(%.1fs 处): roll  = %+.1f°  → %s'
              % (roll_guy[7], roll_guy[0],
                 '右滚为正 正确' if d > 15 else ('左滚为正 错误！' if d < -15 else '偏离太小，动作不到位')))
    print('  yaw 范围: %+.1f° ~ %+.1f°（俯视顺时针=右偏航，应读数为正）'
          % (min(yaw), max(yaw)))
    print()
    print('完整日志: %s' % a.out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
