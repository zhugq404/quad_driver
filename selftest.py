# -*- coding: utf-8 -*-
"""ESP32 四轴工程 —— 串口硬件自检工具

用法:
    python selftest.py                 # 默认 COM6
    python selftest.py -p COM7 -b 115200
    python selftest.py --no-reset      # 不复位，直接读取正在运行的板子

流程:
    复位 -> 启动日志 -> 全项自检(7) -> IMU(3) / 气压计(4) / 电池(5) 数据流
    -> 自动发送 0 停止输出 -> 完整日志写入 selftest.log，并在终端打印分析结论
"""
import argparse
import re
import statistics
import sys
import time

import serial


def mean(xs):
    return statistics.mean(xs) if xs else float('nan')


def sd(xs):
    return statistics.pstdev(xs) if len(xs) > 1 else 0.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-p', '--port', default='COM6', help='串口，如 COM6')
    ap.add_argument('-b', '--baud', type=int, default=115200)
    ap.add_argument('-o', '--out', default='selftest.log')
    ap.add_argument('--no-reset', action='store_true', help='不复位，直接读取')
    ap.add_argument('--reset-hold', type=float, default=0.15)
    a = ap.parse_args()

    f = open(a.out, 'w', encoding='utf-8')

    def put(s):
        f.write(s + '\n')
        f.flush()

    try:
        ser = serial.Serial(a.port, a.baud, timeout=0.1)
    except Exception as e:
        print('[ERROR] 打开串口 %s 失败: %s' % (a.port, e))
        f.close()
        return 2

    ser.reset_input_buffer()

    def drain(sec):
        end = time.time() + sec
        buf = b''
        while time.time() < end:
            d = ser.read(8192)
            if d:
                buf += d
            else:
                time.sleep(0.02)
        txt = buf.decode('utf-8', 'replace')
        for ln in txt.splitlines():
            s = ln.rstrip('\r')
            if s.strip():
                put(s)
        return txt

    def send(s, wait=0.25):
        ser.write(s.encode())
        ser.flush()
        time.sleep(wait)

    put('# ===== 串口自检开始 @ %s %d =====' % (a.port, a.baud))

    if not a.no_reset:
        try:
            ser.setDTR(False)
            ser.setRTS(True)
            time.sleep(a.reset_hold)
            ser.setRTS(False)
        except Exception as e:
            put('# 复位失败: %s' % e)
    time.sleep(0.05)

    put('===== 阶段1: 启动日志（陀螺校准约需 2s）=====')
    boot = drain(7.0)

    put('===== 阶段2: 帮助菜单 (?) =====')
    send('?')
    drain(1.0)

    put('===== 阶段2b: 调试命令 状态(p) =====')
    send('p')
    status = drain(1.2)

    put('===== 阶段2c: 方向校准算法自检 (v) =====')
    send('v')
    tmap = drain(1.5)

    put('===== 阶段3: 全项自检 (7) =====')
    send('7')
    sweep = drain(6.0)

    put('===== 阶段4: IMU 数据流 (3) 3s =====')
    send('3')
    imu = drain(3.0)
    send('3')
    drain(0.3)

    put('===== 阶段5: 气压计数据流 (4) 2s =====')
    send('4')
    baro = drain(2.0)
    send('4')
    drain(0.3)

    put('===== 阶段6: 电池数据流 (5) 1.5s =====')
    send('5')
    bat = drain(1.5)
    send('5')
    drain(0.3)

    put('===== 阶段6b: 电池检测诊断 (b) =====')
    send('b')
    batdiag = drain(2.0)

    put('===== 阶段7: 停止 (0) =====')
    send('0')
    drain(0.5)

    ser.close()

    # ---------------- 分析 ----------------
    out = []

    def p(s=''):
        out.append(s)
        print(s)

    p('')
    p('================ 硬件自检结论 ================')

    fails = re.findall(r'\[FAIL\][^\r\n]*', boot + sweep)
    oks = re.findall(r'\[OK\][^\r\n]*', boot)
    p('初始化 [OK]: %d 条' % len(oks))
    for s in oks:
        p('  ' + s)
    if fails:
        p('初始化 [FAIL]: %d 条' % len(fails))
        for s in fails:
            p('  ' + s)
    else:
        p('初始化 [FAIL]: 无（IMU / BMP280 / 电机PWM / WiFi 全部成功）')

    p('')
    p('--- 调试命令 状态输出 (p) ---')
    for ln in status.splitlines():
        s = ln.rstrip('\r')
        if re.match(r'(轴向映射|姿态|陀螺|加速度|温度|电池|气压|运行模式|电机状态)', s):
            p('  ' + s)

    p('')
    p('--- 方向校准算法自检 (v) ---')
    tm = re.findall(r'\[自检\][^\r\n]*', tmap)
    if tm:
        for s in tm:
            p('  ' + s)
    else:
        p('  !! 未收到自检输出')

    m = re.findall(r'roll=\s*([-0-9.]+)\s*pitch=\s*([-0-9.]+)\s*yaw=\s*([-0-9.]+)', imu)
    g = re.findall(r'gx=\s*([-0-9.]+)\s*gy=\s*([-0-9.]+)\s*gz=\s*([-0-9.]+)', imu)
    ac = re.findall(r'ax=\s*([-0-9.]+)\s*ay=\s*([-0-9.]+)\s*az=\s*([-0-9.]+)', imu)
    p('')
    p('--- IMU (静止平放, 样本 %d) ---' % len(m))
    if m:
        roll = [float(x[0]) for x in m]
        pitch = [float(x[1]) for x in m]
        p('  横滚 roll: 均值 %+.2f°  波动 %.2f°' % (mean(roll), sd(roll)))
        p('  俯仰 pitch: 均值 %+.2f°  波动 %.2f°' % (mean(pitch), sd(pitch)))
    if g:
        p('  陀螺零偏 gx/gy/gz: %+.2f / %+.2f / %+.2f °/s  (校准后应接近 0)'
          % (mean([float(x[0]) for x in g]),
             mean([float(x[1]) for x in g]),
             mean([float(x[2]) for x in g])))
    if ac:
        p('  加速度 ax/ay/az: %+.2f / %+.2f / %+.2f m/s2  (平放应 ≈ 0/0/+9.8)'
          % (mean([float(x[0]) for x in ac]),
             mean([float(x[1]) for x in ac]),
             mean([float(x[2]) for x in ac])))
    if not (m or g or ac):
        p('  !! 未收到 IMU 数据（检查 MPU6050 接线/供电）')

    p('')
    p('--- BMP280 ---')
    pr = re.findall(r'P=\s*([-0-9.]+)\s*Pa', baro)
    te = re.findall(r'T=\s*([-0-9.]+)\s*C', baro)
    al = re.findall(r'alt=\s*([-0-9.]+)', baro)
    if pr:
        p('  气压 %d 样本, 均值 %.0f Pa (海平面≈101325)' % (len(pr), mean([float(x) for x in pr])))
    if te:
        p('  温度 %.2f C (室温应≈20~30)' % mean([float(x) for x in te]))
    if al:
        p('  相对高度 %.2f m (刚上电应≈0)' % mean([float(x) for x in al]))
    if not pr:
        p('  !! 未收到气压计数据')

    p('')
    p('--- 电池 ---')
    vb = re.findall(r'VBAT=\s*([-0-9.]+)\s*V', bat)
    st = re.findall(r'state=(\w+)', bat)
    if vb:
        p('  电压 %.3f V (%d 样本)' % (mean([float(x) for x in vb]), len(vb)))
        p('  状态 %s' % (st[-1] if st else '?'))
    else:
        p('  !! 未收到电池数据')

    p('')
    p('--- 电池 ADC 诊断 (排 0V 用) ---')
    raw = re.findall(r'原始值\s*:\s*(\d+)\s*/\s*4095', batdiag)
    mv = re.findall(r'分压中点电压\s*:\s*(\d+)\s*mV', batdiag)
    cal = re.findall(r'ADC 校准方式\s*:\s*([^\r\n]+)', batdiag)
    sen = re.findall(r'检测线\s*:\s*([^\r\n]+)', batdiag)
    if raw:
        p('  ADC 原始值 %s / 4095' % raw[-1])
        p('  分压中点 %s mV   校准方式 %s' % (mv[-1] if mv else '?', (cal[-1].strip() if cal else '?')))
        p('  检测线 %s' % (sen[-1].strip() if sen else '?'))
        if int(raw[-1]) == 0:
            p('  → 结论：GPIO%d 上是 0V。请用万用表量【GPIO34 对 GND】：' % 34)
            p('      表上 ~1.9V 而这里 0V → 线没插到 GPIO34（或插错脚/断线）')
            p('      表上 0V           → 分压上端 100k 没接到电池正极')
            p('  → 已自动判定"未接检测线"：不再报警、不再阻止解锁，页面显示 --')
        elif int(mv[-1]) < 500:
            p('  → 结论：中点电压偏低。检查两个 100k 是否装对（上端接电池正极、下端接 GND）')
        else:
            p('  → 结论：检测线正常。读数与万用表不一致时改 config.h 的 VBAT_TRIM')
    else:
        p('  !! 未收到电池诊断输出（固件可能没烧到最新版）')

    p('==============================================')

    f.write('\n'.join(['', '======== 分析结论 ========'] + out) + '\n')
    f.close()
    print('完整日志: %s' % a.out)
    return 0


if __name__ == '__main__':
    sys.exit(main())
