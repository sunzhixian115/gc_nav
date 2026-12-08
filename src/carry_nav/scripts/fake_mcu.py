#!/usr/bin/python3
"""模拟电控（STM32），用来在没有硬件时测试 chassis_serial。

自己创建一对虚拟串口（pty），把给 chassis_serial 用的那一端软链接到 --link（默认 /tmp/carry_mcu）。
行为按协议：
  - 启动后 state=0，--start-delay 秒后模拟按下一键启动 -> state=1
  - 收到 arrive=1 且 point_idx > 已完成编号：state=2，作业 --work-time 秒
    完成后 point_idx=该点，state=1（--fail 指定的点位则 state=3）
  - 已完成的点重复收到 arrive=1：不重做
  - 打印收到的速度和 CRC 错误数

用法：
  fake_mcu.py [--link /tmp/carry_mcu] [--work-time 2] [--fail 4,6] [--start-delay 1]
  然后 chassis_serial 的 port 设为 /tmp/carry_mcu
"""

import argparse
import os
import pty
import select
import signal
import struct
import sys
import termios
import time
import tty

T = []
for i in range(256):
    c = i
    for _ in range(8):
        c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    T.append(c)


def crc16(d, c=0xFFFF):
    for b in d:
        c = (c >> 8) ^ T[(c ^ b) & 0xFF]
    return c


NAV = struct.Struct('<BfffBB')       # + crc = 17
NAV_LEN = NAV.size + 2


def mcu_frame(state, idx):
    b = bytes([0x5A, state, idx])
    return b + struct.pack('<H', crc16(b))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--link', default='/tmp/carry_mcu')
    ap.add_argument('--work-time', type=float, default=2.0)
    ap.add_argument('--start-delay', type=float, default=1.0)
    ap.add_argument('--fail', default='', help='这些点位作业失败，逗号分隔')
    ap.add_argument('--rate', type=float, default=50.0)
    args, _ = ap.parse_known_args()   # 忽略 ros2 launch 附加的 --ros-args
    fail_set = {int(x) for x in args.fail.split(',') if x.strip()}

    def _stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    master, slave = pty.openpty()
    tty.setraw(slave)
    attrs = termios.tcgetattr(slave)
    attrs[3] &= ~termios.ECHO
    termios.tcsetattr(slave, termios.TCSANOW, attrs)
    slave_name = os.ttyname(slave)
    if os.path.islink(args.link) or os.path.exists(args.link):
        os.remove(args.link)
    os.symlink(slave_name, args.link)
    print(f'[fake_mcu] 虚拟串口 {args.link} -> {slave_name}', flush=True)

    state, done_idx = 0, 0
    working_idx, work_end = 0, 0.0
    t0 = time.time()
    buf = bytearray()
    crc_err, rx_ok = 0, 0
    last_print = 0.0
    last_vel = (0.0, 0.0, 0.0)
    nav_idx, nav_arrive = 0, 0
    period = 1.0 / args.rate
    next_tx = time.time()

    try:
        while True:
            now = time.time()
            r, _, _ = select.select([master], [], [], max(0.0, next_tx - now))
            if r:
                try:
                    buf += os.read(master, 4096)
                except OSError:
                    pass
                while len(buf) >= NAV_LEN:
                    i = buf.find(b'\xA5')
                    if i < 0:
                        buf.clear()
                        break
                    del buf[:i]
                    if len(buf) < NAV_LEN:
                        break
                    f = bytes(buf[:NAV_LEN])
                    if struct.unpack('<H', f[-2:])[0] != crc16(f[:-2]):
                        crc_err += 1
                        del buf[:1]
                        continue
                    del buf[:NAV_LEN]
                    rx_ok += 1
                    _, vx, vy, wz, nav_idx, nav_arrive = NAV.unpack(f[:-2])
                    last_vel = (vx, vy, wz)

                    if state in (1, 3) and nav_arrive == 1 and nav_idx > done_idx:
                        state, working_idx, work_end = 2, nav_idx, now + args.work_time
                        print(f'[fake_mcu] 收到到点 {nav_idx}，开始作业 {args.work_time}s', flush=True)
                    elif state == 2 and (vx or vy or wz):
                        print(f'[fake_mcu] 警告：作业中收到非零速度 {last_vel}', flush=True)

            now = time.time()
            if state == 0 and now - t0 >= args.start_delay:
                state = 1
                print('[fake_mcu] 一键启动', flush=True)
            if state == 2 and now >= work_end:
                done_idx = working_idx
                state = 3 if working_idx in fail_set else 1
                print(f'[fake_mcu] {working_idx} 号点作业{"失败" if state == 3 else "完成"}', flush=True)

            if now >= next_tx:
                os.write(master, mcu_frame(state, done_idx))
                next_tx += period
                if next_tx < now:
                    next_tx = now + period

            if now - last_print > 1.0:
                last_print = now
                print(f'[fake_mcu] rx={rx_ok} crc_err={crc_err} 导航: idx={nav_idx} arrive={nav_arrive} '
                      f'v=({last_vel[0]:.2f},{last_vel[1]:.2f},{last_vel[2]:.2f}) | 电控: state={state} '
                      f'done={done_idx}', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if os.path.islink(args.link):
            os.remove(args.link)
        os.close(master)
        os.close(slave)
    return 0


if __name__ == '__main__':
    sys.exit(main())
