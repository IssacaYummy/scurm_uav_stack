#!/usr/bin/env python3
"""OpenVINS -> PX4 EKF2 一屏状态面板（每秒刷新一行）。
运行位置：香橙派。先 source ~/px4_ws/env.sh（需要能 import px4_msgs），再 python3 openvins_status.py
"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry, EstimatorStatusFlags, VehicleLocalPosition

G, R, Y, N = '\033[32m', '\033[31m', '\033[33m', '\033[0m'


def ok(good, text=None):
    return f"{G if good else R}{text or ('OK' if good else 'NO')}{N}"


class Track:
    def __init__(self):
        self.n, self.last, self.msg = 0, None, None

    def cb(self, msg):
        self.n += 1
        self.last = time.monotonic()
        self.msg = msg

    def hz(self, dt):
        h, self.n = self.n / dt, 0
        return h

    def alive(self, timeout):
        return self.last is not None and time.monotonic() - self.last < timeout


class VioStatus(Node):
    def __init__(self):
        super().__init__('vio_status')
        self.ov, self.ev, self.flags, self.lpos = Track(), Track(), Track(), Track()
        q = qos_profile_sensor_data  # best-effort，可兼容 PX4 话题和普通 reliable 发布者
        self.create_subscription(Odometry, '/ov_msckf/odomimu', self.ov.cb, q)
        self.create_subscription(VehicleOdometry, '/fmu/in/vehicle_visual_odometry', self.ev.cb, q)
        self.create_subscription(EstimatorStatusFlags, '/fmu/out/estimator_status_flags', self.flags.cb, q)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position', self.lpos.cb, q)
        self.t0 = time.monotonic()
        self.create_timer(1.0, self.show)

    def show(self):
        now = time.monotonic()
        dt, self.t0 = now - self.t0, now
        ov_hz, ev_hz = self.ov.hz(dt), self.ev.hz(dt)
        self.flags.hz(dt)
        self.lpos.hz(dt)
        out = [time.strftime('%H:%M:%S'),
               f"OpenVINS {ok(ov_hz > 50, f'{ov_hz:5.1f}Hz')}",
               f"发往PX4 {ok(ev_hz > 20, f'{ev_hz:4.1f}Hz')}"]

        e = self.ev.msg
        if e is not None and self.ev.alive(0.5):
            # timestamp_sample 应为香橙派系统时间(us)；数值异常说明时间基准不对
            age_ms = (time.time() * 1e6 - e.timestamp_sample) / 1e3
            out.append(f"延迟 {ok(0 < age_ms < 100, f'{age_ms:6.0f}ms')}")
            out.append(f"EV[{e.position[0]:+.2f} {e.position[1]:+.2f} {e.position[2]:+.2f}] reset {e.reset_counter}")

        f = self.flags.msg
        if f is not None and self.flags.alive(3.0):
            def st(on, rej):
                if on and not rej:
                    return f"{G}融合{N}"
                return f"{Y}被拒{N}" if on else f"{R}未用{N}"
            out.append("EKF 位置 " + st(f.cs_ev_pos, f.reject_hor_pos) +
                       " 高度 " + st(f.cs_ev_hgt, f.reject_ver_pos) +
                       " 速度 " + st(f.cs_ev_vel, f.reject_hor_vel) +
                       " 航向 " + st(f.cs_ev_yaw, f.reject_yaw))
        else:
            out.append(f"EKF状态 {R}无数据{N}")

        p = self.lpos.msg
        if p is not None and self.lpos.alive(1.5):
            yaw = math.degrees(p.heading) if math.isfinite(p.heading) else float('nan')
            out.append(f"本地位置 xy {ok(p.xy_valid)} z {ok(p.z_valid)} "
                       f"[{p.x:+.2f} {p.y:+.2f} {p.z:+.2f}] 航向 {yaw:+.0f}°")
        else:
            out.append(f"本地位置 {R}无数据{N}")
        print(' | '.join(out), flush=True)


def main():
    rclpy.init()
    node = VioStatus()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
