#!/usr/bin/env python3
"""实车验证脚本：验证问题 2（重规划承接当前运动状态）与问题 7（人工停止锁存）。

用法示例（先 source ROS 与工作空间环境）：
  # 只监听并判定（默认，推荐实车先用这个，由你手动发指令）
  python3 scripts/verify_robot.py --problem 2
  python3 scripts/verify_robot.py --problem 7
  python3 scripts/verify_robot.py --problem both

  # 自动下发指令测试（务必低速、场地空旷、有人守硬件急停）
  python3 scripts/verify_robot.py --problem 7 --auto
  python3 scripts/verify_robot.py --problem 2 --auto --drive-cmd 4 --replan-cmd 3

验证指标：
  问题 2（运动中重规划）：
    - 新轨迹首点速度 v_traj0 与当前 odom 速度 v_odom 的大小误差、方向夹角；
    - 新轨迹首点位置与机器人当前位置偏差；
    - 重规划后 2 秒内最小速度（观察急刹/顿挫）。
  问题 7（停止锁存）：
    - 停止指令到 /target_pos 输出 [0,0] 的延迟；
    - 保持期间（hold 秒）是否再次出现非零速度指令；
    - 停稳后机器人是否发生位移；
    - 新任务后是否恢复运动。
结果打印在终端，同时写入 ~/nav_test_logs/<时间戳>/*.csv
"""
import argparse
import csv
import math
import os
import time
from collections import deque

import rclpy
from rclpy.node import Node
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Int16, Int16MultiArray
from trajectory_msgs.msg import MultiDOFJointTrajectory


def yaw_from_quaternion(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class VerifyRobot(Node):
    def __init__(self, args):
        super().__init__('verify_robot')
        self.args = args

        self.odom_pos = None          # odom 系位置
        self.odom_yaw = 0.0
        self.odom_vel = (0.0, 0.0)    # odom 世界系速度 (m/s)
        self.odom_time = None
        self.cmd = None               # /target_pos (mm/s)
        self.stop_latched = False
        self.stop_latch_time = None
        self.stop_cmd_time = None
        self.last_target_number = None
        self.target_number_time = None
        self.latest_traj = None
        self.traj_count = 0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.create_subscription(Odometry, '/Odometry', self.odom_cb, 10)
        self.create_subscription(Int16MultiArray, '/target_pos', self.cmd_cb, 10)
        self.create_subscription(Bool, '/manual_stop_latched', self.stop_cb, 10)
        self.create_subscription(Int16, '/target_number', self.cmd_num_cb, 10)
        self.create_subscription(MultiDOFJointTrajectory, '/planned_trajectory',
                                 self.traj_cb, 10)

        self.pub_num = self.create_publisher(Int16, '/target_number', 10)

        os.makedirs(args.log_dir, exist_ok=True)
        self.replan_csv = open(os.path.join(args.log_dir, 'replan_events.csv'),
                               'w', newline='')
        self.replan_writer = csv.writer(self.replan_csv)
        self.replan_writer.writerow([
            'time', 'event', 'v_odom', 'v_traj0', 'speed_err', 'angle_deg',
            'pos_err', 'min_speed_after', 'speed_drop', 'verdict'])

        self.stop_csv = open(os.path.join(args.log_dir, 'stop_events.csv'),
                             'w', newline='')
        self.stop_writer = csv.writer(self.stop_csv)
        self.stop_writer.writerow([
            'time', 'event', 'zero_latency', 'nonzero_after_grace',
            'move_after_stop', 'resume_ok', 'verdict'])

        # 问题 2 重规划事件跟踪
        self.pending_events = deque()   # dict: start_time, v_before, ...
        self.last_odom_speed = 0.0
        self.active_replan_wait = False

        # 问题 7 停止事件跟踪
        self.stop_phase = None          # None / 'wait_zero' / 'holding'
        self.stop_hold_start = None
        self.stop_zero_latency = None
        self.stop_nonzero_after_grace = 0
        self.stop_pos_at_settle = None
        self.stop_hold_end = None

    # ---------------- 回调 ----------------
    def odom_cb(self, msg: Odometry):
        self.odom_pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.odom_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.odom_vel = (msg.twist.twist.linear.x, msg.twist.twist.linear.y)
        self.odom_time = time.time()
        self.last_odom_speed = math.hypot(*self.odom_vel)

    def cmd_cb(self, msg: Int16MultiArray):
        if len(msg.data) >= 2:
            self.cmd = (int(msg.data[0]), int(msg.data[1]))
            now = time.time()
            if self.stop_phase is not None:
                zero = (self.cmd == (0, 0))
                if self.stop_cmd_time is not None:
                    if zero and self.stop_zero_latency is None:
                        self.stop_zero_latency = now - self.stop_cmd_time
                    elif (not zero) and (now - self.stop_cmd_time > 0.5):
                        self.stop_nonzero_after_grace += 1

    def stop_cb(self, msg: Bool):
        prev = self.stop_latched
        self.stop_latched = bool(msg.data)
        if self.stop_latched and not prev:
            self.stop_latch_time = time.time()
            if self.stop_phase is None and self.args.problem_monitor_stop:
                self._begin_stop_window(self.stop_cmd_time or self.stop_latch_time)
            print(f'[{_ts()}] [问题7] /manual_stop_latched -> true')
        elif prev and not self.stop_latched:
            print(f'[{_ts()}] [问题7] /manual_stop_latched -> false (锁存已解除)')

    def cmd_num_cb(self, msg: Int16):
        self.last_target_number = int(msg.data)
        self.target_number_time = time.time()
        if self.last_target_number == 0:
            self.stop_cmd_time = self.target_number_time
            if self.args.problem_monitor_stop and self.stop_phase is None:
                self._begin_stop_window(self.stop_cmd_time)

    def traj_cb(self, msg: MultiDOFJointTrajectory):
        if not msg.points:
            return
        self.latest_traj = msg
        self.traj_count += 1
        if not self.args.problem_monitor_replan:
            return
        if self.odom_pos is None:
            return
        self._evaluate_replan(msg)

    # ---------------- 辅助 ----------------
    def robot_map_pos(self):
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
            return (tf.transform.translation.x, tf.transform.translation.y)
        except Exception:
            return (self.odom_pos[0] + self.args.odom_to_map_x,
                    self.odom_pos[1] + self.args.odom_to_map_y)

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            self._check_pending_events()

    def wait_for(self, pred, timeout, desc=''):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.05)
            self._check_pending_events()
            if pred():
                return True
        if desc:
            print(f'[{_ts()}] 等待超时 ({timeout:.1f}s): {desc}')
        return False

    def send_target_number(self, data, repeat=3):
        # 等待 DDS 发现订阅者，否则刚启动时前几条指令可能丢失
        t0 = time.time()
        while self.pub_num.get_subscription_count() == 0 and time.time() - t0 < 5.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        for _ in range(repeat):
            self.pub_num.publish(Int16(data=data))
            self.spin_for(0.1)

    # ---------------- 问题 2：重规划指标 ----------------
    def _evaluate_replan(self, msg):
        pt = msg.points[0]
        if not pt.transforms or not pt.velocities:
            # 只有位置或速度缺省时按 0 处理
            p0 = (pt.transforms[0].translation.x, pt.transforms[0].translation.y) \
                if pt.transforms else (0.0, 0.0)
            v0 = (pt.velocities[0].linear.x, pt.velocities[0].linear.y) \
                if pt.velocities else (0.0, 0.0)
        else:
            p0 = (pt.transforms[0].translation.x, pt.transforms[0].translation.y)
            v0 = (pt.velocities[0].linear.x, pt.velocities[0].linear.y)

        rx, ry = self.robot_map_pos()
        v_odom_x, v_odom_y = self.odom_vel
        v_odom = math.hypot(v_odom_x, v_odom_y)
        v_traj0 = math.hypot(*v0)
        speed_err = abs(v_traj0 - v_odom)
        if v_odom > 0.05 and v_traj0 > 0.05:
            dot = v_odom_x * v0[0] + v_odom_y * v0[1]
            cosang = max(-1.0, min(1.0, dot / (v_odom * v_traj0)))
            angle_deg = math.degrees(math.acos(cosang))
        else:
            angle_deg = 0.0
        pos_err = math.hypot(p0[0] - rx, p0[1] - ry)

        moving = v_odom > self.args.moving_threshold
        event = {
            'time': time.time(),
            'p0': p0,
            'v0': v0,
            'v_odom': v_odom,
            'v_traj0': v_traj0,
            'speed_err': speed_err,
            'angle_deg': angle_deg,
            'pos_err': pos_err,
            'moving': moving,
            'min_speed_after': v_odom,
            'end_time': time.time() + self.args.speed_window,
        }
        self.pending_events.append(event)
        tag = '运动中重规划' if moving else '静止/起步规划'
        print(f'[{_ts()}] [问题2] 新轨迹({len(msg.points)}点) {tag}: '
              f'v_odom={v_odom:.3f} m/s, v_traj0={v_traj0:.3f} m/s, '
              f'速度误差={speed_err:.3f} m/s, 夹角={angle_deg:.1f}°, '
              f'起点偏差={pos_err:.3f} m')

    def _check_pending_events(self):
        now = time.time()
        while self.pending_events and now >= self.pending_events[0]['end_time']:
            ev = self.pending_events.popleft()
            if not ev['moving']:
                verdict = 'IDLE'
            else:
                ok_speed = ev['speed_err'] <= self.args.speed_tol
                ok_angle = ev['angle_deg'] <= self.args.angle_tol
                ok_pos = ev['pos_err'] <= self.args.pos_tol
                verdict = 'PASS' if (ok_speed and ok_angle and ok_pos) else 'FAIL'
            speed_drop = ev['v_odom'] - ev['min_speed_after']
            print(f'[{_ts()}] [问题2] 判定: {verdict} | '
                  f'误差={ev["speed_err"]:.3f}/{self.args.speed_tol}, '
                  f'夹角={ev["angle_deg"]:.1f}/{self.args.angle_tol}°, '
                  f'起点偏差={ev["pos_err"]:.3f}/{self.args.pos_tol} m, '
                  f'2s内最低速度={ev["min_speed_after"]:.3f} m/s (掉速 {speed_drop:.3f} m/s)')
            self.replan_writer.writerow([
                f'{ev["time"]:.3f}',
                'replan_moving' if ev['moving'] else 'replan_idle',
                f'{ev["v_odom"]:.4f}', f'{ev["v_traj0"]:.4f}',
                f'{ev["speed_err"]:.4f}', f'{ev["angle_deg"]:.2f}',
                f'{ev["pos_err"]:.4f}', f'{ev["min_speed_after"]:.4f}',
                f'{speed_drop:.4f}', verdict])
            self.replan_csv.flush()
        # 更新进行中事件的最低速度
        for ev in self.pending_events:
            if ev['moving']:
                ev['min_speed_after'] = min(ev['min_speed_after'], self.last_odom_speed)

    # ---------------- 问题 7：停止锁存 ----------------
    def _begin_stop_window(self, t0):
        self.stop_phase = 'wait_zero'
        self.stop_hold_start = t0
        self.stop_zero_latency = None
        self.stop_nonzero_after_grace = 0
        self.stop_pos_at_settle = None
        self.stop_hold_end = t0 + self.args.stop_hold
        print(f'[{_ts()}] [问题7] 开始停止锁存观察窗口 ({self.args.stop_hold:.1f}s)...')

    def check_stop_window(self):
        if self.stop_phase is None:
            return
        now = time.time()
        if (self.stop_phase == 'wait_zero' and self.cmd == (0, 0)
                and self.stop_zero_latency is not None):
            self.stop_phase = 'holding'
        # 停稳后记录参考位置（停止后 1 秒）
        if (self.stop_pos_at_settle is None
                and now - self.stop_hold_start >= 1.0):
            self.stop_pos_at_settle = self.robot_map_pos()
        if now < self.stop_hold_end:
            return

        # 窗口结束判定
        moved = 0.0
        if self.stop_pos_at_settle is not None and self.stop_latched:
            end_pos = self.robot_map_pos()
            moved = math.hypot(end_pos[0] - self.stop_pos_at_settle[0],
                               end_pos[1] - self.stop_pos_at_settle[1])
        latency = self.stop_zero_latency
        ok = (self.stop_latched
              and latency is not None and latency <= self.args.stop_latency_tol
              and self.stop_nonzero_after_grace == 0
              and moved <= self.args.stop_move_tol)
        verdict = 'PASS' if ok else 'FAIL'
        print(f'[{_ts()}] [问题7] 停止判定: {verdict} | '
              f'zero延迟={latency if latency is not None else float("nan"):.3f}s/{self.args.stop_latency_tol}, '
              f'宽限后非零指令数={self.stop_nonzero_after_grace}, '
              f'停稳后位移={moved:.3f}/{self.args.stop_move_tol} m, '
              f'锁存保持={self.stop_latched}')
        self.stop_writer.writerow([
            f'{self.stop_hold_start:.3f}', 'stop_window',
            f'{latency:.3f}' if latency is not None else '',
            self.stop_nonzero_after_grace, f'{moved:.4f}', '', verdict])
        self.stop_csv.flush()
        self.stop_phase = None

    # ---------------- 自动测试流程 ----------------
    def auto_problem7(self):
        print(f'[{_ts()}] [自动-问题7] 发指令 {self.args.drive_cmd} 让车动起来...')
        self.send_target_number(self.args.drive_cmd)
        ok = self.wait_for(
            lambda: self.cmd is not None and self.cmd != (0, 0) and self.last_odom_speed > 0.05,
            timeout=10.0, desc='机器人开始运动')
        if not ok:
            print('FAIL: 车未启动，请检查 /target_pos 链路和电控')
            return False
        self.spin_for(1.0)
        print(f'[{_ts()}] [自动-问题7] 发停止指令 0')
        self.stop_cmd_time = time.time()
        self._begin_stop_window(self.stop_cmd_time)
        self.send_target_number(0, repeat=1)
        t0 = time.time()
        while time.time() - t0 < self.args.stop_hold + 0.5:
            rclpy.spin_once(self, timeout_sec=0.05)
            self._check_pending_events()
            self.check_stop_window()
        # 新任务恢复
        print(f'[{_ts()}] [自动-问题7] 发新任务指令 {self.args.resume_cmd}，验证解锁恢复...')
        before_time = time.time()
        self.send_target_number(self.args.resume_cmd)
        resumed = self.wait_for(
            lambda: (not self.stop_latched)
                    and self.cmd is not None and self.cmd != (0, 0),
            timeout=8.0, desc='新任务后恢复运动')
        print(f'[{_ts()}] [自动-问题7] 恢复判定: '
              f'{"PASS" if resumed else "FAIL"} (锁存={self.stop_latched}, cmd={self.cmd})')
        self.stop_writer.writerow([
            f'{before_time:.3f}', 'resume', '', '', '', int(resumed),
            'PASS' if resumed else 'FAIL'])
        self.stop_csv.flush()
        return resumed

    def auto_problem2(self):
        print(f'[{_ts()}] [自动-问题2] 发指令 {self.args.drive_cmd} 左侧任务，让车加速...')
        self.send_target_number(self.args.drive_cmd)
        ok = self.wait_for(
            lambda: self.last_odom_speed > self.args.moving_threshold,
            timeout=10.0, desc='机器人达到运动速度')
        if not ok:
            print('FAIL: 车未达到运动速度，无法测试运动中重规划')
            return False
        self.spin_for(1.0)
        self.active_replan_wait = True
        before = self.traj_count
        print(f'[{_ts()}] [自动-问题2] 运动中发新指令 {self.args.replan_cmd} 触发重规划...')
        self.send_target_number(self.args.replan_cmd)
        ok = self.wait_for(lambda: self.traj_count > before, timeout=5.0,
                           desc='收到重规划后的新轨迹')
        self.spin_for(self.args.speed_window + 0.5)
        self.active_replan_wait = False
        # 通过 CSV 最近一行判定
        self.replan_csv.flush()
        if not ok:
            print('FAIL: 未收到重规划轨迹')
            return False
        with open(os.path.join(self.args.log_dir, 'replan_events.csv')) as f:
            rows = list(csv.reader(f))
        verdicts = [r[-1] for r in rows[1:] if r[1] == 'replan_moving']
        passed = any(v == 'PASS' for v in verdicts)
        print(f'[{_ts()}] [自动-问题2] 总体判定: {"PASS" if passed else "FAIL"}')
        return passed


def _ts():
    return time.strftime('%H:%M:%S')


def main():
    parser = argparse.ArgumentParser(description='实车验证：问题2/问题7')
    parser.add_argument('--problem', choices=['2', '7', 'both'], default='both')
    parser.add_argument('--auto', action='store_true',
                        help='自动下发指令执行测试（默认只监听判定）')
    parser.add_argument('--drive-cmd', type=int, default=4)
    parser.add_argument('--replan-cmd', type=int, default=3)
    parser.add_argument('--resume-cmd', type=int, default=1)
    parser.add_argument('--moving-threshold', type=float, default=0.08,
                        help='认为机器人“在运动”的速度阈值 (m/s)')
    parser.add_argument('--speed-tol', type=float, default=0.20,
                        help='问题2：首点速度与 odom 速度误差容限 (m/s)')
    parser.add_argument('--angle-tol', type=float, default=30.0,
                        help='问题2：速度方向夹角容限 (deg)')
    parser.add_argument('--pos-tol', type=float, default=0.15,
                        help='问题2：轨迹起点位置偏差容限 (m)')
    parser.add_argument('--speed-window', type=float, default=2.0,
                        help='问题2：重规划后观察最低速度的时间窗口 (s)')
    parser.add_argument('--stop-hold', type=float, default=8.0,
                        help='问题7：停止后保持观察时间 (s)')
    parser.add_argument('--stop-latency-tol', type=float, default=0.5,
                        help='问题7：停止到零速度的延迟容限 (s)')
    parser.add_argument('--stop-move-tol', type=float, default=0.05,
                        help='问题7：停稳后允许位移容限 (m)')
    parser.add_argument('--odom-to-map-x', type=float, default=3.5,
                        help='TF 不可用时，odom->map 平移 x (m)')
    parser.add_argument('--odom-to-map-y', type=float, default=7.5,
                        help='TF 不可用时，odom->map 平移 y (m)')
    parser.add_argument('--log-dir', default=os.path.expanduser(
        '~/nav_test_logs/' + time.strftime('%Y%m%d_%H%M%S')))
    args = parser.parse_args()

    args.problem_monitor_replan = args.problem in ('2', 'both')
    args.problem_monitor_stop = args.problem in ('7', 'both')

    rclpy.init()
    node = VerifyRobot(args)
    print(f'日志目录: {args.log_dir}')
    print(f'模式: {"自动发指令" if args.auto else "只监听判定(手动发指令)"} | '
          f'问题: {args.problem}')

    try:
        if not node.wait_for(lambda: node.odom_pos is not None, 20.0,
                             desc='等待 /Odometry'):
            print('FAIL: 未收到 /Odometry，请确认导航系统已启动且环境已 source')
            return 2

        if args.auto:
            results = []
            if args.problem_monitor_stop:
                results.append(('问题7', node.auto_problem7()))
            if args.problem_monitor_replan:
                results.append(('问题2', node.auto_problem2()))
            print('\n===== 自动测试结果 =====')
            for name, ok in results:
                print(f'{"PASS" if ok else "FAIL"}  {name}')
            return 0 if all(ok for _, ok in results) else 1
        else:
            print('开始监听判定，按 Ctrl+C 结束...')
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
                node._check_pending_events()
                node.check_stop_window()
            return 0
    except KeyboardInterrupt:
        print('\n已停止监听')
        return 0
    finally:
        node.replan_csv.close()
        node.stop_csv.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
