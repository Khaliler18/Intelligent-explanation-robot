#!/usr/bin/env python3
"""交互式手动逐轴运行（灵巧手）。走 guohua_sdk 既有话题/服务，不绕过任何门禁。

    python3 07_hand_manual.py --side id1                        # 交互，逐轴手动点动
    python3 07_hand_manual.py --side id1 --read                 # 只读打印状态后退出（不发命令）
    python3 07_hand_manual.py --side id1 --motor 2 --delta 5    # 单次步进后退出

交互命令：
    r / 回车         读状态（位置/角度/转速/电流/故障/电压/量程）
    j <轴> <增量>    jog 小步进，|增量| ≤ 5（bridge 的普通点动上限）
    p <轴> <增量>    probe 诊断步进，|增量| ≤ 30
    s <6 个数>       绝对位置（厂商单位 0..1153，不是角度）
    z                六轴全部回零（绝对 0）
    c                清除该侧锁存故障（/guohua/hand/clear_error）
    t                停止（/guohua/hand/stop）
    q                退出

如实报告相关（厂商器件实测，脚本不粉饰）：
* 位置是**厂商原始单位**，不是角度；各轴实际上限不同。
* 手指在命令结束后会**回弹 1~3 个单位**，\"命令后读一次\"常看起来像没动，
  故这里同时打印运动期间的**峰值**行程与静置值。
* 残差 ≤ 3 个单位时器件可能完全不动（死区），不是脚本 bug。
* ID2 电机2 实测在约 96~98 处卡阻，下发超过 ~90 会触发堵转并封锁该侧全部运动。
* 该固件的 current(0x23) 实测恒为 0 mA、temperature 恒 0℃，均不可信。
"""
from __future__ import annotations

import argparse
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header

from guohua_msgs.msg import HandCommand, HandSideState
from guohua_msgs.srv import HandClearError, HandStop

FAULTS = ('stall', 'hall_fault', 'phase_fault', 'current_sample_fault')
SETTLE_JOG_SEC = 6.0
SETTLE_PROBE_SEC = 9.0


class Manual(Node):
    def __init__(self, side: str) -> None:
        super().__init__('guohua_example_hand_manual')
        self.side = side
        self.publisher = self.create_publisher(HandCommand, f'/guohua/hand/{side}/command', 10)
        self.state: HandSideState | None = None
        self.state_received_at = 0.0
        self.tracking = False
        self.start: list[int] = []
        self.peak: list[int] = []
        self.create_subscription(HandSideState, f'/guohua/hand/{side}/state', self._on_state, 10)
        self.clear_client = self.create_client(HandClearError, '/guohua/hand/clear_error')
        self.stop_client = self.create_client(HandStop, '/guohua/hand/stop')

    def _on_state(self, msg: HandSideState) -> None:
        self.state = msg
        self.state_received_at = time.monotonic()
        if self.tracking and msg.positions:
            now = [int(v) for v in msg.positions]
            if not self.peak:
                self.peak = list(now)
            else:
                for i, v in enumerate(now):
                    if abs(v - self.start[i]) > abs(self.peak[i] - self.start[i]):
                        self.peak[i] = v

    def pump(self, seconds: float) -> None:
        """在等待期间持续 spin，否则运动中的峰值样本收不到。"""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)

    def wait_for_new_state_frames(self, count: int = 2, timeout: float = 6.0) -> int:
        """Read fresh state frames after the command's minimum wait window."""
        deadline = time.monotonic() + timeout
        last_received_at = self.state_received_at
        received = 0
        while received < count and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.state_received_at > last_received_at:
                received += 1
                last_received_at = self.state_received_at
        return received

    def wait_online(self, timeout: float = 10.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.state is not None and self.state.online:
                return True
        return False

    def positions(self) -> list[int] | None:
        return [int(v) for v in self.state.positions] if self.state else None

    def print_state(self, tag: str = '') -> None:
        if self.state is None:
            print(f'{self.side} 尚未收到状态话题（SDK hand 节点没在跑？）')
            return
        prefix = f'{tag} ' if tag else ''
        if not self.state.online:
            print(f'{prefix}{self.side} 离线：{self.state.last_error}')
            return
        print(f'{prefix}{self.side} 位置={self.positions()} 角度={[round(v, 1) for v in self.state.joint_angles_deg]}')
        print(f'{prefix}  转速={list(self.state.speeds_rpm)} 电流={list(self.state.currents_ma)}'
              f' 电压={self.state.voltage:.3f}V')
        print(f'{prefix}  量程={list(self.state.position_limit)} 角度上限={[round(v, 1) for v in self.state.joint_angle_limit]}')
        faults = {name: list(getattr(self.state, name)) for name in FAULTS}
        active = {name: v for name, v in faults.items() if any(v)}
        print(f'{prefix}  故障={active if active else "无"}')

    def _guard_ready(self) -> bool:
        if not self.wait_online():
            print(f'{self.side} 状态不可用（离线或 SDK hand 节点未启动），已拒绝发送命令')
            return False
        return True

    def do_step(self, motor: int, delta: int, max_delta: int) -> None:
        if not 0 <= motor <= 5:
            print(f'轴号必须在 0..5，收到 {motor}')
            return
        if delta == 0:
            print('增量不能为 0（bridge 拒绝零增量）')
            return
        if max_delta not in (5, 30):
            print('上限只能是 5（jog）或 30（probe）')
            return
        if abs(delta) > max_delta:
            print(f'|增量| {abs(delta)} 超过该接口上限 ±{max_delta}')
            return
        if not self._guard_ready():
            return
        interface = 'jog' if max_delta == 5 else 'probe'
        self.start = self.positions() or [0] * 6
        self.peak = []
        before = list(self.start)
        print(f'{self.side} 电机{motor} {interface} {delta:+d}（上限 ±{max_delta}）；起始={before}')
        msg = HandCommand()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.control_mode = HandCommand.RELATIVE_CONTROL
        msg.data = [delta if i == motor else 0 for i in range(6)]
        msg.max_delta = max_delta
        msg.query_only = False
        self.tracking = True
        try:
            self.publisher.publish(msg)
            self.pump(SETTLE_JOG_SEC if max_delta == 5 else SETTLE_PROBE_SEC)
            fresh_frames = self.wait_for_new_state_frames()
        finally:
            self.tracking = False
        if fresh_frames < 2:
            print('  警告：命令后未收到足够的新状态帧；下列位置可能过期，请先用 r 复读')
        after = self.positions() or []
        peak = self.peak or after
        if peak and len(peak) > motor:
            print(f'  峰值={peak}（该轴行程 {peak[motor] - before[motor]:+d}）→ 静置={after}')
        else:
            print(f'  静置={after}')
        if after and len(after) > motor:
            net = after[motor] - before[motor]
            print(f'  净变化 {net:+d}；注：手指停机后回弹 1~3 个单位、残差 ≤3 可能完全不动（器件死区）')
        self.print_state('  现在')

    def do_abs(self, values: list[int]) -> None:
        if len(values) != 6:
            print('绝对位置需要 6 个数，例：s 120 0 0 0 0 0')
            return
        if not self._guard_ready():
            return
        limits = [int(v) for v in self.state.position_limit]
        over = [i for i, (v, lim) in enumerate(zip(values, limits)) if v > lim]
        if over:
            print(f'拒绝：电机 {over} 超过上报量程 {limits}（厂商量程个别轴不可信，尤其 ID2 电机2）')
            return
        self.start = self.positions() or [0] * 6
        self.peak = []
        print(f'{self.side} 绝对位置 {values}（厂商单位）；起始={self.start}')
        msg = HandCommand()
        msg.header = Header()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.control_mode = HandCommand.POSITION_CONTROL
        msg.data = [int(v) for v in values]
        msg.max_delta = 5
        msg.query_only = False
        self.tracking = True
        try:
            self.publisher.publish(msg)
            self.pump(SETTLE_PROBE_SEC)
        finally:
            self.tracking = False
        after = self.positions() or []
        print(f'  峰值={self.peak or after} → 静置={after}；差值={[a - v for a, v in zip(after, values)] if after else "未知"}')
        self.print_state('  现在')

    def do_clear(self) -> None:
        if not self.clear_client.wait_for_service(timeout_sec=5.0):
            print('/guohua/hand/clear_error 不可用')
            return
        request = HandClearError.Request()
        request.side = self.side
        future = self.clear_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=60.0)
        response = future.result()
        if response is None:
            print('清故障调用超时')
            return
        print(f'清故障 success={response.success} cleared={response.cleared} message={response.message}')
        if not response.cleared:
            print('故障仍存在：运动路径会重新读取标志，真实存在的故障会在下次尝试时再次锁存')

    def do_stop(self) -> None:
        if not self.stop_client.wait_for_service(timeout_sec=5.0):
            print('/guohua/hand/stop 不可用')
            return
        request = HandStop.Request()
        request.side = self.side
        future = self.stop_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=60.0)
        response = future.result()
        if response is None:
            print('停止调用超时')
            return
        print(f'停止 success={response.success} stop_confirmed={response.stop_confirmed} message={response.message}')

    # ------------------------------------------------------------- interactive
    def repl(self) -> None:
        if not self.wait_online(timeout=10.0):
            print(f'{self.side} 状态不可用：SDK hand 节点未启动、话题不通，或该侧离线')
            return
        self.print_state('起始')
        print('命令：r 读状态 | j <轴> <±≤5 增量> | p <轴> <±≤30 增量> | s <6 个数> | z 回零 | c 清故障 | t 停止 | q 退出')
        while True:
            try:
                line = input(f'hand_{self.side}> ').strip()
            except EOFError:
                print()
                return
            if line in ('', 'r', 'read'):
                rclpy.spin_once(self, timeout_sec=0.2)
                self.print_state()
                continue
            if line in ('q', 'quit', 'exit'):
                return
            parts = line.split()
            head, args = parts[0], parts[1:]
            if head in ('j', 'jog'):
                if len(args) != 2:
                    print('用法：j <轴 0..5> <增量，|增量| ≤ 5>')
                    continue
                self.do_step(int(args[0]), int(args[1]), 5)
            elif head in ('p', 'probe'):
                if len(args) != 2:
                    print('用法：p <轴 0..5> <增量，|增量| ≤ 30>')
                    continue
                self.do_step(int(args[0]), int(args[1]), 30)
            elif head in ('s', 'set'):
                try:
                    self.do_abs([int(v) for v in args])
                except ValueError:
                    print('用法：s <6 个整数>，例：s 120 0 0 0 0 0')
            elif head in ('z', 'zero'):
                self.do_abs([0] * 6)
            elif head in ('c', 'clear'):
                self.do_clear()
            elif head in ('t', 'stop'):
                self.do_stop()
            elif head in ('h', 'help', '?'):
                print('命令：r 读状态 | j <轴> <±≤5> | p <轴> <±≤30> | s <6 个数> | z 回零 | c 清故障 | t 停止 | q 退出')
            else:
                print(f'未知命令 {head}；输入 h 看帮助')


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--side', default='id1', choices=['id1', 'id2'])
    parser.add_argument('--read', action='store_true', help='只读打印一次状态后退出，不发任何命令')
    parser.add_argument('--motor', type=int, help='单次步进的轴号 0..5（配合 --delta）')
    parser.add_argument('--delta', type=int, help='单次步进的增量；配合 --max-delta 决定 jog/probe')
    parser.add_argument('--max-delta', type=int, default=5, choices=[5, 30])
    args = parser.parse_args()

    rclpy.init()
    node = Manual(args.side)
    try:
        if args.read:
            if not node.wait_online(timeout=15.0):
                print(f'{args.side} 状态不可用：SDK hand 节点未启动、话题不通，或该侧离线')
                return 1
            node.print_state('只读')
            return 0
        if args.motor is not None and args.delta is not None:
            node.do_step(args.motor, args.delta, args.max_delta)
            return 0
        if args.motor is not None or args.delta is not None:
            print('--motor 与 --delta 必须同时给出（或都不给）')
            return 2
        node.repl()
        return 0
    except KeyboardInterrupt:
        print()
        return 130
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
