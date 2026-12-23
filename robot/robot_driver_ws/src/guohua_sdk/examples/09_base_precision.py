#!/usr/bin/env python3
"""底盘移动精度（重复性）测试：重复下发**同一条**原始指令，人工录入实测位移。

为什么必须人工量：
    本底盘没有可靠的反馈帧，里程计 `units_verified` 恒为 false，
    所以「到底走了多少」只能靠卷尺 / 量角器 / 外部跟踪测量。
    本脚本保证的是「每次都发出完全相同的帧」，然后把测量值记下来算重复性。

前置：
    source /opt/ros/humble/setup.bash
    source ~/robot_driver_ws/install/setup.bash
    ros2 launch guohua_sdk base.launch.py          # 先让服务起来

示例（前进 0.5 s，重复 5 次，量位移 mm）：
    python3 examples/09_base_precision.py --trials 5 \
        --linear-direction forward --linear-raw 48 --duration-ms 500 --unit mm

示例（原地左转 0.3 s，重复 5 次，量角度 deg）：
    python3 examples/09_base_precision.py --trials 5 \
        --linear-raw 0 --angular-direction left --angular-raw 20 \
        --duration-ms 300 --unit deg

注意：
    - 单次最长 1000 ms，且每次调用结束都会自动发 5 帧停车帧，所以是点动、不是连续运动；
    - 后退 / 右转 / 原地转的编码从未做过物理验收，第一次测请用小值并有人守急停；
    - linear_raw 与 angular_raw 同时为 0 会被编码成全零停车帧，等于没动。
"""
from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node

from guohua_msgs.srv import BaseDrive, BaseStop, BaseQueryOdometry, BaseQueryStatus

DRIVE = '/guohua/base/drive'
STOP = '/guohua/base/stop'
ODOM = '/guohua/base/query_odometry'
STATUS = '/guohua/base/query_status'

UNVERIFIED = ('⚠ 未验证方向：该编码只与厂家示例离线对齐过，从未做物理验收。'
              '第一次请用 linear_raw≤30 / duration_ms≤300，并确保有人守急停。')
VERIFIED = ('已验证方向：前进（以及前进+左转）有现场目视记录，'
            '但「到位精度」仍未标定，仍需实测。')


class PrecisionTester(Node):
    def __init__(self) -> None:
        super().__init__('guohua_base_precision_tester')
        self.drive_client = self.create_client(BaseDrive, DRIVE)
        self.stop_client = self.create_client(BaseStop, STOP)
        self.odom_client = self.create_client(BaseQueryOdometry, ODOM)
        self.status_client = self.create_client(BaseQueryStatus, STATUS)

    # ------------------------------------------------------------------ 基础
    def call(self, client, request, timeout=15.0):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'服务不可用：{client.srv_name}（launch 起了吗？）')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            future.cancel()
            raise TimeoutError(f'{client.srv_name} 超时（{timeout}s）')
        result = future.result()
        if result is None:
            raise RuntimeError(f'{client.srv_name} 无响应')
        return result

    def stop(self):
        try:
            return self.call(self.stop_client, BaseStop.Request(), timeout=10.0)
        except Exception as exc:  # noqa: BLE001
            print(f'  ⚠ 停车调用失败：{exc}')
            return None

    # ------------------------------------------------------------------ 预检
    def precheck(self) -> None:
        print('== 预检：链路是否活着 ==')
        try:
            odom = self.call(self.odom_client, BaseQueryOdometry.Request())
            if odom.complete:
                print(f'  query_odometry: complete=True '
                      f'x={odom.x:.6f} y={odom.y:.6f} heading={odom.heading:.6f} '
                      f'linear={odom.linear_speed:.6f} angular={odom.angular_speed:.6f}')
                print(f'  units_verified={odom.units_verified}')
                if not odom.units_verified:
                    print('  ⚠ 单位未验证，这些数字不能用来判定位移距离')
            else:
                print(f'  query_odometry: complete=False —— {odom.message}')
        except Exception as exc:  # noqa: BLE001
            print(f'  query_odometry 失败：{exc}')

        try:
            status = self.call(self.status_client, BaseQueryStatus.Request())
            if status.received:
                print(f'  query_status: battery={status.battery_percent} '
                      f'(valid={status.battery_valid}) fault={status.fault_code}')
                if not status.battery_valid:
                    print('  ⚠ 电量字段被判为不可信，勿据它判断供电状态')
            else:
                print(f'  query_status: received=False —— {status.message}')
        except Exception as exc:  # noqa: BLE001
            print(f'  query_status 失败：{exc}')
        print()


# ---------------------------------------------------------------------- 统计
def summarize(values, target=None):
    count = len(values)
    mean = sum(values) / count
    if count > 1:
        variance = sum((v - mean) ** 2 for v in values) / (count - 1)
        std = math.sqrt(variance)
    else:
        std = 0.0
    lo, hi = min(values), max(values)
    cv = (std / abs(mean) * 100.0) if mean else float('inf')
    report = {'n': count, 'mean': mean, 'std': std, 'min': lo, 'max': hi,
              'range': hi - lo, 'cv': cv}
    if target is not None:
        errors = [v - target for v in values]
        report['target'] = target
        report['mean_error'] = mean - target
        report['max_abs_error'] = max(abs(e) for e in errors)
    return report


def verdict(cv):
    if not math.isfinite(cv):
        return '无法评估（均值为 0）'
    if cv < 2.0:
        return '重复性良好'
    if cv < 5.0:
        return '重复性一般'
    return '重复性差：优先排查打滑、地面、电量、机械间隙'


def build_request(args):
    request = BaseDrive.Request()
    request.linear_direction = args.linear_direction
    request.linear_raw = args.linear_raw
    request.angular_direction = args.angular_direction
    request.angular_raw = args.angular_raw
    request.light_bits = args.light_bits
    request.duration_ms = args.duration_ms
    return request


def validate(args, parser):
    if not 0 <= args.linear_raw <= 100:
        parser.error('linear_raw 必须在 0..100（厂家原始值上限 100）')
    if not 0 <= args.angular_raw <= 50:
        parser.error('angular_raw 必须在 0..50（厂家原始值上限 50）')
    if not 1 <= args.duration_ms <= 1000:
        parser.error('duration_ms 必须在 1..1000（单次上限 1000 ms）')
    if not 0 <= args.light_bits <= 15:
        parser.error('light_bits 必须在 0..15（协议只占低 4 位）')
    if args.linear_raw == 0 and args.angular_raw == 0:
        parser.error('linear_raw 和 angular_raw 同时为 0 会编码成全零停车帧，底盘不会动')


def movement_label(args) -> str:
    if args.linear_raw == 0:
        return f'原地{args.angular_direction}转 angular_raw={args.angular_raw}'
    if args.angular_raw == 0:
        return f'{args.linear_direction} linear_raw={args.linear_raw}'
    return (f'{args.linear_direction} linear_raw={args.linear_raw} '
            f'+ {args.angular_direction} angular_raw={args.angular_raw}')


def main() -> int:
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--trials', type=int, default=5, help='重复次数，默认 5')
    parser.add_argument('--linear-direction', default='forward',
                        choices=('forward', 'backward'))
    parser.add_argument('--linear-raw', type=int, default=48)
    parser.add_argument('--angular-direction', default='left',
                        choices=('left', 'right'))
    parser.add_argument('--angular-raw', type=int, default=0)
    parser.add_argument('--light-bits', type=int, default=0)
    parser.add_argument('--duration-ms', type=int, default=500)
    parser.add_argument('--unit', default='mm', help='测量单位标签，默认 mm')
    parser.add_argument('--target', type=float, default=None,
                        help='期望位移；给了就会算偏差（不给只算重复性）')
    parser.add_argument('--interval', type=float, default=2.0,
                        help='自动模式下两次之间的间隔秒数，默认 2.0')
    parser.add_argument('--auto', action='store_true',
                        help='不询问、不录入测量值（只验证帧是否发出）')
    parser.add_argument('--timeout', type=float, default=15.0)
    parser.add_argument('--skip-precheck', action='store_true')
    args = parser.parse_args()
    validate(args, parser)

    if args.trials < 1:
        parser.error('--trials 至少 1')

    print(f'动作: {movement_label(args)} / {args.duration_ms} ms')
    if args.linear_direction == 'forward' and (
            args.angular_raw == 0 or args.angular_direction == 'left'):
        print(VERIFIED)
    else:
        print(UNVERIFIED)
    print()

    rclpy.init()
    tester = PrecisionTester()
    measured = []
    accepted = 0
    interactive = not args.auto and sys.stdin.isatty()

    try:
        if not args.skip_precheck:
            tester.precheck()
        if not interactive and not args.auto:
            print('⚠ 标准输入不是终端，自动切到 --auto 模式（不录入测量值）\n')

        for index in range(1, args.trials + 1):
            if interactive:
                try:
                    input(f'== 第 {index}/{args.trials} 次：确认场地安全后回车…')
                except EOFError:
                    interactive = False
            if not interactive:
                if index > 1:
                    time.sleep(args.interval)

            request = build_request(args)
            started = time.monotonic()
            try:
                result = tester.call(tester.drive_client, request, args.timeout)
            except Exception as exc:  # noqa: BLE001
                print(f'  调用失败：{exc}')
                break
            elapsed = (time.monotonic() - started) * 1000.0

            print(f'  accepted={result.accepted} '
                  f'stop_frames_sent={result.stop_frames_sent} '
                  f'rtt={elapsed:.1f} ms')
            print(f'  frame_hex={result.frame_hex or "(空)"}')
            print(f'  message={result.message}')

            if not result.accepted:
                print('  ⚠ 未被接受，本次不计入统计\n')
                continue
            accepted += 1

            if interactive:
                try:
                    raw = input(f'  实测位移（{args.unit}，回车跳过）：').strip()
                except EOFError:
                    raw = ''
                if raw:
                    try:
                        measured.append(float(raw))
                    except ValueError:
                        print('  无效数值，跳过')
            print()

        tester.stop()
    except KeyboardInterrupt:
        print('\n已中断，发送停车帧…')
        tester.stop()
    finally:
        tester.destroy_node()
        rclpy.try_shutdown()

    # ---------------------------------------------------------------- 汇总
    print('== 汇总 ==')
    print(f'  下发次数={args.trials}  accepted={accepted}  '
          f'有效测量={len(measured)}')
    if not measured:
        print('  没有测量值，无法评估精度。'
              '（只验证了帧是否发出；要算精度请交互运行并录入 ' + args.unit + '）')
        return 0 if accepted == args.trials else 1

    report = summarize(measured, args.target)
    print(f'  均值 {report["mean"]:.3f} {args.unit}  '
          f'标准差 {report["std"]:.3f}  '
          f'极差 {report["range"]:.3f}')
    print(f'  最小 {report["min"]:.3f}  最大 {report["max"]:.3f}  '
          f'变异系数 {report["cv"]:.2f}%')
    if 'mean_error' in report:
        print(f'  目标 {report["target"]:.3f}  平均偏差 {report["mean_error"]:+.3f}  '
              f'最大绝对偏差 {report["max_abs_error"]:.3f}')
    print(f'  判定：{verdict(report["cv"])}')
    print('  （阈值 2% / 5% 是经验值，不是厂家指标）')
    return 0 if accepted == args.trials else 1


if __name__ == '__main__':
    raise SystemExit(main())
