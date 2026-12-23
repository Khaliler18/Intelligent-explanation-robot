"""canX 链路预检：存在 / UP / ERROR-ACTIVE / 500 kbit/s。

只读检查，绝不修改接口配置 —— 改波特率需要 root，应由 `guohua-can1.service`
（开机单元）或现场手工完成。检查失败时打印可直接复制的修复命令，并以非零码退出，
好让 launch 在把运动帧发进一个没配好的链路之前就停下来。

用法：
    ros2 run guohua_sdk can_preflight
    ros2 run guohua_sdk can_preflight --iface can1 --bitrate 500000
    ros2 run guohua_sdk can_preflight --no-enforce     # 只报告，失败也返回 0
"""
from __future__ import annotations

import argparse
import re
import subprocess
import sys

EXIT_MISSING = 2
EXIT_DOWN = 3
EXIT_STATE = 4
EXIT_BITRATE = 5
EXIT_TOOLING = 6

FLAGS_RE = re.compile(r'<([^>]*)>')
STATE_RE = re.compile(r'can state ([A-Z-]+)')
BITRATE_RE = re.compile(r'bitrate (\d+)')
COUNTERS = ('bus-error', 'error-warning', 'restart', 'arbitration-lost')


def _run(cmd):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=5)


def inspect(iface: str, expected_bitrate: int):
    """返回 (info, problems, code)；code 为 None 表示链路合格。"""
    info = {'iface': iface}
    problems: list[str] = []

    try:
        probe = _run(['ip', 'link', 'show', iface])
    except FileNotFoundError:
        return info, ['ip 命令不存在，请确认已安装 iproute2'], EXIT_TOOLING
    except subprocess.TimeoutExpired:
        return info, ['ip 命令超时'], EXIT_TOOLING

    if probe.returncode != 0:
        detail = (probe.stderr or probe.stdout).strip() or 'no such device'
        return info, [f'接口 {iface} 不可用：{detail}'], EXIT_MISSING

    try:
        detailed = _run(['ip', '-details', '-statistics', 'link', 'show', iface])
    except Exception as exc:  # noqa: BLE001
        return info, [f'读取 {iface} 详情失败：{exc}'], EXIT_TOOLING

    text = detailed.stdout

    match = FLAGS_RE.search(text)
    info['flags'] = sorted(set(match.group(1).split(','))) if match else []
    info['up'] = 'UP' in info['flags']

    match = STATE_RE.search(text)
    info['can_state'] = match.group(1) if match else None

    match = BITRATE_RE.search(text)
    info['bitrate'] = int(match.group(1)) if match else None

    for name in COUNTERS:
        match = re.search(re.escape(name) + r' (\d+)', text)
        info[name] = int(match.group(1)) if match else None

    code = None
    if not info['up']:
        problems.append('接口未 UP')
        code = EXIT_DOWN
    if info['can_state'] != 'ERROR-ACTIVE':
        problems.append(f'CAN 状态为 {info["can_state"] or "未知"}，要求 ERROR-ACTIVE')
        code = code or EXIT_STATE
    if info['bitrate'] is None:
        problems.append('未读到 bitrate（接口可能没有按 CAN 类型初始化）')
        code = code or EXIT_STATE
    elif info['bitrate'] != expected_bitrate:
        problems.append(f'bitrate 为 {info["bitrate"]}，要求 {expected_bitrate}')
        code = code or EXIT_BITRATE
    return info, problems, code


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--iface', default='can1', help='CAN 接口名，默认 can1')
    parser.add_argument('--bitrate', type=int, default=500000,
                        help='期望波特率，默认 500000')
    parser.add_argument('--no-enforce', dest='enforce', action='store_false',
                        help='只报告不阻断：有问题也返回 0')
    parser.set_defaults(enforce=True)
    args = parser.parse_args()

    info, problems, code = inspect(args.iface, args.bitrate)
    ifaces = info.get('iface', args.iface)

    if not problems:
        print(f'[can_preflight] {ifaces}: UP, {info.get("can_state")}, '
              f'bitrate {info.get("bitrate")}')
        counters = ' '.join(f'{name}={info.get(name)}' for name in COUNTERS
                            if info.get(name) is not None)
        if counters:
            print(f'[can_preflight] 错误计数: {counters}')
        print('[can_preflight] OK')
        return 0

    print(f'[can_preflight] {ifaces}: 不通过', file=sys.stderr)
    for problem in problems:
        print(f'[can_preflight]   - {problem}', file=sys.stderr)
    print('[can_preflight] 修复（需要 root）：', file=sys.stderr)
    print(f'    sudo ip link set {ifaces} down', file=sys.stderr)
    print(f'    sudo ip link set {ifaces} type can bitrate {args.bitrate}', file=sys.stderr)
    print(f'    sudo ip link set {ifaces} up', file=sys.stderr)
    print('[can_preflight] 若已由开机单元负责配置，检查：'
          'systemctl status guohua-can1.service', file=sys.stderr)

    if not args.enforce:
        print('[can_preflight] --no-enforce：仅报告，不阻断', file=sys.stderr)
        return 0
    return code or EXIT_STATE


if __name__ == '__main__':
    raise SystemExit(main())
