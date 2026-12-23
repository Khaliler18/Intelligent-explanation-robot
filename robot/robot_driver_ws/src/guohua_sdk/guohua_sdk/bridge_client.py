"""Signed client for the local guohua bridge HTTP API.

Every write goes through the bridge's admission protocol (prepare -> command), so the
existing safety gates stay in force: ROBOT_CONTROL_MODE=lan_test, per-command
admission tokens, stop-generation checks, the durable command journal and the
hand/arm preflight rules. This module never talks to the vendor SDK directly.
"""
from __future__ import annotations

import hashlib
import hmac
import json
import secrets
import time
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

DEFAULT_BASE = 'http://127.0.0.1:8765'
DEFAULT_KEY = '~/.config/robot-agent/guohua-bridge.key'

# 普通命令/查询的超时（bridge 里可能包含耗时运动）
DEFAULT_TIMEOUT = 120.0
# 停止类请求的超时：急停不能被慢请求阻塞，必须很快返回
STOP_TIMEOUT = 3.0


class BridgeError(RuntimeError):
    def __init__(self, code: str, detail: str):
        super().__init__(f'{code}: {detail}')
        self.code = code
        self.detail = detail


class BridgeClient:
    def __init__(self, base: str = DEFAULT_BASE, key_path: str = DEFAULT_KEY,
                 robot_id: str = 'guohua_01'):
        self.base = base.rstrip('/')
        self.key_path = Path(key_path).expanduser()
        self.robot_id = robot_id
        self._health: dict | None = None

    # ---------------------------------------------------------------- transport
    def _signed_request(self, method: str, path: str, query: dict | None = None,
                        body: dict | None = None, raw: bool = False,
                        timeout: float = DEFAULT_TIMEOUT):
        url = self.base + path + (('?' + urllib.parse.urlencode(query)) if query else '')
        payload = json.dumps(body, separators=(',', ':')).encode() if body is not None else b''
        timestamp, nonce = str(int(time.time())), secrets.token_hex(16)
        digest = hashlib.sha256(payload).hexdigest()
        canonical = f'{method.upper()}\n{path}\n{timestamp}\n{nonce}\n{digest}'.encode()
        signature = hmac.new(self.key_path.read_bytes().strip(), canonical, hashlib.sha256).hexdigest()
        request = urllib.request.Request(url, data=payload if payload else None, method=method.upper())
        request.add_header('X-Bridge-Timestamp', timestamp)
        request.add_header('X-Bridge-Nonce', nonce)
        request.add_header('X-Bridge-Signature', signature)
        if payload:
            request.add_header('Content-Type', 'application/json')
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                data = response.read()
                return data if raw else json.loads(data.decode())
        except urllib.error.HTTPError as exc:
            text = exc.read().decode(errors='replace')
            try:
                parsed = json.loads(text)
            except json.JSONDecodeError:
                raise BridgeError(f'HTTP_{exc.code}', text[:400]) from exc
            raise BridgeError(parsed.get('code', f'HTTP_{exc.code}'),
                              parsed.get('detail', text[:400])) from exc

    # ------------------------------------------------------------------ reads
    def health(self, refresh: bool = False) -> dict:
        if self._health is None or refresh:
            self._health = self._signed_request('GET', '/v1/health')
        return self._health

    def config_sha256(self, refresh: bool = False) -> str:
        return self.health(refresh)['config_sha256']

    def read(self, interface_id: str):
        return self._signed_request('GET', f'/v1/interfaces/{interface_id}/read')

    def interfaces(self, interface_id: str | None = None):
        query = {'interface_id': interface_id} if interface_id else None
        return self._signed_request('GET', '/v1/interfaces', query)

    def camera_jpeg(self, stream: str = 'rgb') -> bytes:
        path = '/v1/camera/rgb.jpg' if stream == 'rgb' else '/v1/camera/depth.jpg'
        return self._signed_request('GET', path, raw=True)

    def camera_status(self, stream: str = 'rgb') -> dict:
        """Link status for one stream: online / width / height / seq / age_ms / valid_depth_ratio."""
        path = '/v1/camera/status' if stream == 'rgb' else '/v1/camera/depth/status'
        return self._signed_request('GET', path)

    # ----------------------------------------------------------------- writes
    def command(self, interface_id: str, request: dict, declaration_id: str = 'ros2-sdk',
                declaration_revision: int = 1, stop_generation: int = 0,
                task_id: str | None = None) -> dict:
        """Submit one component command through prepare + command."""
        stamp = time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())
        command = {
            'command_id': f'ros2.{interface_id}.{stamp}.{secrets.token_hex(4)}',
            'task_id': task_id or f'ros2_task_{interface_id}_{stamp}',
            'robot_id': self.robot_id,
            'skill_id': 'guohua.sdk_command',
            'declaration_id': declaration_id,
            'declaration_revision': declaration_revision,
            'stop_generation': stop_generation,
            'config_sha256': self.config_sha256(refresh=True),
            'interface_id': interface_id,
            'request': request,
            'admission_token': '',
        }
        prepared = self._signed_request('POST', '/v1/components/prepare', body=command)
        command['admission_token'] = prepared['admission_token']
        return self._signed_request('POST', '/v1/components/command', body=command)

    def stop(self, arm: str = 'both', reason: str = 'ros2 sdk software stop') -> dict:
        stamp = time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())
        return self._signed_request('POST', '/v1/commands/stop', body={
            'command_id': f'ros2.stop.{stamp}.{secrets.token_hex(4)}',
            'arm': arm,
            'reason': reason,
        }, timeout=STOP_TIMEOUT)

    # ------------------------------------------------------- 组件专用便捷方法
    # 这些端点原本由各节点直接调用 `_signed_request(...)` 绕过 command()，
    # 使「私有方法」变成了事实上的公开 API。此处补成正式方法，
    # 节点侧不再直接触碰 _signed_request。

    def base_stop(self) -> dict:
        """底盘专用停车端点（独立于机械臂停止入口）。

        返回里的 stop_frames_sent 只表示停车帧已写入本机 CAN 发送接口，
        不表示底盘已停稳 —— 底盘从未返回运动反馈帧。
        """
        return self._signed_request('POST', '/v1/base/stop', body={}, timeout=STOP_TIMEOUT)

    def read_component(self, interface_id: str) -> dict:
        """读取某个组件的当前值（等价于 read()，语义更明确）。"""
        return self.read(interface_id)

    # ---- 灵巧手专用端点 ----
    # 与 base_stop 同理：这些端点在 hand_node 里原本是用 _signed_request 直接调的。

    def hand_state(self, side: str) -> dict:
        """读取单侧灵巧手状态（GET /v1/hands/{side}/state）。"""
        return self._signed_request('GET', f'/v1/hands/{side}/state')

    def hand_stop(self, side: str, command_id: str,
                  reason: str = 'ROS2 hand stop') -> dict:
        """下发灵巧手停止（POST /v1/hands/{side}/stop）。

        side 可为 'id1'、'id2' 或 'both'；停止端点独立于普通组件命令，
        不经过 prepare/command 两段式准入。
        """
        return self._signed_request('POST', f'/v1/hands/{side}/stop', body={
            'command_id': command_id,
            'reason': reason,
        }, timeout=STOP_TIMEOUT)

    def hand_configuration(self, side: str) -> dict:
        """读取灵巧手当前配置（GET /v1/hands/{side}/configuration）。"""
        return self._signed_request('GET', f'/v1/hands/{side}/configuration')
