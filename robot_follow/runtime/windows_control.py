"""Loopback command channel for Windows, where SIGUSR and pass_fds are absent.

Only the receiver thread touches the socket in the worker. The servo samples a
bounded buffer without blocking on network I/O. No pickle or remote commands.
"""
from __future__ import annotations

import os
from pathlib import Path
import secrets
import socket
import struct
from threading import Event, Lock, Thread

from robot_follow.runtime.process_lock import exclusive_lock
from robot_follow.runtime.screen_jog import ScreenJog

_MESSAGE = struct.Struct('!cdi')
_PORT = 'REBOT_WINDOWS_CONTROL_PORT'
_TOKEN = 'REBOT_WINDOWS_CONTROL_TOKEN'


def _read(sock, n):
    result = bytearray()
    while len(result) < n:
        chunk = sock.recv(n - len(result))
        if not chunk:
            raise EOFError
        result.extend(chunk)
    return bytes(result)


class WindowsControl:
    """One web process, one authenticated child, one session."""

    def __init__(self, logs, token):
        self._token = token.encode('ascii')
        if len(self._token) < 16:
            raise ValueError('控制会话令牌过短')
        self._listener = socket.socket()
        self._listener.bind(('127.0.0.1', 0))
        self._listener.listen(1)
        self._listener.settimeout(.2)
        self.env = {_PORT: str(self._listener.getsockname()[1]), _TOKEN: token}
        self._sock = None
        self._lock = Lock()
        self._closed = Event()
        self._stop_pending = False
        self._thread = Thread(target=self._accept, daemon=True, name='control-connect')
        self._thread.start()

    def _accept(self):
        while not self._closed.is_set():
            try:
                sock, _ = self._listener.accept()
            except socket.timeout:
                continue
            except OSError:
                return
            try:
                sock.settimeout(.5)
                if secrets.compare_digest(_read(sock, len(self._token)), self._token):
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    with self._lock:
                        if not self._closed.is_set():
                            sock.sendall(b'S' if self._stop_pending else b'Y')
                            self._sock = sock
                            self._listener.close()
                            return
            except (OSError, EOFError):
                pass
            sock.close()

    def _send(self, kind, deadline=0., code=0):
        with self._lock:
            if self._sock is None:
                if kind == b'S' and not self._closed.is_set():
                    # Shutdown can precede Python imports in the child.
                    self._stop_pending = True
                    return
                raise RuntimeError('控制进程未连接')
            self._sock.sendall(_MESSAGE.pack(kind, deadline, code))

    def follow(self, enabled):
        self._send(b'F', code=int(enabled))

    def key(self, deadline, code):
        self._send(b'K', deadline, code)

    def shutdown(self):
        self._send(b'S')

    def close(self):
        self._closed.set()
        self._listener.close()
        with self._lock:
            if self._sock is not None:
                self._sock.close()
                self._sock = None
        self._thread.join(1.)


class WindowsCommands:
    """Keep the child lock until motor shutdown, even if the dashboard exits."""

    def __init__(self, on_stop, on_follow=None, *, env=None, logs=None):
        source = os.environ if env is None else env
        root = Path(__file__).resolve().parents[2]
        directory = Path(logs) if logs else root / 'logs'
        if not source.get(_PORT) or len(source.get(_TOKEN, '')) < 16:
            raise RuntimeError('缺少网页控制会话')
        self._guard = exclusive_lock(directory / '.web_child.lock', '已有控制进程，请等待其退出')
        self._sock = None
        self._closed = Event()
        self._keys = bytearray()
        self._lock = Lock()
        self._on_stop = on_stop
        self._on_follow = on_follow
        self._thread = None
        try:
            self._sock = socket.create_connection(('127.0.0.1', int(source[_PORT])), timeout=2)
            self._sock.sendall(source[_TOKEN].encode('ascii'))
            if _read(self._sock, 1) != b'Y':
                raise InterruptedError('网页已取消启动')
            self._sock.settimeout(None)
            self._thread = Thread(target=self._run, daemon=True, name='control-receive')
            self._thread.start()
        except BaseException:
            self.close()
            raise

    def _stop_motion(self):
        with self._lock:
            self._keys.clear()
            self._keys.extend(ScreenJog.packet.pack(0., 0))
        if self._on_follow:
            self._on_follow(False)

    def _run(self):
        try:
            while not self._closed.is_set():
                kind, deadline, code = _MESSAGE.unpack(_read(self._sock, _MESSAGE.size))
                if kind == b'S':
                    self._stop_motion()
                    self._on_stop()
                elif self._on_follow and kind == b'F' and code in (0, 1):
                    if code:
                        self._on_follow(True)
                    else:
                        self._stop_motion()
                elif self._on_follow and kind == b'K':
                    with self._lock:
                        if len(self._keys) < ScreenJog.batch_size * ScreenJog.packet.size:
                            self._keys.extend(ScreenJog.packet.pack(deadline, code))
                else:
                    break
        except (OSError, EOFError):
            pass
        finally:
            if not self._closed.is_set():
                self._stop_motion()
                self._on_stop()

    def receive(self):
        with self._lock:
            if self._keys:
                data = bytes(self._keys)
                self._keys.clear()
                return data
            return None

    def close(self):
        self._closed.set()
        if self._sock:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self._sock.close()
        if self._thread and self._thread.ident is not None:
            self._thread.join(1.)
        self._guard.close()
