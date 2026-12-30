"""腕の制御盤が流すフランジの RS485 の先の Hand-E：TCP の上の生の Modbus RTU。

- UR（e-Series）：ToolComm Forwarder URCap の 54321。
- Dobot Nova 2s：制御盤の末端の透過転送の 60000（制御盤の外から届くかは未確認）。
どちらも、送ったバイトがそのまま RS485 に出て、来たバイトがそのまま返る。フレームの区切りは TCP には無いので、
要求ごとに答えの長さで読み切る。

**答えが無いことの意味**：その要求の結果が分からない（``lost``）。FC04 の答えはレジスタの番地を持たないので、
遅れて届いた答えは次の読みの答えに見える。だから答えが欠けた・壊れた後は、次の要求の前に ``max_late_reply_ms``
待ち、届いたものを捨てる（最後の応答窓の間も届き続けていれば、送らずに lost）。

読みは ``read_attempts`` 回まで訊き直す（冪等）。書きは決して送り直さない。
切れた接続は、つなぎ直さない：何が起きていたか分からないので unknown のまま、人がドライバを起動し直す。

この PC で同じ相手につなぐドライバは1つだけ（``lock_dir`` の flock）。ほかの PC やペンダントのプログラムは見えない。
"""

from __future__ import annotations

import fcntl
import math
import os
import select
import socket
import time
from dataclasses import dataclass
from typing import Callable, Sequence

from . import modbus
from .bus import Answer, SendGate, answered, failed

#: 要求と要求の間（ms）。マニュアル §4.7.1：200 Hz まで、間を 5 ms 以上空ける。
BETWEEN_REQUESTS_MS = 5.0


@dataclass(frozen=True)
class LinkOptions:
    host: str
    port: int
    unit: int
    #: 1回の要求の答えを待つ最長（ms）。ネットワークと転送の遅れを含む。
    call_timeout_ms: float
    read_attempts: int
    max_late_reply_ms: float
    connect_timeout_ms: float
    lock_dir: str = "/run/lock"

    def validate(self) -> None:
        for name in ("call_timeout_ms", "max_late_reply_ms", "connect_timeout_ms"):
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be a finite positive number of ms ({value!r})")
        if self.max_late_reply_ms < 2 * self.call_timeout_ms:
            raise ValueError(f"max_late_reply_ms ({self.max_late_reply_ms}) must be at least twice call_timeout_ms "
                             f"({self.call_timeout_ms}): a late answer is waited out before the next request")
        if self.read_attempts < 1:
            raise ValueError("a gripper read is asked at least once")
        if not 1 <= self.port <= 65535:
            raise ValueError(f"port must be 1 to 65535 ({self.port})")
        if not 1 <= self.unit <= 247:
            raise ValueError(f"a Modbus unit is 1 to 247 ({self.unit})")


@dataclass
class _Tally:
    calls: int = 0
    answered: int = 0
    slowest_ms: float = 0.0


class TcpHandeBus:
    def __init__(self, options: LinkOptions, now_ms: Callable[[], float] | None = None) -> None:
        options.validate()
        self.options = options
        self.where = f"{options.host}:{options.port}"
        self._now = now_ms or (lambda: time.monotonic() * 1000.0)
        self._socket: socket.socket | None = None
        self._lock_fd: int | None = None
        self._broken: str | None = None
        self._last_ended = -math.inf
        self._suspect_since: float | None = None
        self._misses = 0
        self._tallies = {"read": _Tally(), "write": _Tally()}

    # ── 接続 ─────────────────────────────────────────────────────────────

    def open(self) -> Answer:
        self.close()
        lock = os.path.join(self.options.lock_dir, f"hande-{self.options.host}-{self.options.port}.lock")
        try:
            fd = os.open(lock, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC, 0o666)
        except OSError as e:
            return failed(f"the gripper could not be claimed ({lock}): {e}. Nothing was opened.", lost=False)
        try:
            fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            os.close(fd)
            return failed(f"another driver on this computer holds the gripper at {self.where} ({lock})", lost=False)
        try:
            link = socket.create_connection((self.options.host, self.options.port),
                                            timeout=self.options.connect_timeout_ms / 1000.0)
        except OSError as e:
            os.close(fd)
            return failed(f"the gripper's line at {self.where} could not be opened: {e}. Is the arm's controller on, "
                          "and is it forwarding the flange's RS485 (UR: the ToolComm Forwarder URCap)?", lost=False)
        link.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        link.setblocking(False)
        self._socket, self._lock_fd, self._broken = link, fd, None
        return answered()

    def close(self) -> None:
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        if self._lock_fd is not None:
            os.close(self._lock_fd)  # flock もここで外れる
            self._lock_fd = None

    def is_open(self) -> bool:
        return self._socket is not None and self._broken is None

    def misses(self) -> int:
        return self._misses

    # ── 要求 ─────────────────────────────────────────────────────────────

    def read(self, address: int, count: int) -> Answer:
        request = modbus.read_input(self.options.unit, address, count)
        said = failed("not asked", lost=True)
        for _ in range(self.options.read_attempts):
            said = self._ask("read", request, None)
            if said.ok or not said.lost or not self.is_open():
                return said
        return failed(f"{said.reason} - asked {self.options.read_attempts} time(s)", lost=True)

    def write(self, address: int, values: Sequence[int], gate: SendGate | None = None) -> Answer:
        return self._ask("write", modbus.write_multiple(self.options.unit, address, values), gate)

    def _ask(self, kind: str, request: modbus.Request, gate: SendGate | None) -> Answer:
        tally = self._tallies[kind]
        tally.calls += 1
        began = self._now()
        said = self._transact(request, gate)
        if said.held_back:
            tally.calls -= 1
            return said
        if said.lost:
            self._misses += 1
        else:
            tally.answered += 1
            tally.slowest_ms = max(tally.slowest_ms, self._now() - began)
        self._last_ended = self._now()
        return said

    def _break(self, why: str) -> Answer:
        self._broken = f"the connection to {self.where} was lost: {why}. Restart the driver once the line is back"
        return failed(self._broken, lost=True)

    def _receive(self, wait_ms: float) -> bytes | None:
        """来たバイト。``wait_ms`` の間に来なければ空。相手が閉じていれば None。"""
        assert self._socket is not None
        ready, _, _ = select.select([self._socket], [], [], max(0.0, wait_ms) / 1000.0)
        if not ready:
            return b""
        try:
            return self._socket.recv(256) or None
        except (BlockingIOError, InterruptedError):
            return b""

    def _drain(self) -> str | None:
        """前の要求への答えを捨てる。欠けた後なら max_late_reply_ms まで待つ。送ってはいけない理由か None。"""
        until = self._now() if self._suspect_since is None else self._suspect_since + self.options.max_late_reply_ms
        heard = -math.inf
        while True:
            left = until - self._now()
            got = self._receive(left)
            if got is None:
                raise ConnectionError("the controller closed it")
            if got:
                heard = self._now()
                # 黙っているはずの線に何か来た：その後も来うるので、欠けたときと同じだけ待つ。
                if self._suspect_since is None:
                    self._suspect_since = heard
                    until = heard + self.options.max_late_reply_ms
            elif left <= 0:
                break
            if self._now() > until + self.options.call_timeout_ms:
                break
        if self._now() - heard < self.options.call_timeout_ms:
            self._suspect_since = self._now()
            return "the line did not go quiet after an answer went missing, so nothing was sent"
        self._suspect_since = None
        return None

    def _transact(self, request: modbus.Request, gate: SendGate | None) -> Answer:
        if self._socket is None:
            return failed("the gripper's line is not open", lost=True)
        if self._broken:
            return failed(self._broken, lost=True)
        try:
            noisy = self._drain()
            if noisy:
                return failed(noisy, lost=True)
            quiet = BETWEEN_REQUESTS_MS - (self._now() - self._last_ended)
            if quiet > 0:
                time.sleep(quiet / 1000.0)
            deadline = self._now() + self.options.call_timeout_ms
            sent = 0
            while sent < len(request.data):
                if self._now() >= deadline:
                    # 一部は出たかもしれない。残りを後で出すと壊れたフレームになるので、この接続は使わない。
                    return self._break(f"the request could not be written ({sent} of {len(request.data)} bytes)")
                if sent == 0 and gate is not None:
                    why, went = gate(lambda: self._send(request.data))
                    if why is not None:
                        return Answer(ok=False, reason=why, held_back=True)
                else:
                    went = self._send(request.data[sent:])
                sent += went
                if went == 0:
                    time.sleep(0.001)
            received = b""
            while not modbus.is_complete(request, received):
                left = deadline - self._now()
                if left <= 0:
                    break
                got = self._receive(left)
                if got is None:
                    return self._break("the controller closed it")
                received += got
        except OSError as e:
            return self._break(str(e))
        if not received:
            self._suspect_since = self._now()
            return failed(f"the gripper did not answer within {self.options.call_timeout_ms:g}ms", lost=True)
        reply = modbus.decode_reply(request, received)
        if reply.ok:
            return answered(reply.registers)
        if not reply.refused:
            self._suspect_since = self._now()
        return failed(reply.reason, lost=not reply.refused)

    def _send(self, data: bytes) -> int:
        assert self._socket is not None
        try:
            return self._socket.send(data)
        except (BlockingIOError, InterruptedError):
            return 0

    def timing_lines(self) -> list[str]:
        calls = " | ".join(f"{kind} {t.answered}/{t.calls} answered, slowest {t.slowest_ms:.1f}ms"
                           for kind, t in self._tallies.items())
        return [f"hande calls (call_timeout_ms {self.options.call_timeout_ms:g}ms): {calls}"]
