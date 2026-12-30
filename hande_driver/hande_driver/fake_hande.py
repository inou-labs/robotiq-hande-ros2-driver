"""偽の Hand-E。マニュアルの文から作った。**実機の測定ではない**（位置の端・速さの向き・初期化の時間は仮の数）。

- ``FakeDevice``：レジスタと、時計で動く指。
- ``FakeBus``：同じプロセスのテスト用の回線。
- ``TcpFakeHande``：127.0.0.1 で生の Modbus RTU を話す（腕の制御盤の転送の代わり）。
"""

from __future__ import annotations

import argparse
import signal
import socket
import threading
import time
from dataclasses import dataclass, replace
from typing import Callable, Sequence

from . import modbus
from . import registers as reg
from .bus import Answer, SendGate, answered, failed
from .registers import Status

ACTIVATION_MS = 600.0


@dataclass
class FakeOptions:
    #: 端の位置の読み。0・255 にしないのは、実機がそうだから（マニュアル §4.7.5 の 13）。
    open_count: int = 3
    closed_count: int = 230
    position: int = 3
    initialised: bool = True
    #: ここで閉じる指が物に当たる（位置の読み）。
    object_at: int | None = None
    #: ここで開く指が物に当たる。
    blocked_opening_at: int | None = None
    #: 指令の受け取りの後、前の状態を言い続ける時間。
    stale_ms: float = 0.0
    #: 初期化が「終わった」と言った後も、指が開く端へ動き続ける時間（800 ms まで。inf なら止まらない）。
    #: 実機で初期化の終わりの静止の確かめが通らなかったこと（2026-12-30）の、推定した原因の模型。
    active_before_rest_ms: float = 0.0
    unit: int = 9


class FakeDevice:
    def __init__(self, options: FakeOptions, now_ms: Callable[[], float]) -> None:
        self.o = options
        self.now_ms = now_ms
        self.at = float(options.position)
        self.act = options.initialised
        self.go = False
        self.echo = 0
        self.contact = reg.MOVING
        self.fault = 0
        self.speed_mm_s = reg.MIN_SPEED_MM_S
        self.activating_until: float | None = None
        self.stage = reg.ACTIVE if options.initialised else reg.RESET
        self.stuck_moving = False  # 停止を聞かない
        self.writes: list[tuple[int, tuple[int, ...]]] = []
        self._stepped = now_ms()
        self._rests_at: float | None = None  # 「終わった」の後、指が止まる時刻
        self._heard_at: float | None = None  # 最後に要求を受けた時刻
        self._stale: tuple[float, Status] | None = None

    def _step(self) -> None:
        now = self.now_ms()
        dt, self._stepped = now - self._stepped, now
        if self.activating_until is not None:
            if now >= self.activating_until:
                self.activating_until, self.stage, self.at = None, reg.ACTIVE, float(self.o.open_count)
                if self.o.active_before_rest_ms:
                    self._rests_at = now + self.o.active_before_rest_ms
            if self._rests_at is None:
                return
        if self._rests_at is not None:
            # 20 ms で 1 刻み。止まらない方は、端から 40 刻みの中を繰り返す
            left = self._rests_at - now
            self.at = self.o.open_count + (now / 20.0 % 40 if left == float("inf") else max(0.0, left) / 20.0)
            if left <= 0.0:
                self._rests_at = None
            return
        moving = (self.go and self.contact == reg.MOVING) or self.stuck_moving
        if not moving or self.stage != reg.ACTIVE:
            return
        target = min(self.o.closed_count, max(self.o.open_count, self.echo))
        closing = target > self.at
        step = self.speed_mm_s * dt / 1000.0 / 50.0 * (self.o.closed_count - self.o.open_count)
        stop_at, contact = float(target), reg.AT_REQUEST
        if closing and self.o.object_at is not None and self.at <= self.o.object_at < target:
            stop_at, contact = float(self.o.object_at), reg.CONTACT_CLOSING
        if not closing and self.o.blocked_opening_at is not None and target < self.o.blocked_opening_at <= self.at:
            stop_at, contact = float(self.o.blocked_opening_at), reg.CONTACT_OPENING
        if abs(stop_at - self.at) <= step:
            self.at, self.contact = stop_at, contact
        else:
            self.at += step if closing else -step

    def status(self) -> Status:
        self._step()
        if self._stale is not None:
            until, old = self._stale
            if self.now_ms() < until:
                return old
            self._stale = None
        return Status(self.act, self.go, self.stage, self.contact if self.go else 0, self.fault, self.echo,
                      round(self.at), 0)

    def read(self, address: int, count: int) -> tuple[int, ...] | None:
        first = address - reg.INPUT
        if first < 0 or first + count > reg.STATUS_COUNT:
            return None
        # 通信断（9）は、黙っていた後の最初の答えにだけ載る（実機、2026-12-30）。
        quiet = self._heard_at is None or self.now_ms() - self._heard_at >= 1000.0
        self._heard_at = self.now_ms()
        status = self.status()
        if quiet and status.fault == 0:
            status = replace(status, fault=0x09)
        return reg.status_words(status)[first:first + count]

    def write(self, address: int, values: Sequence[int]) -> bool:
        if address != reg.OUTPUT or not 1 <= len(values) <= 3:
            return False
        before = self.status()
        self._heard_at = self.now_ms()
        self.writes.append((address, tuple(values)))
        action = values[0] >> 8
        act, go = bool(action & reg.ACTIVATE), bool(action & reg.GO_TO)
        if not act:
            self.act, self.go, self.stage, self.activating_until, self.fault = False, False, reg.RESET, None, 0
            self._rests_at = None
        elif not self.act:
            self.act, self.go, self.stage = True, False, reg.ACTIVATING
            self.activating_until = self.now_ms() + ACTIVATION_MS
        else:
            if len(values) == 3:
                self.echo = values[1] & 0xFF
                self.speed_mm_s = reg.speed_of(values[2] >> 8)
            self.go = go
            self.contact = reg.MOVING
        if self.o.stale_ms:
            self._stale = (self.now_ms() + self.o.stale_ms, before)
        return True

    # 外で起きること
    def power_cycle(self) -> None:
        self._step()
        self.act, self.go, self.stage, self.activating_until = False, False, reg.RESET, None
        self._rests_at = None

    def lose_the_object(self) -> None:
        self._step()
        self.o.object_at = None
        self.contact = reg.MOVING


class FakeClock:
    def __init__(self) -> None:
        self.now = 0.0

    def elapsed_ms(self) -> float:
        return self.now

    def pause(self, ms: float) -> None:
        self.now += ms


class FakeBus:
    """同じプロセスの回線。``lose_next``・``lose_answers`` で答えを失くせる。"""

    where = "the fake"

    def __init__(self, device: FakeDevice, clock: FakeClock, call_ms: float = 5.0) -> None:
        self.device, self.clock, self.call_ms = device, clock, call_ms
        self.lost_reads = 0
        #: 次の書き込みの答えを失くす（書き込みは届く）。
        self.lost_writes = 0
        self._misses = 0
        self._open = False

    def open(self) -> Answer:
        self._open = True
        return answered()

    def close(self) -> None:
        self._open = False

    def is_open(self) -> bool:
        return self._open

    def misses(self) -> int:
        return self._misses

    def timing_lines(self) -> list[str]:
        return ["hande calls (fake)"]

    def read(self, address: int, count: int) -> Answer:
        self.clock.pause(self.call_ms)
        if self.lost_reads:
            self.lost_reads -= 1
            self._misses += 1
            return failed("no answer", lost=True)
        words = self.device.read(address, count)
        return failed("refused", lost=False) if words is None else answered(words)

    def write(self, address: int, values: Sequence[int], gate: SendGate | None = None) -> Answer:
        self.clock.pause(self.call_ms)
        if gate is not None:
            why, _ = gate(lambda: 1)
            if why is not None:
                return Answer(ok=False, reason=why, held_back=True)
        if not self.device.write(address, values):
            return failed("refused", lost=False)
        if self.lost_writes:
            self.lost_writes -= 1
            self._misses += 1
            return failed("no answer", lost=True)
        return answered()


class TcpFakeHande:
    """127.0.0.1 の1つのポートで、制御盤の転送とその先のグリッパのふりをする。"""

    def __init__(self, options: FakeOptions, port: int = 0) -> None:
        self.device = FakeDevice(options, lambda: time.monotonic() * 1000.0)
        self.unit = options.unit
        self.lock = threading.Lock()
        self.silent = False  # 聞くが答えない
        self.delay_s = 0.0
        self._server = socket.create_server(("127.0.0.1", port))
        self.port = self._server.getsockname()[1]
        self._client: socket.socket | None = None
        self._closing = False
        self._thread = threading.Thread(target=self._serve, daemon=True)

    def start(self) -> "TcpFakeHande":
        self._thread.start()
        return self

    def _serve(self) -> None:
        while not self._closing:
            try:
                client, _ = self._server.accept()
            except OSError:
                return
            client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self._client = client
            try:
                self._talk(client)
            except OSError:
                pass
            finally:
                client.close()

    def _talk(self, client: socket.socket) -> None:
        held = b""
        while True:
            got = client.recv(256)
            if not got:
                return
            held += got
            while len(held) >= 8:
                length = 8 if held[1] == modbus.READ_INPUT else 9 + held[6]
                if len(held) < length:
                    break
                frame, held = held[:length], held[length:]
                with self.lock:
                    answer = self._answer(frame)
                if answer and not self.silent:
                    if self.delay_s:
                        time.sleep(self.delay_s)
                    client.sendall(answer)

    def _answer(self, frame: bytes) -> bytes | None:
        if modbus.crc16(frame[:-2]) != frame[-2] | frame[-1] << 8 or frame[0] != self.unit:
            return None
        address, count = frame[2] << 8 | frame[3], frame[4] << 8 | frame[5]
        if frame[1] == modbus.READ_INPUT:
            words = self.device.read(address, count)
            if words is None:
                return None
            return modbus.with_crc([self.unit, frame[1], count * 2, *(b for w in words for b in (w >> 8, w & 0xFF))])
        values = [frame[7 + i * 2] << 8 | frame[8 + i * 2] for i in range(count)]
        return modbus.with_crc(list(frame[:6])) if self.device.write(address, values) else None

    def hang_up(self) -> None:
        if self._client is not None:
            self._client.shutdown(socket.SHUT_RDWR)

    def close(self) -> None:
        self._closing = True
        self._server.close()
        if self._client is not None:
            self._client.close()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="偽の Hand-E を 127.0.0.1 で走らせ、host:port を1行出す。実機ではない。")
    parser.add_argument("--port", type=int, default=0)
    parser.add_argument("--object-at", type=int, default=None, help="閉じる指が当たる位置（0〜255）")
    parser.add_argument("--uninitialised", action="store_true")
    args = parser.parse_args(argv)
    fake = TcpFakeHande(FakeOptions(object_at=args.object_at, initialised=not args.uninitialised), args.port).start()
    print(f"127.0.0.1:{fake.port}", flush=True)
    done = threading.Event()
    for name in (signal.SIGINT, signal.SIGTERM):
        signal.signal(name, lambda *_: done.set())
    done.wait()
    fake.close()
    return 0
