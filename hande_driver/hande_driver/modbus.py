"""Modbus RTU の、Hand-E に要る分だけ。純粋：バイトを受けてバイトを返す。

送る機能は FC04（入力レジスタの読み）と FC16（複数のレジスタの書き）だけ。テストは Robotiq のマニュアル §4.7 に
印字された実例のバイトと比べる。マニュアルは例外の答えを「対応しない」と言うが、来たら読む。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

READ_INPUT = 0x04
WRITE_MULTIPLE = 0x10

EXCEPTIONS = {1: "illegal function", 2: "illegal data address", 3: "illegal data value",
              4: "slave device failure", 6: "slave device busy"}


def crc16(data: bytes) -> int:
    """CRC-16/MODBUS：多項式 0xA001（反転）、初期値 0xFFFF。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def with_crc(body: Sequence[int]) -> bytes:
    crc = crc16(bytes(body))
    return bytes([*body, crc & 0xFF, crc >> 8])  # CRC だけ下位バイトが先


@dataclass(frozen=True)
class Request:
    """要求と、それへの完全な答えの長さ（CRC 込み）。例外の答えは 5 バイト。"""

    data: bytes
    unit: int
    function: int
    reply_length: int


def _check(unit: int, address: int, count: int) -> None:
    if not 1 <= unit <= 247:
        raise ValueError(f"a Modbus unit is 1 to 247 ({unit!r})")
    if not 0 <= address <= 0xFFFF:
        raise ValueError(f"a register address is 0 to 65535 ({address!r})")
    if not 1 <= count <= 123:
        raise ValueError(f"a request is 1 to 123 registers ({count!r})")


def read_input(unit: int, address: int, count: int) -> Request:
    _check(unit, address, count)
    return Request(with_crc([unit, READ_INPUT, address >> 8, address & 0xFF, 0, count]),
                   unit, READ_INPUT, 5 + count * 2)


def write_multiple(unit: int, address: int, values: Sequence[int]) -> Request:
    _check(unit, address, len(values))
    body = [unit, WRITE_MULTIPLE, address >> 8, address & 0xFF, 0, len(values), len(values) * 2]
    for value in values:
        if not 0 <= value <= 0xFFFF:
            raise ValueError(f"a register holds 0 to 65535 ({value!r})")
        body += [value >> 8, value & 0xFF]
    return Request(with_crc(body), unit, WRITE_MULTIPLE, 8)


def is_complete(request: Request, received: bytes) -> bool:
    if len(received) >= 2 and received[1] == (request.function | 0x80):
        return len(received) >= 5
    return len(received) >= request.reply_length


@dataclass(frozen=True)
class Reply:
    """``ok`` なら ``registers``。``refused`` は、グリッパが答えて「しなかった」と言った（例外 01〜03）。
    どちらでもなければ答えでないバイトで、要求が実行されたかは何も言わない。"""

    ok: bool
    registers: tuple[int, ...] = ()
    refused: bool = False
    reason: str = ""


def decode_reply(request: Request, received: bytes) -> Reply:
    """CRC・ユニット・機能・長さ、書き込みなら番地と数の写しを、全部確かめる。"""

    def noise(why: str) -> Reply:
        return Reply(ok=False, reason=f"{why} (received {received.hex(' ') or 'nothing'})")

    if len(received) < 5:
        return noise("the gripper's answer is too short")
    if crc16(received[:-2]) != received[-2] | received[-1] << 8:
        return noise("the gripper's answer fails its CRC")
    if received[0] != request.unit:
        return noise(f"the answer is from unit {received[0]}, not {request.unit}")
    if received[1] == (request.function | 0x80):
        if len(received) != 5:
            return noise("an exception answer of the wrong length")
        code = received[2]
        said = f"exception {code} ({EXCEPTIONS.get(code, 'unlisted')})"
        if 1 <= code <= 3:
            return Reply(ok=False, refused=True, reason=f"the gripper refused it: {said}")
        return Reply(ok=False, reason=f"the gripper answered {said}, which does not say it did nothing")
    if received[1] != request.function:
        return noise(f"the answer is to function {received[1]}, not {request.function}")
    if len(received) != request.reply_length:
        return noise(f"the answer is {len(received)} bytes, not {request.reply_length}")
    if request.function == WRITE_MULTIPLE:
        if received[2:6] != request.data[2:6]:
            return noise("the gripper echoed different registers than it was sent")
        return Reply(ok=True)
    count = (request.reply_length - 5) // 2
    if received[2] != count * 2:
        return noise(f"the answer carries {received[2]} bytes of data, not {count * 2}")
    return Reply(ok=True, registers=tuple(
        received[3 + i * 2] << 8 | received[4 + i * 2] for i in range(count)))
