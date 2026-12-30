"""Hand-E のレジスタの意味と、物理量との換算。ベンダーの語彙はここと ``modbus`` の外へ出さない。

出典：Robotiq "Hand-E Instruction Manual"（汎用、2024-04-02 版）§4.2〜4.4（レジスタ）、§4.7（Modbus RTU）、
§5.2.1（力 20〜185 N、速さ 20〜150 mm/s、行程 50 mm、分解能 0.2 mm）。

力と速さの刻み（0〜255）と N・mm/s の関係は、マニュアルが両端の値だけを言うので、**間は直線とみなす（推定）**。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

#: 出力（指令）の先頭。3 レジスタ：[ACTION, 予約] [予約, 位置] [速さ, 力]
OUTPUT = 0x03E8
#: 入力（状態）の先頭。3 レジスタ：[STATUS, 予約] [FAULT, 位置の要求の写し] [位置, 電流]
INPUT = 0x07D0
STATUS_COUNT = 3

ACTIVATE = 0x01  # rACT
GO_TO = 0x08  # rGTO
# rATR（0x10、自動の開放）・rARD（0x20）は使わない：緊急停止の後のためのもので、終わると初期化が要る。

COUNTS = 255
MIN_FORCE_N, MAX_FORCE_N = 20.0, 185.0
MIN_SPEED_MM_S, MAX_SPEED_MM_S = 20.0, 150.0

# gSTA
RESET, ACTIVATING, ACTIVE = 0, 1, 3
# gOBJ（gGTO が 1 のときだけ意味がある）
MOVING, CONTACT_OPENING, CONTACT_CLOSING, AT_REQUEST = 0, 1, 2, 3

FAULTS = {
    0x05: "action delayed: the activation must be completed first",
    0x07: "the activation bit must be set before the action",
    0x08: "over the maximum operating temperature; let it cool down",
    0x09: "no communication for at least 1 second",
    0x0A: "under the minimum operating voltage",
    0x0B: "automatic release in progress",
    0x0C: "internal fault; contact Robotiq",
    0x0D: "activation fault; check for interference",
    0x0E: "overcurrent",
    0x0F: "automatic release completed",
}
#: 故障として扱わないもの。9 は、つなぐ前に 1 秒以上誰も話していなければいつも立つ。
#: 5・7 は初期化を求めるだけで、gACT・gSTA が同じことを言う。
BENIGN_FAULTS = frozenset({0x00, 0x05, 0x07, 0x09})


@dataclass(frozen=True)
class Status:
    """0x07D0 から 3 レジスタ。"""

    activated: bool  # gACT
    going: bool  # gGTO
    stage: int  # gSTA
    contact: int  # gOBJ
    fault: int  # gFLT
    echo: int  # gPR
    position: int  # gPO
    current_ma: int  # gCU × 10

    @property
    def active(self) -> bool:
        return self.activated and self.stage == ACTIVE

    @property
    def faulted(self) -> bool:
        return self.fault not in BENIGN_FAULTS

    def same_but_position(self, other: "Status") -> bool:
        """通信断（9）の有無は違いに数えない：1 秒以上誰も話していなかった後の最初の読みにだけ立ち、次の読みで消える
        （実機、2026-12-30）。グリッパの動きではない。"""
        quiet = (0x00, 0x09)
        same_fault = self.fault == other.fault or (self.fault in quiet and other.fault in quiet)
        return same_fault and (self.activated, self.going, self.stage, self.contact, self.echo) == (
            other.activated, other.going, other.stage, other.contact, other.echo)


def parse_status(words: Sequence[int]) -> Status:
    status = words[0] >> 8
    return Status(
        activated=bool(status & 0x01),
        going=bool(status & 0x08),
        stage=(status >> 4) & 0x03,
        contact=(status >> 6) & 0x03,
        fault=(words[1] >> 8) & 0x0F,
        echo=words[1] & 0xFF,
        position=words[2] >> 8,
        current_ma=(words[2] & 0xFF) * 10,
    )


def status_words(s: Status) -> tuple[int, int, int]:
    """``parse_status`` の逆（偽物が使う）。"""
    byte = int(s.activated) | int(s.going) << 3 | s.stage << 4 | s.contact << 6
    return byte << 8, s.fault << 8 | s.echo, s.position << 8 | s.current_ma // 10


def describe_fault(code: int) -> str:
    return f"fault 0x{code:02X} ({FAULTS.get(code, 'not in the manual')})"


def go_to(position: int, speed: int, force: int) -> tuple[int, int, int]:
    """位置・速さ・力・rGTO を1つの書き込みで（前の指令の力や速さで動き出さない）。"""
    for name, value in (("position", position), ("speed", speed), ("force", force)):
        if not 0 <= value <= COUNTS:
            raise ValueError(f"{name} must be 0 to {COUNTS} ({value})")
    return (ACTIVATE | GO_TO) << 8, position, speed << 8 | force


#: 止める：rACT は 1 のまま rGTO だけ 0。先頭の1レジスタだけを書く。
STOP = (ACTIVATE << 8,)
#: リセット（初期化の前半）。3 レジスタとも 0。
CLEAR = (0, 0, 0)
#: 初期化を始める。
ACTIVATION = (ACTIVATE << 8, 0, 0)


def _count_for(value: float, least: float, most: float) -> int:
    # 上限なので切り捨てる。1e-9 は、count_to から戻した値が誤差で 1 つ下がらないため。
    return min(COUNTS, math.floor((value - least) / (most - least) * COUNTS + 1e-9))


def force_count(force_n: float) -> int:
    return _count_for(force_n, MIN_FORCE_N, MAX_FORCE_N)


def force_of(count: int) -> float:
    return MIN_FORCE_N + (MAX_FORCE_N - MIN_FORCE_N) * count / COUNTS


def speed_count(speed_mm_s: float) -> int:
    return _count_for(speed_mm_s, MIN_SPEED_MM_S, MAX_SPEED_MM_S)


def speed_of(count: int) -> float:
    return MIN_SPEED_MM_S + (MAX_SPEED_MM_S - MIN_SPEED_MM_S) * count / COUNTS
