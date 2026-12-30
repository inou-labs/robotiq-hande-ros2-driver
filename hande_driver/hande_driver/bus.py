"""レジスタの回線と時計の形（``fingers`` が要る分だけ）。

本物は ``tcp_link.TcpHandeBus``、テストは ``fake_hande`` の同じプロセスの偽物。どちらも同じ形を満たす。
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable, Protocol, Sequence

#: 書き込みの最初のバイトを送ってよいかを、送るのと同じ鍵の区間で決める門。
#: ``gate(write_first)`` は鍵を取り、送ってよければ ``write_first()``（非ブロッキングの最初の send。出た
#: バイト数、0 もありうる）を呼んで ``(None, 出たバイト数)``、だめなら呼ばずに ``(理由, 0)`` を返す。
SendGate = Callable[[Callable[[], int]], "tuple[str | None, int]"]


@dataclass(frozen=True)
class Answer:
    """1回の呼び出しの答え。

    ``ok`` なら ``value``（読みならレジスタ、書きなら空）。そうでなければ ``reason`` と ``lost``：
    ``lost`` は信頼できる答えが来なかった（無応答・ノイズ・切断）で、要求が実行されたかは分からない。
    """

    ok: bool
    value: tuple[int, ...] = ()
    reason: str = ""
    lost: bool = False
    #: 門が断った：1 バイトも送っていない（グリッパは何も受けていない）。
    held_back: bool = False


def answered(value: tuple[int, ...] = ()) -> Answer:
    return Answer(ok=True, value=value)


def failed(reason: str, lost: bool) -> Answer:
    return Answer(ok=False, reason=reason, lost=lost)


class HandeBus(Protocol):
    #: どこにあるか（人が読むため）。
    where: str

    def open(self) -> Answer: ...

    def close(self) -> None: ...

    def is_open(self) -> bool: ...

    def read(self, address: int, count: int) -> Answer:
        """連続する入力レジスタ（FC04）。冪等なので回線が訊き直してよい。"""

    def write(self, address: int, values: Sequence[int], gate: SendGate | None = None) -> Answer:
        """連続するレジスタ（FC16）。1回だけ送る：応答が無いのは結果が分からないのであって、送り直す理由ではない。"""

    def misses(self) -> int:
        """答えが欠けた回数。増えた後は、前の要求への遅れた答えを受けうる（FC04 の答えは番地を持たない）。"""

    def timing_lines(self) -> list[str]: ...


class Clock(Protocol):
    def elapsed_ms(self) -> float:
        """単調な ms。原点は任意。"""

    def pause(self, ms: float) -> None:
        """呼んだスレッドを ``ms`` 止める。"""


class RealClock:
    def elapsed_ms(self) -> float:
        return time.monotonic() * 1000.0

    def pause(self, ms: float) -> None:
        if ms > 0:
            time.sleep(ms / 1000.0)
