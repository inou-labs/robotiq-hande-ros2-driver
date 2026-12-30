"""Robotiq Hand-E の指。純粋なロジックで、ROS を知らない。1つのスレッドから呼ぶこと（ノードが鍵で守る）。

── 受理は到着ではない ──
書き込みの受け取りは「聞いた」だけ。指令の終わりは、受け取りから ``settle_ms`` 過ぎた後に訊いた読みで、位置の要求の
写し（gPR）が送った目標と同じで、gOBJ が「動いている」（0）でないときにだけ決める（写しが合えば状態は有効、と
マニュアル §4.7.5 が言う）。書き込みは1回だけ送る。応答が無ければ unknown。

── unknown は理由を問わず停止を負債にする ──
負債は「止まったのを見た停止」でしか消えず、それまで照合も次の指令も断る。負債が消えた後も、人が照合するか初期化が
終わるまで、指令は断る。

── 停止 ──
rGTO を 0 にする（マニュアル §4.3.1「0x0 - Stop」）。初期化の途中は rGTO では止まらない（同「The only motions
performed without the rGTO bit are activation and automatic release routines」）ので、rACT を 0 にする。
どちらも、間を空けた2回の読みで位置が動いていないのを見たときだけ「止まった」と言う。

── 把持の言い方 ──
``holding`` はグリッパの gOBJ が 2（閉じる途中で当たって止まった）。``force_n`` は指令した力で、測った力ではない。
gOBJ は gGTO が 0 の間は意味が無い（マニュアル §4.4.1）ので、止めた後の指が物を挟んでいるかは分からない。

── 初期化 ──
``initialise`` からだけ送る。指が端から端まで動き、持っている物は落ちる。接続・指令・停止・終了の経路からは送らない。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Literal, Protocol

from . import registers as reg
from .bus import Answer, Clock, HandeBus, SendGate
from .registers import Status

#: 指令の終わりを待つ余裕（ms）。行程を指令した速さで2回動く時間と settle_ms に足す。
STALL_MARGIN_MS = 2000.0
#: 初期化の終わりを待つ最長（ms）。
INITIALISE_TIMEOUT_MS = 30000.0
#: 静止を見る2回の読みの間（ms）。最も遅い 20 mm/s で 2 mm（約 10 刻み）動く時間。
REST_MS = 100.0
#: 静止とみなす位置の差（刻み）。
REST_COUNTS = 1
#: rACT を 0 にした後、グリッパがリセットを言うのを待つ読みの回数と間。
RESET_READS, RESET_PAUSE_MS = 10, 50.0

Kind = Literal["idle", "closing", "opening", "initialising", "holding", "open", "arrived", "closed_on_nothing",
               "stopped_part_way", "uninitialised", "unknown"]

UNINITIALISED = ("グリッパが初期化されていません。指の間に物や手が無いことを確かめて、初期化（InitialiseGripper）して"
                 "ください（指が端から端まで動き、持っている物は落ちます）")


@dataclass(frozen=True)
class Refusal:
    reason: str
    #: 初期化だけ：送ったかもしれない（unknown）。
    maybe_sent: bool = False


@dataclass(frozen=True)
class Accepted:
    pass


ACCEPTED = Accepted()
Result = Accepted | Refusal


@dataclass(frozen=True)
class Position:
    """指の幅。分からないのは 0 ではなく「分からない」。"""

    known: bool
    width_mm: float = 0.0
    force_n: float = 0.0
    because: str = ""


@dataclass(frozen=True)
class GripState:
    kind: Kind
    at: Position
    why: str = ""


def _number(value: float) -> bool:
    return isinstance(value, (int, float)) and math.isfinite(value)


@dataclass(frozen=True)
class FingerConfig:
    """指の設定。物理量はどれも既定値を持たない：測った人がノードのパラメータに書く。"""

    unit: int
    #: ``~/release`` が着く幅（mm）。
    open_width_mm: float
    #: 閉じきったときの指先の間（mm）。
    closed_width_mm: float
    #: 閉じきってから開ききるまでに幅が変わる量（mm）。標準の指で 50。
    stroke_mm: float
    #: 開ききったとき・閉じきったときの位置の読み（gPO）。0・255 とは限らない：マニュアル §4.7.5 の実例は、0 へ
    #: 開き終えて 13。
    open_position_count: int
    closed_position_count: int
    #: 幅が同じとみなす許容（mm）。
    width_tolerance_mm: float
    #: 指令を終わったと言ってよい最も早い時刻（ms）。
    settle_ms: float
    #: 停止の静止を見る読みの数。2 以上。
    stop_confirm_reads: int
    #: このドライバが受ける上限。
    force_ceiling_n: float
    speed_ceiling_mm_s: float

    def validate(self) -> None:
        for name in ("stroke_mm", "width_tolerance_mm", "settle_ms", "force_ceiling_n", "speed_ceiling_mm_s"):
            value = getattr(self, name)
            if not _number(value) or value <= 0:
                raise ValueError(f"{name} must be a finite positive number ({value!r})")
        if not _number(self.closed_width_mm) or self.closed_width_mm < 0:
            raise ValueError(f"closed_width_mm must be a finite width, not negative ({self.closed_width_mm!r})")
        if not _number(self.open_width_mm) or not self.open_width_mm > self.closed_width_mm:
            raise ValueError(f"a gripper opens wider than it closes: open {self.open_width_mm}mm, "
                             f"closed {self.closed_width_mm}mm")
        if self.open_width_mm > self.widest_mm + 1e-9:
            raise ValueError(f"open is {self.open_width_mm}mm and the fingers reach at most {self.widest_mm}mm")
        if self.width_tolerance_mm * 2 >= self.open_width_mm - self.closed_width_mm:
            raise ValueError(f"a width tolerance of {self.width_tolerance_mm}mm cannot tell closed and open apart")
        if not 0 <= self.open_position_count < self.closed_position_count <= reg.COUNTS:
            raise ValueError("open_position_count must be below closed_position_count, both 0 to 255 "
                             f"({self.open_position_count}, {self.closed_position_count})")
        if self.width_tolerance_mm < self.mm_per_count:
            raise ValueError(f"width_tolerance_mm {self.width_tolerance_mm} is finer than the gripper's own step "
                             f"({self.mm_per_count:.2f}mm)")
        if self.stop_confirm_reads < 2:
            raise ValueError("stop_confirm_reads must be at least 2: rest is two readings that agree")
        for name, value, least, most, unit in (
            ("force_ceiling_n", self.force_ceiling_n, reg.MIN_FORCE_N, reg.MAX_FORCE_N, "N"),
            ("speed_ceiling_mm_s", self.speed_ceiling_mm_s, reg.MIN_SPEED_MM_S, reg.MAX_SPEED_MM_S, "mm/s"),
        ):
            if not least <= value <= most:
                raise ValueError(f"{name} must be {least:g} to {most:g}{unit}, what a Hand-E can do ({value})")

    @property
    def widest_mm(self) -> float:
        return self.closed_width_mm + self.stroke_mm

    @property
    def mm_per_count(self) -> float:
        return self.stroke_mm / (self.closed_position_count - self.open_position_count)

    def width_at(self, count: int) -> float:
        """位置の読みから幅。測った両端の間は直線（マニュアル「quasi-linear」）。端を越えた読みは端の幅。"""
        width = self.closed_width_mm + (self.closed_position_count - count) * self.mm_per_count
        return min(self.widest_mm, max(self.closed_width_mm, width))

    def count_at(self, width_mm: float) -> int:
        """幅から位置の要求。端の幅は 0・255（機械の端まで）を頼む。"""
        if width_mm >= self.widest_mm - 1e-9:
            return 0
        if width_mm <= self.closed_width_mm + 1e-9:
            return reg.COUNTS
        return round(self.closed_position_count - (width_mm - self.closed_width_mm) / self.mm_per_count)


class MotionGate(Protocol):
    """指令を出した側（ノードのゴール）が、書き込みの直前に「まだ送ってよいか」を答える。

    ``before_motion`` は早い確かめ、``send_motion`` は最初のバイトを送る門（``bus.SendGate``）。"""

    def before_motion(self) -> str | None: ...

    def send_motion(self, write_first: Callable[[], int]) -> tuple[str | None, int]: ...


@dataclass
class _Command:
    kind: Literal["closing", "opening", "initialising"]
    acked_at: float
    deadline_ms: float
    force_n: float = 0.0
    target_width_mm: float = 0.0
    #: grip・release・move_to のどれか。結末の言い方が違う。
    asked: Literal["grip", "release", "move_to", "initialise"] = "initialise"


class HandeFingers:
    def __init__(self, bus: HandeBus, clock: Clock, config: FingerConfig) -> None:
        config.validate()
        self.bus = bus
        self.clock = clock
        self.config = config
        self.connected = False
        self.identity: str | None = None
        self.position = Position(False, because="the gripper has not been read yet")
        self.outcome: GripState | None = None
        self.command: _Command | None = None
        self.stop_owed = False
        self.gate: MotionGate | None = None
        self._status: Status | None = None
        #: 線の上のグリッパにあるはずの（gGTO, gPR）。違えば、ほかの誰かが指令している。gPR は gGTO が 1 のときだけ見る。
        self._expected: tuple[bool, int] = (False, 0)
        #: unknown になった理由。照合か初期化まで残る。
        self._awaiting: str | None = None
        #: 物を持っていないと言えない理由（起動したとき開ききっていなかった・unknown になった）。人が見るか、開ききって
        #: 止まっているのを見るまで残り、動かす指令も初期化も断る。
        self._held_at_start: str | None = None
        self._holding = False
        #: 止めた指が開ききっていない：物に当たっていたかもしれず、止めたグリッパはそれを言えない。初期化だけを断る。
        self._stopped_part_closed: str | None = None
        #: 初期化の合図（rACT 0→1）を送った。終わりかリセットを見るまで残る（unknown になっても）：停止は rACT = 0 で送る。
        self._activation_sent = False
        #: 初期化が「終わった」と言った最初の読み。
        self._finished_as: Status | None = None
        #: 停止を確かめた後も残っている故障（0 は無し）。初期化へ進めるように、同じ故障を二度は unknown にしない。
        self._known_fault = 0
        self._misses_trusted = 0

    # ── 読み ───────────────────────────────────────────────────────────────

    def _read(self) -> Status | str:
        said: Answer = self.bus.read(reg.INPUT, reg.STATUS_COUNT)
        if not said.ok:
            return f"the gripper did not say what its fingers are doing: {said.reason}"
        self._status = reg.parse_status(said.value)
        if not self._status.faulted:
            self._known_fault = 0  # 消えた故障がまた出たら、新しい故障
        return self._status

    def _read_trusted(self) -> Status | str:
        """決めるのに使う読み。前に答えが欠けていれば、遅れた答えかもしれないので、続けて2回が一致したときだけ。"""
        first = self._read()
        if isinstance(first, str) or self.bus.misses() == self._misses_trusted:
            return first
        before = self.bus.misses()
        again = self._read()
        if isinstance(again, str):
            return again
        if (not first.same_but_position(again) or abs(first.position - again.position) > REST_COUNTS
                or self.bus.misses() != before):
            return "after an answer went missing, two readings in a row do not agree"
        self._misses_trusted = before
        return again

    def _read_stage(self) -> Status | str:
        """停止を選ぶための読み。指は動いていてよいので、位置は比べず、初期化の段階だけが2回一致すればよい。"""
        first = self._read()
        if isinstance(first, str) or self.bus.misses() == self._misses_trusted:
            return first
        before = self.bus.misses()
        again = self._read()
        if isinstance(again, str):
            return again
        if self.bus.misses() != before or (first.activated, first.stage) != (again.activated, again.stage):
            return "after an answer went missing, two readings in a row do not agree on the initialisation"
        return again

    def _at_rest(self) -> Status | str:
        """間を空けた2回の読みで、位置も状態も変わらないこと。"""
        first = self._read_trusted()
        if isinstance(first, str):
            return first
        self.clock.pause(REST_MS)
        again = self._read_trusted()
        if isinstance(again, str):
            return again
        if not first.same_but_position(again) or abs(first.position - again.position) > REST_COUNTS:
            return f"the fingers are moving (position {first.position} then {again.position})"
        return again

    # ── 接続 ───────────────────────────────────────────────────────────────

    def connect(self) -> Result:
        """読むだけ。何も指令しない（初期化もしない）。"""
        opened = self.bus.open()
        if not opened.ok:
            return Refusal(opened.reason)
        self._misses_trusted = self.bus.misses()
        seen = self._at_rest()
        if isinstance(seen, str) and self._status is None:
            return Refusal(seen)
        self.connected = True
        self.identity = f"robotiq-hande/modbus-unit-{self.config.unit}"
        if isinstance(seen, str):
            self._lose(f"when this driver connected, {seen}")
            return ACCEPTED
        if seen.stage == reg.ACTIVATING:
            self._lose("when this driver connected, the gripper was initialising")
        elif not seen.active:
            self._say_uninitialised()
        elif seen.faulted:
            self._lose(f"when this driver connected, the gripper reported {reg.describe_fault(seen.fault)}")
        elif seen.going and seen.contact == reg.MOVING:
            self._lose("when this driver connected, the gripper said its fingers were moving")
        else:
            self._settle_as_read(seen)
            self._held_at_start = self._maybe_holding(seen)
            self._holding = seen.going and seen.contact == reg.CONTACT_CLOSING
        return ACCEPTED

    def _settle_as_read(self, seen: Status) -> None:
        self.position = Position(True, self.config.width_at(seen.position))
        self._expected = (seen.going, seen.echo)
        self.outcome = None

    def _wide_open(self, width_mm: float) -> bool:
        """機械の端まで開いているか。設定の open_width_mm はそれより狭くてよく、その幅の物を持っていることがある。"""
        return width_mm >= self.config.widest_mm - self.config.width_tolerance_mm

    def _maybe_holding(self, seen: Status) -> str | None:
        if seen.going and seen.contact in (reg.CONTACT_CLOSING, reg.CONTACT_OPENING):
            return "the gripper said its fingers were against something when this driver connected"
        # 開ききっていなければ、物を持っていないとは言えない：止めた指はそれを言えず、閉じきった指は薄い物を挟んでいる
        # かもしれず、前のドライバの指令の終わりを誰も見ていないかもしれない（指令の記録はプロセスと一緒に消える）。
        if not self._wide_open(self.config.width_at(seen.position)):
            return "the fingers were not fully open when this driver connected, and may be holding something"
        return None

    def _say_uninitialised(self) -> None:
        self.command = None
        self.stop_owed = False
        self._holding = False
        self._activation_sent = False
        # _held_at_start は残す：電源が切れても、ブレーキが物を持ち続けている。
        self.position = Position(False, because="the gripper is not initialised")
        self.outcome = GripState("uninitialised", self.position, UNINITIALISED)

    # ── 指令 ───────────────────────────────────────────────────────────────

    def grip(self, force_n: float, speed_mm_s: float) -> Result:
        return self._go("grip", self.config.closed_width_mm, force_n, speed_mm_s)

    def release(self, force_n: float, speed_mm_s: float) -> Result:
        return self._go("release", self.config.open_width_mm, force_n, speed_mm_s)

    def move_to(self, width_mm: float, force_n: float, speed_mm_s: float) -> Result:
        if not _number(width_mm) or not self.config.closed_width_mm <= width_mm <= self.config.open_width_mm:
            return Refusal(f"{width_mm}mm is outside this gripper's fingers, {self.config.closed_width_mm}mm closed "
                           f"to {self.config.open_width_mm}mm open")
        return self._go("move_to", width_mm, force_n, speed_mm_s)

    def _not_ready(self) -> str | None:
        if not self.connected:
            return "the gripper is not connected"
        if self.command is not None:
            return "a gripper command is already in flight"
        if self.stop_owed:
            return ("the end of an earlier command or movement was not seen, so the fingers may still be moving. "
                    "Stop them first.")
        return None

    def _go(self, asked: Literal["grip", "release", "move_to"], width_mm: float, force_n: float,
            speed_mm_s: float) -> Result:
        for name, value, least, most, unit in (
            ("force_n", force_n, reg.MIN_FORCE_N, self.config.force_ceiling_n, "N"),
            ("speed_mm_s", speed_mm_s, reg.MIN_SPEED_MM_S, self.config.speed_ceiling_mm_s, "mm/s"),
        ):
            if not _number(value):
                return Refusal(f"{name} must be a finite number ({value!r})")
            if value < least:
                return Refusal(f"{name} {value:g}{unit} is below the least a Hand-E can do ({least:g}{unit}); it would "
                               "do more than asked")
            if value > most:
                return Refusal(f"{name} {value:g}{unit} is above this driver's ceiling of {most:g}{unit}")
        self._observe()
        problem = self._not_ready()
        if problem:
            return Refusal(problem)
        if self.outcome is not None and self.outcome.kind == "uninitialised":
            return Refusal(UNINITIALISED)
        if self._awaiting is not None:
            return Refusal(self._awaits() or "")
        if self._held_at_start:
            return Refusal(f"{self._held_at_start}. Look at the fingers and reconcile what you see first.")
        # 観測（上）の後にもう一度、決めるための読み。
        seen = self._read_trusted()
        why = seen if isinstance(seen, str) else self._not_as_expected(seen)
        if why:
            self._lose(why)
            return Refusal(f"{why}; nothing was sent")
        assert isinstance(seen, Status)
        held_back = self.gate.before_motion() if self.gate is not None else None
        if held_back:
            return Refusal(f"{held_back}; nothing was sent")
        target, speed, force = self.config.count_at(width_mm), reg.speed_count(speed_mm_s), reg.force_count(force_n)
        # 送る前に負債にする：バイトは、それがどうなったか誰も知らないうちに出ていく。
        self.stop_owed = True
        sent = self.bus.write(reg.OUTPUT, reg.go_to(target, speed, force), self._send_gate())
        if sent.held_back:
            self.stop_owed = False
            return Refusal(f"{sent.reason}; nothing was sent")
        if not sent.ok:
            if sent.lost:
                self._lose(f"the command was not acknowledged: {sent.reason}")
            else:
                self.stop_owed = False
            return Refusal(sent.reason)
        travel_ms = self.config.stroke_mm / reg.speed_of(speed) * 1000.0
        now = self.clock.elapsed_ms()
        closing = asked == "grip" or (asked == "move_to" and target > seen.position)
        self.command = _Command(
            kind="closing" if closing else "opening", acked_at=now,
            deadline_ms=now + self.config.settle_ms + 2 * travel_ms + STALL_MARGIN_MS,
            force_n=reg.force_of(force), target_width_mm=width_mm, asked=asked)
        self._expected = (True, target)
        self._holding = False
        self.outcome = None
        return ACCEPTED

    def _send_gate(self) -> SendGate | None:
        return None if self.gate is None else self.gate.send_motion

    def initialise(self, mode: str) -> Result:
        """rACT を 0 にしてから 1。持っているかもしれない物があれば断る（指が開いて落ちる）。"""
        if mode not in ("quick", "full"):
            return Refusal(f"mode must be quick or full, not {mode!r}")
        self._observe()
        problem = self._not_ready()
        if problem:
            return Refusal(problem)
        if self._holding:
            return Refusal("the gripper is holding something, and initialising would drop it. Release it first.")
        if self._held_at_start:
            return Refusal(f"{self._held_at_start}; initialising would drop it. Look at the fingers and reconcile "
                           "what you see first.")
        if self._stopped_part_closed:
            return Refusal(f"{self._stopped_part_closed}; initialising would drop it. Release it, or look at the "
                           "fingers and reconcile what you see first.")
        seen = self._at_rest()
        if isinstance(seen, str):
            self._lose(seen)
            return Refusal(f"{seen}; nothing was sent")
        held_back = self.gate.before_motion() if self.gate is not None else None
        if held_back:
            return Refusal(f"{held_back}; nothing was sent")
        self.stop_owed = True
        # リセットは指を動かさないが、把持の設定も初期化も消すので、門を通す。
        cleared = self.bus.write(reg.OUTPUT, reg.CLEAR, self._send_gate())
        if cleared.held_back:
            self.stop_owed = False
            return Refusal(f"{cleared.reason}; nothing was sent")
        if not cleared.ok:
            self._lose(f"the reset before initialising was not acknowledged: {cleared.reason}")
            return Refusal(cleared.reason, maybe_sent=True)
        why = self._wait_for_reset()
        if why:
            self._lose(why)
            return Refusal(why, maybe_sent=True)
        self._activation_sent = True
        self._finished_as = None
        sent = self.bus.write(reg.OUTPUT, reg.ACTIVATION, self._send_gate())
        if sent.held_back:
            self._say_uninitialised()
            return Refusal(f"{sent.reason}; the gripper was reset and not initialised")
        if not sent.ok:
            self._lose(f"the initialisation was not acknowledged: {sent.reason}")
            return Refusal(sent.reason, maybe_sent=True)
        now = self.clock.elapsed_ms()
        self.command = _Command(kind="initialising", acked_at=now, deadline_ms=now + INITIALISE_TIMEOUT_MS)
        self._expected = (False, 0)
        self.position = Position(False, because="the gripper is initialising")
        self.outcome = None
        return ACCEPTED

    def _wait_for_reset(self) -> str | None:
        for _ in range(RESET_READS):
            seen = self._read_trusted()
            if isinstance(seen, str):
                return seen
            if not seen.activated and seen.stage == reg.RESET:
                return None
            self.clock.pause(RESET_PAUSE_MS)
        return "the gripper did not say it was reset before initialising"

    # ── 観測 ───────────────────────────────────────────────────────────────

    def poll(self) -> GripState:
        """1回の観測と、その答え。指令が無い間も読む（見張り。グリッパの通信断の判定も防ぐ）。"""
        self._observe()
        return self.current()

    def current(self) -> GripState:
        """読まずに、今言えること。"""
        if self.outcome is not None:
            return self.outcome
        return GripState(self.command.kind if self.command is not None else "idle", self.position)

    def _observe(self) -> None:
        if not self.connected:
            return
        if self.command is not None:
            if self.command.kind == "initialising":
                self._observe_the_initialisation(self.command)
            else:
                self._observe_the_command(self.command)
            return
        if self.stop_owed:
            self._read()  # 判定はしない：負債は停止だけが消す
            return
        seen = self._read_trusted()
        if isinstance(seen, str):
            self._lose(seen)
            return
        if self.outcome is not None and self.outcome.kind == "uninitialised":
            if seen.stage != reg.RESET:
                self._lose("the gripper was not initialised, and something other than this driver initialised it")
            return
        why = self._not_as_expected(seen)
        if why:
            self._lose(why)

    def _not_as_expected(self, seen: Status) -> str | None:
        """指令していない指に、起きてはいけないこと。"""
        why = self._not_ours(seen)
        if why:
            return why
        if seen.going and seen.contact == reg.MOVING:
            return ("what the gripper held slipped, and it is closing after it (re-grasp)" if self._holding
                    else "the gripper says its fingers are moving and nothing here commanded them")
        if self._holding and seen.contact != reg.CONTACT_CLOSING:
            return "the gripper no longer says it is holding: what it held may have slipped or been taken"
        width = self.config.width_at(seen.position)
        if self.position.known and abs(width - self.position.width_mm) > self.config.width_tolerance_mm:
            return (f"the fingers read {width:.1f}mm, not the {self.position.width_mm:.1f}mm last known, and nothing "
                    "here commanded them there")
        return None

    def _not_ours(self, seen: Status) -> str | None:
        """電源の入れ直し・故障・ほかからの指令。動いている間も止まっている間も同じ。"""
        if not seen.active:
            return ("the gripper is no longer initialised: it lost power (it is powered from the arm's flange) or was "
                    "reset, and the fingers may not be where they were last seen")
        if seen.faulted and seen.fault != self._known_fault:
            return f"the gripper reports {reg.describe_fault(seen.fault)}"
        going, echo = self._expected
        if seen.going != going or (going and seen.echo != echo):
            return ("something other than this driver commanded the gripper (is Robotiq's URCap or a pendant program "
                    f"running?): it reports going={seen.going}, request {seen.echo}")
        return None

    def _observe_the_command(self, command: _Command) -> None:
        asked_at = self.clock.elapsed_ms()
        seen = self._read()
        if isinstance(seen, str):
            self._lose(seen)
            return
        settled = asked_at - command.acked_at >= self.config.settle_ms
        if settled:
            why = self._not_ours(seen)
            if why is None and seen.contact != reg.MOVING:
                trusted = self._read_trusted()
                if isinstance(trusted, str):
                    why = trusted
                else:
                    seen = trusted
                    why = self._not_ours(seen)
            if why:
                self._lose(why)
                return
        width = self.config.width_at(seen.position)
        if self.clock.elapsed_ms() > command.deadline_ms:
            self._lose(f"the fingers were not seen at rest within the command's time (they read {width:.1f}mm)")
            return
        self.position = Position(True, width)
        if settled and seen.contact != reg.MOVING:
            self._end(command, seen, width)

    def _end(self, command: _Command, seen: Status, width: float) -> None:
        near = lambda mark: abs(width - mark) <= self.config.width_tolerance_mm  # noqa: E731
        self.command = None
        self.stop_owed = False
        self._holding = False
        # 閉じきって「何も無い」と言っても、薄い物は挟んでいることがある（マニュアル §4.4.1）。
        self._stopped_part_closed = (None if self._wide_open(width) else
                                     "the fingers are not fully open and may be holding something thin")
        if seen.contact == reg.CONTACT_CLOSING:
            if command.kind == "closing" and not near(self.config.widest_mm):
                self._holding = True
                self.position = Position(True, width, command.force_n)
                self.outcome = GripState("holding", self.position)
                return
            why = f"the gripper says it met something while closing, at {width:.1f}mm, and nothing was closed onto"
        elif seen.contact == reg.CONTACT_OPENING:
            why = f"the fingers met something while opening, at {width:.1f}mm"
        elif not near(command.target_width_mm):
            why = f"the gripper says it arrived and reads {width:.1f}mm, not the {command.target_width_mm:.1f}mm asked"
        else:
            kind: Kind = ("closed_on_nothing" if near(self.config.closed_width_mm)
                          else "open" if near(self.config.open_width_mm) else "arrived")
            self.outcome = GripState(kind, self.position)
            return
        self.outcome = GripState("stopped_part_way", self.position, why)

    def _observe_the_initialisation(self, command: _Command) -> None:
        asked_at = self.clock.elapsed_ms()
        seen = self._read_trusted()
        if isinstance(seen, str):
            self._lose(seen)
            return
        if self.clock.elapsed_ms() > command.deadline_ms:
            self._lose("the gripper did not finish initialising in time")
            return
        if asked_at - command.acked_at < self.config.settle_ms:
            return
        if not seen.activated or seen.stage == reg.RESET:
            self._lose("the gripper was reset while it was initialising"
                       + (f" ({reg.describe_fault(seen.fault)})" if seen.fault else ""))
            return
        if seen.faulted:
            self._lose(f"the gripper reports {reg.describe_fault(seen.fault)} while initialising")
            return
        if seen.stage != reg.ACTIVE:
            return
        # 「終わった」と言った直後の静止の確かめが、実機で1回通らなかった（2026-12-30。指がまだ動いていたというのは推定）。
        # 位置だけが変わっている間は、期限の中で次の観測を待つ。「終わった」と言った最初の読みから、位置のほかが
        # 1つでも変われば（ほかからの指令・故障・リセット）、待たずに unknown。
        if self._finished_as is None:
            self._finished_as = seen
        self.clock.pause(REST_MS)
        rested = self._read_trusted()
        if isinstance(rested, str):
            self._lose(f"the gripper said it had finished initialising, and then: {rested}")
            return
        for reading in (seen, rested):
            if (not reading.active or reading.going or reading.faulted
                    or not reading.same_but_position(self._finished_as)):
                self._lose("the gripper said it had finished initialising and then changed or was not ready: "
                           f"first {self._finished_as}, then {reading}")
                return
        if self.clock.elapsed_ms() > command.deadline_ms:
            self._lose("the gripper was not seen at rest within the initialisation's time "
                       f"(position {seen.position} then {rested.position})")
            return
        if abs(seen.position - rested.position) > REST_COUNTS:
            return
        self.command = None
        self.stop_owed = False
        self._awaiting = None
        self._held_at_start = None
        self._stopped_part_closed = None
        self._activation_sent = False
        self._known_fault = 0
        self._settle_as_read(rested)

    # ── unknown と停止 ─────────────────────────────────────────────────────

    def _lose(self, because: str) -> GripState:
        """指は unknown で、停止を負う。理由が何であれ。"""
        # 指令の途中でなく、開ききっていると分かっていた指だけは、物を持っていないと言える。
        empty = (not self.stop_owed and self.command is None and not self._holding and self.position.known
                 and self._wide_open(self.position.width_mm))
        if not empty:
            self._held_at_start = self._held_at_start or "the fingers were unknown and may be holding something"
        self.stop_owed = True
        self._awaiting = because
        self.command = None
        self._holding = False
        self.position = Position(False, because=because)
        self.outcome = GripState("unknown", self.position, because)
        return self.outcome

    def stop(self, why: str) -> GripState:
        """確かめた停止。止まったのを見たときだけ、unknown でないものを返す。"""
        initialising = self._activation_sent
        if self.command is None and not self.stop_owed:
            # 止める物が無いはず：静止を2回の読みで見る。合わなければ、このまま下で止める。
            seen = self._at_rest()
            if isinstance(seen, Status):
                if self.outcome is not None and self.outcome.kind == "uninitialised":
                    if seen.stage == reg.RESET:
                        return self.outcome
                    problem: str | None = "the gripper was initialised by something other than this driver"
                else:
                    problem = self._not_as_expected(seen)
                if problem is None:
                    return self.current()
            else:
                problem = seen
            self._lose(problem)
        # どの停止を送るかは、グリッパの今の状態で決める。停止の書き込み（rACT = 1、rGTO = 0）は、電源が入り直して
        # リセットの中にいるグリッパには「初期化を始めろ」になる（指が端まで動き、物が落ちる）。だから読めなければ
        # 送らない：送った指令の動きは、目標か、物に当たった所で終わる。
        before = self._read_stage()
        if isinstance(before, str):
            return self._lose(f"a stop was not sent: {before}")
        # 初期化を送った後は、リセットと読めても rACT = 0 を送る：送った直後の古い答えかもしれず、動き出すところかもしれない。
        if before.stage == reg.RESET and not initialising:
            sent = None
        else:
            sent = self.bus.write(reg.OUTPUT, reg.STOP if before.active and not initialising else reg.CLEAR)
        if sent is not None and not sent.ok:
            return self._lose(f"a stop was sent and not acknowledged: {sent.reason}")
        self.clock.pause(self.config.settle_ms)
        rested = self._confirm_rest()
        if isinstance(rested, str):
            return self._lose(f"a stop was sent and the fingers were not seen at rest: {rested}")
        awaiting = self._awaiting
        if rested.stage == reg.RESET:
            self._say_uninitialised()
            assert self.outcome is not None
            return self.outcome
        if not rested.active:
            return self._lose("a stop was sent and the gripper is still initialising")
        if rested.going:
            return self._lose("a stop was sent and the gripper still says it is going to a position")
        self.command = None
        self.stop_owed = False
        self._holding = False
        self._settle_as_read(rested)
        if self._wide_open(self.position.width_mm):
            self._held_at_start = self._stopped_part_closed = None
        elif awaiting is not None:
            self._held_at_start = self._held_at_start or "the fingers were unknown and may be holding something"
        else:
            self._stopped_part_closed = "the fingers were stopped part closed and may be holding something"
        self._awaiting = awaiting
        self._known_fault = rested.fault if rested.faulted else 0
        if rested.faulted:
            self._awaiting = f"the gripper reports {reg.describe_fault(rested.fault)}; initialise it"
        self.outcome = GripState("stopped_part_way", self.position, why)
        return self.outcome

    def _confirm_rest(self) -> Status | str:
        previous: Status | None = None
        said = "no two readings agreed"
        for attempt in range(self.config.stop_confirm_reads):
            if attempt:
                self.clock.pause(REST_MS)
            seen = self._read_trusted()
            if isinstance(seen, str):
                previous, said = None, seen
                continue
            if (previous is not None and seen.same_but_position(previous)
                    and abs(seen.position - previous.position) <= REST_COUNTS):
                return seen
            if previous is not None:
                said = f"position {previous.position} then {seen.position}"
            previous = seen
        return said

    # ── 人 ─────────────────────────────────────────────────────────────────

    def _awaits(self) -> str | None:
        if self._awaiting is not None:
            return (f"the fingers were unknown ({self._awaiting}); grip, release and move_to are refused until somebody "
                    "reconciles what they see (stop first if a stop is owed)")
        if self._held_at_start is not None:
            return f"{self._held_at_start}; every motion is refused until somebody reconciles what they see"
        return None

    awaits_reconciliation = _awaits

    def reconcile(self, width_mm: float, force_n: float) -> Result:
        """人が見て、指はこうだと言う。再試行ではない。"""
        if not _number(width_mm) or not _number(force_n) or force_n < 0:
            return Refusal("a width and a force are numbers, and a force is not negative")
        if not self.config.closed_width_mm <= width_mm <= self.config.widest_mm:
            return Refusal(f"{width_mm}mm is outside what this gripper can be ({self.config.closed_width_mm}mm to "
                           f"{self.config.widest_mm}mm)")
        self._observe()
        problem = self._not_ready()
        if problem:
            return Refusal(problem)
        if self.outcome is not None and self.outcome.kind == "uninitialised":
            if self._awaits() is None:
                return Refusal(UNINITIALISED)
            # 人が見たことだけを受け取り、初期化へ進める。リセットの中の位置の読みは当てにならないので比べない。
            # 状態は未初期化のまま。
            self._awaiting = self._held_at_start = self._stopped_part_closed = None
            return ACCEPTED
        seen = self._at_rest()
        why = seen if isinstance(seen, str) else self._not_ours(seen)
        if why:
            self._lose(why)
            return Refusal(why)
        assert isinstance(seen, Status)
        reads = self.config.width_at(seen.position)
        if abs(reads - width_mm) > self.config.width_tolerance_mm:
            return Refusal(f"the gripper reads {reads:.1f}mm and you said {width_mm}mm. Look again.")
        if seen.faulted:
            # 人が指を見たことだけを受け取る：初期化へ進める。故障が残る間、指令は断ったまま。
            self._held_at_start = self._stopped_part_closed = None
            return Refusal(f"the gripper still reports {reg.describe_fault(seen.fault)}. What you saw was noted: "
                           "initialise it if nothing is in the fingers")
        self.position = Position(True, width_mm)
        self._holding = seen.going and seen.contact == reg.CONTACT_CLOSING
        self._held_at_start = self._stopped_part_closed = None
        self._awaiting = None
        self.outcome = None
        return ACCEPTED

    def on_line(self) -> bool:
        """接続していて、回線が切れていないか。切れた後も停止の負債は残る。"""
        return self.connected and self.bus.is_open()

    # ── 報告 ───────────────────────────────────────────────────────────────

    def initialisation_said(self) -> str:
        if self._status is None:
            return "unreported"
        if self._status.active:
            return "initialised"
        return "initialising" if self._status.stage == reg.ACTIVATING else "not_initialised"

    def health(self) -> tuple[bool, str]:
        """観測はしない（呼ぶ側が直前に poll している）。"""
        parts = [f"connected through {self.bus.where}" if self.on_line() else "not connected",
                 self.identity or "unidentified",
                 "no serial number or firmware version can be read over Modbus"]
        if self._status is not None:
            parts.append(f"position reading {self._status.position}/{reg.COUNTS}")
        if self._status is not None and self._status.fault:
            parts.append(reg.describe_fault(self._status.fault))
        if not self.position.known:
            parts.append(f"fingers unknown: {self.position.because}")
        return self.on_line() and self.position.known, "Robotiq Hand-E over Modbus RTU - " + "; ".join(parts)

    def timing_lines(self) -> list[str]:
        return self.bus.timing_lines()

    def close(self) -> None:
        self.bus.close()
        self.connected = False
