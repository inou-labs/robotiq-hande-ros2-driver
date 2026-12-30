"""Robotiq Hand-E の ROS 2 ノード（rclpy。ros2_control ではない）。グリッパへの接続を1人で持つ。

インタフェース（どれも ``~/`` の下。呼ぶのは監督ノードだけにする：SROS2 の権限で絞る）：
- アクション ``~/initialise``（InitialiseGripper）・``~/grip``（GripFingers）・``~/release``（ReleaseFingers）・
  ``~/move_to``（MoveFingers）。受理は到着ではない：結果の outcome は指令より新しい読みで決める。
  ゴールの取り消しは、確かめる停止を送る。
- サービス ``~/stop``（StopFingers）・``~/get_state``（GetFingerState）・``~/reconcile``（ReconcileFingers）。
- トピック ``~/state``（FingerState）：``poll_period_ms`` ごとの観測（見張り）。

指令は一度に1つ：全部の呼び出しを1つの鍵で守り、``HandeFingers`` が途中の指令の上の指令を断る。
アクションは、受理したゴール1つがその終わりまでドライバを予約する。予約の間の別のゴールは拒む。
取り消しは自分のゴールにだけ効き、始まる前に取り消されたゴールは何も書かずに終わる。
command_id はこのプロセスの間ずっと一意（受けた ID を全部覚え、二度と送らない）。

相手（host・port）が設定されていなければ起動しない。SROS2（Enforce・enclave /hande_driver）が効いていなければ
起動しない。例外は ``unsecured_for_fake_only``（この PC の中の偽物だけ）。
"""

from __future__ import annotations

import ipaddress
import math
import os
import sys
import threading
import time
from typing import Any, Callable

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter

from hande_msgs.action import GripFingers, InitialiseGripper, MoveFingers, ReleaseFingers
from hande_msgs.msg import FingerOutcome, FingerState
from hande_msgs.srv import GetFingerState, ReconcileFingers, StopFingers

from .bus import RealClock
from .fingers import ACCEPTED, FingerConfig, GripState, HandeFingers, Refusal
from .security import security_problem, unsecured_problem
from .tcp_link import LinkOptions, TcpHandeBus

#: 動いている指令の kind。これ以外なら終わり。
IN_FLIGHT = frozenset({"closing", "opening", "initialising"})

#: コールバックのスレッドの数。CPU の数に任せない：アクション1つ・見張り・状態の問い合わせ・照合が埋まっていても、
#: 停止と取り消しに空きが残る。
WORKERS = 8

REQUIRED: dict[str, Parameter.Type] = {
    "host": Parameter.Type.STRING,
    "port": Parameter.Type.INTEGER,
    "unit": Parameter.Type.INTEGER,
    "call_timeout_ms": Parameter.Type.DOUBLE,
    "max_late_reply_ms": Parameter.Type.DOUBLE,
    "connect_timeout_ms": Parameter.Type.DOUBLE,
    "read_attempts": Parameter.Type.INTEGER,
    "open_width_mm": Parameter.Type.DOUBLE,
    "closed_width_mm": Parameter.Type.DOUBLE,
    "stroke_mm": Parameter.Type.DOUBLE,
    "open_position_count": Parameter.Type.INTEGER,
    "closed_position_count": Parameter.Type.INTEGER,
    "width_tolerance_mm": Parameter.Type.DOUBLE,
    "settle_ms": Parameter.Type.DOUBLE,
    "stop_confirm_reads": Parameter.Type.INTEGER,
    "force_ceiling_n": Parameter.Type.DOUBLE,
    "speed_ceiling_mm_s": Parameter.Type.DOUBLE,
}


class ConfigError(Exception):
    pass


def to_outcome(state: GripState) -> FingerOutcome:
    msg = FingerOutcome()
    msg.kind = state.kind
    msg.width_known = state.at.known
    msg.width_mm = float(state.at.width_mm) if state.at.known else 0.0
    msg.force_n = float(state.at.force_n) if state.at.known else 0.0
    msg.why = state.why or (state.at.because if not state.at.known else "")
    return msg


class HandeDriverNode(Node):
    def __init__(self, argv: list[str] | None = None, **kwargs: Any) -> None:
        super().__init__("hande_driver", **kwargs)
        # どのパラメータも読み取り専用。起動時に確かめた前提（相手、偽物だけの無防備、上限、
        # 時間）を稼働中の set_parameters で置き換えられないように。変えるには起動し直す。
        fixed = ParameterDescriptor(read_only=True)
        for name, kind in REQUIRED.items():
            self.declare_parameter(name, kind, fixed)
        self.declare_parameter("poll_period_ms", 100.0, fixed)
        self.declare_parameter("lock_dir", "/run/lock", fixed)
        self.declare_parameter("unsecured_for_fake_only", False, fixed)
        self._refuse_other_names()
        self.lock = threading.Lock()
        self.fingers: HandeFingers | None = None
        self.config = self._read_config()
        self._refuse_unsecured(sys.argv if argv is None else argv)
        poll_period_ms = float(self.get_parameter("poll_period_ms").value)
        if not math.isfinite(poll_period_ms) or poll_period_ms <= 0:
            raise ConfigError(f"poll_period_ms must be a finite positive number ({poll_period_ms!r})")
        self.poll_period_s = poll_period_ms / 1000.0
        # 受けた command_id は全部（プロセスの間）。小さい。
        self._seen_ids: set[str] = set()
        # 受理したゴールの予約：goal_callback で取り、そのゴールの終わりで返す。
        self._reservation_lock = threading.Lock()
        self._reserved: object | None = None
        #: 予約したゴールが最初の書き込みに入ったか。入る前に停止・終了が来れば、そのゴールは無効。
        self._reserved_started = False
        self._reserved_void: str | None = None
        #: 受理した取り消し（ゴールの UUID）。書き始めた後のゴールも。ROS がゴールを CANCELING にするのは
        #: _on_cancel が返った後なので、is_cancel_requested より先にこれが立つ。
        self._cancels_accepted: set[bytes] = set()
        #: 結果（成功・中止）を決めたゴール。この後の取り消しは断る（_on_cancel と予約の鍵で順番に並ぶ）。
        self._ends_decided: set[bytes] = set()
        #: 停止の処理の数（入口から終わりまで）。立っている間は新しいゴールを受けない。
        self._stopping = 0
        #: 終了処理が始まった。動いているアクションのループはここで打ち切る（成功にしない）。
        self._closing = threading.Event()
        # SIGTERM・SIGINT で ROS のコンテキストが終わったら、すぐ立てる（rclpy は両方のシグナルで
        # コンテキストを終える）。コールバックが呼ばれない終わり方に備えて、門は context.ok() も見る。
        self.context.on_shutdown(self._closing.set)
        self._actions_running = 0
        self._action_servers_kept: list[ActionServer] = []

    def _required(self, name: str) -> Any:
        try:
            value = self.get_parameter(name).value
        except rclpy.exceptions.ParameterUninitializedException as e:
            raise ConfigError(f"parameter '{name}' is not set; it has no default") from e
        if value is None:
            raise ConfigError(f"parameter '{name}' is not set; it has no default")
        return value

    def _refuse_unsecured(self, argv: list[str]) -> None:
        host = self.config[0].host
        if self.get_parameter("unsecured_for_fake_only").value is True:
            problem = unsecured_problem(host)
            if problem:
                raise ConfigError(problem)
            self.get_logger().warn(
                "!!! UNSECURED: unsecured_for_fake_only is set. Anyone in this ROS domain can command "
                f"the gripper at {host}. This is for tests and the fake Hand-E only. !!!"
            )
            return
        problem = security_problem(os.environ, argv)
        if problem:
            raise ConfigError(f"not starting without SROS2 enforced: {problem}")

    def _refuse_other_names(self) -> None:
        """名前空間やリマップで別の名前に出さない：監督ノードだけに開く SROS2 の権限は、この名前を守っている。"""
        names = {"node": (self.get_fully_qualified_name(), "/hande_driver")}
        for name in ("initialise", "grip", "release", "move_to"):
            for part in ("send_goal", "cancel_goal", "get_result"):
                full = f"{name}/_action/{part}"
                names[full] = (self.resolve_service_name(f"~/{full}"), f"/hande_driver/{full}")
            names[name] = (self.resolve_topic_name(f"~/{name}"), f"/hande_driver/{name}")
        for name in ("stop", "get_state", "reconcile"):
            names[name] = (self.resolve_service_name(f"~/{name}"), f"/hande_driver/{name}")
        names["state"] = (self.resolve_topic_name("~/state"), "/hande_driver/state")
        for name, (resolved, expected) in names.items():
            if resolved != expected:
                raise ConfigError(f"{name} would be {resolved}, not {expected}: the names are fixed, because the SROS2 "
                                  "permissions protect them by name")

    def _read_config(self) -> tuple[LinkOptions, FingerConfig]:
        host = str(self._required("host"))
        try:
            # 名前は受けない：名前解決の先が変われば、別の腕のグリッパを動かす。
            address = ipaddress.ip_address(host)
            # 同じ相手の書き方の違いで、鎖錠が別々にならないように。
            host = str(getattr(address, "ipv4_mapped", None) or address)
        except ValueError:
            raise ConfigError(
                f"parameter 'host' must be the IP address of the arm's controller, not {host!r}: this driver "
                "never guesses one"
            ) from None
        link = LinkOptions(
            host=host,
            port=int(self._required("port")),
            unit=int(self._required("unit")),
            call_timeout_ms=float(self._required("call_timeout_ms")),
            read_attempts=int(self._required("read_attempts")),
            max_late_reply_ms=float(self._required("max_late_reply_ms")),
            connect_timeout_ms=float(self._required("connect_timeout_ms")),
            lock_dir=str(self.get_parameter("lock_dir").value),
        )
        if link.lock_dir != "/run/lock" and self.get_parameter("unsecured_for_fake_only").value is not True:
            raise ConfigError("lock_dir may differ from /run/lock only with the fake: two drivers with different "
                              "lock directories would not see each other")
        fingers = FingerConfig(
            unit=link.unit,
            open_width_mm=float(self._required("open_width_mm")),
            closed_width_mm=float(self._required("closed_width_mm")),
            stroke_mm=float(self._required("stroke_mm")),
            open_position_count=int(self._required("open_position_count")),
            closed_position_count=int(self._required("closed_position_count")),
            width_tolerance_mm=float(self._required("width_tolerance_mm")),
            settle_ms=float(self._required("settle_ms")),
            stop_confirm_reads=int(self._required("stop_confirm_reads")),
            force_ceiling_n=float(self._required("force_ceiling_n")),
            speed_ceiling_mm_s=float(self._required("speed_ceiling_mm_s")),
        )
        try:
            link.validate()
            fingers.validate()
        except ValueError as e:
            raise ConfigError(str(e)) from e
        return link, fingers

    def start(self) -> None:
        """つなぎ、グリッパを読み、インタフェースを出す。断られたら ConfigError。"""
        link, config = self.config
        fingers = HandeFingers(TcpHandeBus(link), RealClock(), config)
        connected = fingers.connect()
        if isinstance(connected, Refusal):
            fingers.close()
            raise ConfigError(f"the gripper could not be connected: {connected.reason}")
        self.fingers = fingers
        first = fingers.poll()
        self.get_logger().info(
            f"connected to {fingers.identity} through {link.host}:{link.port}: {first.kind}"
            + (f" ({first.why})" if first.why else "")
        )
        self._offer_interfaces()

    def _offer_interfaces(self) -> None:
        actions = ReentrantCallbackGroup()
        services = ReentrantCallbackGroup()
        self.state_pub = self.create_publisher(FingerState, "~/state", 10)
        # 状態の要求は専用の排他グループ：並行する要求が使うワーカーは1つ。重なっても停止・取り消し・照合の
        # ワーカーを奪わない。
        self.create_service(
            GetFingerState, "~/get_state", self._get_state, callback_group=MutuallyExclusiveCallbackGroup()
        )
        self.create_service(StopFingers, "~/stop", self._stop, callback_group=services)
        self.create_service(ReconcileFingers, "~/reconcile", self._reconcile, callback_group=services)
        for kind, name, run in (
            (InitialiseGripper, "~/initialise", lambda f, g: f.initialise(g.mode)),
            (GripFingers, "~/grip", lambda f, g: f.grip(g.force_n, g.speed_mm_s)),
            (ReleaseFingers, "~/release", lambda f, g: f.release(g.force_n, g.speed_mm_s)),
            (MoveFingers, "~/move_to", lambda f, g: f.move_to(g.width_mm, g.force_n, g.speed_mm_s)),
        ):
            self._action_servers_kept.append(ActionServer(
                self,
                kind,
                name,
                execute_callback=self._executor_for(kind, run),
                goal_callback=self._on_goal,
                handle_accepted_callback=self._on_accepted,
                cancel_callback=self._on_cancel,
                callback_group=actions,
            ))
        self.create_timer(
            self.poll_period_s, self._watch, callback_group=MutuallyExclusiveCallbackGroup()
        )

    # ── 見張り ────────────────────────────────────────────────────────────

    def _state(self, outcome: GripState) -> FingerState:
        fingers = self.fingers
        assert fingers is not None
        msg = FingerState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = ""
        msg.connected = fingers.on_line()
        msg.identity = fingers.identity or ""
        msg.state = to_outcome(outcome)
        msg.stop_owed = fingers.stop_owed
        msg.command_in_flight = fingers.command is not None
        msg.awaits_reconciliation = fingers.awaits_reconciliation() or ""
        msg.initialisation = fingers.initialisation_said()
        healthy, detail = fingers.health()
        msg.healthy = healthy
        msg.detail = detail
        msg.timings = fingers.timing_lines()
        return msg

    def _publish(self, state: FingerState) -> None:
        """状態を出す。呼ぶのはいつも、その状態を作ったのと同じ ``self.lock`` の区間の中（作る順と出す順を
        同じにする。鍵を放してから出すと、後で作った状態が先に出て、古い状態が最後に残りうる）。

        ROS が終わった後（SIGTERM の後に続くコールバック）は出さない。出せなくても指令の判断は変えない。"""
        if not self.context.ok():
            return
        try:
            self.state_pub.publish(state)
        except Exception as e:
            # rclpy は終わりかけのコンテキストで RCLError（非公開の型）を投げる。
            self.get_logger().warn(f"state not published: {e}")

    def _look(self) -> FingerState:
        """鍵の下で1回観測し、状態を出す。"""
        assert self.fingers is not None
        with self.lock:
            before = self.fingers.outcome
            outcome = self.fingers.poll()
            state = self._state(outcome)
            self._publish(state)
        if outcome.kind == "unknown" and (before is None or before.kind != "unknown"):
            self.get_logger().error(f"gripper unknown, stop owed: {outcome.why}")
        return state

    def _watch(self) -> None:
        # アクションが走っている間は、そのループが観測する（同じ読みを2回しない）。
        if self._actions_running:
            return
        self._look()

    # ── サービス ──────────────────────────────────────────────────────────

    def _get_state(self, _request: GetFingerState.Request, response: GetFingerState.Response):
        response.state = self._look()
        return response

    def _stop(self, request: StopFingers.Request, response: StopFingers.Response):
        assert self.fingers is not None
        why = request.why or "stopped by request"
        self.get_logger().info(f"stop intent: {why}")
        # 入口で、予約の鍵だけを取って（バスの鍵は待たずに）まだ書き始めていないゴールを無効にし、停止の印を
        # 立てる。ゴールが読みの途中でバスの鍵を持っていても、動かす書き込みの直前の門でこれを見る。
        # 停止が終わるまで新しいゴールは受けない。
        with self._reservation_lock:
            self._stopping += 1
            if self._reserved is not None and not self._reserved_started:
                self._reserved_void = f"a stop ({why}) arrived before it started"
        try:
            with self.lock:
                outcome = self.fingers.stop(why)
                state = self._state(outcome)
                self._publish(state)
        finally:
            with self._reservation_lock:
                self._stopping -= 1
        response.confirmed = outcome.kind != "unknown"
        response.outcome = to_outcome(outcome)
        said = f"stop ended: {outcome.kind}" + (f" ({outcome.why})" if outcome.why else "")
        # 1つの行から重さを変えて呼ばない：rclpy は呼んだ行ごとに重さを覚え、変わると ValueError を投げる
        # （このサービスの答えが返らず、ノードが落ちる）。
        if response.confirmed:
            self.get_logger().info(said)
        else:
            self.get_logger().error(said)
        return response

    def _reconcile(self, request: ReconcileFingers.Request, response: ReconcileFingers.Response):
        assert self.fingers is not None
        # 照合も予約を取る：照合が終わるまでゴールを受けない。アクションが予約していれば断る
        # （止めたアクションが終わりを読む前に照合を差し込むと、idle・成功で終わる）。
        with self._reservation_lock:
            if self._reserved is not None:
                response.accepted = False
                response.reason = (
                    "an action still holds the driver; reconcile after it has ended (stop it or wait "
                    "for its result)"
                )
                return response
            self._reserved = self._RECONCILING
            self._reserved_started = True
            self._reserved_void = None
        try:
            return self._reconcile_reserved(request, response)
        finally:
            with self._reservation_lock:
                if self._reserved is self._RECONCILING:
                    self._reserved = None

    def _reconcile_reserved(self, request: ReconcileFingers.Request, response: ReconcileFingers.Response):
        assert self.fingers is not None
        self.get_logger().info(
            f"reconcile intent: {request.width_mm}mm, {request.force_n}N"
        )
        with self.lock:
            said = self.fingers.reconcile(request.width_mm, request.force_n)
        response.accepted = said is ACCEPTED
        response.reason = said.reason if isinstance(said, Refusal) else ""
        self.get_logger().info(
            f"reconcile ended: {'accepted' if response.accepted else 'refused: ' + response.reason}"
        )
        self._look()
        return response

    # ── アクション ────────────────────────────────────────────────────────

    def _remember(self, command_id: str) -> str | None:
        """同じ command_id は二度と送らない（プロセスの間ずっと覚える）。断る理由か None。"""
        if not command_id:
            return "a command carries a command_id"
        if command_id in self._seen_ids:
            return f"duplicate command: {command_id} was already received and is never sent twice"
        self._seen_ids.add(command_id)
        return None

    # ── ゴールの予約：受理から、そのゴールの終わりまで ────────────────────

    _PENDING = object()
    _RECONCILING = object()

    def _on_goal(self, _request: Any) -> GoalResponse:
        """予約が空いていれば取る（受理を待つ印）。別のゴールが予約していれば拒む。"""
        with self._reservation_lock:
            if self._reserved is not None:
                self.get_logger().warn("goal rejected: another goal holds the driver until it ends")
                return GoalResponse.REJECT
            if self._closing.is_set():
                return GoalResponse.REJECT
            if self._stopping:
                self.get_logger().warn("goal rejected: a stop is in progress")
                return GoalResponse.REJECT
            self._reserved = self._PENDING
            self._reserved_started = False
            self._reserved_void = None
            return GoalResponse.ACCEPT

    def _on_accepted(self, goal_handle: Any) -> None:
        with self._reservation_lock:
            self._reserved = bytes(goal_handle.goal_id.uuid)
        goal_handle.execute()

    def _holds(self, goal_handle: Any) -> bool:
        with self._reservation_lock:
            return self._reserved == bytes(goal_handle.goal_id.uuid)

    def _release(self, goal_handle: Any) -> None:
        with self._reservation_lock:
            self._cancels_accepted.discard(bytes(goal_handle.goal_id.uuid))
            self._ends_decided.discard(bytes(goal_handle.goal_id.uuid))
            if self._reserved == bytes(goal_handle.goal_id.uuid):
                self._reserved = None

    def _decide_end(self, goal_handle: Any) -> bool:
        """結果を決める直前に、予約の鍵の下で：取り消しが先に受理されていれば True（取り消しの経路へ）。
        そうでなければ、結果を決めたと記録する（この後の取り消しは _on_cancel が断る）。"""
        with self._reservation_lock:
            key = bytes(goal_handle.goal_id.uuid)
            if key in self._cancels_accepted or goal_handle.is_cancel_requested:
                return True
            self._ends_decided.add(key)
            return False

    def _finish_cancelled(
        self, name: str, goal: Any, goal_handle: Any, result: Any, when: str
    ) -> Any:
        """取り消しの経路（1か所）：確かめ付きの停止をして、``_end_cancelled`` で終える。"""
        with self.lock:
            fingers = self.fingers
            if fingers is None:
                goal_handle.abort()
                return result
            outcome = fingers.stop(f"{name} {goal.command_id} was cancelled{when}")
            state = self._state(outcome)
            self._publish(state)
        result.outcome = state.state
        self.get_logger().info(f"{name} {goal.command_id} cancelled{when}: {outcome.kind}")
        ended = self._end_cancelled(goal_handle)
        if ended != "canceled":
            self.get_logger().warn(
                f"{name} {goal.command_id}: the cancel was accepted but ROS did not mark the goal as "
                "cancelling in time; it ends aborted (the stop was still sent and checked)"
            )
        return result

    def _cancel_accepted(self, goal_handle: Any) -> bool:
        if goal_handle.is_cancel_requested:
            return True
        with self._reservation_lock:
            return bytes(goal_handle.goal_id.uuid) in self._cancels_accepted

    #: 取り消しを受理した後、ROS がゴールを CANCELING にするのを待つ回数と間隔（最長 1 秒）。
    CANCELING_WAIT_TRIES = 100
    CANCELING_WAIT_S = 0.01

    def _end_cancelled(self, goal_handle: Any) -> str:
        """受理した取り消しでゴールを終える。canceled() は is_cancel_requested が真になってからだけ呼ぶ
        （rclpy の状態機械は CANCELING からしか CANCELED に移れない）。``CANCELING_WAIT_TRIES`` 回
        （最長 1 秒）待っても真にならなければ aborted にする。どちらにしたかを返す。"""
        for _ in range(self.CANCELING_WAIT_TRIES):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return "canceled"
            time.sleep(self.CANCELING_WAIT_S)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return "canceled"
        goal_handle.abort()
        return "aborted"

    def _void_unstarted(self, why: str) -> None:
        """予約があり、まだ書き始めていなければ無効にする（予約の鍵だけを取る。バスの鍵は要らない）。"""
        with self._reservation_lock:
            if self._reserved is not None and not self._reserved_started:
                self._reserved_void = why

    def _held_back(self, goal_handle: Any) -> str | None:
        """書き込みの前（self.lock の下）：停止・取り消し・終了でこの予約が無効なら理由。印は付けない。"""
        with self._reservation_lock:
            return self._void_reason_locked(goal_handle)

    def _void_reason_locked(self, goal_handle: Any) -> str | None:
        if self._reserved_void is None:
            if self._closing.is_set() or not self.context.ok():
                # ROS のコンテキストが終わった（SIGTERM・SIGINT）：コールバックが再開しても動かさない。
                self._closing.set()
                self._reserved_void = "the driver is shutting down"
            elif goal_handle.is_cancel_requested or bytes(goal_handle.goal_id.uuid) in self._cancels_accepted:
                self._reserved_void = "cancelled before it started"
            elif self._stopping:
                # 1つ目の書き込み（初期化のリセット）の後に来た停止：バスの鍵を待っている間に、次を送らない。
                self._reserved_void = "a stop is waiting"
        return self._reserved_void

    def _send_motion(self, goal_handle: Any, write_first: Callable[[], int]) -> tuple[str | None, int]:
        """グリッパへの書き込みの最初のバイトの門（``bus.SendGate``）。

        判定と最初の非ブロッキングの write を、同じ予約の鍵の区間で行う。停止（``_stop``）・取り消しの受理
        （``_on_cancel``）・終了も同じ鍵の中で印を見るので、どちらかが先：先に来ていれば 1 バイトも出さない。
        バイトが出たときだけ書き始めた印を付ける（0 バイトなら、回線が次の試行の直前にまた訊く）。"""
        with self._reservation_lock:
            why = self._void_reason_locked(goal_handle)
            if why is not None:
                return why, 0
            went = write_first()
            if went > 0:
                self._reserved_started = True
            return None, went

    def _on_cancel(self, goal_handle: Any) -> CancelResponse:
        """取り消しは、予約を持っている自分のゴールにだけ効く。受けるときは、同じ予約の鍵の中で、まだ
        書き始めていない予約を無効にする（実行が書く前に必ずこの印を見る）。"""
        with self._reservation_lock:
            if self._reserved != bytes(goal_handle.goal_id.uuid):
                return CancelResponse.REJECT
            if bytes(goal_handle.goal_id.uuid) in self._ends_decided:
                # 結果はもう決まった（取り消しより先）：取り消しは間に合わなかった。
                return CancelResponse.REJECT
            self._cancels_accepted.add(bytes(goal_handle.goal_id.uuid))
            if not self._reserved_started and self._reserved_void is None:
                self._reserved_void = "cancelled before it started"
            return CancelResponse.ACCEPT

    def _executor_for(self, kind: Any, run: Callable[[HandeFingers, Any], Any]):
        def execute(goal_handle):
            self._actions_running += 1
            try:
                return self._execute(kind, run, goal_handle)
            finally:
                self._actions_running -= 1
                # 終わり（succeed・abort・canceled）を決めた後で返す。
                self._release(goal_handle)

        return execute

    def _stop_after_an_interrupted_send(
        self, name: str, goal: Any, goal_handle: Any, said: Refusal, result: Any
    ) -> bool:
        """動かすバイトが出た後に断りで返った（答えが欠けた・回線が開き直された）とき、取り消し・停止・終了の
        どれかが成立していて停止の負債があれば、ここで止めて確かめる。取り消しなら canceled、それ以外は aborted。

        どれも成立していなければ止めない（aborted・unknown・負債を返す）：指令した目標へ動いているだけかも
        しれず、止めるかは監督ノード（か人）が ``~/stop`` で決める。見張りは負債の上では停止を送らない。"""
        with self._reservation_lock:
            started = self._reserved_started
            stopping = self._stopping > 0
        # 応答を失ったときに止めるかは、受理した取り消しの記録で決める（is_cancel_requested はまだ偽でありうる）。
        # 結果を決めるのと取り消しの受理は、予約の鍵で順番に並べる。
        cancelled = self._decide_end(goal_handle)
        interrupted = cancelled or stopping or self._closing.is_set() or not self.context.ok()
        if not (started and interrupted):
            return False
        with self.lock:
            fingers = self.fingers
            owed = fingers is not None and fingers.stop_owed
        if not owed:
            return False
        if cancelled:
            result.accepted = False
            result.refused_reason = said.reason
            if hasattr(result, "maybe_sent"):
                result.maybe_sent = said.maybe_sent
            self._finish_cancelled(name, goal, goal_handle, result, " after its target went out")
            return True
        with self.lock:
            fingers = self.fingers
            if fingers is None or not fingers.stop_owed:
                return False
            why = "stopped" if stopping else "cut short by the driver shutting down"
            outcome = fingers.stop(f"{name} {goal.command_id} was {why} after its target went out")
            state = self._state(outcome)
            self._publish(state)
        result.accepted = False
        result.refused_reason = said.reason
        if hasattr(result, "maybe_sent"):
            result.maybe_sent = said.maybe_sent
        result.outcome = state.state
        self.get_logger().warn(
            f"{name} {goal.command_id} {why} after its target went out ({said.reason}); stop: {outcome.kind}"
        )
        goal_handle.abort()
        return True

    def _execute(self, kind: Any, run: Callable[[HandeFingers, Any], Any], goal_handle):
        goal = goal_handle.request
        result = kind.Result()
        name = kind.__name__
        if not self._holds(goal_handle):
            # 起こらないはず：予約の無いゴールは何もしない。
            result.accepted = False
            result.refused_reason = "this goal does not hold the driver"
            goal_handle.abort()
            return result
        if goal_handle.is_cancel_requested:
            # 始まる前に取り消された：何も書かない。ID は受けたものとして覚える。
            with self.lock:
                self._remember(goal.command_id)
                state = self._state(self._current())
            result.accepted = False
            result.refused_reason = "cancelled before it started; nothing was sent"
            result.outcome = state.state
            self.get_logger().info(f"{name} {goal.command_id} cancelled before it started")
            goal_handle.canceled()
            return result
        with self.lock:
            refused = self._remember(goal.command_id)
            if refused is None and self.fingers is None:
                refused = "the driver is shutting down; nothing was sent"
            if refused is None:
                # 同じ鍵の中で、何かを書く前に：停止・取り消し・終了がこの予約を無効にしていないか。
                held = self._held_back(goal_handle)
                if held is not None:
                    refused = f"{held}; nothing was sent"
            if refused is None:
                self.get_logger().info(f"{name} intent {goal.command_id}: {_describe_goal(goal)}")
                # 指を動かす書き込みの直前にも訊く（指令の間の読みの間に来る取り消し）。
                self.fingers.gate = _GoalGate(self, goal_handle)
                try:
                    said = run(self.fingers, goal)
                finally:
                    self.fingers.gate = None
            else:
                said = Refusal(refused)
            with self._reservation_lock:
                voided = self._reserved_void is not None and not self._reserved_started
            if self.fingers is None:
                result.accepted = False
                result.refused_reason = said.reason if isinstance(said, Refusal) else ""
                goal_handle.abort()
                return result
            if voided and self._cancel_accepted(goal_handle):
                state = self._state(self._current())
                result.accepted = False
                result.refused_reason = said.reason
                result.outcome = state.state
                self.get_logger().info(f"{name} {goal.command_id} cancelled before it started")
                self._end_cancelled(goal_handle)
                return result
            outcome: Any = None
            if refused is None and said is ACCEPTED:
                outcome = self.fingers.poll()
            state = self._state(self._current())
            self._publish(state)
        if isinstance(said, Refusal) and self._stop_after_an_interrupted_send(
            name, goal, goal_handle, said, result
        ):
            return result
        if isinstance(said, Refusal):
            result.accepted = False
            result.refused_reason = said.reason
            if hasattr(result, "maybe_sent"):
                result.maybe_sent = said.maybe_sent
            result.outcome = state.state
            self.get_logger().warn(f"{name} {goal.command_id} refused: {said.reason}")
            goal_handle.abort()
            return result
        result.accepted = True
        observed_end = False
        while rclpy.ok(context=self.context) and not self._closing.is_set():
            if self._cancel_accepted(goal_handle):
                return self._finish_cancelled(name, goal, goal_handle, result, "")
            with self.lock:
                if self.fingers is None:
                    break
                outcome = self.fingers.poll()
                state = self._state(self._current())
                self._publish(state)
            if outcome.kind not in IN_FLIGHT:
                observed_end = True
                break
            feedback = kind.Feedback()
            feedback.current = state.state
            goal_handle.publish_feedback(feedback)
            time.sleep(self.poll_period_s)
        if not observed_end:
            # ROS か、このドライバが終わる：終わりを見ていない指令は成功ではない。停止の負債を残し、
            # 終了処理（止めて確かめる）に渡す。
            why = f"{name} {goal.command_id} was cut short by the driver shutting down; the end was not seen"
            with self.lock:
                if self.fingers is not None and self.fingers.command is not None:
                    self.fingers.stop_owed = True
            result.outcome = to_outcome(GripState("unknown", outcome.at, why))
            self.get_logger().error(why)
            goal_handle.abort()
            return result
        # 結果を決める直前に、受理済みの取り消しを見る（poll の読みの途中で受けた取り消し）。取り消しが先なら、
        # 確かめ付きの停止へ。そうでなければ結果を決めたと記録し、この後の取り消しは断る。
        if self._decide_end(goal_handle):
            return self._finish_cancelled(name, goal, goal_handle, result, " as it ended")
        result.outcome = to_outcome(outcome)
        if outcome.kind == "unknown":
            self.get_logger().error(f"{name} {goal.command_id} ended unknown: {outcome.why}")
            goal_handle.abort()
        else:
            self.get_logger().info(f"{name} {goal.command_id} ended: {outcome.kind}")
            goal_handle.succeed()
        return result

    def _current(self) -> GripState:
        """読まずに、今言えること。"""
        assert self.fingers is not None
        return self.fingers.current()

    # ── 終わり ────────────────────────────────────────────────────────────

    def shut_down(self) -> None:
        """終了時：動いている・負債のある指を止めてからポートを閉じる。止めたとは確かめた時だけ言う。"""
        self._closing.set()
        # バスの鍵を待つ前に：まだ書き始めていないゴールを無効にする（門は _closing も見る）。
        self._void_unstarted("the driver is shutting down")
        fingers = self.fingers
        if fingers is None:
            return
        with self.lock:
            if fingers.command is not None or fingers.stop_owed:
                outcome = fingers.stop("the driver is shutting down")
                if outcome.kind == "unknown":
                    self.get_logger().error(f"shutdown stop not confirmed: {outcome.why}")
                else:
                    self.get_logger().info(f"shutdown stop: {outcome.kind}")
            fingers.close()
            self.fingers = None


class _GoalGate:
    """``HandeFingers.gate``：ゴールの予約に、書いてよいかを訊く。"""

    def __init__(self, node: HandeDriverNode, goal_handle: Any) -> None:
        self._node = node
        self._goal_handle = goal_handle

    def before_motion(self) -> str | None:
        return self._node._held_back(self._goal_handle)

    def send_motion(self, write_first: Callable[[], int]) -> tuple[str | None, int]:
        return self._node._send_motion(self._goal_handle, write_first)


def _describe_goal(goal: Any) -> str:
    fields = [f for f in goal.get_fields_and_field_types() if f != "command_id"]
    return ", ".join(f"{f}={getattr(goal, f)}" for f in fields)


def main(argv: list[str] | None = None) -> int:
    rclpy.init(args=argv)
    node: HandeDriverNode | None = None
    code = 0
    try:
        node = HandeDriverNode()
        try:
            node.start()
        except ConfigError:
            raise
        except (KeyboardInterrupt, ExternalShutdownException):
            return code
        except Exception:
            # SIGTERM・SIGINT が起動の途中（接続の後、インタフェースを出す前）に来ると、終わったコンテキストで
            # rclpy が投げる。頼まれた終わりなので、終了処理（止めてからポートを返す）に進む。
            if node.context.ok():
                raise
            print("hande_driver: asked to stop while starting", file=sys.stderr)
            return code
        executor = MultiThreadedExecutor(num_threads=WORKERS, context=node.context)
        executor.add_node(node)
        try:
            executor.spin()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        except Exception:
            # SIGTERM の後、rclpy の待ちが終わったコンテキストで投げることがある：頼まれた終わり。
            if node.context.ok():
                raise
    except ConfigError as e:
        # 設定が無い・違う・グリッパに繋がらないなら、起動しない。
        if node is not None:
            node.get_logger().fatal(f"refusing to start: {e}")
        else:
            print(f"hande_driver: refusing to start: {e}", file=sys.stderr)
        code = 2
    finally:
        if node is not None:
            node.shut_down()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
