"""물류 놓을 자리(동적 상자 목표)의 실시간 ROS 입력과 공급자(provider) `provider(part_class) -> PlaceTargetDecision`.

D가 독립으로 제공하는 API다. 이 모듈은 다른 파트 코드를 부르지 않으며, 진입점(run_pipeline 등)·BStage에
연결하는 일은 아직 없다. 연결은 호출자 책임이며 해당 파트(B·C)에 협업 요청으로 진행한다.
새 메시지 계약 없이 이미 있는 토픽만 읽는다.

입력(모두 이 모듈이 만든 따로 된 rclpy Context·노드·spin 스레드에서 받음)
  /central_agent/place_table  eyetoarm_interfaces/PlaceTable (E). RELIABLE·TRANSIENT_LOCAL·깊이 1 = E 발행자와 같음
  /b/bin_observations         std_msgs/String JSON (B b_color_bin_observer). RELIABLE·VOLATILE·깊이 10 = B 발행자와 같음
  /clock                      rosgraph_msgs/Clock. RELIABLE·깊이 10(링크 영상 수신기와 같음)

SIM_TIME은 /clock 값을 직접 기억해서 쓴다. 노드에 use_sim_time을 켜지 않으므로 기존 실행·감시 타이머(단조·벽시계)는
그대로다. 상태는 잠금 하나로 묶어 공급자 호출마다 같은 순간의 (표, 관측, 시각)을 한 번에 복사한다.

닫힘 쪽(fail closed) 규칙
  - /clock을 아직 못 받았으면 now_ns = None (해석기가 TABLE 목표를 내지 않음)
  - /clock이 되감기면(값이 줄면) 이전 시간축의 표·관측을 비운다(다시 받을 때까지 표 없음)
  - 오래됨(표 3 s 등)·미래 stamp는 해석기 `resolve_place_target`이 publish_stamp_ns·stamp_ns와 now_ns로 판정한다
    (PLACE_TABLE_FUTURE 등 까닭을 그대로 남기려고 여기서 미리 거르지 않음)
  - 잘못된 메시지(JSON 깨짐·필드 없음)는 버리고 센다. 마지막 정상 값은 그 값의 stamp로만 계속 판정된다
  - 수신이 끝나면(정상 close·spin 실패·Context 무효) 시계·표·관측을 비우고 다시 받지 않는다. 멈춘 시계로
    마지막 값이 계속 유효하게 보이는 것을 막는다
"""

from __future__ import annotations

import json
import threading
from pathlib import Path
from typing import Any, Callable

PLACE_TABLE_TOPIC = "/central_agent/place_table"   # E agent.yaml place_table_topic (sort_manager와 같음)
BIN_OBSERVATIONS_TOPIC = "/b/bin_observations"     # B b_color_bin_observer 출력
CLOCK_TOPIC = "/clock"
DEFAULT_LAYOUT = "config/logistics/layout.yaml"    # D 자리 표
MAX_OBSERVATIONS = 64                              # 한 메시지에서 받을 관측 수 상한(경계)

_ENTRY_FIELDS = ("part_class", "active", "generation", "bin_id", "pallet_id", "slot_id", "color")


def load_layout(path: str | Path, root: str | Path | None = None) -> dict:
    """D 자리 표 YAML을 읽는다. 상대 경로는 `root` 기준. 사전이 아니면 ValueError."""
    import yaml

    p = Path(path).expanduser()
    if not p.is_absolute() and root is not None:
        p = Path(root) / p

    with open(p, encoding="utf-8") as f:
        data = yaml.safe_load(f)

    if not isinstance(data, dict):
        raise ValueError(f"logistics layout is not a mapping: {p}")

    return data


def table_from_msg(msg) -> dict:
    """PlaceTable 메시지 → 해석기 입력 사전 {publish_stamp_ns, entries:[...]}. 필드가 없으면 AttributeError."""
    entries = []
    for e in msg.entries:
        row = {k: getattr(e, k) for k in _ENTRY_FIELDS}
        row["active"], row["generation"] = bool(row["active"]), int(row["generation"])
        row.update({k: str(row[k]) for k in ("part_class", "bin_id", "pallet_id", "slot_id", "color")})
        entries.append(row)

    return {"publish_stamp_ns": int(msg.publish_stamp_ns), "entries": entries}


def observations_from_json(text: str) -> tuple[int | None, list[dict]]:
    """B JSON 문자열 → (메시지 stamp_ns, 관측 사전 목록). 형식이 틀리면 ValueError."""
    data = json.loads(text)

    if not isinstance(data, dict) or not isinstance(data.get("observations"), list):
        raise ValueError("bin observations JSON needs an object with an 'observations' list")

    stamp = data.get("stamp_ns")
    # 묶음 stamp는 정수(bool 제외, 0 이상)일 때만 쓴다. 아니면 채우지 않고, 각 줄 검사는 해석기가 한다
    # (줄 하나가 이상해도 다른 줄을 버리지 않으려고 여기서는 줄 stamp를 바꾸거나 고르지 않음)
    stamp = stamp if isinstance(stamp, int) and not isinstance(stamp, bool) and stamp >= 0 else None
    # 관측에 stamp_ns가 없으면 묶음 stamp_ns를 씀(해석기 _flatten_observations와 같은 규칙)
    obs = [o if "stamp_ns" in o or stamp is None else {**o, "stamp_ns": stamp}
           for o in data["observations"] if isinstance(o, dict)][:MAX_OBSERVATIONS]

    return stamp, obs


class PlaceTargetState:
    """표·B 관측·SIM 시각의 마지막 값(잠금 하나). 수신 스레드가 쓰고 공급자를 부르는 호출자 스레드가 `snapshot`으로 읽는다."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._clock_ns: int | None = None
        self._table: dict | None = None
        self._obs: list[dict] = []
        self._obs_stamp_ns: int | None = None
        self._dead: str | None = None   # 수신이 죽은 까닭. 있으면 이후 값을 받지 않고 스냅샷은 늘 비어 있음
        self.counts = {"table": 0, "observations": 0, "clock_resets": 0, "rejected": 0}

    def invalidate(self, reason: str) -> None:
        """수신이 예기치 않게 멈춤: 시계·표·관측을 한 번에 비우고 다시 받지 않는다(닫힘 쪽)."""
        with self._lock:
            self._clock_ns, self._table, self._obs, self._obs_stamp_ns = None, None, [], None
            self._dead = str(reason)

    @property
    def dead(self) -> str | None:
        with self._lock:
            return self._dead

    def on_clock_ns(self, ns: int) -> None:
        """SIM 시각을 받는다. 줄면 되감기: 이전 시간축의 표·관측을 비운다."""
        ns = int(ns)
        with self._lock:
            if self._dead is not None:
                return
            if self._clock_ns is not None and ns < self._clock_ns:
                self._table, self._obs, self._obs_stamp_ns = None, [], None
                self.counts["clock_resets"] += 1
            self._clock_ns = ns

    def on_table(self, table: dict) -> None:
        """해석기 형식의 표를 받는다(마지막 하나만)."""
        with self._lock:
            if self._dead is not None:
                return
            self._table = table
            self.counts["table"] += 1

    def on_observations(self, stamp_ns: int | None, observations: list[dict]) -> None:
        """B 관측 메시지 하나를 받는다(마지막 메시지만, 목록 전체를 바꿈)."""
        with self._lock:
            if self._dead is not None:
                return
            self._obs, self._obs_stamp_ns = list(observations), stamp_ns
            self.counts["observations"] += 1

    def reject(self) -> None:
        with self._lock:
            self.counts["rejected"] += 1

    def snapshot(self) -> tuple[dict | None, list[dict], int | None]:
        """같은 순간의 (표, 관측, now_ns). 시계가 없으면 (None, [], None)."""
        with self._lock:
            now, table, obs = self._clock_ns, self._table, list(self._obs)

        if now is None:   # 시계 없음·수신 죽음(invalidate)
            return None, [], None

        return table, obs, now


def make_provider(state: PlaceTargetState, layout: dict, resolve: Callable | None = None) -> Callable[[str], Any]:
    """공급자 `provider(part_class) -> PlaceTargetDecision`를 만든다.

    호출자가 목표 생성 쪽(예: BStage)에 넘겨 쓴다. 그런 연결 지점은 해당 파트에 협업 요청으로 마련한다.
    """
    if resolve is None:
        from eyetoarm.logistics.place_target import resolve_place_target as resolve

    def provider(part_class: str):
        table, observations, now_ns = state.snapshot()
        return resolve(part_class, table=table, observations=observations, layout=layout, now_ns=now_ns)

    return provider


class PlaceTargetRosInput:
    """따로 된 rclpy Context·노드·spin 스레드로 세 토픽을 받아 `state`에 쓴다. `close`로 끝낸다.

    `_RosSortPartRuntime`(C 송신) 노드와 합치지 않은 까닭: 그 런타임은 시험에서 가짜로 바뀌는 주입 지점이고 액션
    결과 감시 타이머를 같은 실행기에서 돈다. 구독 콜백을 따로 돌리면 송신·감시 시각에 영향이 없고, 닫는 순서도
    서로 묶이지 않는다(이 입력은 만든 호출자가 `close`로 닫는다).

    인터페이스(eyetoarm_interfaces)·rclpy가 없으면 ImportError. 노드에 use_sim_time을 켜지 않는다.
    """

    NODE_NAME = "eyetoarm_place_target_input"

    def __init__(self, state: PlaceTargetState | None = None, *, table_topic: str = PLACE_TABLE_TOPIC,
                 observations_topic: str = BIN_OBSERVATIONS_TOPIC, clock_topic: str = CLOCK_TOPIC) -> None:
        import rclpy
        from eyetoarm_interfaces.msg import PlaceTable
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from rosgraph_msgs.msg import Clock
        from std_msgs.msg import String

        self.state = state if state is not None else PlaceTargetState()
        self._context = Context()
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        self._node = self._executor = self._thread = None
        self._closed = False
        self.spin_error = None

        try:
            self._node = rclpy.create_node(self.NODE_NAME, context=self._context)
            table_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
            obs_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.VOLATILE)
            clock_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
            self._node.create_subscription(PlaceTable, table_topic, self.handle_table, table_qos)
            self._node.create_subscription(String, observations_topic, self.handle_observations, obs_qos)
            self._node.create_subscription(Clock, clock_topic, self.handle_clock, clock_qos)
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._spin, name="eyetoarm-place-target-spin", daemon=True)
            self._thread.start()
        except BaseException:
            self.close(1.0)
            raise

    # 콜백은 ROS 없이도 시험할 수 있게 메시지 모양만 본다
    def handle_clock(self, msg) -> None:
        try:
            self.state.on_clock_ns(int(msg.clock.sec) * 1_000_000_000 + int(msg.clock.nanosec))
        except (AttributeError, TypeError, ValueError):
            self.state.reject()

    def handle_table(self, msg) -> None:
        try:
            self.state.on_table(table_from_msg(msg))
        except (AttributeError, TypeError, ValueError):
            self.state.reject()

    def handle_observations(self, msg) -> None:
        try:
            self.state.on_observations(*observations_from_json(msg.data))
        except (AttributeError, TypeError, ValueError):
            self.state.reject()

    def _spin(self) -> None:
        """spin 루프. close 없이 끝나면(예외·Context 무효) 상태를 비워 낡은 목표를 내지 않게 한다."""
        try:
            while self._context.ok() and not self._closed:
                self._executor.spin_once(timeout_sec=0.1)
        except Exception as exc:
            if not self._closed:
                self.spin_error = exc
        finally:
            if not self._closed:
                err = self.spin_error
                self.state.invalidate("spin stopped" if err is None else f"spin failed: {type(err).__name__}: {err}")

    def close(self, timeout_s: float = 1.0) -> None:
        """상태를 먼저 비우고(닫힘 쪽) spin 스레드를 멈춘 뒤 노드·Context를 정리한다. 여러 번 불러도 된다."""
        import rclpy

        if self._closed:
            return
        self._closed = True
        # 정리 전에 바로 비운다: 멈춘 /clock으로 마지막 표·관측이 계속 유효하게 보여 낡은 목표가 나가지 않게
        self.state.invalidate("closed")

        if self._thread is not None:
            self._thread.join(timeout_s)

        if self._executor is not None:
            self._executor.shutdown(timeout_sec=timeout_s)

        if self._node is not None:
            self._node.destroy_node()

        try:
            rclpy.shutdown(context=self._context)
        except Exception:
            pass
