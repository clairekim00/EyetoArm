"""세계 상태 자료 구조 (E 상세설계 §4). ROS 의존 없음.

- E가 주인인 것: 파레트 등록부(Pallet·Bin), 자리 점유·예약(Slot), 놓을 상자 표(PlaceEntry),
  교대 구역 잠금(ZoneLock), 운전 상태(AgentState).
- 남의 것을 비춘 사본(읽기 전용): 분류 팔(ArmView, C get_run), 이동 로봇(AmrView, VDA state).
  사본에는 마지막 수신 시각(SIM_TIME ns)을 두고 오래되면 판단에 쓰지 않는다.

상태·종류 값은 메시지(eyetoarm_interfaces)와 같은 문자열을 쓴다.
"""

from __future__ import annotations

from dataclasses import dataclass, field

# ---- 값 이름 (메시지 문자열과 같음) ----

PART_CLASSES = ('BOLT_A', 'BOLT_B', 'NUT')


class PalletState:
    EMPTY_READY = 'EMPTY_READY'
    STAGED = 'STAGED'
    ACTIVE = 'ACTIVE'
    FULL_WAITING = 'FULL_WAITING'
    IN_TRANSIT = 'IN_TRANSIT'
    AT_DRAIN = 'AT_DRAIN'
    EMPTIED = 'EMPTIED'
    ALL = (EMPTY_READY, STAGED, ACTIVE, FULL_WAITING, IN_TRANSIT, AT_DRAIN, EMPTIED)


class Fill:
    NORMAL = 'NORMAL'
    NEAR_FULL = 'NEAR_FULL'
    FULL = 'FULL'
    ORDER = {NORMAL: 0, NEAR_FULL: 1, FULL: 2}


class SlotKind:
    CELL = 'CELL'
    STAGE = 'STAGE'
    STORE = 'STORE'
    DRAIN = 'DRAIN'
    CHARGER = 'CHARGER'
    PARK = 'PARK'


class AgentMode:
    OFF = 'OFF'
    RUNNING = 'RUNNING'
    PAUSED = 'PAUSED'
    STOPPING = 'STOPPING'


class Holder:
    NONE = 'NONE'
    ARM = 'ARM'
    AMR = 'AMR'


# ---- E가 주인인 것 ----

@dataclass
class Threshold:
    """상자 교체 기준 (§4.4). max_count = 꽉 참(대시보드), near_full_count = 담당자 D 또는 임시값."""
    part_class: str
    max_count: int
    near_full_count: int
    near_full_from_d: bool = False
    upper_limit: int | None = None


@dataclass
class Bin:
    bin_id: str                     # <pallet_id>/<gazebo bin model>
    part_class: str
    color: str
    count: int = 0                  # C BinCount의 누적값(덮어씀)
    count_seq: int = 0              # 이 상자에 마지막으로 반영한 seq
    place_table_generation: int = 0  # 이 상자가 ACTIVE가 될 때의 그 종류 세대


@dataclass
class Pallet:
    """파레트 하나에 상자 하나 (계획 v2.5)."""
    pallet_id: str
    part_class: str
    state: str
    bin: Bin
    slot_id: str | None = None      # 자리 위. 로봇 위면 None
    on_robot: str | None = None     # 로봇 serial. 자리 위면 None


@dataclass
class Slot:
    slot_id: str
    kind: str
    part_class: str | None
    vda_node_id: str
    in_handover_zone: bool
    occupied_by: str | None = None  # pallet_id
    reserved_by: str | None = None  # task_id


@dataclass
class PlaceEntry:
    """놓을 상자 표의 한 줄. 세대는 부품 종류별 (§4.7)."""
    part_class: str
    generation: int = 0
    active: bool = False
    bin_id: str = ''
    pallet_id: str = ''
    slot_id: str = ''
    color: str = ''


@dataclass
class ZoneLock:
    """교대 구역 잠금 (§4.6). 허가·반납 규칙은 12/4 이후 lock 모듈에서."""
    zone_id: str
    holder: str = Holder.NONE
    holder_serial: str = ''
    lease_id: str = ''
    granted_ns: int = 0
    lease_until_ns: int = 0
    priority: str = Holder.ARM
    handover_requested: bool = False
    handover_to: str = ''
    waiting: list[str] = field(default_factory=list)


@dataclass
class AgentState:
    """운전 상태 (§4.1)."""
    mode: str = AgentMode.OFF
    auto_recovery: bool = False
    auto_recovery_used: int = 0
    run_id: str = ''


# ---- 읽기 전용 사본 ----

def _stale(last_seen_ns: int | None, now_ns: int, limit_ns: int) -> bool:
    return last_seen_ns is None or now_ns - last_seen_ns > limit_ns


@dataclass
class ArmView:
    """분류 팔 사본: C get_run 응답 (§4.2, EA-01 회신 필드)."""
    active: bool = False
    sort_job_id: str = ''
    run_epoch: int = 0
    purge_required: bool = False
    e_stop_latched: bool = False
    recovery_required: bool = False
    locked: bool = False
    lock_id: int = 0
    lock_cause: str = ''
    auto_recovery_allowed: bool = False
    recovery_attempts: int = 0
    in_handover_zone: bool = False
    holding_part: bool = False
    last_seen_ns: int | None = None

    def is_stale(self, now_ns: int, limit_ns: int) -> bool:
        return _stale(self.last_seen_ns, now_ns, limit_ns)


@dataclass
class AmrView:
    """이동 로봇 사본: VDA 5050 state·connection (§4.3)."""
    serial: str
    connection: str = 'OFFLINE'        # ONLINE | OFFLINE | CONNECTIONBROKEN
    order_id: str = ''
    order_update_id: int = 0
    last_node_id: str = ''
    driving: bool = False
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    localized: bool = False
    soc: float = 0.0                   # 배터리 %
    charging: bool = False
    action_states: dict[str, str] = field(default_factory=dict)  # actionId -> actionStatus
    errors: list[tuple[str, str]] = field(default_factory=list)  # (errorType, errorLevel)
    estop: bool = False
    loads: list[str] = field(default_factory=list)               # loadId = pallet_id
    last_seen_ns: int | None = None

    def is_stale(self, now_ns: int, limit_ns: int) -> bool:
        return _stale(self.last_seen_ns, now_ns, limit_ns)


# ---- 입력 ----

@dataclass(frozen=True)
class CountUpdate:
    """C BinCount 한 건 (EA-03 회신 필드)."""
    bin_id: str
    part_class: str
    count: int
    seq: int
    place_table_generation: int
    stamp_ns: int = 0
    sort_job_id: str = ''
    run_epoch: int = 0


# ---- 세계 상태 ----

@dataclass
class World:
    agent: AgentState
    pallets: dict[str, Pallet]
    slots: dict[str, Slot]
    place_table: dict[str, PlaceEntry]   # part_class -> entry
    thresholds: dict[str, Threshold]     # part_class -> threshold
    zone_locks: dict[str, ZoneLock]
    arm: ArmView = field(default_factory=ArmView)
    amrs: dict[str, AmrView] = field(default_factory=dict)
    near_full_margin: int = 3
    # 개수 seq는 C 실행 관리자 하나가 이어서 센다. 실행(sort_job_id, run_epoch)이 바뀌면 다시 셈.
    count_run_key: tuple[str, int] | None = None
    last_count_seq: int = 0

    def pallet_by_bin(self, bin_id: str) -> Pallet | None:
        for p in self.pallets.values():
            if p.bin.bin_id == bin_id:
                return p
        return None

    def active_pallet(self, part_class: str) -> Pallet | None:
        for p in self.pallets.values():
            if p.part_class == part_class and p.state == PalletState.ACTIVE:
                return p
        return None
