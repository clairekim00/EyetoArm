"""BinCount용 상자별 부품 개수(로봇 실행 설계 §5.3·§9.3, D5·D13; E 요청 EA-03).

ROS 없는 순수 로직이다. C 실행 관리자(sort_manager.py)가 BinCounter 하나를 가지고, 부품이 상자 안에 들어간 것을
확인하면 ``record``를 불러 돌려받은 BinCountRecord를 낸다. 개수와 메시지 ``seq``는 바뀔 때마다 JSON 파일에
저장하고 C를 켤 때 되살리므로, C를 다시 켜거나 실행 번호(epoch)가 바뀌어도 이어진다(A 결정 2026-12-01).
여러 스레드에서 불러도 된다: 목표 콜백과 공급기 타이머가 동시에 부를 수 있다.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import os
from pathlib import Path
import tempfile
from threading import Lock


FILE_FORMAT = "eyetoarm.bin_count"
FILE_VERSION = 1

# 놓을 상자 표가 없는 동안 bin_id로 쓰는 상자 모델 이름(설계 §5.3·§9.3, 모델 SDF).
DEFAULT_BIN_IDS = {
    "BOLT_A": "sort_bin_bolt_a",
    "BOLT_B": "sort_bin_bolt_b",
    "NUT": "sort_bin_nut",
}
PART_CLASSES = tuple(DEFAULT_BIN_IDS)

UINT32_MAX = 2 ** 32 - 1
INT64_MAX = 2 ** 63 - 1     # BinCount의 seq·세대는 int64(A 결정 2026-12-01). 0 이상만 씀


class BinCountError(ValueError):
    """모르는 부품 종류이거나 범위를 벗어난 상자 지정."""


@dataclass(frozen=True)
class BinCountRecord:
    """BinCount 메시지 하나의 내용(필드 이름은 eyetoarm_interfaces/msg/BinCount.msg와 같음)."""

    bin_id: str
    part_class: str
    count: int
    seq: int
    place_table_generation: int
    stamp_ns: int
    sort_job_id: str
    run_epoch: int


@dataclass
class _BinState:
    bin_id: str
    place_table_generation: int
    count: int


@dataclass(frozen=True)
class LoadReport:
    """시작할 때 저장 파일을 읽은 결과. ``status``는 RESTORED, MISSING, CORRUPT 중 하나다. ``detail``은
    MISSING·CORRUPT의 이유이고, ``moved_to``는 깨진 파일을 옮겨 둔 곳이다(옮기지 못했으면 None)."""

    status: str
    detail: str = ""
    moved_to: Path | None = None


def _is_uint(value, limit):
    """bool이 아닌 int이고 0..limit 안이면 참."""
    return isinstance(value, int) and not isinstance(value, bool) and 0 <= value <= limit


def _default_bins():
    """놓을 상자 표가 없을 때의 상자: 상자 모델 이름, 세대 0, 개수 0."""
    return {part: _BinState(bin_id, 0, 0) for part, bin_id in DEFAULT_BIN_IDS.items()}


def _reject_constant(name):
    """json parse_constant 훅: 파일에 NaN·Infinity가 있으면 늘 잘못이다."""
    raise ValueError(f"non-finite number {name}")


def parse_state(text):
    """저장된 JSON 글을 (seq, bins)로 읽는다. 올바른 파일이 아니면(형식·버전이 다름, 부품 종류가 모르는 것이거나
    빠짐, 개수가 범위 밖) 이유를 담아 ValueError를 낸다."""
    data = json.loads(text, parse_constant=_reject_constant)
    if not isinstance(data, dict) or data.get("format") != FILE_FORMAT or data.get("version") != FILE_VERSION:
        raise ValueError("not a bin count file of this version")
    seq = data.get("seq")
    if not _is_uint(seq, INT64_MAX):
        raise ValueError(f"bad seq {seq!r}")
    saved = data.get("bins")
    if not isinstance(saved, dict) or set(saved) != set(PART_CLASSES):
        raise ValueError(f"bins must hold exactly {list(PART_CLASSES)}")
    bins = {}
    for part, entry in saved.items():
        if not isinstance(entry, dict) or set(entry) != {"bin_id", "place_table_generation", "count"}:
            raise ValueError(f"bad entry for {part}")
        if not isinstance(entry["bin_id"], str) or not entry["bin_id"]:
            raise ValueError(f"bad bin_id for {part}")
        if not _is_uint(entry["place_table_generation"], INT64_MAX) or not _is_uint(entry["count"], UINT32_MAX):
            raise ValueError(f"bad generation or count for {part}")
        bins[part] = _BinState(entry["bin_id"], entry["place_table_generation"], entry["count"])
    return seq, bins


def apply_assignment(state, bin_id, generation):
    """설계 §9.3 규칙(D5·D13): 놓을 상자 표가 이 부품 종류에 다른 상자나 다른 세대를 주면 그 상자는 0부터
    센다. 같은 상자·같은 세대면 이어서 센다. (새 상태, 0으로 되돌렸는지)를 돌려준다."""
    if state.bin_id == bin_id and state.place_table_generation == generation:
        return state, False
    return _BinState(bin_id, generation, 0), True


class BinCounter:
    """C 실행 관리자 안에서 상자별 개수와 BinCount seq를 가지는 곳.

    모든 메서드가 잠금 하나를 잡으므로 목표 스레드와 공급기 타이머가 같은 seq를 받는 일은 없다. 바뀔 때마다
    기록을 돌려주기 전에 저장한다. 저장이 실패해도 메모리 상태는 이미 바뀌었으므로(부품은 실제로 도착함)
    부르는 쪽이 그 실패를 기록하고 그래도 메시지를 낼 수 있다.
    """

    def __init__(self, path):
        self.path = Path(path).expanduser().resolve()
        self._lock = Lock()
        self._seq = 0
        self._bins = _default_bins()
        self.load_report = self._load()

    def _load(self):
        """개수와 seq를 되살린다. 파일이 없거나 깨졌으면 0부터 시작한다. 깨진 파일은 다음 저장이 덮어쓰지
        않도록 옆으로 옮긴다(``<이름>.corrupt-<n>``). 조용히 넘어가지 않는다: 무엇이었는지 보고에 담는다."""
        try:
            text = self.path.read_text(encoding="utf-8")
        except FileNotFoundError:
            return LoadReport("MISSING", f"no file at {self.path}")
        except (OSError, UnicodeDecodeError) as exc:
            return self._corrupt(f"{type(exc).__name__}: {exc}")
        try:
            seq, bins = parse_state(text)
        except ValueError as exc:   # json.JSONDecodeError도 ValueError다
            return self._corrupt(f"{type(exc).__name__}: {exc}")
        self._seq, self._bins = seq, bins
        return LoadReport("RESTORED", f"seq={seq} " + " ".join(f"{p}={b.count}" for p, b in bins.items()))

    def _corrupt(self, detail):
        """깨진 파일을 새 이름으로 남긴다. 옮기지 못하면 그 자리에 남는다(나중에 덮어써짐)."""
        for index in range(1, 1000):
            target = self.path.with_name(f"{self.path.name}.corrupt-{index}")
            if target.exists():
                continue
            try:
                os.replace(self.path, target)
            except OSError as exc:
                return LoadReport("CORRUPT", f"{detail}; not moved aside: {type(exc).__name__}: {exc}")
            return LoadReport("CORRUPT", detail, target)
        return LoadReport("CORRUPT", f"{detail}; not moved aside: too many corrupt copies")

    def _snapshot_text(self):
        bins = {part: {"bin_id": b.bin_id, "place_table_generation": b.place_table_generation, "count": b.count}
                for part, b in self._bins.items()}
        return json.dumps({"format": FILE_FORMAT, "version": FILE_VERSION, "seq": self._seq, "bins": bins},
                          ensure_ascii=False, indent=1, sort_keys=True) + "\n"

    def _save(self):
        """한 번에 바뀌는 쓰기: 같은 폴더의 임시 파일에 쓰고 fsync한 뒤 옛 파일 위로 이름을 바꾼다."""
        self.path.parent.mkdir(parents=True, exist_ok=True)
        descriptor, temporary = tempfile.mkstemp(prefix=f".{self.path.name}.", suffix=".tmp", dir=self.path.parent)
        replaced = False
        try:
            with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
                stream.write(self._snapshot_text())
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, self.path)
            replaced = True
        finally:
            if not replaced:
                # 정리만 한다: 임시 파일은 우리가 만든 것이고 쓰기가 실패하면 쓸모가 없다. 쓰기 오류
                # 자체는 그대로 올라간다.
                try:
                    os.unlink(temporary)
                except OSError:
                    pass

    def _check_part(self, part_class):
        if part_class not in self._bins:
            raise BinCountError(f"unknown part_class {part_class!r}")

    def _next_record(self, part_class, stamp_ns, sort_job_id, run_epoch):
        self._seq += 1
        state = self._bins[part_class]
        return BinCountRecord(state.bin_id, part_class, state.count, self._seq, state.place_table_generation,
                              int(stamp_ns), sort_job_id, int(run_epoch))

    def record(self, part_class, stamp_ns, sort_job_id, run_epoch, bin_id=None):
        """``part_class``의 상자에 부품 하나가 들어간 것을 확인함: 개수 +1, seq +1, 저장. 기록과 저장 오류
        (저장됐으면 None)를 돌려준다. 저장이 실패해도 메모리 상태는 이 부품을 센다.

        ``bin_id``(#534): 실행기가 판정한 상자 이름(파레트 판의 P1-A 등). 지금 이 종류에 매긴 상자와 다르면
        ``apply_assignment``와 같은 규칙으로(세대는 그대로) 그 상자로 바꾸고 0부터 센다. None이면 지금 상자."""
        if bin_id is not None and (not isinstance(bin_id, str) or not bin_id):
            raise BinCountError(f"bad bin_id {bin_id!r}")
        with self._lock:
            self._check_part(part_class)
            if bin_id is not None:
                current = self._bins[part_class]
                self._bins[part_class], _ = apply_assignment(current, bin_id, current.place_table_generation)
            state = self._bins[part_class]
            if state.count >= UINT32_MAX:
                raise BinCountError(f"count of {part_class} is at the uint32 limit")
            if self._seq >= INT64_MAX:
                raise BinCountError("seq is at the int64 limit")
            state.count += 1
            record = self._next_record(part_class, stamp_ns, sort_job_id, run_epoch)
            return record, self._try_save()

    def assign(self, part_class, bin_id, generation):
        """부품 종류 하나에 대한 놓을 상자 표 입력(아직 E의 PlaceTable과 잇지 않음). 다른 상자나 다른 세대면
        그 상자 개수를 0부터 다시 센다(``apply_assignment``). (0으로 되돌렸는지, 저장 오류)를 돌려준다."""
        if not isinstance(bin_id, str) or not bin_id or not _is_uint(generation, INT64_MAX):
            raise BinCountError(f"bad assignment bin_id={bin_id!r} generation={generation!r}")
        with self._lock:
            self._check_part(part_class)
            self._bins[part_class], reset = apply_assignment(self._bins[part_class], bin_id, generation)
            return reset, (self._try_save() if reset else None)

    def reset_count(self, part_class, stamp_ns, sort_job_id, run_epoch):
        """「개수 0으로 되돌리기」(12/2 회의 안건 7 너트 안 N3·21, 서비스 연결은 12/2 뒤): ``part_class``의
        상자를 0으로 둔다. seq는 그래도 1 늘어나므로 돌려주는 기록(개수 0)은 앞선 모든 메시지보다 새것이다.
        (기록, 저장 오류)를 돌려준다."""
        with self._lock:
            self._check_part(part_class)
            if self._seq >= INT64_MAX:
                raise BinCountError("seq is at the int64 limit")
            self._bins[part_class].count = 0
            record = self._next_record(part_class, stamp_ns, sort_job_id, run_epoch)
            return record, self._try_save()

    def _try_save(self):
        try:
            self._save()
        except OSError as exc:
            return exc
        return None

    def counts(self):
        """로그·시험용 (seq, {part_class: (bin_id, 세대, 개수)}) 사본."""
        with self._lock:
            return self._seq, {p: (b.bin_id, b.place_table_generation, b.count) for p, b in self._bins.items()}


__all__ = ["BinCounter", "BinCountError", "BinCountRecord", "DEFAULT_BIN_IDS", "LoadReport", "PART_CLASSES",
           "apply_assignment", "parse_state"]
