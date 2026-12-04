"""E 사건 기록(jsonl)에서 물류 연동 평가 지표를 뽑는다 (계획 §10.6, E 상세설계 §10, 작업계획 12/15).

    ros2 run central_agent eval_report outputs/central_agent/logs/           # 폴더(아래 *.jsonl 모두)
    ros2 run central_agent eval_report a.jsonl b.jsonl --md report.md --json report.json

시간 기준(계획 §10.6): 로봇 동작(지시 → 완료, 복구, 충전 대기, 분류 멈춤)은 시뮬 초가 기본이고 같은 줄에
실제 초와 그때 배율을 함께 적는다. 분류 처리량은 실제 초(분당 개수)로 잰다.

E 기록으로 내는 지표: 운반 성공률, 지시 → 운반 완료 시간, 복구 성공률(E가 판단·기록한 것), 충전 대기 지연,
파레트 교체 중 분류 멈춘 시간(HOLD), 개수 반영 처리량·이상 사건. 도킹 오차·배터리 부족 실패 수·Gazebo 파레트
최종 자세는 다른 기능(인식·주행, 로봇 실행)의 기록으로 잰다.
"""

from __future__ import annotations

import argparse
import json
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path

from central_agent.eventlog import read

SENT = ('DISPATCHED', 'RUNNING')
WAITING = ('CHARGING', 'LOW_BATTERY')


def load(paths: list[str | Path]) -> list[dict]:
    """파일·폴더(아래 *.jsonl 모두)를 읽어 파일 이름을 붙인 줄 목록으로. 파일·줄 순서 유지."""
    files: list[Path] = []
    for p in map(Path, paths):
        files += sorted(p.rglob('*.jsonl')) if p.is_dir() else [p]
    rows = []
    for f in files:
        for r in read(f):
            r['_file'] = str(f)
            rows.append(r)
    return rows


def _stats(xs: list[float]) -> dict:
    if not xs:
        return {'n': 0, 'median': None, 'max': None, 'mean': None}
    return {'n': len(xs), 'median': round(statistics.median(xs), 3), 'max': round(max(xs), 3),
            'mean': round(statistics.fmean(xs), 3)}


def _rate(ok: int, n: int) -> float | None:
    return round(ok / n, 4) if n else None


def _key(r: dict, task_id: str | None = None) -> tuple:
    return (r['_file'], r.get('run_id', ''), task_id or r.get('task_id', ''))


def transport(rows: list[dict]) -> dict:
    """운반 성공률(시도 = order 한 번)과 지시 → 완료 시간(MOVE_PALLET)."""
    tries: set[tuple] = set()
    sent_wall: dict[tuple, float] = {}
    ok, fails, sim_s, wall_s, rtf = 0, Counter(), [], [], []
    for r in rows:
        if r['event'] != 'task' or r.get('kind') != 'MOVE_PALLET':
            continue
        k = _key(r) + (r.get('attempts', 0),)
        if r['state'] in SENT:
            tries.add(k)
            sent_wall.setdefault(k, r['wall_time'])
        elif r['state'] == 'SUCCEEDED':
            tries.add(k)
            ok += 1
            if r.get('dispatched_ns'):
                sim_s.append((r['sim_time_ns'] - r['dispatched_ns']) / 1e9)
            if k in sent_wall:
                wall_s.append(r['wall_time'] - sent_wall[k])
            if r.get('rtf'):
                rtf.append(r['rtf'])
        elif r['state'] == 'FAILED':
            tries.add(k)
            fails[r.get('reason') or '?'] += 1
    return {'attempts': len(tries), 'succeeded': ok, 'failed': sum(fails.values()),
            'success_rate': _rate(ok, len(tries)), 'fail_reasons': dict(fails),
            'order_to_done_sim_s': _stats(sim_s), 'order_to_done_wall_s': _stats(wall_s),
            'rtf_mean': round(statistics.fmean(rtf), 3) if rtf else None}


def recovery(rows: list[dict]) -> dict:
    """복구 성공률. 이동 로봇: 자동 재시도·사용자 RETRY 뒤 그 작업이 끝까지 갔는지와 복구 시간.
    분류 팔: E가 시작한 ~/recover_run의 결과(풀림 여부)."""
    out = {'amr_auto': {'tried': 0, 'ok': 0, 'times_sim_s': []},
           'amr_user': {'tried': 0, 'ok': 0, 'times_sim_s': []},
           'arm_auto': {'tried': 0, 'ok': 0, 'causes': Counter()},
           'to_user': Counter()}
    open_: dict[tuple, tuple[str, int]] = {}         # 작업 → (종류, 시작 sim)
    for r in rows:
        ev = r['event']
        if ev == 'recovery' and r.get('side') == 'AMR' and r.get('phase') == 'start':
            open_[_key(r, r['target'])] = ('amr_auto', r['sim_time_ns'])
            out['amr_auto']['tried'] += 1
        elif ev == 'recovery' and r.get('phase') == 'to_user':
            out['to_user'][f"{r.get('side')}:{r.get('why') or r.get('reason')}"] += 1
        elif ev == 'command' and r.get('command') == 'RETRY' and r.get('accepted'):
            open_[_key(r)] = ('amr_user', r['sim_time_ns'])
            out['amr_user']['tried'] += 1
        elif ev == 'recovery' and r.get('side') == 'ARM' and r.get('phase') == 'start':
            out['arm_auto']['tried'] += 1
            out['arm_auto']['causes'][r.get('reason') or '?'] += 1
        elif ev == 'recovery' and r.get('side') == 'ARM' and r.get('phase') == 'result':
            out['arm_auto']['ok'] += int(bool(r.get('accepted')))
        elif ev == 'task' and _key(r) in open_ and r['state'] in ('SUCCEEDED', 'FAILED',
                                                                  'CANCELED'):
            kind, t0 = open_.pop(_key(r))
            if r['state'] == 'SUCCEEDED':
                out[kind]['ok'] += 1
                out[kind]['times_sim_s'].append((r['sim_time_ns'] - t0) / 1e9)
    res = {}
    for kind in ('amr_auto', 'amr_user', 'arm_auto'):
        d = out[kind]
        res[kind] = {'tried': d['tried'], 'ok': d['ok'], 'success_rate': _rate(d['ok'], d['tried'])}
        if 'times_sim_s' in d:
            res[kind]['time_sim_s'] = _stats(d['times_sim_s'])
        else:
            res[kind]['causes'] = dict(d['causes'])
    res['to_user'] = dict(out['to_user'])
    return res


def _end_ns(rows: list[dict], f: str) -> int:
    return max(r['sim_time_ns'] for r in rows if r['_file'] == f)


def charge_wait(rows: list[dict]) -> dict:
    """충전 대기 지연: 로봇이 충전 중·배터리 낮음인데 기다리는 작업이 있던 시간(robot 사건 사이).

    robot 줄은 이용 가능 상태가 바뀔 때만 남으므로, 그 사이 기다리는 작업 수는 바뀐 순간 값으로 본다(어림).
    """
    last: dict[tuple, dict] = {}
    spans: list[float] = []
    for r in rows + [{'event': '_end'}]:
        if r['event'] == '_end':
            for (f, _s), prev in last.items():
                if prev['state'] in WAITING and prev.get('pending', 0) > 0:
                    spans.append((_end_ns(rows, f) - prev['sim_time_ns']) / 1e9)
            break
        if r['event'] != 'robot':
            continue
        k = (r['_file'], r['serial'])
        prev = last.get(k)
        if prev is not None and prev['state'] in WAITING and prev.get('pending', 0) > 0:
            spans.append((r['sim_time_ns'] - prev['sim_time_ns']) / 1e9)
        last[k] = r
    return {'episodes': len(spans), 'total_sim_s': round(sum(spans), 3), 'sim_s': _stats(spans)}


def sort_hold(rows: list[dict]) -> dict:
    """파레트 교체 중 분류 멈춘 시간: 종류별 SET_SORT_PLAN HOLD → PLACE(끝날 때 HOLD면 끝까지)."""
    start: dict[tuple, dict] = {}
    per: dict[str, list[tuple[float, float]]] = defaultdict(list)
    for r in rows:
        if r['event'] != 'decision' or r.get('kind') != 'SET_SORT_PLAN':
            continue
        k = (r['_file'], r['part_class'])
        if r['value'] == 'HOLD':
            start.setdefault(k, r)
        elif r['value'] == 'PLACE' and k in start:
            s = start.pop(k)
            per[r['part_class']].append(((r['sim_time_ns'] - s['sim_time_ns']) / 1e9,
                                         r['wall_time'] - s['wall_time']))
    still = sorted({pc for (_f, pc) in start})
    for (f, pc), s in start.items():
        end = max((r for r in rows if r['_file'] == f), key=lambda r: r['sim_time_ns'])
        per[pc].append(((end['sim_time_ns'] - s['sim_time_ns']) / 1e9,
                        end['wall_time'] - s['wall_time']))
    return {pc: {'holds': len(v), 'total_sim_s': round(sum(x for x, _ in v), 3),
                 'total_wall_s': round(sum(y for _, y in v), 3)} for pc, v in sorted(per.items())} \
        | ({'_open_at_end': still} if still else {})


def throughput(rows: list[dict]) -> dict:
    """개수 반영 처리량(실제 초 기준, 종류별 분당 개수)과 이상 사건."""
    by: dict[tuple[str, str], list[float]] = defaultdict(list)     # (종류, 파일) → 시각
    anomalies: Counter = Counter()
    for r in rows:
        if r['event'] != 'count':
            continue
        if r.get('applied'):
            by[(r['part_class'], r['_file'])].append(r['wall_time'])
        else:
            anomalies[r.get('reason') or '?'] += 1
    out = {}
    for pc in sorted({pc for pc, _f in by}):
        runs = [ts for (c, _f), ts in by.items() if c == pc]     # 파일 사이 빈 시간은 빼고 더함
        n, span = sum(len(ts) for ts in runs), sum(max(ts) - min(ts) for ts in runs)
        gaps = sum(len(ts) - 1 for ts in runs)
        out[pc] = {'applied': n, 'wall_s': round(span, 3),
                   'per_min': round(gaps / span * 60, 3) if span > 0 else None}
    return {'by_class': out, 'anomalies': dict(anomalies)}


def aggregate(rows: list[dict]) -> dict:
    runs = sorted({r['run_id'] for r in rows if r.get('run_id')})
    return {'files': len({r['_file'] for r in rows}), 'runs': runs, 'rows': len(rows),
            'transport': transport(rows), 'recovery': recovery(rows),
            'charge_wait': charge_wait(rows), 'sort_hold': sort_hold(rows),
            'throughput': throughput(rows)}


def _fmt(x, unit: str = '') -> str:
    if x is None:
        return '-'
    if isinstance(x, float):
        return f'{x:.1%}' if unit == '%' else f'{x:.1f}{unit}'
    return f'{x}{unit}'


def upper_bound_note(ok: int, n: int) -> str:
    """계획 §10.6 횟수 규칙: n번 모두 성공이어도 실패율 95 % 상한은 약 3/n."""
    if n and ok == n:
        return f'모두 성공이어도 실패율 95 % 상한 약 {3 / n:.0%}(3/n)'
    return ''


def render_markdown(rep: dict) -> str:
    t, rc = rep['transport'], rep['recovery']
    sim, wall = t['order_to_done_sim_s'], t['order_to_done_wall_s']
    lines = [
        '# 물류 연동 평가 (E 기록 취합, 계획 §10.6)', '',
        f"기록 파일 {rep['files']}개, 실행 {len(rep['runs'])}개({', '.join(rep['runs']) or '-'}), "
        f"줄 {rep['rows']}개.", '',
        '| 지표 | 값 | 비고 |', '|---|---|---|',
        f"| 운반 성공률 | {_fmt(t['success_rate'], '%')} ({t['succeeded']}/{t['attempts']}) | "
        f"실패 이유 {t['fail_reasons'] or '-'}. 시도 = order 한 번(재시도는 따로 셈)"
        f"{'. ' + upper_bound_note(t['succeeded'], t['attempts']) if upper_bound_note(t['succeeded'], t['attempts']) else ''} |",
        f"| 지시 → 운반 완료 시간 | 중앙값 {_fmt(sim['median'], ' s')} · 최대 {_fmt(sim['max'], ' s')} "
        f"(시뮬, n={sim['n']}) | 실제 중앙값 {_fmt(wall['median'], ' s')} · 최대 "
        f"{_fmt(wall['max'], ' s')}, 배율 평균 {_fmt(t['rtf_mean'])} |",
    ]
    names = {'amr_auto': '복구: 이동 로봇 자동 재시도', 'amr_user': '복구: 이동 로봇 사용자 RETRY',
             'arm_auto': '복구: 분류 팔 자동(E 시작)'}
    for kind, name in names.items():
        d = rc[kind]
        extra = (f"복구 시간 중앙값 {_fmt(d['time_sim_s']['median'], ' s')}(시뮬)"
                 if 'time_sim_s' in d else f"원인 {d['causes'] or '-'}")
        lines.append(f"| {name} | {_fmt(d['success_rate'], '%')} ({d['ok']}/{d['tried']}) | {extra} |")
    lines.append(f"| 사용자에게 넘긴 것 | {sum(rc['to_user'].values())}건 | {rc['to_user'] or '-'} |")
    cw = rep['charge_wait']
    lines.append(f"| 충전 대기 지연 | {cw['episodes']}번 · 합 {_fmt(cw['total_sim_s'], ' s')}(시뮬) | "
                 f"충전 중·배터리 낮음인데 기다리는 작업이 있던 시간(어림) |")
    for pc, d in rep['sort_hold'].items():
        if pc.startswith('_'):
            continue
        lines.append(f"| 교체 중 분류 멈춤({pc}) | {d['holds']}번 · 합 {_fmt(d['total_sim_s'], ' s')}"
                     f"(시뮬) | 실제 {_fmt(d['total_wall_s'], ' s')} |")
    if rep['sort_hold'].get('_open_at_end'):
        lines.append(f"| 끝날 때 HOLD | {', '.join(rep['sort_hold']['_open_at_end'])} | "
                     f"기록 끝까지 센 값 |")
    for pc, d in rep['throughput']['by_class'].items():
        lines.append(f"| 개수 반영({pc}) | {d['applied']}개 · 분당 {_fmt(d['per_min'])} | "
                     f"실제 {_fmt(d['wall_s'], ' s')} 동안 |")
    lines.append(f"| 개수 이상 사건 | {sum(rep['throughput']['anomalies'].values())}건 | "
                 f"{rep['throughput']['anomalies'] or '-'} |")
    lines += ['', '도킹 오차·배터리 부족 실패 수·파레트 최종 자세는 다른 기능의 기록으로 잽니다(계획 §10.6).']
    return '\n'.join(lines) + '\n'


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('paths', nargs='+', help='jsonl 파일 또는 폴더')
    ap.add_argument('--md', help='Markdown 표를 쓸 파일')
    ap.add_argument('--json', help='숫자 전부를 쓸 JSON 파일')
    a = ap.parse_args(argv)
    rows = load(a.paths)
    if not rows:
        print('기록이 없음', file=sys.stderr)
        return 1
    rep = aggregate(rows)
    md = render_markdown(rep)
    print(md)
    if a.md:
        Path(a.md).write_text(md, encoding='utf-8')
    if a.json:
        Path(a.json).write_text(json.dumps(rep, ensure_ascii=False, indent=1), encoding='utf-8')
    return 0


if __name__ == '__main__':
    sys.exit(main())
