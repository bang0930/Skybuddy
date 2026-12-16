#!/usr/bin/env python3
"""판정 도구가 끝나기 전에 실행을 꺼서 자동 판정이 '실패'로 남았거나 판정 기록이 없는 run_live 실행을,
같은 판정 기준(mission_check.py)으로 전체 기록에서 다시 판정한다.

  python3 ~/skybuddy/rejudge.py live_20261201_170531 live_20261201_172221

- 시나리오: demos.jsonl 기록이 있으면 그 이름, 없으면 장애 기록(fault-events)으로 정한다
  (battery -> 배터리 부족, link -> 통신 두절, stall -> 웨이포인트 미도달, 장애 없음 -> 정상 운용)
- 시작 시각: demos.jsonl 의 since, 없으면 첫 계획 수락 1초 전. 끝은 두지 않는다 (전체 기록).
- 결과는 그 기록 폴더의 demos_rejudged.jsonl 에 남는다. demos.jsonl 원본은 그대로 둔다.
  kpi_report.py 는 같은 시나리오·시작 시각의 판정을 이 재판정으로 바꿔 쓰고, 보고서에 '재판정'으로 표시한다.
"""
import argparse
import json
import os
import sys
from datetime import datetime, timezone

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import mission_check as mc  # noqa: E402

LOG_DIR = os.path.expanduser("~/skybuddy/logs")
KIND_TO_SCENARIO = {"battery": "battery", "link": "link", "stall": "timeout"}


def ts(value):
    if isinstance(value, (int, float)):
        return float(value)
    try:
        return datetime.fromisoformat(str(value).replace("Z", "+00:00")).timestamp()
    except ValueError:
        return None


def read_jsonl(path):
    rows = []
    if os.path.exists(path):
        with open(path, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    rows.append(json.loads(line))
                except json.JSONDecodeError:
                    pass
    return rows


def guess(run_dir):
    """(시나리오, 시작 시각, 정한 근거)."""
    demos = [d for d in read_jsonl(os.path.join(run_dir, "demos.jsonl"))
             if d.get("scenario") and ts(d.get("since")) is not None]
    if demos:
        return demos[-1]["scenario"], ts(demos[-1]["since"]), "demos.jsonl"
    events = read_jsonl(os.path.join(run_dir, "mission-events.jsonl"))
    plans = [t for t in (ts(e.get("logged_at")) for e in events if e.get("event") == "plan_accepted") if t]
    if not plans:
        return None, None, "계획 수락 기록이 없다"
    kinds = {f.get("kind") for f in read_jsonl(os.path.join(run_dir, "fault-events.jsonl"))
             if f.get("event") == "fault_started"}
    names = {KIND_TO_SCENARIO[k] for k in kinds if k in KIND_TO_SCENARIO}
    if len(names) > 1:
        return None, None, "장애 종류가 여럿이다 (%s)" % ", ".join(sorted(kinds))
    name = names.pop() if names else "normal"
    return name, min(plans) - 1.0, "장애 기록 (%s)" % (", ".join(sorted(k for k in kinds if k)) or "없음")


def main():
    ap = argparse.ArgumentParser(description="꺼진 판정을 전체 기록으로 다시 판정 (mission_check.py 와 같은 기준)")
    ap.add_argument("runs", nargs="+", help="live_* 기록 폴더 이름 또는 경로")
    args = ap.parse_args()
    for r in args.runs:
        run_dir = r if os.path.isdir(r) else os.path.join(LOG_DIR, r)
        name_dir = os.path.basename(os.path.normpath(run_dir))
        events_path = os.path.join(run_dir, "mission-events.jsonl")
        if not os.path.exists(events_path):
            print("!! %s: 이벤트 기록이 없다" % name_dir)
            continue
        name, since, why = guess(run_dir)
        if name is None:
            print("!! %s: 시나리오를 정하지 못했다 (%s)" % (name_dir, why))
            continue
        print("=== %s: %s 다시 판정 (시나리오 근거: %s) ===" % (name_dir, name, why))
        ok = mc.check_scenario(events_path, name, since=since)
        last = max([t for t in (ts(e.get("logged_at")) for e in read_jsonl(events_path)) if t] or [since])
        rec = {"scenario": name, "since": since, "until": last + 1.0, "passed": bool(ok), "rejudged": True,
               "note": "전체 기록 재판정 (mission_check.py 같은 기준)",
               "logged_at": datetime.now(timezone.utc).isoformat()}
        with open(os.path.join(run_dir, "demos_rejudged.jsonl"), "a", encoding="utf-8") as f:
            f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        print("-> %s (demos_rejudged.jsonl 에 남김)\n" % ("통과" if ok else "실패"))


if __name__ == "__main__":
    main()
