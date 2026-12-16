#!/usr/bin/env python3
"""실행 기록(logs/live_*, logs/base_*)으로 계획서 KPI 를 계산한다. 새 비행은 필요 없다.

  python3 ~/skybuddy/kpi_report.py --selftest     가짜 기록으로 계산식 점검 (SITL 불필요, 먼저 한 번)
  python3 ~/skybuddy/kpi_report.py                기록 전부 -> ~/skybuddy/kpi/
  python3 ~/skybuddy/kpi_report.py --runs live_20261117_222017 base_20261201_101500
  python3 ~/skybuddy/kpi_report.py --setup 2026-11-18b   전후 비교에 쓸 설정 (기본: 전후 기록이 다 있는 가장 최근 설정)

기록 종류
  live_*  적용 후(통합 지휘): run_live.sh. LLM 계획 + 미들웨어의 감지·귀환·재배정
  base_*  적용 전(개별 운용): baseline.sh. 드론마다 따로 짠 스크립트, 같은 경로·같은 장애, 대응 없음

결과 (~/skybuddy/kpi/)
  kpi_report.md         사람이 읽는 표: 전후 비교, 시나리오별 요약, 위치 정확도, 데이터 품질, 실행별 상세, 계산 방법
  kpi_compare.csv       전후 비교 (시나리오 x 적용 전/후)
  kpi_tasks.csv         작업(드론 1대 x 섹터 1개)마다 한 줄
  kpi_episodes.csv      시나리오 실행마다 한 줄
  kpi_position.csv      실행 x 드론마다 위치 오차 (AirSim 참값 기록 airsim_truth.jsonl 이 있는 실행만)
  kpi_data_quality.csv  실행 x 드론마다 한 줄

계획서 KPI 와의 대응
  임무 수행 시간       계획 수락 -> 첫 명령 -> 이륙 완료 -> 수색 -> 착륙 (구간별)
  명령 실행 성공 여부  작업별 명령 수·성공·실패 코드
  탐색 구역 커버리지   계획 폭: 실제 비행 궤적을 계획 폭(드론 설정 swath_width_m)으로 넓힌 띠 / 섹터 면적
                       카메라(참고): 실제 높이에서 아래 카메라가 찍는 사각형 / 섹터 면적
  중복 탐색 여부       같은 섹터를 여러 작업이 함께 지난 면적, 서로 다른 드론이 같은 땅을 지난 면적
  상태 데이터 누락     필드별 빈 값 비율, 샘플 간격, 3초(미들웨어가 끊김으로 보는 시간)를 넘는 공백
  수집 정확성          미들웨어가 받은 위치와 AirSim 참값 위치의 수평·수직 오차, 추정 지연
  장애 대응            장애 발생 -> 미들웨어 감지 -> 착륙 -> 재배정 계획 -> 섹터 수색 완료
  통합 지휘 효과       같은 경로·같은 장애에서 적용 전과 적용 후 비교

카메라 촬영 사각형 (5주차 실측 AirSim 아래 카메라: 수평 화각 89.9도, 256x144, 바로 아래, 이미지 가로 = 기체 좌우)
  좌우 폭 = 2 x 지면 위 높이 x tan(89.9/2)  (지면 위 30m 에서 약 60m), 앞뒤 길이 = 좌우 폭 x 144/256
  지면 위 높이 = 홈 기준 고도 - 그 위치의 지면·물체 윗면 높이(map_probe 25m 격자, 홈 기준)
  기수 방향은 텔레메트리 heading_deg 를 쓴다 (두 기체 모두 WP_YAW_BEHAVIOR 0 이라 비행 중 거의 일정).
"""
import argparse
import bisect
import csv
import glob
import json
import math
import os
import re
import shutil
import sys
import tempfile
from datetime import datetime, timezone

try:
    from shapely.geometry import LineString, Polygon
    from shapely.ops import unary_union
except ImportError:
    sys.exit("shapely 가 없다: python3 -m pip install --user shapely  (미들웨어를 돌리는 python3 에는 이미 있다)")

HERE = os.path.dirname(os.path.abspath(__file__))
# 개발 환경(평면 구조, ~/skybuddy)과 팀 저장소(services/simulation/scripts) 어느 쪽에서도 돈다.
BASE = HERE if os.path.exists(os.path.join(HERE, "kpi_mission.py")) else os.path.dirname(HERE)
LOG_DIR = os.path.expanduser("~/skybuddy/logs")
OUT_DIR = os.path.expanduser("~/skybuddy/kpi")
MISSION_FILE = os.path.join(BASE, "scenarios", "missions", "mission-101.json")
DRONES_FILE = os.path.join(BASE, "scenarios", "drones.sitl.json")
HOME = (-35.363261, 149.16523)   # SITL 홈 = AirSim 원점 (map_probe origin 과 같다)

M_PER_DEG = 111320.0             # 미들웨어 coverage.py·make_sections.py 와 같은 값
HFOV_DEG = 89.9
ASPECT = 144.0 / 256.0
MIN_AGL_M = 2.0                  # 이보다 낮으면(지상, 이륙 직후) 촬영 영역으로 치지 않는다
SAMPLE_STEP_S = 0.5              # 촬영 사각형은 0.5초마다 하나 (텔레메트리 약 4Hz)
GAP_LIMIT_S = 3.0                # 미들웨어 telemetry_timeout_s: 이보다 길게 샘플이 없으면 disconnected
DEFAULT_SWATH_M = 60.0           # 드론 설정에 swath_width_m 이 없을 때 (미들웨어 경로 생성기가 줄 간격을 정하는 폭)
FLAT_CAP = 2                     # shapely buffer 끝 모양 = 평평 (shapely 1.8·2.x 모두 정수 2)
LANDED_ALT_M = 1.0               # 텔레메트리 착륙 판단: 홈 기준 1m 아래 + 수직 속도 0.5m/s 아래가 두 샘플 연속
LANDED_VZ = 0.5
TRUTH_SPAN_S = 1.0               # AirSim 참값(미니맵이 약 3Hz 로 읽음)은 앞뒤 샘플 간격이 이보다 짧을 때만 보간
STILL_SPEED = 0.5                # 수평 속도가 이보다 느리면 '정지 중'
MOVING_SPEED = 3.0               # 지연 추정에 쓰는 '이동 중'
LAG_GRID = (-0.5, 1.5, 0.05)     # 지연 추정 범위·간격(초)
SECTOR_NAMES = {"sector-0-0": "남", "sector-0-1": "동", "sector-1-0": "서", "sector-1-1": "북"}
SCENARIO_NAMES = {"normal": "정상 운용", "link": "통신 두절", "battery": "배터리 부족",
                  "timeout": "웨이포인트 미도달", "say": "자연어 명령"}
SCENARIO_ORDER = ["normal", "link", "battery", "timeout", "say"]
COMPARE_ORDER = ["normal", "battery", "timeout", "link"]
MODE_NAMES = {"before": "적용 전(개별 운용)", "after": "적용 후(통합 지휘)"}
MODE_SHORT = {"before": "적용 전", "after": "적용 후"}
FIELDS = ["lat", "lon", "relative_alt_m", "vx", "vy", "vz", "heading_deg", "gps_fix_type",
          "satellites_visible", "gps_eph", "battery_voltage_v", "battery_remaining_pct",
          "vibration_x", "vibration_y", "vibration_z", "clipping", "link_quality_pct"]
DDS_MISSING = {"vibration_x", "vibration_y", "vibration_z", "clipping", "satellites_visible"}
# AP_DDS(ArduPilot 4.7.1)는 GPS 가 정상(healthy) 판정일 때만 NavSatFix(/ap/navsat)를 보낸다 (AP_DDS_Client.cpp).
# AirSim GPS 는 그 판정을 받지 못한다(dds_drone.parm 이 GPS 시동 검사를 끈 이유). 그래서 이 두 필드는 늘 빈다.
ENV_LIMITED = {"ap_dds": {"gps_fix_type", "gps_eph"}}
TERMINAL = {"succeeded", "failed", "timed_out", "cancelled", "rejected"}
DETECT_CODES = {"WAYPOINT_TIMEOUT", "LINK_LOST"}


# ======================================================================== 읽기

def ts(value):
    """ISO 문자열이나 epoch 숫자 -> epoch 초. 못 읽으면 None."""
    if value is None:
        return None
    if isinstance(value, (int, float)):
        return float(value)
    try:
        return datetime.fromisoformat(str(value).replace("Z", "+00:00")).timestamp()
    except ValueError:
        return None


def read_jsonl(path):
    rows = []
    if not os.path.exists(path):
        return rows
    with open(path, encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return rows


def read_text(path):
    if not os.path.exists(path):
        return ""
    with open(path, encoding="utf-8") as f:
        return f.read().strip()


def diff(a, b):
    return (a - b) if a is not None and b is not None else None


def percentile(values, q):
    if not values:
        return None
    v = sorted(values)
    k = (len(v) - 1) * q
    lo, hi = math.floor(k), math.ceil(k)
    return v[lo] if lo == hi else v[lo] + (v[hi] - v[lo]) * (k - lo)


def mean(values):
    values = [v for v in values if v is not None]
    return sum(values) / len(values) if values else None


# ======================================================================== 좌표·지형·촬영 영역

class Frame:
    """위경도 <-> 원점 기준 동(x)·북(y) m. 미들웨어·make_sections 와 같은 식."""

    def __init__(self, lat0, lon0):
        self.lat0, self.lon0 = lat0, lon0
        self.kx = M_PER_DEG * math.cos(math.radians(lat0))

    def xy(self, lat, lon):
        return ((lon - self.lon0) * self.kx, (lat - self.lat0) * M_PER_DEG)


class Terrain:
    """map_probe 25m 격자: 홈 지면 기준 가장 높은 지면·물체 윗면(m). 숫자가 아닌 칸(빈 칸·측정 실패)은 모름."""

    def __init__(self, probe):
        self.step = float(probe.get("step_m") or 25)
        self.cells = {}
        for c in probe.get("cells", []):
            h = c.get("h_home")
            if isinstance(h, (int, float)) and "n" in c and "e" in c:
                self.cells[(round(c["n"] / self.step), round(c["e"] / self.step))] = float(h)

    def height(self, x_e, y_n):
        return self.cells.get((round(y_n / self.step), round(x_e / self.step)))


class Ctx:
    def __init__(self, frame, terrain, sectors, terrain_file=None, mission_file=None, swath=None):
        self.frame, self.terrain, self.sectors = frame, terrain, sectors
        self.terrain_file, self.mission_file = terrain_file, mission_file
        self.swath = swath or {}

    def agl(self, x, y, rel):
        """지면 위 높이. 지면 높이를 모르는 칸은 홈과 같은 높이로 본다."""
        ground = self.terrain.height(x, y) if self.terrain else None
        return rel - ground if ground is not None else rel

    def swath_for(self, drone):
        w = self.swath.get(drone)
        return float(w) if isinstance(w, (int, float)) and w > 0 else DEFAULT_SWATH_M


def footprint(x, y, heading_deg, agl):
    """아래 카메라가 찍는 사각형. 앞뒤 = 기수 방향, 좌우 = 이미지 가로."""
    half_w = agl * math.tan(math.radians(HFOV_DEG / 2))
    half_l = half_w * ASPECT
    h = math.radians(heading_deg or 0.0)
    fx, fy = math.sin(h), math.cos(h)       # 앞 (동, 북)
    rx, ry = math.cos(h), -math.sin(h)      # 오른쪽
    pts = [(x + sl * half_l * fx + sw * half_w * rx, y + sl * half_l * fy + sw * half_w * ry)
           for sl, sw in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
    return Polygon(pts)


def covered_area(samples, t0, t1, ctx):
    """[t0, t1] 동안 카메라가 찍은 영역 (촬영 사각형의 합집합). 없으면 None."""
    polys, last = [], None
    for t, tel, _sim in samples:
        if t < t0 or t > t1:
            continue
        if last is not None and t - last < SAMPLE_STEP_S:
            continue
        lat, lon, rel = tel.get("lat"), tel.get("lon"), tel.get("relative_alt_m")
        if lat is None or lon is None or rel is None:
            continue
        x, y = ctx.frame.xy(lat, lon)
        agl = ctx.agl(x, y, rel)
        if agl < MIN_AGL_M:
            continue
        polys.append(footprint(x, y, tel.get("heading_deg"), agl))
        last = t
    return unary_union(polys) if polys else None


def dedupe(points):
    return [p for i, p in enumerate(points) if i == 0 or p != points[i - 1]]


def swath_area(samples, t0, t1, ctx, width):
    """[t0, t1] 동안 실제 비행 궤적을 계획 폭으로 넓힌 띠 (끝은 평평). 없으면 None.

    지상(지면 위 2m 아래)과 3초 넘는 공백(통신 두절 등 위치를 모르는 구간)에서는 끊고 잇지 않는다.
    """
    runs, cur, last = [], [], None
    for t, tel, _sim in samples:
        if t < t0 or t > t1:
            continue
        lat, lon, rel = tel.get("lat"), tel.get("lon"), tel.get("relative_alt_m")
        if lat is None or lon is None or rel is None:
            continue
        x, y = ctx.frame.xy(lat, lon)
        airborne = ctx.agl(x, y, rel) >= MIN_AGL_M
        if cur and (not airborne or t - last > GAP_LIMIT_S):
            runs.append(dedupe(cur))
            cur = []
        if airborne:
            cur.append((x, y))
            last = t
    if cur:
        runs.append(dedupe(cur))
    polys = [LineString(p).buffer(width / 2.0, cap_style=FLAT_CAP) for p in runs if len(p) >= 2]
    polys = [p for p in polys if not p.is_empty]
    return unary_union(polys) if polys else None


def plan_swath(task, commands, width, frame):
    """계획한 수색 경로(마지막 goto = 홈 귀환은 뺌)를 계획 폭으로 넓힌 띠. 계획대로 다 날았을 때의 커버리지."""
    pts = []
    for cid in task["commands"]:
        c = commands.get(cid) or {}
        tgt = c.get("target") or {}
        if c.get("type") == "goto" and tgt.get("latitude") is not None and tgt.get("longitude") is not None:
            pts.append(frame.xy(tgt["latitude"], tgt["longitude"]))
    pts = dedupe(pts[:-1] if len(pts) >= 2 else pts)
    if len(pts) < 2:
        return None
    return LineString(pts).buffer(width / 2.0, cap_style=FLAT_CAP)


def mean_agl(samples, t0, t1, ctx):
    vals = []
    for t, tel, _sim in samples:
        lat, lon, rel = tel.get("lat"), tel.get("lon"), tel.get("relative_alt_m")
        if t < t0 or t > t1 or lat is None or lon is None or rel is None:
            continue
        x, y = ctx.frame.xy(lat, lon)
        agl = ctx.agl(x, y, rel)
        if agl >= MIN_AGL_M:
            vals.append(agl)
    return mean(vals)


def path_length(samples, t0, t1, frame):
    total, prev = 0.0, None
    for t, tel, _sim in samples:
        if t < t0 or t > t1 or tel.get("lat") is None or tel.get("lon") is None:
            continue
        p = frame.xy(tel["lat"], tel["lon"])
        if prev is not None:
            total += math.hypot(p[0] - prev[0], p[1] - prev[1])
        prev = p
    return total


def load_sectors(path, frame):
    with open(path, encoding="utf-8") as f:
        mission = json.load(f)
    sectors = {}
    for area in mission.get("search_areas", []):
        pts = [frame.xy(p["latitude"], p["longitude"]) for p in area.get("boundary", [])]
        if len(pts) >= 3:
            sectors[area["area_id"]] = {"poly": Polygon(pts), "alt": area.get("search_altitude_m")}
    return sectors


def sector_for(area_id, sectors):
    """(섹터 id, 분할 구역인가). 분할 구역(sector-0-1-1 등)은 모양이 기록에 없어 상위 섹터로 계산한다."""
    if area_id in sectors:
        return area_id, False
    for sid in sorted(sectors, key=len, reverse=True):
        if area_id.startswith(sid + "-"):
            return sid, True
    return None, False


def sector_label(sid):
    return SECTOR_NAMES.get(sid, sid or "-")


# ======================================================================== 기록 해석

def load_telemetry(run_dir):
    by_drone = {}
    for row in read_jsonl(os.path.join(run_dir, "telemetry.jsonl")):
        tel = row.get("telemetry") or {}
        t = ts(tel.get("timestamp")) or ts(row.get("logged_at"))
        drone = row.get("drone")
        if t is None or not drone:
            continue
        by_drone.setdefault(drone, []).append((t, tel, row.get("sim") or {}))
    for samples in by_drone.values():
        samples.sort(key=lambda s: s[0])
    return by_drone


def new_command(cid, task_id, drone, ctype, target=None):
    return {"command_id": cid, "task_id": task_id, "drone": drone, "type": ctype, "target": target,
            "sent": None, "end": None, "status": None, "error": None}


def parse_events(run_dir):
    """미들웨어(또는 baseline) 이벤트 기록 -> (이벤트, 작업, 명령)."""
    events = read_jsonl(os.path.join(run_dir, "mission-events.jsonl"))
    for e in events:
        e["_t"] = ts(e.get("logged_at"))
    tasks, commands = {}, {}
    for e in events:
        kind, t = e.get("event"), e["_t"]
        if kind == "plan_accepted":
            cmd_lists = e.get("commands") or []
            for i, task in enumerate(e.get("tasks") or []):
                tid = task.get("task_id")
                if not tid:
                    continue
                cids = []
                for c in (cmd_lists[i] if i < len(cmd_lists) else []) or []:
                    payload = c.get("payload") or {}
                    cid = c.get("command_id")
                    commands[cid] = new_command(cid, tid, task.get("drone_id"), payload.get("command_type"),
                                                payload.get("target"))
                    cids.append(cid)
                tasks[tid] = {"task_id": tid, "drone": task.get("drone_id"), "area": task.get("area_id") or "",
                              "plan_t": t, "attempt": e.get("attempt"), "commands": cids,
                              "finished_t": None, "state": None, "return": None}
        elif kind == "command_transition":
            cid = e.get("command_id")
            c = commands.get(cid)
            if c is None:
                c = commands[cid] = new_command(cid, e.get("task_id"), e.get("drone_id"), e.get("command_type"))
            upd = ts(e.get("updated_at")) or t
            status = e.get("status")
            if status == "sent" and c["sent"] is None:
                c["sent"] = upd
            elif c["sent"] is None and isinstance(e.get("elapsed_since_sent_s"), (int, float)) and upd:
                c["sent"] = upd - e["elapsed_since_sent_s"]
            if status in TERMINAL and c["end"] is None:
                c["end"], c["status"] = upd, status
                err = e.get("error")
                c["error"] = err.get("code") if isinstance(err, dict) else None
        elif kind == "task_finished":
            task = tasks.get(e.get("task_id"))
            if task is not None:
                task["finished_t"], task["state"] = t, e.get("state")
        elif kind in ("timeout_return_finished", "link_recovery_finished"):
            task = tasks.get(e.get("task_id"))
            if task is not None:
                task["return"] = {"kind": kind, "t": t, "outcome": e.get("outcome"), "leg": e.get("return_leg")}
    for cid, c in commands.items():     # plan_accepted 에 없던 명령도 작업에 붙인다
        task = tasks.get(c.get("task_id"))
        if task is not None and cid not in task["commands"]:
            task["commands"].append(cid)
    return events, tasks, commands


def task_metrics(task, commands, tel, ctx):
    cmds = [commands[c] for c in task["commands"] if c in commands]
    cmds.sort(key=lambda c: c["sent"] if c["sent"] is not None else float("inf"))
    sents = [c["sent"] for c in cmds if c["sent"] is not None]
    first_sent = min(sents) if sents else None
    takeoff = next((c for c in cmds if c["type"] == "takeoff"), None)
    land = next((c for c in reversed(cmds) if c["type"] == "land"), None)
    gotos = [c for c in cmds if c["type"] == "goto"]
    search = gotos[:-1] if len(gotos) >= 2 else gotos      # 마지막 goto 는 홈 귀환 구간
    started = [c["sent"] for c in search if c["sent"] is not None]
    ended = [c["end"] for c in search if c["end"] is not None]
    end_t = task.get("finished_t")
    width = ctx.swath_for(task.get("drone"))
    m = {
        "first_sent": first_sent,
        "dispatch_s": diff(first_sent, task.get("plan_t")),
        "takeoff_s": diff(takeoff["end"], takeoff["sent"]) if takeoff else None,
        "search_s": diff(max(ended), min(started)) if started and ended else None,
        "search_done": "%d/%d" % (sum(1 for c in search if c["status"] == "succeeded"), len(search)),
        "land_s": diff(land["end"], land["sent"]) if land else None,
        "total_s": diff(end_t, first_sent),
        "cmds_total": len(cmds),
        "cmds_ok": sum(1 for c in cmds if c["status"] == "succeeded"),
        "errors": sorted({c["error"] for c in cmds if c["error"]}),
        "path_m": None,
        "agl_m": None,
        "_has_tel": False,
        "_cover": None,
        "_swath": None,
        "_plan": plan_swath(task, commands, width, ctx.frame),
    }
    samples = tel.get(task.get("drone"), [])
    if first_sent is not None and end_t is not None and samples:
        m["_has_tel"] = any(first_sent <= s[0] <= end_t for s in samples)
        m["path_m"] = path_length(samples, first_sent, end_t, ctx.frame)
        m["_cover"] = covered_area(samples, first_sent, end_t, ctx)
        m["_swath"] = swath_area(samples, first_sent, end_t, ctx, width)
    if started and ended and samples:
        m["agl_m"] = mean_agl(samples, min(started), max(ended), ctx)
    return m


def build_episodes(run_dir, tasks):
    """판정 구간(demos.jsonl)마다 하나. 구간 밖 작업은 '기타' 하나로 묶는다.

    demos_rejudged.jsonl (rejudge.py: 판정 도구가 끝나기 전에 꺼진 실행을 같은 기준으로 전체 기록에서 다시 판정)이
    있으면, 같은 시나리오·시작 시각(5초 안)의 판정을 그것으로 바꾸고, 원래 판정이 없던 실행은 구간을 새로 만든다.
    """
    windows = []
    for d in read_jsonl(os.path.join(run_dir, "demos.jsonl")):
        s, u = ts(d.get("since")), ts(d.get("until"))
        if s is not None and u is not None:
            windows.append({"scenario": d.get("scenario"), "since": s, "until": u,
                            "passed": d.get("passed"), "tasks": [], "rejudged": False})
    for r in read_jsonl(os.path.join(run_dir, "demos_rejudged.jsonl")):
        s, u = ts(r.get("since")), ts(r.get("until"))
        if s is None or u is None:
            continue
        match = next((w for w in windows if w["scenario"] == r.get("scenario") and abs(w["since"] - s) < 5), None)
        if match is None:
            windows.append({"scenario": r.get("scenario"), "since": s, "until": u,
                            "passed": r.get("passed"), "tasks": [], "rejudged": True})
        else:
            match["passed"], match["rejudged"] = r.get("passed"), True
            match["until"] = max(match["until"], u)
    others = {"scenario": None, "since": None, "until": None, "passed": None, "tasks": []}
    for task in sorted(tasks.values(), key=lambda x: x["plan_t"] or 0):
        pt = task["plan_t"]
        target = next((w for w in windows if pt is not None and w["since"] - 5 <= pt <= w["until"] + 5), others)
        target["tasks"].append(task)
    episodes = [w for w in windows if w["tasks"]] + ([others] if others["tasks"] else [])
    for ep in episodes:
        starts = [t["first_sent"] for t in ep["tasks"] if t.get("first_sent") is not None]
        ends = [t["finished_t"] for t in ep["tasks"] if t.get("finished_t") is not None]
        ep["t0"] = min(starts) if starts else ep["since"]
        ep["t1"] = max(ends) if ends else ep["until"]
    return episodes


def sector_union(tasks, poly, key, has_tel):
    """섹터 안: key 영역 합집합 비율, 두 작업 이상이 함께 지난 면적, 작업별 비율."""
    covers, own = [], {}
    for task in tasks:
        c = task.get(key)
        if c is None:
            own[task["task_id"]] = 0.0 if task.get("_has_tel") else None
            continue
        inside = c.intersection(poly)
        own[task["task_id"]] = 100.0 * inside.area / poly.area
        if not inside.is_empty:
            covers.append(inside)
    union = unary_union(covers) if covers else None
    pairs = [covers[i].intersection(covers[j]) for i in range(len(covers)) for j in range(i + 1, len(covers))]
    dup = unary_union(pairs) if pairs else None
    # 텔레메트리가 아예 없으면 모름(None), 있는데 섹터를 못 지났으면 0
    final = 100.0 * union.area / poly.area if union is not None else (0.0 if has_tel else None)
    return final, (dup.area if dup is not None else 0.0), own


def episode_sectors(ep, ctx):
    sectors = {}
    for task in ep["tasks"]:
        sid, split = sector_for(task.get("area") or "", ctx.sectors)
        task["sector"], task["split"] = sid, split
        task["own_pct"] = task["own_swath_pct"] = task["plan_pct"] = None
        if sid is None:
            continue
        s = sectors.setdefault(sid, {"tasks": [], "split": False})
        s["tasks"].append(task)
        s["split"] = s["split"] or split
    for sid, s in sectors.items():
        poly = ctx.sectors[sid]["poly"]
        has_tel = any(task.get("_has_tel") for task in s["tasks"])
        s["area_m2"] = poly.area
        s["final_pct"], s["dup_m2"], own_cam = sector_union(s["tasks"], poly, "_cover", has_tel)
        s["final_swath_pct"], s["dup_swath_m2"], own_sw = sector_union(s["tasks"], poly, "_swath", has_tel)
        s["dup_pct"] = 100.0 * s["dup_m2"] / poly.area
        for task in s["tasks"]:
            task["own_pct"] = own_cam.get(task["task_id"])
            task["own_swath_pct"] = own_sw.get(task["task_id"])
            if task.get("_plan") is not None:
                task["plan_pct"] = 100.0 * task["_plan"].intersection(poly).area / poly.area
    return sectors


def cross_drone_overlap(ep, ctx, key="_cover"):
    """배정된 섹터 안에서 서로 다른 드론이 함께 지난 면적 (이동 중 포함)."""
    polys = [ctx.sectors[sid]["poly"] for sid in ep["sectors"]]
    if not polys:
        return None
    region = unary_union(polys)
    by_drone = {}
    for task in ep["tasks"]:
        if task.get(key) is not None:
            by_drone.setdefault(task["drone"] or "-", []).append(task[key])
    covers = {d: unary_union(cs).intersection(region) for d, cs in by_drone.items()}
    names = sorted(covers)
    pairs = [covers[a].intersection(covers[b]) for i, a in enumerate(names) for b in names[i + 1:]]
    return unary_union(pairs).area if pairs else 0.0


def fault_trigger(f):
    ev = f.get("event")
    if ev == "fault_battery_low" and f.get("sent", True):
        return "배터리 부족(기체 귀환)"
    if ev == "fault_battery_empty":
        return "배터리 0%"
    if ev == "fault_link_state" and f.get("state_to") == "down":
        return "통신 두절"
    if ev == "fault_link_low" and f.get("sent", True):
        return "통신 악화(기체 귀환)"
    if ev == "fault_goto_dropped":
        return "웨이포인트 미도달"
    return None


def landed_after(samples, t_from, t_to):
    """t_from 뒤 처음 내려앉은 시각: 홈 기준 1m 아래 + 수직 속도 0.5m/s 아래가 두 샘플 연속. 없으면 None."""
    prev = None
    for t, tel, _sim in samples:
        if t < t_from or t > t_to:
            continue
        rel, vz = tel.get("relative_alt_m"), tel.get("vz")
        ok = rel is not None and rel < LANDED_ALT_M and (vz is None or abs(vz) < LANDED_VZ)
        if ok and prev is not None:
            return prev
        prev = t if ok else None
    return None


def fault_timeline(ep, faults, events, commands, tel):
    lo = ep["since"] if ep["since"] is not None else ep["t0"]
    hi = ep["until"] if ep["until"] is not None else ep["t1"]
    if lo is None or hi is None:
        return []
    triggers = {}
    for f in faults:
        t, kind = f.get("_t"), fault_trigger(f)
        if t is None or kind is None or t < lo - 5 or t > hi + 5:
            continue
        drone = f.get("drone")
        if drone not in triggers or t < triggers[drone][0]:
            triggers[drone] = (t, kind)
    rows = []
    for drone, (t_trig, kind) in sorted(triggers.items(), key=lambda kv: kv[1][0]):
        task = next((t for t in ep["tasks"] if t["drone"] == drone and t.get("first_sent") is not None
                     and t["first_sent"] <= t_trig <= (t.get("finished_t") or hi)), None)
        detect = None
        for t in ep["tasks"]:
            if t["drone"] != drone:
                continue
            for cid in t["commands"]:
                c = commands.get(cid)
                if c and c["error"] in DETECT_CODES and c["end"] is not None and c["end"] >= t_trig - 1:
                    detect = c["end"] if detect is None else min(detect, c["end"])
        for e in events:
            if e.get("event") == "link_lost" and e.get("drone_id") == drone and e.get("_t") and e["_t"] >= t_trig - 1:
                detect = e["_t"] if detect is None else min(detect, e["_t"])
        # 착륙: 텔레메트리에서 처음 내려앉은 시각. 못 찾으면 귀환 처리 끝 기록, 그것도 없으면 작업 끝
        landed = landed_after(tel.get(drone, []), t_trig, max(hi, ep.get("t1") or hi) + 60)
        home = landed
        if home is None and task is not None:
            home = (task.get("return") or {}).get("t") or task.get("finished_t")
        # 적용 전: 기체가 스스로 내려앉지 않아 관측 한도 뒤 실험 종료 처리로 홈에 보낸 경우
        forced = any(e.get("event") == "baseline_experiment_end" and e.get("drone_id") == drone
                     and e.get("_t") is not None and t_trig - 1 <= e["_t"] <= hi + 5 for e in events)
        sector = task.get("sector") if task else None
        reassign = None
        if sector is not None:
            cands = [t for t in ep["tasks"] if t is not task and t.get("sector") == sector and t["drone"] != drone
                     and t.get("plan_t") is not None and t["plan_t"] >= t_trig - 1]
            reassign = min(cands, key=lambda t: t["plan_t"]) if cands else None
        done = reassign.get("finished_t") if reassign and reassign.get("state") == "succeeded" else None
        sec = ep["sectors"].get(sector, {}) if sector else {}
        rows.append({
            "drone": drone, "kind": kind, "sector": sector_label(sector),
            "detect_s": diff(detect, t_trig), "home_s": diff(home, t_trig),
            "land_src": "telemetry" if landed is not None else ("event" if home is not None else None),
            "forced": forced,
            "reassign_s": diff(reassign["plan_t"], home) if reassign else None,
            "complete_s": diff(done, t_trig),
            "reassigned_to": reassign["drone"] if reassign else None,
            "cover_at_fail": task.get("own_pct") if task else None,
            "cover_final": sec.get("final_pct"),
            "cover_at_fail_swath": task.get("own_swath_pct") if task else None,
            "cover_final_swath": sec.get("final_swath_pct"),
        })
    return rows


def down_periods(faults, drone):
    seq = sorted((f["_t"], f.get("state_to")) for f in faults
                 if f.get("event") == "fault_link_state" and f.get("drone") == drone and f.get("_t") is not None)
    periods, start = [], None
    for t, state in seq:
        if state == "down" and start is None:
            start = t
        elif state != "down" and start is not None:
            periods.append((start, t))
            start = None
    if start is not None:
        periods.append((start, float("inf")))
    return periods


def quality_rows(run_name, tel, tasks, faults, protocols):
    """작업 중(첫 명령 ~ 작업 끝)에 미들웨어로 넘어간 샘플만 본다 (대기 중에는 원래 드문드문 읽는다)."""
    rows = []
    for drone, samples in sorted(tel.items()):
        wins = [(t["first_sent"], t["finished_t"]) for t in tasks.values()
                if t["drone"] == drone and t.get("first_sent") is not None and t.get("finished_t") is not None]
        sel = [(t, tl) for t, tl, _ in samples if any(a <= t <= b for a, b in wins)]
        if len(sel) < 2:
            continue
        downs = down_periods(faults, drone)
        intervals, gaps_fault, gaps_other = [], [], []
        for (ta, _), (tb, _) in zip(sel, sel[1:]):
            if not any(a <= ta and tb <= b for a, b in wins):
                continue
            dt = tb - ta
            intervals.append(dt)
            if dt > GAP_LIMIT_S:
                (gaps_fault if any(ta < d1 and tb > d0 for d0, d1 in downs) else gaps_other).append(dt)
        protocol = protocols.get(drone, "")
        expected = DDS_MISSING if protocol == "ap_dds" else set()
        env = ENV_LIMITED.get(protocol, set())
        nulls = {f: sum(1 for _, tl in sel if tl.get(f) is None) / len(sel) for f in FIELDS}
        rows.append({
            "run": run_name, "drone": drone, "protocol": protocol, "samples": len(sel),
            "median_s": percentile(intervals, 0.5), "p95_s": percentile(intervals, 0.95),
            "max_gap_s": max(intervals) if intervals else None,
            "gaps_other": len(gaps_other), "gaps_fault": len(gaps_fault),
            "unexpected_null": {f: r for f, r in nulls.items() if r > 0 and f not in expected and f not in env},
            "env_null": {f: r for f, r in nulls.items() if r > 0 and f in env},
            "expected_null": sorted(f for f in expected if nulls.get(f, 0) > 0),
        })
    return rows


# ======================================================================== 수집 정확성 (AirSim 참값)

def load_truth(run_dir, frame):
    """미니맵이 남긴 AirSim 참값 위치 (airsim_truth.jsonl). drone -> [(시각, x, y, 고도), ...]"""
    by_drone = {}
    for r in read_jsonl(os.path.join(run_dir, "airsim_truth.jsonl")):
        t, drone = ts(r.get("t")), r.get("drone")
        lat, lon, alt = r.get("lat"), r.get("lon"), r.get("alt_m")
        if t is None or not drone or lat is None or lon is None or alt is None:
            continue
        x, y = frame.xy(float(lat), float(lon))
        by_drone.setdefault(drone, []).append((t, x, y, float(alt)))
    for rows in by_drone.values():
        rows.sort(key=lambda r: r[0])
    return by_drone


def truth_at(rows, times, t):
    """시각 t 의 참값 (x, y, 고도). 앞뒤 참값 샘플 사이를 선형 보간한다. 간격이 TRUTH_SPAN_S 보다 길면 None."""
    i = bisect.bisect_left(times, t)
    if i < len(times) and times[i] == t:
        return rows[i][1:]
    if i == 0 or i >= len(times):
        return None
    a, b = rows[i - 1], rows[i]
    span = b[0] - a[0]
    if span <= 0 or span > TRUTH_SPAN_S:
        return None
    k = (t - a[0]) / span
    return (a[1] + (b[1] - a[1]) * k, a[2] + (b[2] - a[2]) * k, a[3] + (b[3] - a[3]) * k)


def estimate_lag(errors, bias):
    """이동 중 수평 오차(정지 중 치우침을 뺀 값)의 중앙값이 가장 작아지는 시간 차. 보고 위치가 참값보다 늦으면 +."""
    start, stop, step = LAG_GRID
    best, k = None, 0
    while start + k * step <= stop + 1e-9:
        lag = round(start + k * step, 3)
        k += 1
        e = [math.hypot(dx - bias[0], dy - bias[1]) for dx, dy, _dz, s in errors(lag)
             if s is not None and s >= MOVING_SPEED]
        if len(e) < 30:
            continue
        m = percentile(e, 0.5)
        if best is None or m < best[1] - 1e-9:
            best = (lag, m)
    return best if best else (None, None)


def position_rows(run_name, tel, truth, tasks, ctx):
    """미들웨어가 받은 위치(텔레메트리)와 AirSim 참값의 차이. 작업 중 공중(홈 기준 2m 위) 샘플만."""
    rows = []
    for drone, samples in sorted(tel.items()):
        tr = truth.get(drone) or []
        if len(tr) < 2:
            continue
        times = [r[0] for r in tr]
        # 수직 기준: 지상에 있을 때 (참값 고도 - 홈 기준 고도)의 중앙값 = 홈 지면의 참값 고도
        offs = []
        for t, tl, _ in samples:
            rel, vz = tl.get("relative_alt_m"), tl.get("vz")
            if rel is None or abs(rel) > 0.5 or (vz is not None and abs(vz) > 0.2):
                continue
            p = truth_at(tr, times, t)
            if p is not None:
                offs.append(p[2] - rel)
        ground_alt = percentile(offs, 0.5) if len(offs) >= 5 else None
        wins = [(t["first_sent"], t["finished_t"]) for t in tasks.values()
                if t["drone"] == drone and t.get("first_sent") is not None and t.get("finished_t") is not None]
        pts = []
        for t, tl, _ in samples:
            lat, lon, rel = tl.get("lat"), tl.get("lon"), tl.get("relative_alt_m")
            if lat is None or lon is None or rel is None or rel < MIN_AGL_M:
                continue
            if not any(a <= t <= b for a, b in wins):
                continue
            vx, vy = tl.get("vx"), tl.get("vy")
            speed = math.hypot(vx, vy) if vx is not None and vy is not None else None
            x, y = ctx.frame.xy(lat, lon)
            pts.append((t, x, y, rel, speed))

        def errors(lag):
            out = []
            for t, x, y, rel, speed in pts:
                p = truth_at(tr, times, t - lag)
                if p is None:
                    continue
                dz = (p[2] - ground_alt) - rel if ground_alt is not None else None
                out.append((x - p[0], y - p[1], dz, speed))
            return out

        errs = errors(0.0)
        if len(errs) < 10:
            continue
        horiz = [math.hypot(dx, dy) for dx, dy, _, _ in errs]
        still = [(dx, dy) for dx, dy, _, s in errs if s is not None and s < STILL_SPEED]
        still_h = [math.hypot(dx, dy) for dx, dy in still]
        vert = [abs(dz) for _, _, dz, _ in errs if dz is not None]
        has_bias = len(still) >= 10
        bias = ((percentile([d[0] for d in still], 0.5), percentile([d[1] for d in still], 0.5))
                if has_bias else (0.0, 0.0))
        lag, lag_med = estimate_lag(errors, bias)
        rows.append({
            "run": run_name, "drone": drone, "n": len(errs),
            "h_med": percentile(horiz, 0.5), "h_p95": percentile(horiz, 0.95), "h_max": max(horiz),
            "still_n": len(still), "still_med": percentile(still_h, 0.5), "still_p95": percentile(still_h, 0.95),
            "bias_e": bias[0] if has_bias else None, "bias_n": bias[1] if has_bias else None,
            "v_med": percentile(vert, 0.5), "v_p95": percentile(vert, 0.95), "ground_alt_m": ground_alt,
            "lag_s": lag, "lag_med": lag_med,
        })
    return rows


# ======================================================================== 묶기

def load_drone_config(path):
    """드론 설정 -> ({drone: 프로토콜}, {drone: 계획 폭 m})."""
    try:
        with open(path, encoding="utf-8") as f:
            cfg = json.load(f)
        drones = [d for d in cfg.get("drones", []) if isinstance(d, dict) and "drone_id" in d]
        return ({d["drone_id"]: d.get("protocol", "") for d in drones},
                {d["drone_id"]: d.get("swath_width_m") for d in drones})
    except (OSError, ValueError, AttributeError):
        return {"drone-01": "mavlink", "drone-02": "ap_dds"}, {}


def load_protocols(path):
    return load_drone_config(path)[0]


def run_mode(run_dir, events):
    """base_* 이거나 계획에 mode=before 가 있으면 적용 전, 아니면 적용 후."""
    if os.path.basename(os.path.normpath(run_dir)).startswith("base_"):
        return "before"
    if any(e.get("event") == "plan_accepted" and e.get("mode") == "before" for e in events):
        return "before"
    return "after"


def setup_key(text):
    """sim_setup.txt 의 첫 낱말(예: 2026-11-18b)이 설정 이름. 없으면 ''."""
    words = (text or "").split()
    return words[0] if words and re.match(r"^\d{4}-\d{2}-\d{2}", words[0]) else ""


def analyze(run_dirs, ctx, protocols):
    episodes, quality, positions = [], [], []
    for run_dir in run_dirs:
        name = os.path.basename(os.path.normpath(run_dir))
        events, tasks, commands = parse_events(run_dir)
        if not tasks:
            continue
        mode = run_mode(run_dir, events)
        tel = load_telemetry(run_dir)
        faults = read_jsonl(os.path.join(run_dir, "fault-events.jsonl"))
        for f in faults:
            f["_t"] = ts(f.get("logged_at"))
        for task in tasks.values():
            task.update(task_metrics(task, commands, tel, ctx))
        setup = read_text(os.path.join(run_dir, "sim_setup.txt"))
        for ep in build_episodes(run_dir, tasks):
            ep["run"], ep["setup"], ep["mode"], ep["setup_id"] = name, setup, mode, setup_key(setup)
            ep["sectors"] = episode_sectors(ep, ctx)
            ep["overlap_m2"] = cross_drone_overlap(ep, ctx, "_cover")
            ep["overlap_swath_m2"] = cross_drone_overlap(ep, ctx, "_swath")
            ep["faults"] = fault_timeline(ep, faults, events, commands, tel)
            plan_ts = [t["plan_t"] for t in ep["tasks"] if t.get("plan_t") is not None]
            starts = [t["first_sent"] for t in ep["tasks"] if t.get("first_sent") is not None]
            ep["mission_s"] = diff(ep["t1"], min(plan_ts)) if plan_ts else None
            ep["flight_s"] = diff(ep["t1"], min(starts)) if starts else None
            episodes.append(ep)
        for q in quality_rows(name, tel, tasks, faults, protocols):
            q["mode"] = mode
            quality.append(q)
        truth = load_truth(run_dir, ctx.frame)
        if truth:
            positions.extend(position_rows(name, tel, truth, tasks, ctx))
    return episodes, quality, positions


def pick_setup(episodes, wanted=None):
    """전후 비교 설정: 지정한 것 > 적용 전·후 기록이 모두 있는 가장 최근 설정 > 가장 최근 설정."""
    if wanted:
        return wanted
    modes = {}
    for ep in episodes:
        if ep.get("setup_id"):
            modes.setdefault(ep["setup_id"], set()).add(ep.get("mode"))
    newest = sorted((e for e in episodes if e.get("setup_id")), key=lambda e: e.get("t0") or 0, reverse=True)
    for ep in newest:
        if {"before", "after"} <= modes[ep["setup_id"]]:
            return ep["setup_id"]
    return newest[0]["setup_id"] if newest else None


def started_all(ep):
    return bool(ep["tasks"]) and all(t.get("first_sent") is not None for t in ep["tasks"])


def compare_rows(episodes, setup_id):
    """같은 설정에서 시나리오마다 적용 전(모든 정상 시작 실행)과 적용 후(판정 통과 실행)."""
    rows = []
    for sc in COMPARE_ORDER:
        for mode in ("before", "after"):
            group = [e for e in episodes if e.get("scenario") == sc and e.get("mode") == mode
                     and e.get("setup_id") == setup_id]
            if not group:
                continue
            used = [e for e in group if (e.get("passed") is True if mode == "after" else started_all(e))]
            frows = [r for e in used for r in e["faults"]]
            done = [r for r in frows if r.get("complete_s") is not None]
            rows.append({
                "setup": setup_id, "scenario": sc, "mode": mode, "runs": len(used), "total": len(group),
                "cover_all": mean([mean([s.get("final_swath_pct") for s in e["sectors"].values()]) for e in used]),
                "cover_fault": mean([r.get("cover_final_swath") for r in frows]),
                "detect_s": mean([r.get("detect_s") for r in frows]),
                "land_s": mean([r.get("home_s") for r in frows]),
                "forced": sum(1 for r in frows if r.get("forced")),
                "faults": len(frows),
                "complete_n": len(done),
                "complete_s": mean([r["complete_s"] for r in done]),
                "dup_m2": mean([sum(s.get("dup_swath_m2") or 0.0 for s in e["sectors"].values()) for e in used]),
                "flight_s": mean([e.get("flight_s") for e in used]),
            })
    return rows


def setup_order(episodes, chosen):
    """요약 표의 설정 순서: 비교 설정 먼저, 나머지는 최근 것부터."""
    latest = {}
    for e in episodes:
        if e.get("mode") != "after":
            continue
        sid = e.get("setup_id") or ""
        latest[sid] = max(latest.get(sid, 0), e.get("t0") or 0)
    order = sorted(latest, key=lambda s: latest[s], reverse=True)
    if chosen in order:
        order.remove(chosen)
        order.insert(0, chosen)
    return order


def summary_rows(episodes, setup_id):
    """적용 후 판정 통과 실행, 한 설정 안에서 시나리오별."""
    rows = []
    for sc in SCENARIO_ORDER:
        eps = [e for e in episodes if e.get("mode") == "after" and e.get("scenario") == sc
               and e.get("passed") is True and (e.get("setup_id") or "") == (setup_id or "")]
        if not eps:
            continue
        times = [e["mission_s"] for e in eps if e.get("mission_s") is not None]
        sw = [s["final_swath_pct"] for e in eps for s in e["sectors"].values() if s.get("final_swath_pct") is not None]
        cam = [s["final_pct"] for e in eps for s in e["sectors"].values() if s.get("final_pct") is not None]
        ok = sum(t["cmds_ok"] for e in eps for t in e["tasks"] if t.get("state") == "succeeded")
        total = sum(t["cmds_total"] for e in eps for t in e["tasks"] if t.get("state") == "succeeded")
        frows = [r for e in eps for r in e["faults"]]
        rows.append([
            setup_id or "(기록 없음)", SCENARIO_NAMES.get(sc, sc), len(eps),
            "%s [%s~%s]" % (f1(mean(times)), f1(min(times) if times else None), f1(max(times) if times else None)),
            "%s [최소 %s]" % (fpct(mean(sw)), fpct(min(sw) if sw else None)),
            fpct(mean(cam)),
            "%d/%d" % (ok, total),
            f1(mean([r["detect_s"] for r in frows])), f1(mean([r["home_s"] for r in frows])),
            f1(mean([r["complete_s"] for r in frows])),
        ])
    return rows


# ======================================================================== 출력

def f1(v):
    return "-" if v is None else "%.1f" % v


def f2(v):
    return "-" if v is None else "%.2f" % v


def fpct(v):
    return "-" if v is None else "%.1f%%" % v


def fm2(v):
    return "-" if v is None else "{:,.0f}".format(v)


def fratio(r):
    """빈 값 비율 (0~1). 1% 아래는 소수 한 자리까지 (연결 직후 한두 샘플이 0% 로 보이지 않게)."""
    pct = 100.0 * r
    return ("%.1f%%" % pct) if pct < 1 else ("%.0f%%" % pct)


def num(v):
    """CSV 용: 빈 값은 빈칸, 실수는 소수 셋째 자리까지."""
    if v is None:
        return ""
    return round(v, 3) if isinstance(v, float) else v


def md_table(headers, rows):
    out = ["| " + " | ".join(headers) + " |", "|" + "---|" * len(headers)]
    out += ["| " + " | ".join(str(x) for x in r) + " |" for r in rows]
    return out


def scenario_label(ep):
    sc = ep.get("scenario")
    return SCENARIO_NAMES.get(sc, sc) if sc else "기타(판정 없음)"


def verdict(ep):
    if ep.get("mode") == "before":
        return "판정 대상 아님"
    text = {True: "통과", False: "실패"}.get(ep.get("passed"), "판정 없음")
    return text + (" (전체 기록 재판정)" if ep.get("rejudged") else "")


def compare_table_rows(rows):
    out = []
    for r in rows:
        fault = r["faults"] > 0
        runs = ("통과 %d/%d" % (r["runs"], r["total"])) if r["mode"] == "after" else "%d" % r["runs"]
        detect, land, done = "-", "-", "-"
        if fault:
            detect = f1(r["detect_s"]) if r["detect_s"] is not None else (
                "없음" if r["mode"] == "before" else "-")
            land = f1(r["land_s"]) + (" (관측 한도 %d회)" % r["forced"] if r["forced"] else "")
            done = "%d/%d" % (r["complete_n"], r["faults"])
            if r["complete_n"]:
                done += " (평균 %s초)" % f1(r["complete_s"])
        out.append([SCENARIO_NAMES.get(r["scenario"], r["scenario"]), MODE_NAMES[r["mode"]], runs,
                     fpct(r["cover_all"]), fpct(r["cover_fault"]) if fault else "-", detect, land, done,
                     fm2(r["dup_m2"]), f1(r["flight_s"])])
    return out


COMPARE_HEADERS = ["시나리오", "구분", "실행", "두 섹터 커버리지(계획 폭)", "장애 섹터 커버리지(계획 폭)",
                   "장애 감지(초)", "장애→착륙(초)", "장애 섹터 수색 완료", "다시 지난 면적(m²)", "비행 시간(초)"]

METHODS = [
    "- 적용 전·후: base_* = 적용 전(드론마다 따로 짠 스크립트로 같은 경로·같은 장애. 감지·귀환 명령·재배정 없음, "
    "기체 자체 귀환만), live_* = 적용 후(run_live). 설정 = sim_setup.txt 첫 낱말. 전후 비교는 같은 설정끼리만 하고, "
    "적용 후는 판정 통과한 실행만 쓴다.",
    "- 시나리오 실행: run_live 판정 구간(demos.jsonl). 적용 전은 baseline 실행 하나가 한 구간. 구간 밖 작업은 '기타'.",
    "- 임무 수행 시간: 미들웨어 이벤트 기록의 명령 상태 변화 시각. 계획→첫 명령 = 계획 수락부터 첫 명령 전송까지, "
    "이륙 = 이륙 명령 전송부터 성공까지, 수색 = 첫 수색 이동 전송부터 마지막 수색 이동이 끝날 때까지(마지막 이동은 "
    "홈 귀환이라 뺌), 작업 전체 = 첫 명령 전송부터 작업 끝까지. 비행 시간 = 첫 명령 전송부터 마지막 작업 끝까지 "
    "(LLM 계획 시간·연결 시간 제외. 적용 전은 관측 한도와 실험 종료 귀환까지 포함). LLM 응답 시간은 이 표에 없다.",
    "- 커버리지(계획 폭): 텔레메트리 위치를 이은 궤적을 계획 폭(드론 설정 swath_width_m)으로 넓힌 띠(끝은 평평)를 "
    "합쳐 섹터와 겹친 면적 / 섹터 면적. 지상(지면 위 2m 아래)과 3초 넘는 공백은 잇지 않는다. 미들웨어 경로 생성기가 "
    "같은 폭으로 줄 간격을 정하므로 계획대로 다 날면 100%가 된다('계획 경로 커버리지' 열).",
    "- 커버리지(카메라, 참고): 0.5초마다 촬영 사각형(좌우 폭 = 2 x 지면 위 높이 x tan(44.95도), 앞뒤 = 좌우 x "
    "144/256, 기수 방향 회전)을 합쳐 섹터와 겹친 면적 / 섹터 면적. 지면 위 높이 = 홈 기준 고도 - 지면·물체 윗면 "
    "높이(map_probe 25m 격자), 모르는 칸은 홈과 같은 높이. 실제 지면 위 높이가 계획 고도보다 높으면 사각형이 커져 "
    "일찍 100%에 닿는다('수색 평균 지면 위 높이' 열).",
    "- 분할 구역(예: sector-0-1-1)은 모양이 기록에 없어 상위 섹터 전체로 계산한다.",
    "- 중복: 같은 섹터를 맡은 작업들이 함께 지난 면적(재배정 때 다시 지난 부분 = '다시 지난 면적'), 서로 다른 드론이 "
    "배정 섹터 안에서 함께 지난 면적(이동 중 지나간 부분 포함).",
    "- 장애 발생: 장애 기록(fault-events)의 기체 귀환 시점(배터리·통신 악화), 두절 시작, 이동 명령 무시 시점. "
    "감지: 그 드론의 WAYPOINT_TIMEOUT·LINK_LOST 또는 link_lost 기록(적용 전은 감지 기능이 없다. 스크립트의 "
    "NOT_REACHED 는 대응으로 이어지지 않아 감지로 치지 않는다). 착륙: 텔레메트리에서 장애 뒤 처음 내려앉은 시각"
    "(홈 기준 1m 아래·수직 속도 0.5m/s 아래가 두 샘플 연속), 못 찾으면 귀환 처리 끝 기록 또는 작업 끝. "
    "관측 한도: 적용 전에서 기체가 스스로 내려앉지 않아 실험을 끝내려고 홈으로 보낸 경우. 재배정: 장애 뒤 같은 섹터를 "
    "다른 드론에 맡긴 첫 계획(사람이 두 번째 명령을 넣은 시간 포함).",
    "- 위치 정확도: 미니맵이 약 3Hz 로 읽은 AirSim 참값(simGetGroundTruthEnvironment 위경도·고도)을 텔레메트리 "
    "시각으로 선형 보간해 비교. 작업 중 공중 샘플만. 수직 = (참값 고도 - 지상에 있을 때의 참값 고도)와 홈 기준 "
    "고도의 차. 정지 중 = 수평 속도 0.5m/s 아래. 치우침 = 정지 중 (보고 위치 - 참값)의 중앙값. 추정 지연 = 치우침을 "
    "뺀 이동 중(3m/s 이상) 수평 오차 중앙값이 가장 작아지는 시간 차(-0.5~1.5초, 0.05초 간격), +면 보고 위치가 "
    "참값보다 늦다.",
    "- 데이터 품질: 작업 중(첫 명령 ~ 작업 끝) 미들웨어로 넘긴 샘플. 3초 넘는 공백은 미들웨어가 끊김으로 보는 "
    "길이. 통신 두절 장애 중의 공백은 따로 센다. AP_DDS 가 원래 주지 않는 5개 필드는 '프로토콜 미제공'. "
    "drone-02(AP_DDS)의 gps_fix_type·gps_eph 는 '환경 한계': AP_DDS 는 GPS 가 정상(healthy) 판정일 때만 "
    "NavSatFix 를 보내는데(ArduPilot 4.7.1 AP_DDS_Client.cpp), AirSim GPS 는 이 판정을 받지 못한다"
    "(dds_drone.parm 이 GPS 시동 검사를 끈 이유와 같다). 토픽(/ap/navsat)은 있으나 메시지가 오지 않는다.",
]


def write_outputs(episodes, quality, positions, out_dir, ctx, run_dirs, setup_id):
    os.makedirs(out_dir, exist_ok=True)
    episodes = sorted(episodes, key=lambda e: (e.get("t0") or 0))
    names = [os.path.basename(os.path.normpath(d)) for d in run_dirs]
    n_before = sum(1 for n in names if n.startswith("base_"))
    comp = compare_rows(episodes, setup_id) if setup_id else []
    comp_table = compare_table_rows(comp)
    order = setup_order(episodes, setup_id)
    summ = [row for sid in order for row in summary_rows(episodes, sid)]
    swath_txt = ", ".join("%s %gm" % (d, ctx.swath_for(d)) for d in sorted(ctx.swath)) or ("%gm" % DEFAULT_SWATH_M)

    lines = ["# KPI 분석 (kpi_report.py 자동 생성)", "",
             "- 생성: %s" % datetime.now().strftime("%Y-%m-%d %H:%M"),
             "- 분석한 실행 기록 %d개 (적용 후 %d · 적용 전 %d), 시나리오 실행 %d개"
             % (len(names), len(names) - n_before, n_before, len(episodes)),
             "- 섹터: %s · 지형: %s · 계획 폭: %s" % (
                 os.path.basename(ctx.mission_file or "-"),
                 os.path.basename(ctx.terrain_file) if ctx.terrain_file else "없음(평지로 계산)", swath_txt),
             "- 전후 비교 설정: %s (sim_setup.txt 첫 낱말)" % (setup_id or "없음"),
             "- 계산 방법은 맨 아래 '6. 계산 방법'.", ""]

    lines += ["## 1. 통합 지휘 적용 전후 비교 (설정 %s)" % (setup_id or "-"), "",
              "적용 전 = 드론마다 따로 짠 스크립트로 같은 경로·같은 장애 (감지·귀환 명령·재배정 없음, 기체 자체 귀환만). "
              "적용 후 = run_live 시연 중 판정 통과한 실행. 커버리지는 계획 폭 기준.", ""]
    if comp_table:
        lines += md_table(COMPARE_HEADERS, comp_table)
        rej = sorted({e["run"] for e in episodes if e.get("mode") == "after" and e.get("rejudged")
                      and e.get("setup_id") == setup_id})
        if rej:
            lines += ["", "재판정 %d건 (%s): 판정 도구가 끝나기 전에 실행을 꺼 자동 판정이 '실패'이거나 남지 않아, "
                      "같은 판정 기준(mission_check.py)으로 전체 기록을 다시 판정했다 (rejudge.py)."
                      % (len(rej), ", ".join(rej))]
    else:
        lines.append("이 설정의 적용 전 기록(base_*)이나 적용 후 기록이 없다. 적용 전은 "
                     "bash ~/skybuddy/baseline.sh <시나리오> 로 만든다.")

    lines += ["", "## 2. 시나리오별 요약 (적용 후, 판정 통과한 실행)", ""]
    lines += md_table(["설정", "시나리오", "실행 수", "임무 완료 시간(초) 평균 [최소~최대]",
                       "섹터 커버리지 계획 폭 평균 [최소]", "카메라 기준 평균", "정상 작업 명령 성공",
                       "장애 감지(초)", "장애→착륙(초)", "장애→섹터 수색 완료(초)"], summ)

    lines += ["", "## 3. 위치 정확도 (미들웨어가 받은 위치 vs AirSim 참값)", ""]
    if positions:
        prow = [[p["run"], p["drone"], p["n"], f2(p["h_med"]), f2(p["h_p95"]), f2(p["h_max"]),
                 "%s [%d]" % (f2(p["still_med"]), p["still_n"]),
                 "%s, %s" % (f2(p["bias_e"]), f2(p["bias_n"])),
                 f2(p["v_med"]), f2(p["v_p95"]), f2(p["lag_s"]), f2(p["lag_med"])] for p in positions]
        lines += md_table(["실행", "드론", "비교 샘플", "수평 오차 중앙값(m)", "수평 95%(m)", "수평 최대(m)",
                           "정지 중 수평 중앙값(m) [샘플]", "정지 중 치우침 동, 북(m)", "수직 오차 중앙값(m)",
                           "수직 95%(m)", "추정 지연(초)", "지연 보정 뒤 이동 중 중앙값(m)"], prow)
    else:
        lines.append("AirSim 참값 기록(airsim_truth.jsonl)이 있는 실행이 없다. run_live.sh 로 새로 돌린 실행부터 생긴다.")

    lines += ["", "## 4. 드론 상태 데이터 품질 (작업 중 미들웨어로 넘어간 샘플)", ""]
    qrows = [[q["run"], MODE_SHORT.get(q.get("mode"), "-"), q["drone"], q["protocol"] or "-", q["samples"],
              f1(q["median_s"]), f1(q["p95_s"]), f1(q["max_gap_s"]), "%d / %d" % (q["gaps_other"], q["gaps_fault"]),
              ", ".join("%s %s" % (f, fratio(r)) for f, r in sorted(q["unexpected_null"].items())) or "없음",
              ", ".join("%s %s" % (f, fratio(r)) for f, r in sorted(q["env_null"].items())) or "-",
              ", ".join(q["expected_null"]) or "-"] for q in quality]
    lines += md_table(["실행", "구분", "드론", "프로토콜", "샘플", "간격 중앙값(초)", "간격 95%(초)", "최대 공백(초)",
                       "3초 넘는 공백(장애 밖 / 통신 두절 중)", "비어 있던 필드(예상 밖)", "환경 한계(AirSim GPS)",
                       "프로토콜 미제공(예상)"], qrows)

    lines += ["", "## 5. 실행별 상세", ""]
    for ep in episodes:
        lines.append("### %s · %s · %s · %s" % (scenario_label(ep), MODE_NAMES.get(ep.get("mode"), "-"),
                                               ep["run"], verdict(ep)))
        if ep.get("setup"):
            lines.append("설정: " + ep["setup"].replace("\n", " "))
        lines.append("")
        trows = []
        for t in ep["tasks"]:
            trows.append([t["drone"], sector_label(t.get("sector")) + (" (분할)" if t.get("split") else ""),
                          t.get("state") or "끝나지 않음", "%d/%d" % (t["cmds_ok"], t["cmds_total"]),
                          ", ".join(t["errors"]) or "-", f1(t["dispatch_s"]), f1(t["takeoff_s"]),
                          "%s (%s)" % (f1(t["search_s"]), t["search_done"]), f1(t["land_s"]), f1(t["total_s"]),
                          f1(t["path_m"]), f1(t.get("agl_m")),
                          "%s / %s" % (fpct(t.get("own_swath_pct")), fpct(t.get("own_pct"))),
                          fpct(t.get("plan_pct"))])
        lines += md_table(["드론", "섹터", "결과", "명령 성공/전체", "실패 코드", "계획→첫 명령", "이륙",
                           "수색 (도착/계획)", "착륙", "작업 전체", "비행 거리(m)", "수색 평균 지면 위 높이(m)",
                           "자기 섹터 커버리지 (계획 폭 / 카메라)", "계획 경로 커버리지"], trows)
        sec = ["%s %s / %s (다시 지난 면적 %s / %s m²)" % (
            sector_label(sid), fpct(s.get("final_swath_pct")), fpct(s.get("final_pct")),
            fm2(s.get("dup_swath_m2")), fm2(s.get("dup_m2"))) for sid, s in sorted(ep["sectors"].items())]
        lines += ["", "섹터 최종 커버리지 (계획 폭 / 카메라): " + (" · ".join(sec) or "-"),
                  "드론 간 중복 (배정 섹터 안, 이동 중 포함, 계획 폭 / 카메라): %s / %s m²"
                  % (fm2(ep.get("overlap_swath_m2")), fm2(ep.get("overlap_m2"))),
                  "임무 완료 시간(첫 계획 수락 → 마지막 작업 끝): %s초 · 비행 시간(첫 명령 → 마지막 작업 끝): %s초"
                  % (f1(ep.get("mission_s")), f1(ep.get("flight_s"))), ""]
        if ep["faults"]:
            frows = [[r["drone"], r["kind"], r["sector"], f1(r["detect_s"]),
                      f1(r["home_s"]) + (" (관측 한도)" if r.get("forced") else ""),
                      r["reassigned_to"] or "-", f1(r["reassign_s"]), f1(r["complete_s"]),
                      fpct(r.get("cover_at_fail_swath")), fpct(r.get("cover_final_swath"))] for r in ep["faults"]]
            lines += md_table(["드론", "장애", "섹터", "감지(초)", "착륙(초)", "재배정 드론", "착륙→재배정 계획(초)",
                               "장애→섹터 완료(초)", "장애 드론 커버리지(계획 폭)", "최종 커버리지(계획 폭)"], frows)
            lines.append("")
    lines += ["## 6. 계산 방법", ""] + METHODS
    with open(os.path.join(out_dir, "kpi_report.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    with open(os.path.join(out_dir, "kpi_compare.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["setup", "scenario", "mode", "runs_used", "runs_total", "cover_two_sectors_swath_pct",
                    "cover_fault_sector_swath_pct", "detect_s", "land_s", "observe_limit_count", "faults",
                    "sector_completed", "complete_s", "redundant_swath_m2", "flight_s"])
        for r in comp:
            w.writerow([r["setup"], r["scenario"], r["mode"], r["runs"], r["total"], num(r["cover_all"]),
                        num(r["cover_fault"]), num(r["detect_s"]), num(r["land_s"]), r["forced"], r["faults"],
                        r["complete_n"], num(r["complete_s"]), num(r["dup_m2"]), num(r["flight_s"])])
    with open(os.path.join(out_dir, "kpi_tasks.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["run", "mode", "setup", "scenario", "passed", "task_id", "drone", "sector", "split", "state",
                    "cmds_ok", "cmds_total", "errors", "dispatch_s", "takeoff_s", "search_s", "search_done",
                    "land_s", "total_s", "path_m", "search_agl_m", "own_swath_pct", "own_camera_pct",
                    "plan_swath_pct"])
        for ep in episodes:
            for t in ep["tasks"]:
                w.writerow([ep["run"], ep.get("mode"), ep.get("setup_id"), ep.get("scenario") or "", ep.get("passed"),
                            t["task_id"], t["drone"], t.get("sector") or "", t.get("split"), t.get("state") or "",
                            t["cmds_ok"], t["cmds_total"], " ".join(t["errors"]), num(t["dispatch_s"]),
                            num(t["takeoff_s"]), num(t["search_s"]), t["search_done"], num(t["land_s"]),
                            num(t["total_s"]), num(t["path_m"]), num(t.get("agl_m")), num(t.get("own_swath_pct")),
                            num(t.get("own_pct")), num(t.get("plan_pct"))])
    with open(os.path.join(out_dir, "kpi_episodes.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["run", "mode", "setup", "scenario", "passed", "mission_s", "flight_s", "sectors",
                    "sector_swath_pct", "sector_camera_pct", "sector_swath_dup_m2", "sector_camera_dup_m2",
                    "drone_overlap_swath_m2", "drone_overlap_camera_m2", "fault_drone", "fault_kind", "detect_s",
                    "land_s", "land_source", "observe_limit", "reassign_s", "complete_s", "cover_at_fail_swath_pct",
                    "cover_final_swath_pct", "cover_at_fail_camera_pct", "cover_final_camera_pct"])
        for ep in episodes:
            secs = sorted(ep["sectors"].items())
            fr = ep["faults"][0] if ep["faults"] else {}
            w.writerow([ep["run"], ep.get("mode"), ep.get("setup_id"), ep.get("scenario") or "", ep.get("passed"),
                        num(ep.get("mission_s")), num(ep.get("flight_s")), " ".join(sid for sid, _ in secs),
                        " ".join(f1(s.get("final_swath_pct")) for _, s in secs),
                        " ".join(f1(s.get("final_pct")) for _, s in secs),
                        " ".join("%.0f" % (s.get("dup_swath_m2") or 0) for _, s in secs),
                        " ".join("%.0f" % (s.get("dup_m2") or 0) for _, s in secs),
                        num(ep.get("overlap_swath_m2")), num(ep.get("overlap_m2")),
                        fr.get("drone", ""), fr.get("kind", ""), num(fr.get("detect_s")), num(fr.get("home_s")),
                        fr.get("land_src") or "", fr.get("forced", ""), num(fr.get("reassign_s")),
                        num(fr.get("complete_s")), num(fr.get("cover_at_fail_swath")),
                        num(fr.get("cover_final_swath")), num(fr.get("cover_at_fail")), num(fr.get("cover_final"))])
    with open(os.path.join(out_dir, "kpi_position.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["run", "drone", "samples", "h_median_m", "h_p95_m", "h_max_m", "still_samples",
                    "still_h_median_m", "still_h_p95_m", "bias_east_m", "bias_north_m", "v_median_m", "v_p95_m",
                    "ground_alt_m", "lag_s", "lag_corrected_moving_median_m"])
        for p in positions:
            w.writerow([p["run"], p["drone"], p["n"], num(p["h_med"]), num(p["h_p95"]), num(p["h_max"]),
                        p["still_n"], num(p["still_med"]), num(p["still_p95"]), num(p["bias_e"]),
                        num(p["bias_n"]), num(p["v_med"]), num(p["v_p95"]), num(p["ground_alt_m"]),
                        num(p["lag_s"]), num(p["lag_med"])])
    with open(os.path.join(out_dir, "kpi_data_quality.csv"), "w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["run", "mode", "drone", "protocol", "samples", "median_s", "p95_s", "max_gap_s",
                    "gaps_over_3s_other", "gaps_over_3s_link_down", "unexpected_null", "env_limited_null",
                    "expected_null"])
        for q in quality:
            w.writerow([q["run"], q.get("mode"), q["drone"], q["protocol"], q["samples"], num(q["median_s"]),
                        num(q["p95_s"]), num(q["max_gap_s"]), q["gaps_other"], q["gaps_fault"],
                        " ".join("%s=%.3f" % kv for kv in sorted(q["unexpected_null"].items())),
                        " ".join("%s=%.3f" % kv for kv in sorted(q["env_null"].items())),
                        " ".join(q["expected_null"])])
    chosen = setup_id or "(기록 없음)"
    return {"compare": comp_table, "summary": [r for r in summ if r[0] == chosen]}


# ======================================================================== 실행

def latest_probe():
    files = sorted(glob.glob(os.path.join(LOG_DIR, "map_probe_*.json")), key=os.path.getmtime)
    return files[-1] if files else None


def make_ctx(mission_file, probe_file, swath=None):
    terrain, frame = None, Frame(*HOME)
    if probe_file and os.path.exists(probe_file):
        with open(probe_file, encoding="utf-8") as f:
            probe = json.load(f)
        origin = probe.get("origin") or HOME
        frame = Frame(origin[0], origin[1])
        terrain = Terrain(probe)
    sectors = load_sectors(mission_file, frame)
    return Ctx(frame, terrain, sectors, probe_file if terrain else None, mission_file, swath)


def main():
    ap = argparse.ArgumentParser(description="실행 기록으로 계획서 KPI 계산 (새 비행 불필요)")
    ap.add_argument("--logs", default=LOG_DIR, help="live_*·base_* 기록 폴더가 있는 곳 (기본 ~/skybuddy/logs)")
    ap.add_argument("--runs", nargs="*", help="이 기록만 (폴더 이름 또는 경로)")
    ap.add_argument("--out", default=OUT_DIR, help="결과 폴더 (기본 ~/skybuddy/kpi)")
    ap.add_argument("--mission", default=MISSION_FILE, help="섹터가 든 임무 파일 (기본 mission-101)")
    ap.add_argument("--probe", default=None, help="지형 측정 파일 (기본: logs 의 최신 map_probe_*.json)")
    ap.add_argument("--setup", default=None, help="전후 비교 설정 이름 (sim_setup.txt 첫 낱말, 예: 2026-11-18b)")
    ap.add_argument("--selftest", action="store_true", help="가짜 기록으로 계산식 점검")
    args = ap.parse_args()
    if args.selftest:
        sys.exit(0 if selftest() else 1)

    if args.runs:
        run_dirs = [r if os.path.isdir(r) else os.path.join(args.logs, r) for r in args.runs]
    else:
        run_dirs = sorted(glob.glob(os.path.join(args.logs, "live_*")) + glob.glob(os.path.join(args.logs, "base_*")))
    run_dirs = [d for d in run_dirs if os.path.exists(os.path.join(d, "mission-events.jsonl"))]
    if not run_dirs:
        sys.exit("분석할 기록이 없다: %s/live_*·base_*/mission-events.jsonl" % args.logs)
    if not os.path.exists(args.mission):
        sys.exit("임무 파일이 없다: " + args.mission)
    protocols, swath = load_drone_config(DRONES_FILE)
    ctx = make_ctx(args.mission, args.probe or latest_probe(), swath)
    episodes, quality, positions = analyze(run_dirs, ctx, protocols)
    setup_id = pick_setup(episodes, args.setup)
    out = write_outputs(episodes, quality, positions, args.out, ctx, run_dirs, setup_id)
    n_before = sum(1 for d in run_dirs if os.path.basename(os.path.normpath(d)).startswith("base_"))
    print("기록 %d개 (적용 후 %d · 적용 전 %d) · 시나리오 실행 %d개 · 데이터 품질 %d줄 · 위치 정확도 %d줄"
          % (len(run_dirs), len(run_dirs) - n_before, n_before, len(episodes), len(quality), len(positions)))
    print("지형: %s" % (ctx.terrain_file or "없음(평지로 계산)"))
    print("전후 비교 설정: %s" % (setup_id or "없음"))
    for r in out["compare"]:
        print("  [전후] %s | %s | 실행 %s | 두 섹터 %s | 장애 섹터 %s | 감지 %s | 착륙 %s | 수색 완료 %s | 다시 지난 %s m²"
              % tuple(r[:9]))
    for r in out["summary"]:
        print("  [요약] %s: %s회, 임무 %s초, 커버리지(계획 폭) %s, 명령 %s" % (r[1], r[2], r[3], r[4], r[6]))
    for p in positions:
        print("  [위치] %s %s: 수평 중앙값 %sm (정지 중 %sm), 수직 %sm, 추정 지연 %s초"
              % (p["run"], p["drone"], f2(p["h_med"]), f2(p["still_med"]), f2(p["v_med"]), f2(p["lag_s"])))
    print("결과: %s/kpi_report.md (+ kpi_compare.csv, kpi_tasks.csv, kpi_episodes.csv, kpi_position.csv, "
          "kpi_data_quality.csv)" % args.out)


# ======================================================================== 자체 점검

def selftest():
    print("kpi_report 자체 점검 (가짜 기록)")
    results = []

    def check(name, cond, detail=""):
        results.append(bool(cond))
        print(("  ok   " if cond else "  FAIL ") + name + ("  (%s)" % detail if detail else ""))

    frame = Frame(*HOME)
    square = Polygon([(100, 100), (200, 100), (200, 200), (100, 200)])
    ctx = Ctx(frame, None, {"sector-0-0": {"poly": square, "alt": 30}}, None, "selftest",
              {"drone-01": 60, "drone-02": 60})

    fp = footprint(0, 0, 0.0, 30.0)
    minx, miny, maxx, maxy = fp.bounds
    check("촬영 폭: 지면 위 30m 에서 좌우 약 60m, 앞뒤 약 34m",
          abs((maxx - minx) - 59.9) < 0.2 and abs((maxy - miny) - 33.7) < 0.2,
          "%.1f x %.1f" % (maxx - minx, maxy - miny))
    fp45 = footprint(0, 0, 45.0, 30.0)
    check("기수 45도면 사각형이 돌아간다 (면적은 같음)", abs(fp45.area - fp.area) < 1.0 and fp45.bounds != fp.bounds)

    def ll(x, y):
        return HOME[0] + y / M_PER_DEG, HOME[1] + x / frame.kx

    def fly(path, t0, speed=10.0, dt=0.25, alt=30.0, heading=90.0):
        """path = [(x, y), ...] 를 일정 속도로. (t, tel, sim) 목록."""
        out, t = [], t0
        for (xa, ya), (xb, yb) in zip(path, path[1:]):
            steps = max(1, int(math.hypot(xb - xa, yb - ya) / (speed * dt)))
            for i in range(steps):
                x, y = xa + (xb - xa) * i / steps, ya + (yb - ya) * i / steps
                lat, lon = ll(x, y)
                out.append((t, {"lat": lat, "lon": lon, "relative_alt_m": alt, "heading_deg": heading}, {}))
                t += dt
        lat, lon = ll(*path[-1])
        out.append((t, {"lat": lat, "lon": lon, "relative_alt_m": alt, "heading_deg": heading}, {}))
        return out

    full = fly([(100, 125), (200, 125), (200, 175), (100, 175)], 0.0)
    cov = covered_area(full, 0, 1e9, ctx).intersection(square).area / square.area * 100
    check("두 줄(간격 50m) 지그재그는 섹터를 다 덮는다", cov > 99.9, "%.2f%%" % cov)
    half = fly([(100, 125), (150, 125)], 0.0)
    cov_half = covered_area(half, 0, 1e9, ctx).intersection(square).area / square.area * 100
    expect = 54.95 * 66.85 / 100.0
    check("첫 줄 절반에서 멈추면 약 %.1f%%" % expect, abs(cov_half - expect) < 0.6, "%.2f%%" % cov_half)

    def swath_pct(samples):
        area = swath_area(samples, 0, 1e9, ctx, 60.0)
        return 0.0 if area is None else area.intersection(square).area / square.area * 100

    sw_full, sw_half = swath_pct(full), swath_pct(half)
    check("계획 폭 60m: 두 줄(간격 50m)이면 섹터를 다 지난다", sw_full > 99.9, "%.2f%%" % sw_full)
    check("계획 폭 60m: 첫 줄 절반에서 멈추면 50m x 55m = 27.5%", abs(sw_half - 27.5) < 0.3, "%.2f%%" % sw_half)
    sw_gap = swath_pct([s for s in full if not 5.0 <= s[0] <= 12.0])
    check("3초 넘는 공백(통신 두절)은 직선으로 잇지 않는다: 76.4%", abs(sw_gap - 76.375) < 0.3, "%.2f%%" % sw_gap)
    pcmds = {"p%d" % i: {"type": "goto", "target": {"latitude": ll(x, y)[0], "longitude": ll(x, y)[1]}}
             for i, (x, y) in enumerate([(100, 125), (200, 125), (200, 175), (100, 175), (0, 0)])}
    plan = plan_swath({"commands": sorted(pcmds)}, pcmds, 60.0, frame)
    plan_pct = plan.intersection(square).area / square.area * 100 if plan is not None else 0.0
    check("계획 경로 커버리지 100%, 마지막 이동(홈 귀환)은 뺀다",
          plan_pct > 99.9 and plan is not None and plan.bounds[0] > 99.0, "%.2f%%" % plan_pct)

    # 기록 파일로 전체 흐름: drone-02 가 배터리 부족으로 귀환 -> drone-01 재배정 (적용 후),
    # 같은 장애에서 드론별 스크립트만 있는 경우 (적용 전)
    tmp = tempfile.mkdtemp(prefix="kpi_selftest_")
    try:
        t0 = 1_800_000_000.0

        def iso(t):
            return datetime.fromtimestamp(t, tz=timezone.utc).isoformat()

        def cmd(task, n, ctype):
            return {"command_id": "%s-c%02d" % (task, n), "payload": {"command_type": ctype}}

        def tr(cid, ctype, drone, status, t, code=None):
            return {"logged_at": iso(t), "event": "command_transition", "command_id": cid, "command_type": ctype,
                    "drone_id": drone, "status": status, "updated_at": iso(t),
                    "error": {"code": code} if code else None}

        def write_run(path, events, faults, demos, samples_by_drone, setup):
            os.makedirs(path, exist_ok=True)
            tel_rows = [{"logged_at": iso(t), "drone": drone, "telemetry": dict(tl, timestamp=t), "sim": {}}
                        for drone, samples in samples_by_drone.items() for t, tl, _ in samples]
            for fname, rows in (("mission-events.jsonl", events), ("fault-events.jsonl", faults),
                                ("demos.jsonl", demos), ("telemetry.jsonl", tel_rows)):
                with open(os.path.join(path, fname), "w", encoding="utf-8") as f:
                    f.write("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows))
            with open(os.path.join(path, "sim_setup.txt"), "w", encoding="utf-8") as f:
                f.write(setup + "\n")

        ev = []
        ta = ["B-c01", "B-c02", "B-c03", "B-c04", "B-c05"]
        ev.append({"logged_at": iso(t0), "event": "plan_accepted", "attempt": 1,
                   "tasks": [{"task_id": "B", "drone_id": "drone-02", "area_id": "sector-0-0"}],
                   "commands": [[cmd("B", 1, "takeoff"), cmd("B", 2, "goto"), cmd("B", 3, "goto"),
                                 cmd("B", 4, "goto"), cmd("B", 5, "land")]]})
        ev += [tr(ta[0], "takeoff", "drone-02", "sent", t0 + 1), tr(ta[0], "takeoff", "drone-02", "succeeded", t0 + 15),
               tr(ta[1], "goto", "drone-02", "sent", t0 + 15), tr(ta[1], "goto", "drone-02", "succeeded", t0 + 25),
               tr(ta[2], "goto", "drone-02", "sent", t0 + 25),
               tr(ta[2], "goto", "drone-02", "timed_out", t0 + 85, "WAYPOINT_TIMEOUT"),
               tr(ta[3], "goto", "drone-02", "failed", t0 + 85, "TASK_ABORTED"),
               tr(ta[4], "land", "drone-02", "failed", t0 + 85, "TASK_ABORTED"),
               {"logged_at": iso(t0 + 105), "event": "timeout_return_finished", "task_id": "B",
                "outcome": "landed", "return_leg": "reached"},
               {"logged_at": iso(t0 + 105), "event": "task_finished", "task_id": "B", "state": "failed"}]
        ev.append({"logged_at": iso(t0 + 200), "event": "plan_accepted", "attempt": 2,
                   "tasks": [{"task_id": "A", "drone_id": "drone-01", "area_id": "sector-0-0"}],
                   "commands": [[cmd("A", 1, "takeoff"), cmd("A", 2, "goto"), cmd("A", 3, "goto"),
                                 cmd("A", 4, "goto"), cmd("A", 5, "land")]]})
        ev += [tr("A-c01", "takeoff", "drone-01", "sent", t0 + 201), tr("A-c01", "takeoff", "drone-01", "succeeded", t0 + 215),
               tr("A-c02", "goto", "drone-01", "sent", t0 + 215), tr("A-c02", "goto", "drone-01", "succeeded", t0 + 260),
               tr("A-c03", "goto", "drone-01", "sent", t0 + 260), tr("A-c03", "goto", "drone-01", "succeeded", t0 + 300),
               tr("A-c04", "goto", "drone-01", "sent", t0 + 300), tr("A-c04", "goto", "drone-01", "succeeded", t0 + 360),
               tr("A-c05", "land", "drone-01", "sent", t0 + 360), tr("A-c05", "land", "drone-01", "succeeded", t0 + 400),
               {"logged_at": iso(t0 + 400), "event": "task_finished", "task_id": "A", "state": "succeeded"}]
        after_dir = os.path.join(tmp, "live_selftest")
        write_run(after_dir, ev,
                  [{"logged_at": iso(t0 + 25), "event": "fault_battery_low", "drone": "drone-02", "sent": True}],
                  [{"scenario": "battery", "since": t0 - 1, "until": t0 + 401, "passed": True}],
                  {"drone-02": fly([(100, 125), (150, 125)], t0 + 15),
                   "drone-01": fly([(100, 125), (200, 125), (200, 175), (100, 175)], t0 + 215)},
                  "2099-01-01x 시험")
        protocols = {"drone-01": "mavlink", "drone-02": "ap_dds"}

        episodes, quality, _ = analyze([after_dir], ctx, protocols)
        check("판정 구간 하나로 묶인다 (배터리 부족, 작업 2개)",
              len(episodes) == 1 and episodes[0]["scenario"] == "battery" and len(episodes[0]["tasks"]) == 2)
        ep = episodes[0] if episodes else {"faults": [], "sectors": {}, "tasks": []}
        fr = ep["faults"][0] if ep["faults"] else {}
        check("장애 감지 = 미도달 시간 초과까지 60초", fr.get("detect_s") is not None and abs(fr["detect_s"] - 60) < 0.01,
              str(fr.get("detect_s")))
        check("장애 -> 착륙 80초 (텔레메트리에 착륙이 없으면 귀환 처리 끝 기록)",
              fr.get("home_s") is not None and abs(fr["home_s"] - 80) < 0.01 and fr.get("land_src") == "event",
              str(fr.get("home_s")))
        check("착륙 -> 재배정 계획 95초, drone-01", fr.get("reassign_s") is not None
              and abs(fr["reassign_s"] - 95) < 0.01 and fr.get("reassigned_to") == "drone-01", str(fr.get("reassign_s")))
        check("장애 -> 섹터 수색 완료 375초", fr.get("complete_s") is not None and abs(fr["complete_s"] - 375) < 0.01)
        check("장애 드론 커버리지(카메라) 약 %.1f%%, 최종 100%%" % expect,
              fr.get("cover_at_fail") is not None and abs(fr["cover_at_fail"] - expect) < 0.6
              and fr.get("cover_final") is not None and fr["cover_final"] > 99.9,
              "%s / %s" % (fpct(fr.get("cover_at_fail")), fpct(fr.get("cover_final"))))
        dup = ep["sectors"].get("sector-0-0", {}).get("dup_m2", 0)
        check("재배정으로 다시 찍은 면적(카메라) = 장애 드론이 찍은 면적", abs(dup - 54.95 * 66.85) < 40, "%.0f m²" % dup)
        sec = ep["sectors"].get("sector-0-0", {})
        check("계획 폭: 장애 드론 27.5%, 재배정 뒤 섹터 100%, 다시 지난 면적 2,750m²",
              fr.get("cover_at_fail_swath") is not None and abs(fr["cover_at_fail_swath"] - 27.5) < 0.3
              and (sec.get("final_swath_pct") or 0) > 99.9 and abs(sec.get("dup_swath_m2", 0) - 2750) < 30,
              "%s / %s / %s m²" % (fpct(fr.get("cover_at_fail_swath")), fpct(sec.get("final_swath_pct")),
                                   fm2(sec.get("dup_swath_m2"))))
        task_b = next((t for t in ep["tasks"] if t["task_id"] == "B"), {})
        check("명령 성공 2/5, 실패 코드 TASK_ABORTED·WAYPOINT_TIMEOUT",
              task_b.get("cmds_ok") == 2 and task_b.get("errors") == ["TASK_ABORTED", "WAYPOINT_TIMEOUT"])
        task_a = next((t for t in ep["tasks"] if t["task_id"] == "A"), {})
        check("구간 시간: 이륙 14초, 수색 85초(마지막 이동은 귀환이라 뺌), 착륙 40초, 전체 199초",
              task_a.get("takeoff_s") == 14 and task_a.get("search_s") == 85 and task_a.get("land_s") == 40
              and task_a.get("total_s") == 199)
        check("적용 후 기록: mode=after, 설정 이름 = sim_setup.txt 첫 낱말",
              ep.get("mode") == "after" and ep.get("setup_id") == "2099-01-01x", "%s %s" % (ep.get("mode"), ep.get("setup_id")))
        q2 = next((q for q in quality if q["drone"] == "drone-02"), {})
        check("데이터 품질: drone-02 의 AP_DDS 미제공 필드는 '예상'으로 따로",
              "vibration_x" in q2.get("expected_null", []) and "vibration_x" not in q2.get("unexpected_null", {}))
        check("데이터 품질: drone-02 gps_fix_type·gps_eph 는 '환경 한계'로 따로",
              "gps_fix_type" in q2.get("env_null", {}) and "gps_eph" in q2.get("env_null", {})
              and "gps_fix_type" not in q2.get("unexpected_null", {}))

        # 적용 전: 같은 장애, 드론별 스크립트. 감지·재배정 없음, 기체가 스스로 귀환해 70초에 내려앉음
        t1 = t0 + 10_000
        bid = "base-001-drone-02"
        bev = [{"logged_at": iso(t1), "event": "plan_accepted", "attempt": 1, "mode": "before",
                "tasks": [{"task_id": bid, "drone_id": "drone-02", "area_id": "sector-0-0"}],
                "commands": [[cmd(bid, 1, "takeoff"), cmd(bid, 2, "goto"), cmd(bid, 3, "goto"),
                              cmd(bid, 4, "goto"), cmd(bid, 5, "land")]]}]
        bev += [tr(bid + "-c01", "takeoff", "drone-02", "sent", t1 + 1),
                tr(bid + "-c01", "takeoff", "drone-02", "succeeded", t1 + 15),
                tr(bid + "-c02", "goto", "drone-02", "sent", t1 + 15),
                tr(bid + "-c02", "goto", "drone-02", "succeeded", t1 + 25),
                tr(bid + "-c03", "goto", "drone-02", "sent", t1 + 25),
                tr(bid + "-c03", "goto", "drone-02", "timed_out", t1 + 85, "NOT_REACHED"),
                tr(bid + "-c04", "goto", "drone-02", "cancelled", t1 + 85, "NOT_SENT"),
                tr(bid + "-c05", "land", "drone-02", "cancelled", t1 + 85, "NOT_SENT"),
                {"logged_at": iso(t1 + 110), "event": "baseline_watch_finished", "task_id": bid,
                 "drone_id": "drone-02", "outcome": "landed"},
                {"logged_at": iso(t1 + 110), "event": "task_finished", "task_id": bid, "state": "failed"}]
        lat_h, lon_h = ll(150, 125)
        rest = [(t1 + 20.25 + 0.25 * i, {"lat": lat_h, "lon": lon_h, "relative_alt_m": 30.0 if i < 199 else 0.0,
                                         "heading_deg": 90.0, "vz": 0.0}, {}) for i in range(360)]
        before_dir = os.path.join(tmp, "base_selftest")
        write_run(before_dir, bev,
                  [{"logged_at": iso(t1 + 25), "event": "fault_battery_low", "drone": "drone-02", "sent": True}],
                  [{"scenario": "battery", "since": t1 - 1, "until": t1 + 111, "passed": None, "mode": "before"}],
                  {"drone-02": fly([(100, 125), (150, 125)], t1 + 15) + rest},
                  "2099-01-01x 시험 / 적용 전(드론별 개별 운용)")

        eps2, quality2, _ = analyze([after_dir, before_dir], ctx, protocols)
        setup = pick_setup(eps2)
        before_ep = next((e for e in eps2 if e.get("mode") == "before"), {})
        check("적용 전 기록(base_*): mode=before, 같은 설정 이름, 전후 비교 설정으로 골라짐",
              before_ep.get("setup_id") == "2099-01-01x" and setup == "2099-01-01x", str(setup))
        crow = {r["mode"]: r for r in compare_rows(eps2, setup) if r["scenario"] == "battery"}
        b, a = crow.get("before") or {}, crow.get("after") or {}
        check("적용 전: 감지 없음, 착륙 45초(텔레메트리), 장애 섹터 27.5%, 수색 완료 0/1",
              b.get("detect_s") is None and b.get("land_s") is not None and abs(b["land_s"] - 45) < 0.01
              and b.get("cover_fault") is not None and abs(b["cover_fault"] - 27.5) < 0.3
              and b.get("complete_n") == 0 and b.get("faults") == 1,
              str({k: b.get(k) for k in ("detect_s", "land_s", "cover_fault", "complete_n", "faults")}))
        check("적용 후: 감지 60초, 장애 섹터 100%, 수색 완료 1/1(375초), 다시 지난 면적 약 2,750m²",
              a.get("detect_s") is not None and abs(a["detect_s"] - 60) < 0.01
              and (a.get("cover_fault") or 0) > 99.9 and a.get("complete_n") == 1
              and abs((a.get("complete_s") or 0) - 375) < 0.01 and abs((a.get("dup_m2") or 0) - 2750) < 30,
              str({k: a.get(k) for k in ("detect_s", "cover_fault", "complete_n", "complete_s", "dup_m2")}))

        # 위치 정확도: 0~5초 지상, 5~25초 동쪽으로 10m/s, 25~35초 제자리 (고도 30m)
        def path(t):
            if t < 5:
                return 0.0, 0.0, 0.0, 0.0, 0.0
            if t < 25:
                return 10.0 * (t - 5), 0.0, 30.0, 0.0, 10.0
            return 200.0, 0.0, 30.0, 0.0, 0.0

        def pos_case(shift_e, delay):
            samples = []
            for i in range(141):                        # 텔레메트리 4Hz, delay 초 늦은 위치
                t = i * 0.25
                x, y, rel, vn, ve = path(t - delay)
                lat, lon = ll(x, y)
                samples.append((t, {"lat": lat, "lon": lon, "relative_alt_m": rel, "vx": vn, "vy": ve,
                                    "vz": 0.0}, {}))
            truth = []
            for i in range(108):                        # 참값 3Hz, 동쪽으로 shift_e m
                x, y, rel, _, _ = path(i / 3.0)
                truth.append((i / 3.0, x + shift_e, y, 583.0 + rel))
            tasks = {"T": {"drone": "drone-01", "first_sent": 0.0, "finished_t": 35.0}}
            rows = position_rows("selftest", {"drone-01": samples}, {"drone-01": truth}, tasks, ctx)
            return rows[0] if rows else {}

        p1 = pos_case(2.0, 0.0)
        check("위치: 참값이 동쪽 2m 옆이면 수평 오차 2m, 치우침 동 -2m, 수직 0m",
              p1.get("h_med") is not None and abs(p1["h_med"] - 2.0) < 0.05
              and p1.get("bias_e") is not None and abs(p1["bias_e"] + 2.0) < 0.05
              and p1.get("v_med") is not None and p1["v_med"] < 0.05,
              "%s / %s / %s" % (f2(p1.get("h_med")), f2(p1.get("bias_e")), f2(p1.get("v_med"))))
        p2 = pos_case(0.0, 0.3)
        check("위치: 보고가 0.3초 늦으면 추정 지연 0.3초, 정지 중 오차 0m",
              p2.get("lag_s") is not None and abs(p2["lag_s"] - 0.3) < 0.051
              and p2.get("still_med") is not None and p2["still_med"] < 0.05,
              "%s초 / %sm" % (f2(p2.get("lag_s")), f2(p2.get("still_med"))))

        out_dir = os.path.join(tmp, "out")
        write_outputs(eps2, quality2, [p1, p2], out_dir, ctx, [after_dir, before_dir], setup)
        with open(os.path.join(out_dir, "kpi_report.md"), encoding="utf-8") as f:
            md = f.read()
        check("보고서 파일이 만들어진다 (전후 비교 표, 위치 정확도 포함)",
              all(os.path.exists(os.path.join(out_dir, n)) for n in
                  ("kpi_report.md", "kpi_compare.csv", "kpi_position.csv", "kpi_tasks.csv"))
              and "적용 전(개별 운용)" in md and "## 3. 위치 정확도" in md)
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    ok = all(results)
    print("자체 점검: %d/%d 통과" % (sum(results), len(results)))
    return ok


if __name__ == "__main__":
    main()
