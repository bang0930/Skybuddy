#!/usr/bin/env python3
"""통합 지휘 '적용 전' 비교 실행: LLM·미들웨어 없이, 드론마다 따로 짠 임무 스크립트로 같은 경로를 난다.

  bash ~/skybuddy/baseline.sh normal|battery|link|timeout     (ROS 2 환경을 불러 이 파일을 실행한다)

전제
  AirSim(산악 맵) + bash ~/skybuddy/start_hetero_sim.sh 로 SITL 2대가 떠 있을 것.
  run_live.sh(미들웨어)는 꺼져 있을 것. MAVLink 포트(UDP 14561)는 한 프로그램만 쓸 수 있다.

같은 조건 (적용 후 = run_live.sh demo 와 비교하려고)
  경로: run_live 기록의 계획에서 drone-01 남(sector-0-0)·drone-02 북(sector-1-1) 명령을 그대로 가져온다
        (이륙 고도, 지그재그 웨이포인트, 홈 귀환, 착륙). 사람이 드론마다 미리 정해 준 배정과 같다.
  장애: run_live.sh demo 와 같은 값(FAULTS)과 같은 환경 모델(SKYBUDDY_SIM_MODEL=1).
  웨이포인트 제한 시간: 미들웨어와 같은 식 max(60초, 구간 거리 / 2.5m/s).

다른 점 (적용 전)
  드론끼리 상태를 모르고, 장애를 알아채 귀환시키거나 못 끝낸 섹터를 다른 드론에 넘기는 기능이 없다.
  기체 자체 failsafe(배터리·통신 귀환)만 동작한다.
  - 웨이포인트에 제한 시간 안에 못 가면 그 드론의 스크립트는 더 명령하지 않고 지켜본다.
  - 기체가 스스로 내려앉으면 끝. 관측 한도(--observe, 기본 180초)가 지나도 공중이면 실험을 끝내려고
    홈으로 보내 착륙시킨다 (감지가 아니라 실험 종료 처리로 기록).

기록: ~/skybuddy/logs/base_<시각>/ (telemetry.jsonl, fault-events.jsonl, mission-events.jsonl, demos.jsonl,
      sim_setup.txt). kpi_report.py 가 live_* 와 함께 읽어 '적용 전'으로 비교한다.
"""
import argparse
import glob
import json
import os
import subprocess
import sys
import threading
import time
from datetime import datetime, timezone

HERE = os.path.dirname(os.path.abspath(__file__))
# 개발 환경(평면 구조, ~/skybuddy)과 팀 저장소(services/simulation/scripts) 어느 쪽에서도 돈다.
BASE = HERE if os.path.exists(os.path.join(HERE, "kpi_mission.py")) else os.path.dirname(HERE)
if BASE != HERE:
    sys.path.insert(0, os.path.join(BASE, "app"))
LOG_DIR = os.path.expanduser("~/skybuddy/logs")
DRONES_FILE = os.path.join(BASE, "scenarios", "drones.sitl.json")
FAULT_PY = os.path.join(HERE, "fault.py")

# run_live.sh demo 와 같은 값. 거기를 바꾸면 여기도 같이 바꾼다 (SIM_SETUP 줄도 같이 기록된다).
FAULTS = {
    "normal": [],
    "link": [["link", "drone-01", "range", "--degraded-m", "120", "--down-m", "200", "--rtl-below", "30"]],
    "battery": [["battery", "drone-01", "0", "--from", "35", "--drain", "315", "--rtl-at", "30"]],
    "timeout": [["stall", "drone-02", "--after-takeoff", "20"]],
}
ASSIGN = {"drone-01": "sector-0-0", "drone-02": "sector-1-1"}   # run_live 의 PLAN1 과 같은 배정
WAYPOINT_TIMEOUT_S = 60.0       # 미들웨어 dispatcher 와 같은 식: max(60초, 구간 거리 / 최소 속도)
MIN_GROUND_SPEED_M_S = 2.5
LANDED_ALT_M = 1.5
LANDED_HOLD_S = 5.0


def now_iso():
    return datetime.now(timezone.utc).isoformat()


class EventLog:
    """미들웨어 이벤트 기록과 같은 모양으로 남긴다 (kpi_report.py 가 그대로 읽는다)."""

    def __init__(self, path):
        self.path = path
        self.lock = threading.Lock()

    def write(self, event, **fields):
        row = {"logged_at": now_iso(), "event": event}
        row.update(fields)
        with self.lock, open(self.path, "a", encoding="utf-8") as f:
            f.write(json.dumps(row, ensure_ascii=False) + "\n")

    def transition(self, task_id, cid, ctype, drone, status, code=None, message=None):
        self.write("command_transition", mission_id="mission-101", task_id=task_id, command_id=cid,
                   command_type=ctype, drone_id=drone, status=status, updated_at=now_iso(),
                   error={"code": code, "message": message} if code else None)


def reference_plan(from_run=None):
    """run_live 기록에서 drone-01 남·drone-02 북 계획의 명령(payload 목록)을 가져온다."""
    if from_run:
        runs = [from_run if os.path.isdir(from_run) else os.path.join(LOG_DIR, from_run)]
    else:
        runs = sorted(glob.glob(os.path.join(LOG_DIR, "live_*")), reverse=True)
    for run in runs:
        path = os.path.join(run, "mission-events.jsonl")
        if not os.path.exists(path):
            continue
        with open(path, encoding="utf-8") as f:
            lines = f.readlines()
        for line in reversed(lines):
            try:
                e = json.loads(line)
            except json.JSONDecodeError:
                continue
            if e.get("event") != "plan_accepted":
                continue
            got = {}
            cmd_lists = e.get("commands") or []
            for i, task in enumerate(e.get("tasks") or []):
                drone = task.get("drone_id")
                if ASSIGN.get(drone) == task.get("area_id") and i < len(cmd_lists):
                    got[drone] = [c.get("payload") or {} for c in cmd_lists[i]]
            if len(got) == len(ASSIGN):
                return run, got
    sys.exit("!! 경로를 가져올 계획(drone-01 남·drone-02 북)을 run_live 기록에서 찾지 못했다. "
             "run_live.sh demo normal 을 한 번 돌린 뒤 다시 하거나 --from-run 으로 기록을 지정할 것")


def load_drones():
    with open(DRONES_FILE, encoding="utf-8") as f:
        cfg = json.load(f)
    return {d["drone_id"]: d for d in cfg.get("drones", [])}


def sim_setup_line():
    try:
        sys.path.insert(0, HERE)
        from mission_check import current_sim_setup
        return current_sim_setup() or ""
    except Exception:  # noqa: BLE001 - 표시용이라 없어도 된다
        return ""


def apply_faults(scenario):
    base = [sys.executable, FAULT_PY]
    subprocess.run(base + ["clear"], check=False, stdout=subprocess.DEVNULL)
    for args in FAULTS[scenario]:
        print("장애:", " ".join(args), flush=True)
        subprocess.run(base + args + ["--config", DRONES_FILE], check=True)


def clear_faults():
    subprocess.run([sys.executable, FAULT_PY, "clear"], check=False, stdout=subprocess.DEVNULL)


def watch_until_landed(drone, limit_s, say):
    """적용 전: 스크립트는 아무 명령도 하지 않고 지켜본다. 내려앉으면 'landed', 한도가 지나면 'airborne'."""
    end = time.time() + limit_s
    calm_since = None
    while time.time() < end:
        t = drone.get_telemetry()
        if t is None:                 # 통신 두절 중이면 아무것도 안 온다
            calm_since = None
            continue
        rel, vz = t.get("relative_alt_m"), t.get("vz")
        if rel is not None and rel < LANDED_ALT_M and (vz is None or abs(vz) < 0.3):
            calm_since = calm_since or time.time()
            if time.time() - calm_since >= LANDED_HOLD_S:
                return "landed"
        else:
            calm_since = None
    say("관측 한도 %.0f초 동안 내려앉지 않음" % limit_s)
    return "airborne"


def fly(drone_id, cfg, payloads, log, task_id, observe_s, results):
    from kpi_mission import execute_waypoint, make_drone

    def say(msg):
        print("[%s] %s" % (drone_id, str(msg).strip()), flush=True)

    cids = ["%s-c%02d" % (task_id, i + 1) for i in range(len(payloads))]
    protocol = "ros2" if cfg.get("protocol") == "ap_dds" else "mavlink"
    state = "failed"
    drone = None
    try:
        drone = make_drone(cfg["connection_string"], drone_id, protocol).connect()
    except Exception as e:  # noqa: BLE001
        say("연결 실패: %s" % e)
        log.write("task_finished", mission_id="mission-101", task_id=task_id, drone_id=drone_id, state="failed")
        results[drone_id] = "connect_failed"
        return
    try:
        first = drone.get_telemetry() or {}
        home = (first.get("lat"), first.get("lon"))
        alt = float(payloads[0].get("altitude_m") or 30)
        failed_at = None
        for i, p in enumerate(payloads):
            ctype = p.get("command_type")
            log.transition(task_id, cids[i], ctype, drone_id, "sent")
            if ctype == "takeoff":
                try:
                    drone.takeoff(alt)            # 목표 고도 도달까지 기다린다 (계약)
                    log.transition(task_id, cids[i], ctype, drone_id, "succeeded")
                except Exception as e:  # noqa: BLE001
                    log.transition(task_id, cids[i], ctype, drone_id, "failed", "TAKEOFF_FAILED", str(e))
                    failed_at = i
                    break
            elif ctype == "goto":
                tgt = p.get("target") or {}
                lat, lon = tgt.get("latitude"), tgt.get("longitude")
                a = float(tgt.get("altitude_m") or alt)
                t = drone.get_telemetry()
                dist = drone.distance_m(t["lat"], t["lon"], lat, lon) if t else 0.0
                limit = max(WAYPOINT_TIMEOUT_S, dist / MIN_GROUND_SPEED_M_S)
                res = execute_waypoint(drone, lat, lon, a, timeout_s=limit, log=say)
                if res["reached"]:
                    log.transition(task_id, cids[i], ctype, drone_id, "succeeded")
                else:
                    # 적용 전: 개별 스크립트는 자기 드론이 못 간 것만 안다. 귀환·재배정 같은 대응은 없다.
                    log.transition(task_id, cids[i], ctype, drone_id, "timed_out", "NOT_REACHED",
                                   "제한 시간 %.0f초 안에 못 감 (적용 전: 대응 없음)" % limit)
                    failed_at = i
                    break
            elif ctype == "land":
                ok = drone.land()
                log.transition(task_id, cids[i], ctype, drone_id, "succeeded" if ok else "failed",
                               None if ok else "LAND_NOT_CONFIRMED")
                state = "succeeded" if ok else "failed"
            else:
                log.transition(task_id, cids[i], ctype, drone_id, "failed", "UNKNOWN_COMMAND", str(ctype))
                failed_at = i
                break
        if failed_at is not None:
            for j in range(failed_at + 1, len(payloads)):
                log.transition(task_id, cids[j], payloads[j].get("command_type"), drone_id, "cancelled",
                               "NOT_SENT", "앞 명령 실패 뒤 보내지 않음")
            say("임무 중단: 지켜보기만 한다 (최대 %.0f초)" % observe_s)
            outcome = watch_until_landed(drone, observe_s, say)
            log.write("baseline_watch_finished", mission_id="mission-101", task_id=task_id, drone_id=drone_id,
                      outcome=outcome)
            if outcome == "airborne" and home[0] is not None:
                say("실험 종료 처리: 홈으로 보내 착륙시킨다 (감지·대응이 아님)")
                log.write("baseline_experiment_end", mission_id="mission-101", task_id=task_id, drone_id=drone_id)
                execute_waypoint(drone, home[0], home[1], alt, timeout_s=180, log=say)
                drone.land()
            state = "failed"
    except Exception as e:  # noqa: BLE001 - 어떤 경우든 기록을 남기고 착륙을 시도한다
        say("오류: %s - 착륙 시도" % e)
        try:
            drone.land()
        except Exception:  # noqa: BLE001
            pass
        state = "failed"
    finally:
        log.write("task_finished", mission_id="mission-101", task_id=task_id, drone_id=drone_id, state=state)
        results[drone_id] = state
        try:
            drone.close()
        except Exception:  # noqa: BLE001
            pass


def main():
    ap = argparse.ArgumentParser(description="통합 지휘 적용 전(드론별 개별 운용) 비교 실행")
    ap.add_argument("scenario", choices=sorted(FAULTS), help="run_live.sh demo 와 같은 이름")
    ap.add_argument("--from-run", help="경로를 가져올 run_live 기록 (기본: 가장 최근 것)")
    ap.add_argument("--observe", type=float, default=180.0, help="임무가 멈춘 뒤 지켜볼 최대 시간(초)")
    args = ap.parse_args()

    source, plans = reference_plan(args.from_run)
    drones = load_drones()
    missing = [d for d in ASSIGN if d not in drones]
    if missing:
        sys.exit("!! 드론 설정에 없다: %s (%s)" % (", ".join(missing), DRONES_FILE))

    out = os.path.join(LOG_DIR, "base_" + datetime.now().strftime("%Y%m%d_%H%M%S"))
    os.makedirs(out, exist_ok=True)
    # 어댑터의 장애 주입기가 이 경로에 텔레메트리·장애 기록을 남긴다 (run_live 와 같은 환경 모델)
    os.environ["SKYBUDDY_FAULT_LOG"] = os.path.join(out, "fault-events.jsonl")
    os.environ["SKYBUDDY_TELEMETRY_LOG"] = os.path.join(out, "telemetry.jsonl")
    os.environ["SKYBUDDY_SIM_MODEL"] = "1"
    os.environ.setdefault("MIDDLEWARE_DRONES_CONFIG", DRONES_FILE)
    setup = sim_setup_line()
    with open(os.path.join(out, "sim_setup.txt"), "w", encoding="utf-8") as f:
        f.write((setup + " / " if setup else "") + "적용 전(드론별 개별 운용)\n")

    print("=== 적용 전 · %s (기록 %s) ===" % (args.scenario, out))
    print("경로: %s 의 계획 (drone-01 남, drone-02 북)" % os.path.basename(source))
    apply_faults(args.scenario)
    log = EventLog(os.path.join(out, "mission-events.jsonl"))
    tasks, commands = [], []
    for n, (drone, area) in enumerate(sorted(ASSIGN.items()), 1):
        task_id = "base-%03d-%s" % (n, drone)
        tasks.append({"task_id": task_id, "drone_id": drone, "area_id": area, "command_count": len(plans[drone])})
        commands.append([{"command_id": "%s-c%02d" % (task_id, i + 1), "task_id": task_id, "drone_id": drone,
                          "payload": p} for i, p in enumerate(plans[drone])])
    since = time.time()
    log.write("plan_accepted", mission_id="mission-101", attempt=1, mode="before",
              source_run=os.path.basename(source), tasks=tasks, commands=commands)
    results = {}
    threads = []
    for task in tasks:
        th = threading.Thread(target=fly, args=(task["drone_id"], drones[task["drone_id"]], plans[task["drone_id"]],
                                                log, task["task_id"], args.observe, results), daemon=True)
        th.start()
        threads.append(th)
        time.sleep(1.0)               # 두 드론 연결이 동시에 몰리지 않게
    try:
        for th in threads:
            th.join()
    except KeyboardInterrupt:
        print("\n중단: 기록은 남긴다. 드론이 공중이면 AirSim·SITL 을 다시 켤 것")
    finally:
        clear_faults()
    until = time.time()
    with open(os.path.join(out, "demos.jsonl"), "a", encoding="utf-8") as f:
        f.write(json.dumps({"scenario": args.scenario, "since": since, "until": until, "passed": None,
                            "mode": "before", "logged_at": now_iso()}, ensure_ascii=False) + "\n")
    print("=== 끝: %s (%.0f초) ===" % (", ".join("%s %s" % kv for kv in sorted(results.items())), until - since))
    print("기록: %s" % out)


if __name__ == "__main__":
    main()
