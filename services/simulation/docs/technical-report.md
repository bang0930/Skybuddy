# SkyBuddy 시뮬레이션 파트 기술 문서

담당: 이태우 (AirSim·ArduPilot SITL 시뮬레이션 환경, MAVLink·AP_DDS 연동, 검증·KPI)

이 문서는 시뮬레이션 파트의 결과를 한곳에서 찾을 수 있게 정리한 최종 기술 문서다. 신청서 15주차에 정리하기로 한
다섯 가지(AirSim 환경 구성 방법, SITL 연동 절차, 상태 데이터 수집 방식, 비행 스크립트, KPI 측정 결과)를 차례로 다룬다.
따라 하는 순서와 함정은 `setup-guide.md`, 미들웨어·LLM과의 계약은 `../INTERFACE.md`, 구축하며 겪은 문제의 원본
기록은 `engineering-notes.md`에 있다.

## 1. 전체 구성

```
자연어 명령
   │
LLM 오케스트레이터 (Gemini, MCP 클라이언트) ──HTTP──▶ 미들웨어 (MCP 서버)
                                                     계획 검사 → 지그재그 경로·명령 변환 → 드론별 실행
                                                     │  어댑터를 직접 import, 드론마다 연결을 유지
                                           DroneInterface (공통 계약: 메서드 7개, 상태 18필드)
                                             ┌───────────────┴───────────────┐
                                     MavlinkDrone (pymavlink)         Ros2Drone (rclpy)
                                     UDP 14561                        Micro XRCE-DDS Agent, UDP 2019
                                     ArduCopter 4.3 SITL (-I1)        ArduCopter 4.7.1 SITL (-I2, AP_DDS)
                                             └───────────────┬───────────────┘
                                                AirSim (LandscapeMountains, 물리·화면)
```

| 위치 | 돌아가는 것 |
|---|---|
| Windows | AirSim 산악 맵 (`settings.json`에 기체 2대, API 포트 31451) |
| WSL2 Ubuntu 22.04 | SITL 2대, Micro XRCE-DDS Agent, ROS 2 Humble, 미들웨어(시스템 Python 3.10), 오케스트레이터(별도 가상환경, MCP 2.x) |

상위 계층(미들웨어·LLM)은 드론의 통신 방식을 모른다. 프로토콜을 아는 곳은 어댑터를 만드는 한 곳뿐이고,
`tests/test_adapters.py`가 이 성질을 자동으로 검사한다.

## 2. AirSim 환경 구성

- **맵**: LandscapeMountains(산악). 평지 맵(Blocks)으로 먼저 검증한 뒤 경로를 다루는 단계부터 산악 맵을 썼다.
- **기체 설정**: `config/airsim_2vehicle.json` → Windows의 `Documents\AirSim\settings.json`. 두 기체 모두
  `ArduCopter` 타입이라 AirSim은 물리·센서·화면만 맡고 비행 제어는 SITL이 한다.
- **API 포트 31451**: 기본값 41451은 WSL이 미리 잡아 두는 포트 범위(예: 37795~41890) 안에 들어가 AirSim이
  `Error at startup: bind`로 API 서버를 열지 못했다. 범위 밖 값으로 바꿨다.
- **lock-step**: AirSim은 연결된 모든 비행 제어기가 응답해야 시간을 진행한다. 한 기체 준비를 기다린 뒤 다음
  기체를 띄우면 서로를 기다리며 멈추므로, 두 SITL을 먼저 모두 띄운 뒤 준비를 확인한다. 같은 이유로 SITL 하나를
  내리면 시뮬레이션 전체가 멈춘다(장애를 SITL 종료로 만들지 않고 어댑터 안에서 만드는 이유).
- **시연 화면**: `scripts/track_drones.py layout`이 작은 창 1=drone-01, 2=drone-02 카메라(짐벌로 흔들림 제거)를
  배치하고, `scripts/minimap.py`가 섹터·경로·드론 상태 미니맵을 띄운다.
- **탐색 섹터**: `scripts/map_probe.py`로 홈 주변 지형·물체 높이를 25m 격자로 재고, 지형이 홈보다 20~45m 낮은
  북동쪽에 한 변 125m 섹터 4개(2×2, 탐색 고도 30·40·50·60m)를 `scripts/make_sections.py`로 정의했다.
  결과는 미들웨어 임무 파일 `scenarios/missions/mission-101.json`이다. 경로 주변 최고 장애물이 탐색 고도보다
  충분히 낮은지 자동 검사한다.

## 3. SITL 연동 절차

| 기체 | 펌웨어 | 통신 | 연결 |
|---|---|---|---|
| drone-01 | ArduCopter 4.3 | MAVLink | pymavlink `udpin:127.0.0.1:14561` |
| drone-02 | ArduCopter 4.7.1 | AP_DDS (XRCE-DDS → ROS 2) | Micro XRCE-DDS Agent `udp4 -p 2019` → ROS 2 토픽·서비스 |

- `scripts/start_hetero_sim.sh` 한 번으로 Agent와 SITL 2대를 띄우고, 두 기체 준비를 확인한 뒤 파라미터
  (`config/*.parm`: 비행 속도, 기수 고정, DDS 기체 시동 검사 생략)와 자세 루프 튜닝(`scripts/tune_damping.py`)을 넣는다.
- **AP_DDS는 4.7.1이 필요하다.** 4.5의 DDS에는 이륙 서비스가 없어 위치 명령을 보내도 지상에 머문다.
- **DDS 기체는 켤 때마다 저장된 파라미터를 지운다.** 저장값이 파라미터 파일보다 우선해 설정이 적용되지 않는다.
- **GPS 정상 판정**: AirSim GPS는 ArduPilot의 GPS 정상(healthy) 판정을 받지 못한다. 그래서 MAVLink 기체는 강제
  시동, DDS 기체는 시동 검사를 끈다. 같은 이유로 AP_DDS는 GPS 메시지(`/ap/navsat`)를 보내지 않는다(4장).
- **미들웨어 실행**: ROS 2 환경을 불러온 뒤 `PYTHONPATH=services/middleware:$PYTHONPATH`처럼 기존 값 앞에 덧붙인다.
  통째로 바꾸면 ROS 2가 넣어 둔 rclpy 경로가 지워져 AP_DDS 어댑터를 불러오지 못한다.
- **연결 구조**: 미들웨어를 미리 켜 두고 오케스트레이터가 HTTP로 접속한다. 명령마다 미들웨어를 새로 켜면 비행
  도중 명령을 보낸 쪽이 사라지고, MAVLink 포트(UDP 14561)는 한 프로그램만 붙을 수 있어 두 번째 프로세스는 드론을
  잡지 못한다.

## 4. 상태 데이터 수집 방식

### 4-1. 공통 계약

`app/drone_interface.py`의 `DroneInterface`(connect, takeoff, goto, land, disarm, get_telemetry, close)와
`Telemetry` 18필드를 두 어댑터가 똑같이 구현한다. 필드는 항상 모두 있고, 값이 없으면 `None`이다.

| 필드 | 단위·기준 | MAVLink 출처 | AP_DDS |
|---|---|---|---|
| lat, lon | WGS84(도) | GLOBAL_POSITION_INT | 위치·속도 토픽 |
| relative_alt_m | 홈 기준(m) | GLOBAL_POSITION_INT (홈 기준) | 해발(AMSL)을 어댑터가 홈 기준으로 환산 |
| vx, vy, vz | NED(m/s), vz 아래가 양수 | GLOBAL_POSITION_INT | 위치·속도 토픽 |
| heading_deg | 진북 기준 시계방향 0~360 | GLOBAL_POSITION_INT | 위치·속도 토픽 |
| gps_fix_type, gps_eph | 3=3D Fix, 수평 정밀도(m) | GPS_RAW_INT | `/ap/navsat` (AirSim에서는 오지 않음) |
| satellites_visible | 위성 수 | GPS_RAW_INT | 없음 (프로토콜에 없음) |
| battery_voltage_v, battery_remaining_pct | V, % | SYS_STATUS | `/ap/battery` |
| vibration_x/y/z, clipping | 진동, 가속도계 포화 | VIBRATION | 없음 (프로토콜에 없음) |
| link_quality_pct | 0~100% | 장애 주입·환경 모델이 채움 | 같음 |
| timestamp | Unix epoch | O | O |

### 4-2. 프로토콜 차이를 맞춘 방법

| 차이 | MAVLink | AP_DDS | 맞춘 방법 |
|---|---|---|---|
| 갱신 주기 | 약 4Hz | 약 28Hz | 두 기체 모두 약 4Hz로 제공 (로그를 나란히 비교하기 위해) |
| 고도 기준 | 홈 기준 | 해발(AMSL, 지면 약 580m) | 이륙할 때마다 시동 직전 해발 고도를 홈으로 잡아 환산 |
| 전달 방식 | UDP 메시지 스트림 | DDS 토픽, 센서 토픽은 BEST_EFFORT | DDS 구독 QoS를 BEST_EFFORT로 맞춤 |
| 명령 | MAV_CMD_NAV_TAKEOFF, SET_POSITION_TARGET_GLOBAL_INT | `/ap/experimental/takeoff` 서비스, `/ap/cmd_gps_pose` 토픽 | 같은 메서드 이름 뒤에 감춤 |
| 없는 값 | - | 진동·클리핑·위성 수 | 필드는 남기고 `None` |

이륙 완료는 두 어댑터 모두 목표 고도의 95% 도달 시점으로 같다. 명령 수락 시점을 완료로 보면 상승과 첫 이동이
겹친다(MAVLink 첫 구간 10.87초 → 약 5.3초로 정상화).

### 4-3. 연결을 유지한 채 쓸 때

미들웨어는 드론마다 한 번 연결해 두고 명령 단위로 메서드를 부른다. 이때만 드러나는 문제를 어댑터에서 막았다
(자세한 표는 `../INTERFACE.md` 2-1-2).

- MAVLink 수신 버퍼의 오래된 위치를 읽지 않도록 읽기·명령 전에 버퍼를 비운다.
- 모드 변경에도 오는 COMMAND_ACK를 시동·이륙 응답으로 착각하지 않도록 명령 번호가 맞는 응답만 인정한다.
- 착륙을 기다리는 동안에도 위치를 계속 읽는다. 읽지 않으면 미들웨어가 3초 넘는 공백을 연결 끊김으로 본다.
- 홈보다 낮은 곳에 내릴 때는 아직 내려가는 중(vz > 0.15m/s)이면 더 기다린다(최대 300초).

### 4-4. 수집 기록과 품질

실행 폴더(`logs/live_*` 적용 후, `logs/base_*` 적용 전)마다 남는 기록이다.

| 파일 | 내용 |
|---|---|
| `mission-events.jsonl` | 미들웨어 이벤트 (계획 수락·거부, 명령 상태 변화, 귀환·통신 복구, 작업 끝) |
| `telemetry.jsonl` | 미들웨어로 넘긴 텔레메트리 그대로 (약 4Hz, 장애 주입 뒤 값) |
| `fault-events.jsonl` | 장애 주입 (배터리·링크 상태 변화, 기체 귀환, 이동 명령 무시) |
| `demos.jsonl` | 시나리오 판정 구간과 결과 |
| `sim_setup.txt` | 장애 값·환경 모델 설정 이름 (전후 비교는 같은 이름끼리만) |
| `airsim_truth.jsonl` | 적용 후만: AirSim 참값 위치 (약 3Hz). 수집 정확성 비교용 |

12월 1일 기록 기준으로 샘플 간격 중앙값은 두 드론 모두 0.3초였고, 비어 있는 필드는 AP_DDS가 원래 주지 않는
5개(진동 3, 클리핑, 위성 수)와 GPS 2개(gps_fix_type, gps_eph)뿐이었다.

**GPS 2개 필드는 환경 한계다.** ArduPilot 4.7.1 AP_DDS(`AP_DDS_Client.cpp`)는 GPS가 정상 판정을 받지 못하면 GPS
메시지를 보내지 않는다. 토픽 `/ap/navsat`은 존재하지만 BEST_EFFORT로 구독해도 메시지가 없다. 어댑터 코드로 채울 수
없는 값이라 분석 도구는 예상 밖 누락, 프로토콜 미제공, 환경 한계를 따로 표시한다.

## 5. 비행·실험 스크립트

| 스크립트 | 하는 일 |
|---|---|
| `scripts/start_hetero_sim.sh` | Agent + SITL 2대 기동, 준비 확인, 파라미터·튜닝 |
| `scripts/run_live.sh` | 미들웨어 + LLM 오케스트레이터 + AirSim 표시 + 미니맵. `check`(비행 없이 점검), `say "<명령>"`(자연어 명령), `demo normal\|link\|battery\|timeout`(정상 운용·장애 시나리오), `--no-llm`(LLM 없이 같은 배정) |
| `scripts/mission_check.py` | 미들웨어 이벤트로 시나리오 판정. `--follow`, `--scenario`, `--report`(검증 현황), `--selftest` |
| `scripts/fault.py` | 장애 걸기·풀기 (`link`, `battery`, `stall`), `stream`(미들웨어로 넘긴 값 보기), `status`, `clear` |
| `scripts/baseline.sh`, `baseline_run.py` | 통합 지휘 적용 전(드론별 개별 운용) 비교 실행. 적용 후 기록의 계획(`--from-run`)과 같은 경로·장애, 감지·귀환 명령·재배정 없음. 기체 자체 귀환만 동작, 최대 180초 관측(`--observe`) |
| `scripts/rejudge.py` | 판정 도구가 먼저 멈춘 실행을 같은 기준으로 전체 기록에서 다시 판정 |
| `scripts/kpi_report.py` | 실행 기록 → KPI·전후 비교·위치 정확도·데이터 품질 (`kpi/kpi_report.md`와 CSV). `--setup`, `--runs`, `--selftest`(답을 아는 가짜 기록으로 계산식 점검) |
| `scripts/minimap.py` | 미니맵, 적용 후 실행에서 AirSim 참값 위치 기록 |
| `scripts/map_probe.py`, `make_sections.py` | 지형 측정, 섹터 정의·안전 검사 |
| `scripts/run_plan.py` | LLM 없이 같은 배정 제출 (리허설) |
| `scripts/speed_check.py`, `apply_params.py`, `tune_damping.py` | 두 기체 실제 속도 비교·맞춤, 자세 튜닝 |
| `scripts/session_check.py`, `fault_live_check.py` | 연결 한 번에 임무 두 번, 실제 SITL에서 장애 주입 확인 |

### 5-1. 장애·환경 모델

SITL은 배터리가 줄지 않고 통신도 끊기지 않으므로, 어댑터가 텔레메트리 샘플마다 값을 바꿔 미들웨어가 읽는 경로
그대로 넣는다(`app/fault_injection.py`).

| 항목 | 정상(환경 모델) | 장애 (demo 설정) | 기체 동작 |
|---|---|---|---|
| 배터리 | 비행 중 분당 4% 감소 | drone-01 35%에서 빠르게 감소 | 30% 미만이면 기체가 스스로 귀환 |
| 링크 품질 | 홈에서 멀수록 천천히 감소(400m 80%) | drone-01 120m부터 악화, 200m에서 0% | 30% 미만이 3초 이어지면 끊기기 전에 귀환 |
| 웨이포인트 미도달 | - | drone-02가 다음 이동 명령 1번 무시 | 그 자리에 머무름 (스스로 귀환 없음) |

미들웨어는 웨이포인트 제한 시간(구간 거리에 따라 최소 60초)을 넘기면 `WAYPOINT_TIMEOUT`으로 작업을 멈추고, 통신이
되면 귀환 후 착륙시킨다. 텔레메트리가 3초 넘게 없으면 연결 끊김(`LINK_LOST`)으로 본다.

## 6. KPI 측정 방법과 결과

### 6-1. 지표

| 지표 | 계산 |
|---|---|
| 임무 수행 시간 | 첫 명령부터 마지막 작업 끝까지, 작업별 이륙·수색·착륙 구간 |
| 탐색 구역 커버리지 | 비행 궤적을 계획 폭(60m, 경로 생성기의 줄 간격 기준) 띠로 넓혀 섹터와 겹친 비율. 지상 구간과 3초 넘는 위치 공백은 잇지 않음. 카메라 화각(89.9°) 기준 값은 참고로 함께 계산 |
| 중복 탐색 | 같은 섹터를 맡은 작업들이 함께 지난 면적(재배정 때 다시 지난 부분), 서로 다른 드론이 배정 섹터 안에서 함께 지난 면적 |
| 명령 실행 성공 | 작업별 명령 성공/전체, 실패 코드 |
| 장애 대응 | 장애 발생 → 미들웨어 감지, 착륙, 재배정 계획, 섹터 수색 완료까지 시간 |
| 데이터 품질 | 필드별 빈 값 비율, 샘플 간격, 3초 넘는 공백 |
| 수집 정확성 | 미들웨어가 받은 위치와 AirSim 참값의 차이. 보고 지연을 추정(0.05초 간격 탐색)해 보정한 이동 중 오차 |

커버리지 기준을 계획 폭으로 둔 이유: 섹터 지형이 홈보다 낮아 실제 지면 위 높이가 50~105m이고, 이때 카메라 사각형
폭이 약 100~210m로 섹터 한 변(125m)과 비슷해 한두 줄만 지나도 섹터 대부분이 찍힌 것으로 계산된다.

### 6-2. 통합 지휘 적용 전후 비교 (2026-12-01, 설정 2026-11-18b)

적용 전 = 드론마다 따로 짠 스크립트로 같은 경로·같은 장애 (감지·귀환 명령·재배정 없음, 기체 자체 귀환만).
적용 후 = run_live 시연에서 시나리오가 정상적으로 끝난 실행.

| 시나리오 | 구분 | 실행 | 두 섹터 커버리지 | 장애 섹터 커버리지 | 장애 감지(초) | 장애 후 착륙(초) | 장애 섹터 수색 완료 | 비행 시간(초) |
|---|---|---|---|---|---|---|---|---|
| 정상 운용 | 적용 전 | 2 | 99.9% | - | - | - | - | 208.3 |
| 정상 운용 | 적용 후 | 1 | 99.9% | - | - | - | - | 205.1 |
| 배터리 부족 | 적용 전 | 2 | 73.2% | 46.4% | 없음 | 65.1 | 0/2 | 209.6 |
| 배터리 부족 | 적용 후 | 1 | 100.0% | 100.0% | 47.6 | 64.9 | 1/1 (318.9초) | 365.5 |
| 웨이포인트 미도달 | 적용 전 | 2 | 54.5% | 9.4% | 없음 | 304.5* | 0/2 | 360.9 |
| 웨이포인트 미도달 | 적용 후 | 2 | 99.8% | 99.8% | 60.1 | 125.7 | 2/2 (평균 373.1초) | 426.5 |
| 통신 두절 | 적용 전 | 1 | 74.4% | 48.8% | 없음 | 66.4 | 0/1 | 207.9 |
| 통신 두절 | 적용 후 | 1 | 74.4% | 48.9% | 44.9 | 66.2 | 재배정 없음 | 205.3 |

\* 기체가 스스로 돌아오지 않아 3분 관측 뒤 실험 종료 귀환시킨 값.

- 장애 섹터 수색 완료: 적용 전 0/4 → 적용 후 3/3. 이전 설정(11/17~18)의 재배정 수색 4회도 모두 완료.
- 재배정 드론은 섹터를 처음부터 수색해, 장애 드론이 이미 지난 부분을 다시 지난다(배터리 부족 7,404㎡ = 섹터의 47%,
  미도달 1,464㎡ = 9%).
- LLM 계획 13건 모두 첫 제출에 수락. 결과로 쓴 5회에서 장애를 건 드론을 뺀 작업 9개의 명령 81개 모두 성공.
- 적용 후 9회 중 4회(기체 흔들림 1, AirSim 그래픽 오류 1, 시나리오 도중 실행 중단 2)는 시나리오가 정상적으로 끝나지
  않아 결과에서 뺐다. 판정 도구만 먼저 멈춘 미도달 2회는 `rejudge.py`로 전체 기록을 다시 판정했다(통과).

### 6-3. 수집 정확성 (적용 후 8회, 드론 15건)

| 항목 | drone-01 (MAVLink) | drone-02 (AP_DDS) |
|---|---|---|
| 정지 중 수평 오차 중앙값 | 0.01~0.02m | 0.04~0.35m |
| 이동 중 수평 오차 중앙값 (지연 0.2초 보정 뒤) | 0.16~0.18m | 0.41~0.45m |
| 수직 오차 중앙값 | 1.42~1.55m (실행마다 거의 일정) | 0.01~0.15m |
| 샘플 간격 중앙값 | 0.3초 | 0.3초 |

보정 전 전체 수평 오차 중앙값은 0.05~1.27m였고, 큰 값은 움직이는 동안 위치가 약 0.2초 늦게 보고되어 생긴다.

### 6-4. 한계와 다음 작업

- 장애 감지가 웨이포인트 시간 초과에 기대 장애 뒤 45~60초가 걸린다. 배터리·링크 값은 그보다 먼저 미들웨어에
  들어오므로 이 값을 직접 쓰면 더 빨리 알아챌 수 있다.
- 재배정 드론이 장애 드론이 멈춘 지점부터 이어서 수색하면 중복 탐색을 줄일 수 있다.
- 통신 지연은 장애로 주입하지 않고, 실제 전달 지연(위치 약 0.2초)과 3초 넘는 공백을 측정해 기준으로 삼았다.
- 시나리오별 실행 수가 1~2회라 반복을 늘리면 결과의 폭을 더 분명히 볼 수 있다.

## 7. 다시 돌리는 순서 (요약)

```bash
# Windows: AirSim 산악 맵 실행 (settings.json 배포 뒤)
bash scripts/start_hetero_sim.sh                    # WSL: SITL 2대
bash scripts/run_live.sh                            # 터미널 1: 미들웨어 + LLM + 미니맵
bash scripts/run_live.sh demo battery               # 터미널 2: 적용 후 (판정 '검증 현황'이 나온 뒤 끈다)
bash scripts/baseline.sh battery                    # run_live 를 끈 상태: 적용 전
python3 scripts/kpi_report.py --setup 2026-11-18b   # kpi/kpi_report.md, CSV
```

시나리오마다 AirSim·SITL·미들웨어를 모두 다시 켠다. 자세한 순서와 확인 방법은 `setup-guide.md`.
