# 시뮬레이션 환경 구성·실행 가이드

시뮬레이션 환경(AirSim 산악 맵 + ArduPilot SITL 2대)을 처음 띄우거나 다시 만들 때 보는 문서입니다.
띄우는 순서, 단계마다 끝났는지 확인하는 방법, 지금까지 실제로 걸린 함정을 한곳에 모았습니다.

- 구축하면서 쌓은 원본 기록(시행착오와 근거): `docs/engineering-notes.md`
- 미들웨어·오케스트레이터 설치와 단독 실행: 팀 문서 `docs/development/local-full-pipeline.md`
- 시나리오와 화면 구성: `scenarios/README.md`, 어댑터 규약: `INTERFACE.md`

명령은 개발 환경(`~/skybuddy`, 파일이 한 폴더에 있음) 기준입니다. 팀 저장소에서는 같은 이름의 파일이
`services/simulation/scripts/`(실행 스크립트)와 `services/simulation/app/`(어댑터)에 있습니다.

## 1. 구성

```text
[Windows] AirSim 산악 맵 ─ UDP 9012/9013 ─ SITL 1: ArduCopter 4.3   (-I1) ─ MAVLink UDP 14561 ──────────────┐
                        └ UDP 9022/9023 ─ SITL 2: ArduCopter 4.7.1 (-I2) ─ AP_DDS ─ Agent UDP 2019 ─ ROS 2 /ap ─┤
[WSL2]    오케스트레이터(LLM) :8001 ──HTTP──▶ 미들웨어 MCP 서버 :9000 ◀─────────────────────────────────────────┘
          미니맵 :8765 (AirSim 참값 위치 + 미들웨어로 넘긴 텔레메트리)
```

| 구성 요소 | 위치 | 비고 |
|---|---|---|
| AirSim 산악 맵 | `C:\SkyBuddy_Mountains\WindowsNoEditor\LandscapeMountains.exe` | 기체 2대 Copter1(drone-01)·Copter2(drone-02) |
| AirSim 설정 | `%USERPROFILE%\OneDrive\Documents\AirSim\settings.json` | 참고 사본 `config/airsim_2vehicle.json` (개발 환경 `config_reference/airsim_settings_reference.json`) |
| drone-01 | `~/ardupilot` (ArduCopter 4.3), 실행 폴더 `copter1_instance` | MAVLink `udpin:127.0.0.1:14561`, 비행 속도 `config/mavlink_drone.parm` |
| drone-02 | `~/ardupilot45` (ArduCopter 4.7.1, DDS 포함 빌드), 실행 폴더 `copter2_instance` | 부팅 파라미터 `config/dds_drone.parm` |
| DDS Agent | `MicroXRCEAgent udp4 -p 2019` | `start_hetero_sim.sh` 가 띄움 |
| ROS 2 | Humble, 메시지 워크스페이스 `~/ardu_ws` (ardupilot_msgs) | `source /opt/ros/humble/setup.bash` + `source ~/ardu_ws/install/setup.bash` |
| 미들웨어 | 팀 저장소 `services/middleware`, 시스템 `python3`(3.10) | `rclpy` 때문에 가상환경을 쓰지 않음 |
| 오케스트레이터 | 팀 저장소 `services/orchestrator/venv` | `mcp` 2.x. LLM 키는 환경 변수 `GOOGLE_API_KEY` 로만 (파일에 적지 않음) |
| 드론·임무 설정 | `scenarios/drones.sitl.json`, `scenarios/missions/mission-101.json` | 계획 폭 60m, 한 구간 최대 130m, 섹터 2x2(한 변 125m) |

## 2. 처음 한 번

1. **ArduPilot 두 벌** (절차와 근거는 `docs/engineering-notes.md` 의 'DDS 함정 5가지')
   - 4.7.1 은 waf 에 `--enable-DDS` (대문자). 소문자 `--enable-dds` 는 오류 없이 무시되고 DDS 가 빠진 바이너리가
     나온다. configure 로그에 `Checking for program 'microxrceddsgen'` 줄이 있어야 한다.
   - 코드 생성기 `microxrceddsgen` 은 ArduPilot 포크의 v4.7.0 을 쓴다(eProsima 원본 아님). 맞지 않으면
     `'GlobalPosition' has not been declared` 로 빌드가 실패한다.
2. **ROS 2 Humble + ardupilot_msgs**
   ```bash
   sudo apt install ros-humble-ros-base ros-humble-geographic-msgs
   ```
   ardupilot_msgs 는 ArduPilot 소스에서 colcon 으로 `~/ardu_ws` 에 빌드한다.
3. **Python 패키지 (시스템 python3)**
   ```bash
   python3 -m pip install --user pymavlink msgpack shapely
   ```
   pymavlink = MAVLink 어댑터, msgpack = AirSim API 도구(map_probe·track_drones·minimap), shapely = 미들웨어와
   `kpi_report.py`. 미들웨어 의존성까지 한 번에: `local-full-pipeline.md` 의 '미들웨어 의존성'.
4. **AirSim 설정 배포** (PowerShell, 그다음 AirSim 완전히 껐다 켜기)
   ```powershell
   Copy-Item "\\wsl.localhost\ubuntu-22.04\home\l9302\skybuddy\config_reference\airsim_settings_reference.json" `
             "$env:USERPROFILE\OneDrive\Documents\AirSim\settings.json" -Force
   ```
   - 이 노트북은 AirSim API 포트를 `"ApiServerPort": 31451` 로 바꿔 쓴다(5장 첫 줄). 참고 사본에는 이 줄이 없으므로
     배포한 뒤 다시 넣는다. 팀 Docker 구성(`AIRSIM_PORT`)의 기본값은 41451 그대로다.
   - 작은 창 배치(1 = drone-01, 2 = drone-02 촬영 카메라, 3 = 숨김)는 `start_hetero_sim.sh` 가 확인하고, 다르면 고친 뒤
     AirSim 을 다시 켜라고 멈춘다.
5. **WSL interop** (미니맵 창을 화면 오른쪽 아래에 저절로 띄우는 데 필요)
   ```bash
   echo ':WSLInterop:M::MZ::/init:PF' | sudo tee /usr/lib/binfmt.d/WSLInterop.conf
   ```
   PowerShell 에서 `wsl --shutdown` 후 WSL 을 다시 열고 `cmd.exe /c echo ok` 가 `ok` 면 된다.
6. **오케스트레이터 가상환경** (WSL, 팀 저장소 루트)
   ```bash
   python3 -m venv services/orchestrator/venv
   services/orchestrator/venv/bin/pip install -r services/orchestrator/requirements.txt "mcp>=2"
   ```

## 3. 매번 띄우는 순서

| 순서 | 어디서 | 명령 | 끝났다는 표시 |
|---|---|---|---|
| 1 | Windows | `LandscapeMountains.exe` 실행 | 산악 맵 화면. SITL 이 붙기 전에는 드론이 안 보이는 게 정상 |
| 2 | WSL 터미널 1 | `bash ~/skybuddy/start_hetero_sim.sh` | `준비 끝` (두 기체 GPS 준비, `DDS 초기화 통과`, `/ap/...` 서비스 목록) |
| 3 | WSL 터미널 1 | `bash ~/skybuddy/run_live.sh` (LLM 없이: `--no-llm`) | 미들웨어 `준비됨`, 미니맵 `http://localhost:8765`, 오케스트레이터 시작 |
| 4 | WSL 터미널 2 | `bash ~/skybuddy/run_live.sh check` | 비행 없이 오케스트레이터·미들웨어·LLM 도구 호출 점검 통과 |
| 5 | WSL 터미널 2 | `bash ~/skybuddy/run_live.sh say "..."` 또는 `demo normal\|link\|battery\|timeout` | `판정: 통과` |

- 장애 시나리오를 한 번 돌리면 장애 드론이 `unavailable` 로 남는다. 다음 시나리오 전에 run_live 를 Ctrl+C 로 끄고,
  AirSim 을 껐다 켠 뒤 2번·3번을 다시 한다. 정상 운용(`demo normal`)은 실패한 드론이 없어 바로 이어서 해도 된다.
- `demo` 를 돌렸으면 터미널 2 에 `검증 현황: ...` 줄이 나오고 프롬프트가 돌아올 때까지 기다린 뒤 run_live 를 끈다.
  배터리 부족·미도달은 `=== 2단계: 못 끝낸 섹터 재배정 ===` 뒤에 한 번 더 기다린다. 먼저 끄면 판정 기록이 남지 않거나 '실패'로 남는다.
- 끝낼 때는 착륙을 확인한 뒤 run_live 를 Ctrl+C 로 끈다. 기록은 `~/skybuddy/logs/live_<시각>/` 에 남는다.
- 비행 중에 미들웨어를 꺼서 드론이 공중에 남았으면 `local-full-pipeline.md` 의 '서버 중단 시 수동 착륙'.

## 4. 실험과 분석

| 목적 | 명령 | 결과 |
|---|---|---|
| 적용 후(통합 지휘) 시나리오 | `bash ~/skybuddy/run_live.sh demo <시나리오>` | `logs/live_<시각>/` |
| 적용 전(드론별 개별 운용) 비교 | `bash ~/skybuddy/baseline.sh <시나리오>` (run_live 는 끈 상태, SITL 은 켠 상태) | `logs/base_<시각>/` |
| 시나리오 판정 현황 | `python3 ~/skybuddy/mission_check.py --report` | 지금 설정으로 검증된 시나리오와 남은 것 |
| KPI 계산 (새 비행 없음) | `python3 ~/skybuddy/kpi_report.py` (처음 한 번은 `--selftest`) | `~/skybuddy/kpi/kpi_report.md` + CSV |
| 두 드론 실제 속도 비교 | `python3 ~/skybuddy/speed_check.py` | 같은 길이 구간 시간·유지 속도 |

- 적용 전 실행은 run_live 기록의 계획(drone-01 남·drone-02 북)을 그대로 가져와 같은 경로·같은 장애 값으로 난다.
  감지·귀환 명령·재배정은 없고 기체 자체 귀환만 동작한다. 기체가 스스로 내려앉지 않으면 최대 180초 지켜본 뒤
  실험을 끝내려고 홈으로 보낸다(감지가 아니라 실험 종료 처리로 기록).
- 실행 폴더마다 남는 기록

| 파일 | 내용 |
|---|---|
| `mission-events.jsonl` | 미들웨어 이벤트 (계획 수락·거부, 명령 상태 변화, 귀환·통신 복구, 작업 끝) |
| `telemetry.jsonl` | 미들웨어로 넘긴 텔레메트리를 그대로 (약 4Hz, 장애 주입 뒤 값) |
| `fault-events.jsonl` | 장애 주입 (배터리·링크 상태 변화, 기체 귀환, 이동 명령 무시) |
| `demos.jsonl` | 시나리오 판정 구간과 결과 (적용 전은 `mode: before`) |
| `sim_setup.txt` | 장애 값·환경 모델 설정 이름 (첫 낱말, 예: `2026-11-18b`). 전후 비교는 같은 설정끼리만 |
| `airsim_truth.jsonl` | run_live 만: AirSim 참값 위치 (미니맵이 약 3Hz 로 읽음). 수집 정확성 비교용 |

## 5. 알려진 함정

| 증상 | 원인 | 조치 |
|---|---|---|
| AirSim 시작 때 RpcLib/bind 오류, 맵 측정·미니맵이 AirSim 에 못 붙음 | 기본 API 포트 41451 이 WSL 이 쓰는 포트 범위와 겹침 (이 노트북) | settings.json 에 `"ApiServerPort": 31451`. 도구들은 settings.json 의 값을 읽는다. 확인: `cmd.exe /c "netstat -ano \| findstr 31451"` 에 `LISTENING` |
| AirSim 화면이 멈춰 있음 | lock-step: settings.json 에 정의된 기체의 SITL 이 하나라도 안 붙으면 시계가 안 감 | SITL 2대를 연달아 띄운 뒤 함께 기다린다 (`start_hetero_sim.sh` 가 그렇게 함) |
| AirSim 이 `Assertion failed: GD3D11RHI->GetQueryData ... D3D11Query.cpp` 창을 띄우고 꺼짐 | 언리얼 엔진 그래픽 쪽 크래시. GPU 가 응답하지 못함 (12/1 산악 맵 + 카메라 작은 창 2개를 몇 시간 연속 실행 중 발생) | 그 실행은 버리고 전체 재시작(run_live 끄기 → AirSim → `start_hetero_sim.sh` → `run_live.sh`). 세션마다 AirSim 을 새로 켜고, 다른 GPU 프로그램을 닫는다. 반복되면 `LandscapeMountains.exe -windowed -ResX=1280 -ResY=720` 처럼 해상도를 낮춰 실행 |
| drone-02 시동 거부 `Vehicle is Not Armable` / `GPS 1: not healthy` | AirSim GPS 가 ArduPilot 의 GPS 정상 판정을 받지 못함 | `dds_drone.parm` 의 `ARMING_SKIPCHK -1` (4.7 의 이름, 뜻은 '건너뛸 검사'). drone-01 은 MAVLink 어댑터가 강제 시동(21196) |
| 파라미터 파일을 바꿨는데 적용이 안 됨 | eeprom 에 저장된 값이 `--add-param-file` 보다 우선 | 시작할 때 `copter2_instance/eeprom.bin` 을 지운다 (`start_hetero_sim.sh`) |
| drone-02 의 `gps_fix_type`·`gps_eph` 가 늘 빈 값 | AP_DDS 4.7.1 은 GPS 가 정상 판정일 때만 `/ap/navsat` 을 보낸다 (`AP_DDS_Client.cpp`). 위 줄과 같은 원인이라 이 환경에서는 토픽만 있고 메시지가 오지 않음 | 환경 한계. `kpi_report.py` 는 '환경 한계'로 따로 표시한다. 위치·고도·속도는 `/ap/geopose/filtered`·`/ap/twist/filtered` 로 정상 |
| `ros2 topic echo` 에 아무것도 안 나옴 | ArduPilot 은 BEST_EFFORT 로 발행 | `--qos-reliability best_effort` 를 붙인다 |
| DDS 드론이 이동 명령을 무시 (오류 없음) | 명령의 `frame_id` 가 `map` 이 아니면 무시 | 어댑터가 넣는다 (`ros2_drone.py` 의 MAP_FRAME) |
| DDS 드론이 위치 명령만으로는 이륙하지 않음 | 착륙 상태에서는 GUIDED 목표를 무시 | `/ap/experimental/takeoff` 서비스 (어댑터 `takeoff`) |
| `MAVProxy exited` 로 SITL 이 바로 꺼짐 | MAVProxy 는 대화형이라 입력이 없으면 종료 | `sim_vehicle.py -m "--daemon"` (`start_hetero_sim.sh`) |
| 두 SITL 을 같은 폴더에서 돌리면 `Bad file descriptor` | eeprom·파일 충돌 | 기체마다 실행 폴더 분리 (`copter1_instance`, `copter2_instance`) |
| drone-01 이 부들거리고 느림 | AirSim 센서 지연으로 자세 루프 발진 | `tune_damping.py 14561 damped` (`start_hetero_sim.sh` 가 적용). AirSim 을 오래 켜 두었으면 완전히 껐다 켬 |
| 미니맵 창이 저절로 안 뜸, `cmd.exe: Exec format error` | WSL interop 등록이 빠짐 | 2장 5번. 그동안은 브라우저로 `http://localhost:8765` |
| `ModuleNotFoundError: rclpy` / `ardupilot_msgs` | 가상환경 python 이거나 ROS 2 `source` 를 빠뜨림 | 시스템 python3 + `source` 두 줄 (`run_live.sh`·`baseline.sh` 는 알아서 함) |
| 미들웨어가 안 뜸 (9000 포트 사용 중) | 이전 서버가 남아 있음 | `ss -ltnp \| grep 9000` 으로 찾아 끈다 |
| 계획이 `DRONE_NOT_AVAILABLE` 로 거부 | 앞 시나리오의 장애 드론이 `unavailable` | 3장의 재시작 |
| `demo` 판정이 '실패'이거나 `demos.jsonl` 이 없는데, 이벤트 기록에는 재배정 수색·착륙까지 남아 있음 | 판정(`검증 현황` 줄)이 끝나기 전에 run_live 를 껐음 (12/1 미도달 실행) | 3장처럼 판정이 끝난 뒤 끈다. 이미 끈 실행은 `mission_check.py <기록>/mission-events.jsonl --scenario <이름> --since <시작 epoch>` 로 전체 기록을 다시 판정 |
| `baseline.sh` 가 "미들웨어가 떠 있다"며 멈춤 | MAVLink UDP 14561 은 한 프로그램만 쓸 수 있음 | run_live 를 끈 뒤 실행 |
| 적용 전 실행의 drone-01 첫 샘플에 GPS·진동 값이 빔 | 연결 직후라 MAVLink 의 GPS_RAW_INT·VIBRATION 이 아직 안 옴 | 연결 직후 첫 샘플 1개만 해당 (12/1 적용 전 정상 운용 기록). 미들웨어는 시작할 때 연결해 두므로 적용 후 작업 구간에는 없음 |
