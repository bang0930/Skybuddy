#!/bin/bash
# 통합 지휘 '적용 전' 비교 실행 (드론별 개별 운용). 설명은 baseline_run.py 맨 위.
#   bash ~/skybuddy/baseline.sh normal|battery|link|timeout
# 전제: AirSim(산악 맵) + bash ~/skybuddy/start_hetero_sim.sh 로 SITL 2대가 떠 있고, run_live.sh 는 꺼져 있을 것.

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if pgrep -f "app.mcp_server" > /dev/null; then
    echo "!! 미들웨어(run_live.sh)가 떠 있다. 그 터미널에서 Ctrl+C 로 끈 뒤 다시 실행할 것"
    echo "   (MAVLink 포트는 한 프로그램만 쓸 수 있다)"
    exit 1
fi
# ROS setup.bash 는 정의 안 된 변수를 참조하므로 set -u 없이 불러온다 (AP_DDS 드론 어댑터에 필요).
source /opt/ros/humble/setup.bash
source "$HOME/ardu_ws/install/setup.bash"
exec python3 "$HERE/baseline_run.py" "$@"
