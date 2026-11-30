"""자연어 명령 응답시간 측정 (#56).

시나리오마다 같은 명령을 N번 보내고, 단계별 시간·LLM 호출 수·토큰 수·계획 수락 여부를 모은다.
측정할 때마다 미들웨어(FakeDrone 2대)를 stdio로 새로 띄우므로 서버를 따로 켜 둘 필요가 없고,
매번 처음 상태에서 시작한다 (드론이 비행 중이거나 구역이 이미 나뉜 상태가 남지 않는다).

실행 (services/orchestrator에서):

    export GOOGLE_API_KEY=<본인 키>
    venv/bin/python scripts/bench_command.py --label baseline --runs 5

LLM 없이 측정 흐름만 확인 (API 호출·비용 없음, 도구를 정해진 순서로 부름):

    venv/bin/python scripts/bench_command.py --fake-llm --runs 1

결과는 저장소의 tmp/bench/<label>-<시각>/ 에 남는다 (tmp/는 git에서 제외).

- runs.csv: 측정 한 번당 한 줄
- summary.csv: 시나리오별 중앙값과 비율 (화면에도 출력)
- events/: 측정마다의 미들웨어 이벤트 로그 (plan_submitted 등)
- stderr/: 측정마다의 미들웨어 stderr

주의: mcp_connect에는 미들웨어 프로세스를 띄우는 시간이 들어간다. 실제 운영(HTTP, 미들웨어 상주)과
다르므로 비교는 total_minus_connect(접속 제외 시간)로 한다.
"""

import argparse
import asyncio
import csv
import json
import os
import statistics
import sys
import time
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

ORCHESTRATOR_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ORCHESTRATOR_DIR))

from mcp import ClientSession, StdioServerParameters  # noqa: E402
from mcp.client.stdio import stdio_client  # noqa: E402

from app.llm import Timings, run_in_session  # noqa: E402
from app.providers import get_provider  # noqa: E402
from app.providers.base import Decision, LLMProvider, ToolCall  # noqa: E402

REPO_ROOT = ORCHESTRATOR_DIR.parents[1]
MIDDLEWARE_DIR = REPO_ROOT / "services" / "middleware"
_VENV_PYTHON = Path("Scripts", "python.exe") if os.name == "nt" else Path("bin", "python")
DEFAULT_MIDDLEWARE_PYTHON = MIDDLEWARE_DIR / ".venv" / _VENV_PYTHON
DEFAULT_OUT_DIR = REPO_ROOT / "tmp" / "bench"


@dataclass(frozen=True)
class Scenario:
    key: str
    message: str
    expects_plan: bool
    # --fake-llm일 때 부를 도구 순서. 임무가 하나라 mission_id 없이 조회한다 (#56).
    fake_calls: list[ToolCall] = field(default_factory=list)


_MISSION = {"mission_id": "mission-001"}

SCENARIOS = {
    "s1": Scenario(
        "s1",
        "북쪽에 한 대 보내 줘",
        expects_plan=True,
        fake_calls=[
            ToolCall("get_mission_context", {}),
            ToolCall(
                "submit_mission_plan",
                {**_MISSION, "assignments": [{"drone_id": "drone-01", "area_id": "area-north"}]},
            ),
        ],
    ),
    "s2": Scenario(
        "s2",
        "북쪽 구역을 드론 두 대가 나눠 수색해 줘",
        expects_plan=True,
        fake_calls=[
            ToolCall("get_mission_context", {}),
            ToolCall("split_search_area", {**_MISSION, "area_id": "area-north", "n_pieces": 2}),
            ToolCall(
                "submit_mission_plan",
                {
                    **_MISSION,
                    "assignments": [
                        {"drone_id": "drone-01", "area_id": "area-north-1"},
                        {"drone_id": "drone-02", "area_id": "area-north-2"},
                    ],
                },
            ),
        ],
    ),
    "s3": Scenario(
        "s3",
        "지금 상태 알려 줘",
        expects_plan=False,
        fake_calls=[ToolCall("get_mission_status", {})],
    ),
}


class ScriptedProvider(LLMProvider):
    """LLM 대신 정해진 도구를 한 라운드에 하나씩 부른다. 측정 흐름 확인용이며 응답시간 비교에는 쓰지 않는다."""

    def __init__(self, calls: list[ToolCall]) -> None:
        self._calls = calls

    def _step(self, index: int) -> Decision:
        if index < len(self._calls):
            return Decision(text=None, tool_calls=[self._calls[index]], provider_state=index)
        return Decision(text="(fake-llm) 정해진 도구를 모두 불렀습니다.")

    async def decide(self, message, mcp_tools) -> Decision:
        return self._step(0)

    async def continue_with_results(self, mcp_tools, decision, tool_results) -> Decision:
        return self._step(decision.provider_state + 1)


def _middleware_params(python: Path, event_log: Path) -> StdioServerParameters:
    env = {
        "PYTHONPATH": str(MIDDLEWARE_DIR),
        "MCP_TRANSPORT": "stdio",
        "MIDDLEWARE_EVENT_LOG": str(event_log),
    }
    for name in ("MIDDLEWARE_DRONES_CONFIG", "MIDDLEWARE_SCENARIOS_DIR"):
        if os.environ.get(name):
            env[name] = os.environ[name]
    return StdioServerParameters(
        command=str(python), args=["-m", "app.mcp_server"], env=env, cwd=str(REPO_ROOT)
    )


def _plan_events(event_log: Path) -> dict:
    counts = {"plan_submitted": 0, "plan_accepted": 0, "plan_rejected": 0, "area_split": 0}
    if event_log.exists():
        for line in event_log.read_text(encoding="utf-8").splitlines():
            event = json.loads(line).get("event")
            if event in counts:
                counts[event] += 1
    return counts


async def _run_once(
    scenario: Scenario, run: int, args: argparse.Namespace, out_dir: Path
) -> dict:
    name = f"{scenario.key}-{run:02d}"
    event_log = out_dir / "events" / f"{name}.jsonl"
    stderr_path = out_dir / "stderr" / f"{name}.log"
    row: dict = {"label": args.label, "scenario": scenario.key, "run": run, "error": ""}

    timings = Timings()
    with timings.span("provider"):
        provider = ScriptedProvider(scenario.fake_calls) if args.fake_llm else get_provider()

    response = None
    try:
        with stderr_path.open("w", encoding="utf-8") as errlog:
            connect_start = time.perf_counter()
            params = _middleware_params(args.middleware_python, event_log)
            async with stdio_client(params, errlog=errlog) as (read, write):
                async with ClientSession(read, write) as session:
                    await session.initialize()
                    timings.record("mcp_connect", connect_start)
                    response = await run_in_session(session, provider, scenario.message, timings)
    except Exception as exc:  # 한 번 실패해도 나머지 측정은 계속한다
        row["error"] = f"{type(exc).__name__}: {exc}"

    summary = response["timings"] if response else timings.summary()
    connect_ms = next((s["ms"] for s in summary["steps"] if s["step"] == "mcp_connect"), 0)
    events = _plan_events(event_log)
    row.update(
        total_ms=summary["total_ms"],
        connect_ms=connect_ms,
        total_minus_connect_ms=summary["total_ms"] - connect_ms,
        llm_calls=summary["llm_calls"],
        llm_ms=summary["llm_ms"],
        tool_ms=summary["tool_ms"],
        input_tokens=summary["input_tokens"],
        output_tokens=summary["output_tokens"],
        thinking_tokens=summary["thinking_tokens"],
        tools=" > ".join(summary["tools"]),
        **events,
        accepted=events["plan_accepted"] > 0 if scenario.expects_plan else "",
        first_try=(events["plan_submitted"] == 1 and events["plan_accepted"] > 0)
        if scenario.expects_plan
        else "",
        llm_ms_each=" ".join(
            str(s["ms"]) for s in summary["steps"] if s["step"].startswith("llm#")
        ),
        result=(response["result"] if response else "")[:200].replace("\n", " "),
    )
    return row


def _median(rows: list[dict], key: str) -> float | str:
    values = [row[key] for row in rows if not row["error"]]
    return round(statistics.median(values), 1) if values else ""


def _rate(rows: list[dict], key: str) -> str:
    values = [row[key] for row in rows if row[key] != ""]
    return f"{sum(values)}/{len(values)}" if values else "-"


def _summarize(rows: list[dict]) -> list[dict]:
    summary = []
    for key in dict.fromkeys(row["scenario"] for row in rows):
        group = [row for row in rows if row["scenario"] == key]
        summary.append(
            {
                "scenario": key,
                "message": SCENARIOS[key].message,
                "runs": len(group),
                "errors": sum(1 for row in group if row["error"]),
                "median_total_s": _seconds(_median(group, "total_ms")),
                "median_total_minus_connect_s": _seconds(_median(group, "total_minus_connect_ms")),
                "median_llm_s": _seconds(_median(group, "llm_ms")),
                "median_llm_calls": _median(group, "llm_calls"),
                "median_output_tokens": _median(group, "output_tokens"),
                "median_thinking_tokens": _median(group, "thinking_tokens"),
                "accepted": _rate(group, "accepted"),
                "first_try": _rate(group, "first_try"),
            }
        )
    return summary


def _seconds(ms: float | str) -> float | str:
    return round(ms / 1000, 2) if ms != "" else ""


def _write_csv(path: Path, rows: list[dict]) -> None:
    with path.open("w", encoding="utf-8-sig", newline="") as f:  # utf-8-sig: 엑셀에서 한글이 깨지지 않게
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _print_summary(summary: list[dict]) -> None:
    columns = [
        ("scenario", "시나리오"),
        ("runs", "횟수"),
        ("errors", "오류"),
        ("median_total_s", "전체(s)"),
        ("median_total_minus_connect_s", "접속제외(s)"),
        ("median_llm_s", "LLM(s)"),
        ("median_llm_calls", "LLM호출"),
        ("median_output_tokens", "출력토큰"),
        ("median_thinking_tokens", "생각토큰"),
        ("accepted", "수락"),
        ("first_try", "한번에"),
    ]
    print("\t".join(title for _, title in columns))
    for row in summary:
        print("\t".join(str(row[key]) for key, _ in columns))


async def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--label", default="run", help="결과 폴더와 CSV에 붙일 이름 (예: baseline)")
    parser.add_argument("--runs", type=int, default=5, help="시나리오마다 반복할 횟수")
    parser.add_argument(
        "--scenarios", default="s1,s2,s3", help=f"쉼표로 구분 ({', '.join(SCENARIOS)})"
    )
    parser.add_argument("--fake-llm", action="store_true", help="LLM 없이 정해진 도구 순서로 흐름만 확인")
    parser.add_argument("--middleware-python", type=Path, default=DEFAULT_MIDDLEWARE_PYTHON)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT_DIR)
    args = parser.parse_args()

    keys = [key.strip() for key in args.scenarios.split(",") if key.strip()]
    unknown = [key for key in keys if key not in SCENARIOS]
    if unknown:
        parser.error(f"모르는 시나리오: {', '.join(unknown)}")
    if not args.middleware_python.exists():
        parser.error(f"미들웨어 python이 없습니다: {args.middleware_python}")
    if (
        not args.fake_llm
        and os.environ.get("LLM_PROVIDER", "gemini").lower() == "gemini"
        and not os.environ.get("GOOGLE_API_KEY")
    ):
        parser.error("GOOGLE_API_KEY가 없습니다. 키 없이 흐름만 보려면 --fake-llm을 붙이세요.")

    label = f"{args.label}-fake" if args.fake_llm else args.label
    args.label = label
    out_dir = args.out / f"{label}-{datetime.now():%Y%m%d-%H%M%S}"
    (out_dir / "events").mkdir(parents=True)
    (out_dir / "stderr").mkdir()

    rows = []
    for key in keys:
        for run in range(1, args.runs + 1):
            row = await _run_once(SCENARIOS[key], run, args, out_dir)
            rows.append(row)
            status = f"오류 {row['error']}" if row["error"] else row["tools"]
            print(
                f"[{key} {run}/{args.runs}] {row['total_minus_connect_ms'] / 1000:.2f}s "
                f"(접속 {row['connect_ms'] / 1000:.2f}s, LLM {row['llm_calls']}회) {status}",
                flush=True,
            )

    summary = _summarize(rows)
    _write_csv(out_dir / "runs.csv", rows)
    _write_csv(out_dir / "summary.csv", summary)
    print()
    _print_summary(summary)
    print(f"\n결과: {out_dir}")
    return 1 if any(row["error"] for row in rows) else 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
