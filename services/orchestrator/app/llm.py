"""자연어 드론 명령 오케스트레이션: MCP 클라이언트 + 교체 가능한 LLM provider.

이 파일은 특정 LLM SDK에 종속되지 않는다. "어떤 도구를 호출할지 판단"하는 부분은
app.providers.LLMProvider 구현체(GeminiProvider, ClaudeProvider, ...)에 위임하고,
여기서는 MCP 서버 접속과 실제 도구 실행(session.call_tool) 루프만 담당한다.
어떤 provider를 쓸지는 LLM_PROVIDER 환경변수로 정한다.

판단 -> 실행을 한 번만 하고 끝내지 않는다. LLM이 도구 실행 결과를 보고 또 다른
도구를 부르고 싶어할 수 있으므로(예: 상태 확인 후 계획 수립), Decision.is_final이
True가 될 때까지 "실행 -> continue_with_results로 재판단"을 반복한다.
무한 루프를 막기 위해 라운드 수를 _MAX_ROUNDS로 제한한다.
"""

import os
import time
from contextlib import asynccontextmanager, contextmanager
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from mcp.client.streamable_http import streamable_http_client

from app.providers import get_provider
from app.providers.base import LLMProvider

# repo root: services/orchestrator/app/llm.py -> ../../../
_REPO_ROOT = Path(__file__).resolve().parents[3]
_MOCK_SERVER_PATH = _REPO_ROOT / "sandbox" / "mock-orchestrator" / "mock_drone_server.py"
# 가상환경의 python 위치는 운영체제마다 다르다 (윈도우: Scripts/python.exe, 그 외: bin/python).
_VENV_PYTHON = Path("Scripts", "python.exe") if os.name == "nt" else Path("bin", "python")
_MOCK_SERVER_PYTHON = _REPO_ROOT / "sandbox" / "mock-orchestrator" / "venv" / _VENV_PYTHON

_server_params = StdioServerParameters(
    command=str(_MOCK_SERVER_PYTHON),
    args=[str(_MOCK_SERVER_PATH)],
)

_MAX_ROUNDS = 5


@asynccontextmanager
async def _connect():
    """MCP 서버에 접속해 (read, write) 스트림을 돌려준다.

    MCP_SERVER_URL이 있으면 그 주소로 HTTP 접속하고(서버가 다른 컴퓨터에 있을 때),
    없으면 이전처럼 서버 프로그램을 직접 실행해 stdio로 접속한다.
    """
    url = os.environ.get("MCP_SERVER_URL")
    if url:
        async with streamable_http_client(url) as (read, write):
            yield read, write
    else:
        async with stdio_client(_server_params) as (read, write):
            yield read, write


def _ms_since(start: float) -> int:
    return round((time.perf_counter() - start) * 1000)


class Timings:
    """요청 하나의 단계별 소요 시간(ms)과 LLM 토큰 수를 모은다.

    응답시간이 어디에 쓰이는지 보려고 둔다(#56). 단계 이름은 provider, mcp_connect,
    list_tools, llm#1·llm#2·..., tool:<도구 이름>이다.
    """

    def __init__(self) -> None:
        self._start = time.perf_counter()
        self.steps: list[dict] = []

    def record(self, step: str, start: float, **extra) -> dict:
        entry = {"step": step, "ms": _ms_since(start), **extra}
        self.steps.append(entry)
        return entry

    @contextmanager
    def span(self, step: str):
        """with 블록의 소요 시간을 남긴다. 넘겨받은 dict에 넣은 값(토큰 수 등)도 함께 남는다."""
        start = time.perf_counter()
        extra: dict = {}
        try:
            yield extra
        finally:
            self.record(step, start, **extra)

    def summary(self) -> dict:
        llm = [s for s in self.steps if s["step"].startswith("llm#")]
        tools = [s for s in self.steps if s["step"].startswith("tool:")]
        return {
            "total_ms": _ms_since(self._start),
            "llm_calls": len(llm),
            "llm_ms": sum(s["ms"] for s in llm),
            "tool_ms": sum(s["ms"] for s in tools),
            "input_tokens": sum(s.get("input_tokens", 0) for s in llm),
            "output_tokens": sum(s.get("output_tokens", 0) for s in llm),
            "thinking_tokens": sum(s.get("thinking_tokens", 0) for s in llm),
            "tools": [s["step"].removeprefix("tool:") for s in tools],
            "steps": self.steps,
        }


async def run_command(user_message: str) -> dict:
    """자연어 명령을 받아 MCP 서버의 실제 도구를 통해 LLM이 드론을 제어하게 합니다."""
    timings = Timings()
    with timings.span("provider"):
        provider = get_provider()

    connect_start = time.perf_counter()
    async with _connect() as (read, write):
        async with ClientSession(read, write) as session:
            await session.initialize()
            timings.record("mcp_connect", connect_start)
            return await run_in_session(session, provider, user_message, timings)


async def run_in_session(
    session: ClientSession,
    provider: LLMProvider,
    user_message: str,
    timings: Timings,
) -> dict:
    """접속이 끝난 MCP 세션에서 판단 -> 도구 실행 루프를 돈다.

    측정 스크립트(scripts/bench_command.py)가 미들웨어에 따로 접속한 뒤 이 함수를 부른다.
    """
    with timings.span("list_tools"):
        mcp_tools = (await session.list_tools()).tools

    with timings.span("llm#1") as usage:
        decision = await provider.decide(user_message, mcp_tools)
        usage.update(decision.usage)

    rounds = 0
    while not decision.is_final and rounds < _MAX_ROUNDS:
        tool_results = []
        for call in decision.tool_calls:
            with timings.span(f"tool:{call.name}"):
                tool_result = await session.call_tool(call.name, call.args)
            tool_results.append(
                "".join(part.text for part in tool_result.content if hasattr(part, "text"))
            )

        with timings.span(f"llm#{rounds + 2}") as usage:
            decision = await provider.continue_with_results(mcp_tools, decision, tool_results)
            usage.update(decision.usage)
        rounds += 1

    if decision.is_final:
        text = decision.text
    else:
        text = (
            f"요청을 처리하는 데 {_MAX_ROUNDS}번의 시도로도 부족했습니다. "
            "명령을 더 구체적으로 나눠서 다시 시도해주세요."
        )
    return {"result": text, "timings": timings.summary()}
