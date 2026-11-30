"""run_in_session이 단계별 시간과 토큰 수를 남기는지 확인한다 (#56). LLM과 MCP 서버 없이 돈다.

실행 (services/orchestrator에서): venv/bin/python -m pytest
"""

import asyncio
from types import SimpleNamespace

from app.llm import _MAX_ROUNDS, Timings, run_in_session
from app.providers.base import Decision, LLMProvider, ToolCall


class FakeSession:
    def __init__(self) -> None:
        self.called: list[str] = []

    async def list_tools(self):
        return SimpleNamespace(tools=[])

    async def call_tool(self, name: str, args: dict):
        self.called.append(name)
        return SimpleNamespace(content=[SimpleNamespace(text='{"ok": true}')])


class ScriptedProvider(LLMProvider):
    """라운드마다 calls의 도구 묶음을 하나씩 부르고, 다 부르면 끝낸다."""

    def __init__(self, calls: list[list[ToolCall]]) -> None:
        self._calls = calls

    def _step(self, index: int) -> Decision:
        usage = {"input_tokens": 100, "output_tokens": 10, "thinking_tokens": 5}
        if index < len(self._calls):
            return Decision(text=None, tool_calls=self._calls[index], provider_state=index, usage=usage)
        return Decision(text="완료", usage=usage)

    async def decide(self, message, mcp_tools) -> Decision:
        return self._step(0)

    async def continue_with_results(self, mcp_tools, decision, tool_results) -> Decision:
        return self._step(decision.provider_state + 1)


def _run(calls: list[list[ToolCall]]) -> tuple[dict, FakeSession]:
    session = FakeSession()
    response = asyncio.run(run_in_session(session, ScriptedProvider(calls), "명령", Timings()))
    return response, session


def test_records_each_llm_call_and_tool_in_order():
    response, session = _run(
        [[ToolCall("list_missions", {})], [ToolCall("get_mission_context", {"mission_id": "m"})]]
    )
    timings = response["timings"]

    assert response["result"] == "완료"
    assert session.called == ["list_missions", "get_mission_context"]
    assert timings["llm_calls"] == 3
    assert timings["tools"] == ["list_missions", "get_mission_context"]
    assert [step["step"] for step in timings["steps"]] == [
        "list_tools",
        "llm#1",
        "tool:list_missions",
        "llm#2",
        "tool:get_mission_context",
        "llm#3",
    ]
    assert all(step["ms"] >= 0 for step in timings["steps"])


def test_sums_tokens_over_llm_calls():
    timings = _run([[ToolCall("list_missions", {})]])[0]["timings"]

    assert timings["llm_calls"] == 2
    assert timings["input_tokens"] == 200
    assert timings["output_tokens"] == 20
    assert timings["thinking_tokens"] == 10


def test_tools_in_one_round_are_all_recorded():
    timings = _run([[ToolCall("get_mission_context", {}), ToolCall("split_search_area", {})]])[0][
        "timings"
    ]

    assert timings["llm_calls"] == 2
    assert timings["tools"] == ["get_mission_context", "split_search_area"]


def test_gives_up_after_max_rounds_with_timings():
    response = _run([[ToolCall("list_missions", {})]] * (_MAX_ROUNDS + 1))[0]

    assert "시도로도 부족했습니다" in response["result"]
    assert response["timings"]["llm_calls"] == _MAX_ROUNDS + 1
