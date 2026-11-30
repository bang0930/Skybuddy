"""Tests for the MCP tool surface, using fastmcp's in-memory client."""

import asyncio
import time

from conftest import plan, scenario
from fastmcp import Client
from test_mission_service import wait_for_completion

from app.mcp_server import create_mcp_server


def run(coroutine):
    return asyncio.run(coroutine)


def test_exposes_five_tools_with_input_schemas(service) -> None:
    async def list_tools():
        async with Client(create_mcp_server(service)) as client:
            return await client.list_tools()

    tools = {tool.name: tool for tool in run(list_tools())}

    assert set(tools) == {
        "list_missions",
        "get_mission_context",
        "split_search_area",
        "submit_mission_plan",
        "get_mission_status",
    }
    submit = tools["submit_mission_plan"].inputSchema
    # generated_at is optional: an LLM cannot know the current time.
    assert submit["required"] == ["mission_id", "assignments"]
    assert "generated_at" in submit["properties"]
    item = submit["properties"]["assignments"]["items"]
    item = submit.get("$defs", {}).get(item.get("$ref", "").split("/")[-1], item)
    assert set(item["properties"]) == {"drone_id", "area_id", "priority"}
    assert set(item["required"]) == {"drone_id", "area_id"}


def test_full_pipeline_through_mcp_tools(service) -> None:
    async def scenario():
        async with Client(create_mcp_server(service)) as client:
            context = (await client.call_tool(
                "get_mission_context", {"mission_id": "mission-001"}
            )).data
            rejected = (await client.call_tool(
                "submit_mission_plan", plan(("drone-01", "area-west"))
            )).data
            accepted = (await client.call_tool(
                "submit_mission_plan",
                plan(("drone-01", "area-north"), ("drone-02", "area-south")),
            )).data
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                status = (await client.call_tool(
                    "get_mission_status", {"mission_id": "mission-001"}
                )).data
                if status["state"] not in ("running", "idle"):
                    break
                await asyncio.sleep(0.1)
            return context, rejected, accepted, status

    context, rejected, accepted, status = run(scenario())

    assert [d["drone_id"] for d in context["drones"]] == ["drone-01", "drone-02"]
    assert [a["area_id"] for a in context["search_areas"]] == ["area-north", "area-south"]
    assert rejected["status"] == "rejected"
    assert rejected["errors"][0]["code"] == "UNKNOWN_AREA"
    assert accepted["status"] == "accepted"
    assert accepted["attempt"] == 2
    assert status["state"] == "succeeded"
    assert all(task["state"] == "succeeded" for task in status["tasks"])


def test_unknown_mission_is_a_tool_error(service) -> None:
    async def call():
        async with Client(create_mcp_server(service)) as client:
            return await client.call_tool(
                "get_mission_status", {"mission_id": "mission-404"}, raise_on_error=False
            )

    result = run(call())
    assert result.is_error
    assert "mission-404" in result.content[0].text


def _call(service, tool: str, args: dict):
    async def call():
        async with Client(create_mcp_server(service)) as client:
            return await client.call_tool(tool, args, raise_on_error=False)

    return run(call())


def test_mission_id_is_optional_for_context_and_status(service) -> None:
    async def list_tools():
        async with Client(create_mcp_server(service)) as client:
            return {tool.name: tool.inputSchema for tool in await client.list_tools()}

    schemas = run(list_tools())

    for name in ("get_mission_context", "get_mission_status"):
        assert "mission_id" in schemas[name]["properties"]
        assert "mission_id" not in schemas[name].get("required", [])


def test_omitted_mission_id_uses_the_only_mission(service) -> None:
    # #56: the LLM skips the list_missions round when there is nothing to choose.
    context = _call(service, "get_mission_context", {})
    status = _call(service, "get_mission_status", {})

    assert not context.is_error
    assert context.data["mission_id"] == "mission-001"
    assert not status.is_error
    assert status.data["mission_id"] == "mission-001"


def test_explicit_mission_id_still_works(service) -> None:
    result = _call(service, "get_mission_context", {"mission_id": "mission-001"})

    assert not result.is_error
    assert result.data["mission_id"] == "mission-001"


def test_omitted_mission_id_with_several_missions_lists_them(service) -> None:
    service.scenarios["mission-002"] = scenario(mission_id="mission-002")

    for tool in ("get_mission_context", "get_mission_status"):
        result = _call(service, tool, {})

        assert result.is_error
        message = result.content[0].text
        assert "mission-001" in message and "mission-002" in message


def test_server_fills_generated_at_when_omitted(service, event_log) -> None:
    async def submit():
        async with Client(create_mcp_server(service)) as client:
            return (await client.call_tool(
                "submit_mission_plan",
                {
                    "mission_id": "mission-001",
                    "assignments": [{"drone_id": "drone-02", "area_id": "area-south"}],
                },
            )).data

    result = run(submit())

    assert result["status"] == "accepted"
    submitted = next(e for e in event_log.events if e["event"] == "plan_submitted")
    assert "generated_at" not in submitted["plan"]  # logged exactly as the LLM sent it
    assert submitted["generated_at_filled_by_server"] is True
    # The flight continues in the background; let it finish before teardown.
    wait_for_completion(service)


def test_list_missions_returns_loaded_missions(service) -> None:
    async def call():
        async with Client(create_mcp_server(service)) as client:
            return (await client.call_tool("list_missions", {})).data

    result = run(call())

    assert result["missions"] == [
        {
            "mission_id": "mission-001",
            "instruction": "북쪽과 남쪽 구역을 나눠 수색해 줘",
            "area_ids": ["area-north", "area-south"],
        }
    ]


def test_split_search_area_tool_registers_pieces_for_planning(service) -> None:
    async def scenario():
        async with Client(create_mcp_server(service)) as client:
            tools = {tool.name: tool for tool in await client.list_tools()}
            split = (await client.call_tool(
                "split_search_area",
                {"mission_id": "mission-001", "area_id": "area-north", "n_pieces": 2},
            )).data
            missions = (await client.call_tool("list_missions", {})).data
            return tools["split_search_area"].inputSchema, split, missions

    schema, split, missions = run(scenario())

    assert schema["required"] == ["mission_id", "area_id"]
    assert schema["properties"]["n_pieces"]["default"] == 2
    assert split["status"] == "split"
    assert [area["area_id"] for area in split["areas"]] == ["area-north-1", "area-north-2"]
    assert missions["missions"][0]["area_ids"] == ["area-north-1", "area-north-2", "area-south"]


def test_split_search_area_unknown_mission_is_a_tool_error(service) -> None:
    async def call():
        async with Client(create_mcp_server(service)) as client:
            return await client.call_tool(
                "split_search_area",
                {"mission_id": "mission-404", "area_id": "area-north"},
                raise_on_error=False,
            )

    result = run(call())
    assert result.is_error
    assert "mission-404" in result.content[0].text


def test_mission_status_reports_link_quality_per_drone(service) -> None:
    async def call():
        async with Client(create_mcp_server(service)) as client:
            context = (await client.call_tool(
                "get_mission_context", {"mission_id": "mission-001"}
            )).data
            status = (await client.call_tool(
                "get_mission_status", {"mission_id": "mission-001"}
            )).data
            return context, status

    context, status = run(call())

    for result in (context, status):
        drones = {drone["drone_id"]: drone for drone in result["drones"]}
        assert set(drones) == {"drone-01", "drone-02"}
        for drone in drones.values():
            assert drone["link_quality_pct"] == 100.0
            assert "link_quality" in drone["capabilities"]["telemetry_fields"]
