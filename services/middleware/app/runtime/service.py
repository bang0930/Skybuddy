"""Mission service: the state behind the MCP tools."""

import json
import threading
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from pydantic import Field, model_validator
from typing_extensions import Self

from app.schemas import (
    AcceptedTask,
    MissionContext,
    MissionState,
    MissionStatusReport,
    PlanSubmissionResult,
    SearchArea,
    SubmissionStatus,
    TaskState,
    ValidationIssue,
)
from app.schemas.mission import ContractModel, Identifier, _require_unique

from .area_split import AreaSplitError, split_area
from .coverage import _to_geo
from .dispatcher import TERMINAL_STATUSES, Dispatcher, TaskExecution
from .event_log import EventLog
from .planning import build_mission_tasks, validate_plan
from .registry import DroneRegistry
from .waypoints import CoverageGenerator, WaypointGenerator, _local_polygon


class MissionScenario(ContractModel):
    """Static mission input: the instruction and search areas of one mission."""

    mission_id: Identifier
    instruction: str = Field(min_length=1, max_length=2_000)
    search_areas: list[SearchArea] = Field(min_length=1)

    @model_validator(mode="after")
    def area_ids_must_be_unique(self) -> Self:
        _require_unique(
            [area.area_id for area in self.search_areas],
            "search_areas must have unique area_id values",
        )
        return self

    @classmethod
    def load(cls, path: Path) -> "MissionScenario":
        return cls.model_validate(json.loads(Path(path).read_text(encoding="utf-8")))


class UnknownMissionError(KeyError):
    """Raised when a tool references a mission that is not loaded."""


class MissionService:
    """Provide context, accept validated plans, and report progress per mission."""

    def __init__(
        self,
        registry: DroneRegistry,
        scenarios: list[MissionScenario],
        dispatcher: Dispatcher,
        event_log: EventLog,
        *,
        waypoint_generator: WaypointGenerator | None = None,
    ) -> None:
        self.registry = registry
        self.scenarios = {scenario.mission_id: scenario for scenario in scenarios}
        self.dispatcher = dispatcher
        self.event_log = event_log
        self.waypoint_generator = waypoint_generator or CoverageGenerator()
        self._lock = threading.Lock()
        self._attempts: dict[str, int] = {}
        self._executions: dict[str, list[TaskExecution]] = {}
        self._task_sequence = 0

    def mission_context(self, mission_id: str) -> MissionContext:
        scenario = self._scenario(mission_id)
        return MissionContext(
            mission_id=scenario.mission_id,
            instruction=scenario.instruction,
            drones=self.registry.states(),
            search_areas=scenario.search_areas,
            requested_at=datetime.now(timezone.utc),
        )

    def submit_plan(self, raw_plan: dict[str, Any]) -> PlanSubmissionResult:
        """Validate and start a plan. Returns immediately; flights continue in threads.

        An LLM cannot know the current time, so a missing ``generated_at`` is filled with
        the submission time. The event log keeps the plan exactly as submitted.
        """
        mission_id = str(raw_plan.get("mission_id", ""))
        with self._lock:
            attempt = self._attempts.get(mission_id, 0) + 1
            self._attempts[mission_id] = attempt
            filled_by_server = not raw_plan.get("generated_at")
            self.event_log.write(
                "plan_submitted",
                mission_id=mission_id,
                attempt=attempt,
                plan=raw_plan,
                generated_at_filled_by_server=filled_by_server,
            )
            if filled_by_server:
                raw_plan = {**raw_plan, "generated_at": datetime.now(timezone.utc)}

            if mission_id not in self.scenarios:
                return self._reject(
                    mission_id,
                    attempt,
                    [
                        ValidationIssue(
                            code="UNKNOWN_MISSION",
                            message=(
                                f"mission_id {mission_id!r} is not loaded; "
                                f"use one of {sorted(self.scenarios)}"
                            ),
                            location="mission_id",
                        )
                    ],
                )

            context = self.mission_context(mission_id)
            plan, issues = validate_plan(raw_plan, context)
            if plan is None:
                return self._reject(mission_id, attempt, issues)

            # Higher priority starts first; drones then fly concurrently.
            planned, issues = build_mission_tasks(
                plan,
                context,
                generator=self.waypoint_generator,
                swath_widths={
                    handle.drone_id: handle.config.swath_width_m
                    for handle in self.registry.handles()
                },
                first_task_number=self._task_sequence + 1,
                created_at=datetime.now(timezone.utc),
            )
            if issues:
                return self._reject(mission_id, attempt, issues)
            self._task_sequence += len(planned)

            accepted = [
                AcceptedTask(
                    task_id=task.task_id,
                    drone_id=task.drone_id,
                    area_id=area_id,
                    command_count=len(task.commands),
                )
                for task, area_id in planned
            ]
            self.event_log.write(
                "plan_accepted",
                mission_id=mission_id,
                attempt=attempt,
                tasks=accepted,
                commands=[task.commands for task, _ in planned],
            )
            self._executions.setdefault(mission_id, []).extend(
                self.dispatcher.start(task, area_id) for task, area_id in planned
            )
            return PlanSubmissionResult(
                mission_id=mission_id,
                status=SubmissionStatus.ACCEPTED,
                attempt=attempt,
                tasks=accepted,
            )

    def split_area(self, mission_id: str, area_id: str, n_pieces: int) -> dict[str, Any]:
        """Replace ``area_id`` with ``n_pieces`` equal-area sub-areas in the mission.

        The parent is removed so that one plan cannot assign it together with one of its
        pieces, which would search the same ground twice. The change lives in memory only:
        a restart reloads the scenario files.
        """
        scenario = self._scenario(mission_id)
        with self._lock:
            try:
                pieces = self._split_pieces(mission_id, scenario, area_id, n_pieces)
            except AreaSplitError as exc:
                issue = ValidationIssue(code=exc.code, message=str(exc), location="area_id")
                self.event_log.write(
                    "area_split_rejected",
                    mission_id=mission_id,
                    area_id=area_id,
                    n_pieces=n_pieces,
                    errors=[issue],
                )
                return {
                    "mission_id": mission_id,
                    "status": "rejected",
                    "errors": [issue.model_dump(mode="json")],
                }
            areas = scenario.search_areas
            index = next(i for i, area in enumerate(areas) if area.area_id == area_id)
            scenario.search_areas = [*areas[:index], *pieces, *areas[index + 1 :]]
            self.event_log.write(
                "area_split",
                mission_id=mission_id,
                base_area_id=area_id,
                area_ids=[piece.area_id for piece in pieces],
            )
        return {
            "mission_id": mission_id,
            "status": "split",
            "base_area_id": area_id,
            "areas": [
                {"area_id": piece.area_id, "center": _center(piece).model_dump(mode="json")}
                for piece in pieces
            ],
        }

    def mission_status(self, mission_id: str) -> MissionStatusReport:
        self._scenario(mission_id)
        with self._lock:
            executions = list(self._executions.get(mission_id, []))
        tasks = [execution.report() for execution in executions]
        return MissionStatusReport(
            mission_id=mission_id,
            state=_mission_state([task.state for task in tasks]),
            drones=self.registry.states(),
            tasks=tasks,
        )

    def running_tasks(self) -> list[dict[str, Any]]:
        """Tasks still flying, with the command each is on, across every mission.

        Used when the server stops: the Dispatcher threads die with the process, so the
        drones listed here may be left in the air at their last target.
        """
        with self._lock:
            executions = [
                (mission_id, execution)
                for mission_id, mission_executions in self._executions.items()
                for execution in mission_executions
            ]
        running = []
        for mission_id, execution in executions:
            if execution.state != TaskState.RUNNING:
                continue
            report = execution.report()
            current = next(
                (
                    command
                    for command in report.commands
                    if command.status not in TERMINAL_STATUSES
                ),
                None,
            )
            running.append(
                {
                    "mission_id": mission_id,
                    "task_id": report.task_id,
                    "drone_id": report.drone_id,
                    "area_id": report.area_id,
                    "current_command": None
                    if current is None
                    else {
                        "command_id": current.command_id,
                        "command_type": current.command_type,
                        "status": current.status.value,
                    },
                }
            )
        return running

    def resolve_mission_id(self, mission_id: str | None) -> str:
        """Return the mission a tool call refers to; an omitted id means the only mission.

        Without this the LLM spends a whole round on ``list_missions`` just to learn the
        id of the single loaded mission (#56). With several missions it must name one.
        """
        if mission_id:
            return mission_id
        if len(self.scenarios) == 1:
            return next(iter(self.scenarios))
        raise UnknownMissionError(
            "mission_id is required because several missions are loaded; "
            f"use one of {sorted(self.scenarios)}"
        )

    def _scenario(self, mission_id: str) -> MissionScenario:
        try:
            return self.scenarios[mission_id]
        except KeyError:
            raise UnknownMissionError(
                f"unknown mission_id {mission_id!r}; loaded: {sorted(self.scenarios)}"
            ) from None

    def _split_pieces(
        self, mission_id: str, scenario: "MissionScenario", area_id: str, n_pieces: int
    ) -> list[SearchArea]:
        """Validate a split request and cut the area; raises ``AreaSplitError``."""
        areas = {area.area_id: area for area in scenario.search_areas}
        if area_id not in areas:
            raise AreaSplitError(
                "UNKNOWN_AREA", f"unknown area_id {area_id!r}; use one of {sorted(areas)}"
            )
        if any(
            execution.area_id == area_id and execution.state == TaskState.RUNNING
            for execution in self._executions.get(mission_id, [])
        ):
            raise AreaSplitError(
                "AREA_IN_USE", f"{area_id} has a running task; split it after the task ends"
            )
        pieces = split_area(areas[area_id], n_pieces)
        taken = [piece.area_id for piece in pieces if piece.area_id in areas]
        if taken:
            raise AreaSplitError(
                "AREA_ID_TAKEN", f"{', '.join(taken)} already exist in {mission_id}"
            )
        return pieces

    def _reject(
        self, mission_id: str, attempt: int, issues: list[ValidationIssue]
    ) -> PlanSubmissionResult:
        self.event_log.write(
            "plan_rejected", mission_id=mission_id, attempt=attempt, errors=issues
        )
        return PlanSubmissionResult(
            mission_id=mission_id,
            status=SubmissionStatus.REJECTED,
            attempt=attempt,
            errors=issues,
        )


def _mission_state(states: list[TaskState]) -> MissionState:
    if not states:
        return MissionState.IDLE
    if any(state == TaskState.RUNNING for state in states):
        return MissionState.RUNNING
    if any(state == TaskState.FAILED for state in states):
        return MissionState.FAILED
    return MissionState.SUCCEEDED


def _center(area: SearchArea):
    """Centroid of the area, so the LLM can tell where each piece lies."""
    polygon, ref_lat, ref_lon = _local_polygon(area)
    point = polygon.centroid
    return _to_geo(point.x, point.y, ref_lat, ref_lon)
