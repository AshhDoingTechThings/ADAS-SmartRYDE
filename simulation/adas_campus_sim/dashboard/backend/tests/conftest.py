"""Shared fixtures: an app wired to the real workspace config/maps/reports and a fake ROS gateway."""
from __future__ import annotations

import sys
from collections.abc import Callable, Iterator
from dataclasses import dataclass, field
from pathlib import Path

import pytest
from fastapi.testclient import TestClient

BACKEND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(BACKEND))

from adas_dashboard.config.interfaces import InterfaceConfig, SafetyCommand  # noqa: E402
from adas_dashboard.config.settings import DEFAULT_WORKSPACE, Settings  # noqa: E402
from adas_dashboard.main import create_app  # noqa: E402
from adas_dashboard.ros_executor import GoalOutcome, TriggerOutcome  # noqa: E402
from adas_dashboard.state_store import StateStore  # noqa: E402

WORKSPACE = DEFAULT_WORKSPACE


@dataclass
class FakeGateway:
    """Stands in for RosGateway. Records calls; outcomes are configurable per test."""

    available_flag: bool = True
    trigger_outcomes: dict[str, TriggerOutcome] = field(default_factory=dict)
    goal_outcome: GoalOutcome = field(default_factory=lambda: GoalOutcome(True, "abc123", "goal accepted by Nav2"))
    calls: list[tuple] = field(default_factory=list)
    started: bool = False
    stopped: bool = False

    @property
    def available(self) -> bool:
        return self.available_flag

    @property
    def detail(self) -> str:
        return "fake gateway" if self.available_flag else "fake gateway down"

    def start(self) -> None:
        self.started = True

    def stop(self) -> None:
        self.stopped = True

    async def call_trigger(self, key: SafetyCommand, timeout_s: float = 5.0) -> TriggerOutcome:
        self.calls.append(("trigger", key))
        if not self.available_flag:
            return TriggerOutcome(False, False, "ROS 2 unavailable: fake gateway down")
        return self.trigger_outcomes.get(key, TriggerOutcome(True, True, f"{key} ok"))

    async def send_goal(self, x: float, y: float, yaw: float, frame: str) -> GoalOutcome:
        self.calls.append(("goal", x, y, yaw, frame))
        return self.goal_outcome

    async def cancel_goal(self) -> TriggerOutcome:
        self.calls.append(("cancel",))
        return TriggerOutcome(True, True, "cancel accepted by Nav2")


@pytest.fixture
def fake_gateway() -> FakeGateway:
    return FakeGateway()


@pytest.fixture
def settings(tmp_path: Path) -> Settings:
    return Settings(workspace=WORKSPACE, runtime_dir=tmp_path / "runtime", frontend_dist=tmp_path / "no_dist",
                    enable_ros=False)


AppFactory = Callable[..., TestClient]


@pytest.fixture
def make_client(settings: Settings) -> Iterator[AppFactory]:
    clients: list[TestClient] = []

    def factory(gateway: FakeGateway | None = None, ros2: Callable[[], str | None] = lambda: None,
                **overrides: object) -> TestClient:
        s = settings.model_copy(update=overrides) if overrides else settings
        gw = gateway

        def gateway_factory(cfg: InterfaceConfig, store: StateStore) -> FakeGateway:
            return gw if gw is not None else FakeGateway(available_flag=False)

        client = TestClient(create_app(s, gateway_factory=gateway_factory, run_broadcaster=False,
                                       ros2_executable=ros2))
        client.__enter__()
        clients.append(client)
        return client

    yield factory
    for c in clients:
        c.__exit__(None, None, None)


@pytest.fixture
def client(make_client: AppFactory, fake_gateway: FakeGateway) -> TestClient:
    return make_client(fake_gateway)


def ctx_of(client: TestClient):
    return client.app.state.ctx  # type: ignore[attr-defined]
