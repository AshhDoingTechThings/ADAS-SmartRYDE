"""ROS 2 gateway: runs the rclpy executor in a background thread and bridges calls to asyncio.

``RosGateway`` owns a private rclpy Context (no global signal handlers, so
uvicorn keeps control of Ctrl-C) and a MultiThreadedExecutor. Service and
action futures complete in executor threads and are handed to the event loop
with ``loop.call_soon_threadsafe``; nothing in this module blocks the executor.

``UnavailableGateway`` is used when rclpy cannot be imported or initialised:
every command fails explicitly ("ROS 2 unavailable") instead of pretending.
"""
from __future__ import annotations

import asyncio
import contextlib
import logging
import math
import os
import threading
import time
from dataclasses import dataclass
from typing import Any, Protocol

from .config.interfaces import InterfaceConfig, SafetyCommand
from .ros_converters import GOAL_STATUS
from .state_store import StateStore

log = logging.getLogger("adas_dashboard.gateway")


@dataclass(frozen=True)
class TriggerOutcome:
    called: bool
    success: bool
    message: str


@dataclass(frozen=True)
class GoalOutcome:
    accepted: bool
    goal_id: str | None
    message: str


class Gateway(Protocol):
    """What the API layer needs from ROS. Implemented by RosGateway, UnavailableGateway and test fakes."""

    @property
    def available(self) -> bool: ...

    @property
    def detail(self) -> str: ...

    def start(self) -> None: ...

    def stop(self) -> None: ...

    async def call_trigger(self, key: SafetyCommand, timeout_s: float = 5.0) -> TriggerOutcome: ...

    async def send_goal(self, x: float, y: float, yaw: float, frame: str) -> GoalOutcome: ...

    async def cancel_goal(self) -> TriggerOutcome: ...


class UnavailableGateway:
    def __init__(self, reason: str) -> None:
        self._reason = reason

    @property
    def available(self) -> bool:
        return False

    @property
    def detail(self) -> str:
        return self._reason

    def start(self) -> None:
        return None

    def stop(self) -> None:
        return None

    async def call_trigger(self, key: SafetyCommand, timeout_s: float = 5.0) -> TriggerOutcome:
        return TriggerOutcome(False, False, f"ROS 2 unavailable: {self._reason}")

    async def send_goal(self, x: float, y: float, yaw: float, frame: str) -> GoalOutcome:
        return GoalOutcome(False, None, f"ROS 2 unavailable: {self._reason}")

    async def cancel_goal(self) -> TriggerOutcome:
        return TriggerOutcome(False, False, f"ROS 2 unavailable: {self._reason}")


async def await_ros_future(fut: Any, timeout_s: float) -> Any:
    """Await an rclpy Future from the asyncio loop without blocking either side."""
    loop = asyncio.get_running_loop()
    afut: asyncio.Future[Any] = loop.create_future()

    def _transfer(f: Any) -> None:
        if afut.done():
            return
        exc = f.exception()
        if exc is not None:
            afut.set_exception(exc)
        else:
            afut.set_result(f.result())

    def _done(f: Any) -> None:
        with contextlib.suppress(RuntimeError):  # event loop already closed (shutdown)
            loop.call_soon_threadsafe(_transfer, f)

    fut.add_done_callback(_done)
    return await asyncio.wait_for(afut, timeout_s)


def make_executor(context: Any) -> Any:
    """EventsExecutor (rclpy.experimental) when available: far lower per-callback overhead than the
    wait-set based executors at the ~1 kHz aggregate message rate of the simulator. Override with
    ADAS_DASHBOARD_EXECUTOR=multithreaded."""
    choice = os.environ.get("ADAS_DASHBOARD_EXECUTOR", "events")
    if choice == "events":
        try:
            from rclpy.experimental import EventsExecutor
            return EventsExecutor(context=context)
        except ImportError:
            log.info("EventsExecutor not available; using MultiThreadedExecutor")
    from rclpy.executors import MultiThreadedExecutor
    return MultiThreadedExecutor(num_threads=4, context=context)


class RosGateway:
    def __init__(self, cfg: InterfaceConfig, store: StateStore) -> None:
        self._cfg = cfg
        self._store = store
        self._node: Any = None
        self._executor: Any = None
        self._context: Any = None
        self._thread: threading.Thread | None = None
        self._available = False
        self._detail = "not started"
        self._goal_handle: Any = None
        self._goal_lock = threading.Lock()

    @property
    def available(self) -> bool:
        return self._available

    @property
    def detail(self) -> str:
        return self._detail

    # ---------------------------------------------------------------- lifecycle
    def start(self) -> None:
        try:
            import rclpy
            from rclpy.signals import SignalHandlerOptions

            from .ros_node import DashboardNode
        except ImportError as exc:
            self._detail = f"rclpy / ROS message packages not importable ({exc}); run 'source scripts/env.sh'"
            log.warning("ROS unavailable", extra={"reason": self._detail})
            return
        try:
            self._context = rclpy.Context()
            rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
            self._node = DashboardNode(self._cfg, self._store, context=self._context)
            self._executor = make_executor(self._context)
            self._executor.add_node(self._node)
            self._thread = threading.Thread(target=self._spin, name="ros-executor", daemon=True)
            self._thread.start()
            self._available = True
            self._detail = "rclpy executor running"
            log.info("ROS gateway started", extra={"executor": type(self._executor).__name__})
        except Exception as exc:
            self._detail = f"ROS 2 initialisation failed: {exc}"
            log.exception("ROS init failed")
            self.stop()

    def _spin(self) -> None:
        try:
            self._executor.spin()
        except Exception as exc:
            if self._context is not None and self._context.ok():
                self._available = False
                self._detail = f"ROS executor stopped: {exc}"
                log.exception("executor crashed")
                self._store.add_event("error", "ros", self._detail)

    def stop(self) -> None:
        self._available = False
        if self._executor is not None:
            try:
                self._executor.shutdown(timeout_sec=2.0)
            except Exception:
                log.exception("executor shutdown")
        if self._node is not None:
            try:
                self._node.destroy_node()
            except Exception:
                log.exception("node destroy")
        if self._context is not None:
            import rclpy
            rclpy.try_shutdown(context=self._context)
        if self._thread is not None:
            self._thread.join(timeout=3.0)
        self._node = self._executor = self._context = self._thread = None
        if self._detail == "rclpy executor running":
            self._detail = "stopped"

    # ---------------------------------------------------------------- services
    async def call_trigger(self, key: SafetyCommand, timeout_s: float = 5.0) -> TriggerOutcome:
        node = self._node
        if not self._available or node is None:
            return TriggerOutcome(False, False, f"ROS 2 unavailable: {self._detail}")
        from std_srvs.srv import Trigger
        client = node.trigger_clients[key]
        if not client.service_is_ready() and not await asyncio.to_thread(client.wait_for_service, 1.0):
            return TriggerOutcome(False, False, f"service {client.srv_name} is not available (is the simulator "
                                                f"running?)")
        fut = client.call_async(Trigger.Request())
        try:
            res = await await_ros_future(fut, timeout_s)
        except TimeoutError:
            client.remove_pending_request(fut)
            return TriggerOutcome(True, False, f"no response from {client.srv_name} within {timeout_s:.0f} s")
        return TriggerOutcome(True, bool(res.success), str(res.message))

    # ---------------------------------------------------------------- navigation
    async def send_goal(self, x: float, y: float, yaw: float, frame: str) -> GoalOutcome:
        node = self._node
        if not self._available or node is None:
            return GoalOutcome(False, None, f"ROS 2 unavailable: {self._detail}")
        from nav2_msgs.action import NavigateToPose
        client = node.nav_client
        if not client.server_is_ready() and not await asyncio.to_thread(client.wait_for_server, 1.0):
            return GoalOutcome(False, None, "Nav2 navigate_to_pose action server is not available")
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = frame
        sim_t = self._store.value("clock")          # latest Gazebo /clock (simulation time), as Nav2 expects
        if isinstance(sim_t, float):
            goal.pose.header.stamp.sec = int(sim_t)
            goal.pose.header.stamp.nanosec = int((sim_t % 1.0) * 1e9)
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(x), float(y)
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        try:
            handle = await await_ros_future(client.send_goal_async(goal), 10.0)
        except TimeoutError:
            return GoalOutcome(False, None, "Nav2 did not answer the goal request within 10 s")
        if not handle.accepted:
            return GoalOutcome(False, None, "Nav2 rejected the goal")
        gid = bytes(bytearray(handle.goal_id.uuid)).hex()
        with self._goal_lock:
            self._goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f, g=gid: self._on_result(g, f))
        return GoalOutcome(True, gid, "goal accepted by Nav2")

    def _on_result(self, goal_id: str, fut: Any) -> None:
        try:
            status = GOAL_STATUS.get(int(fut.result().status), "unknown")
        except Exception as exc:
            status = "unknown"
            log.warning("goal result unavailable", extra={"error": repr(exc)})
        self._store.update("nav_result", {"goal_id": goal_id, "status": status, "wall_time": time.time()})
        with self._goal_lock:
            if self._goal_handle is not None and bytes(bytearray(self._goal_handle.goal_id.uuid)).hex() == goal_id:
                self._goal_handle = None

    async def cancel_goal(self) -> TriggerOutcome:
        with self._goal_lock:
            handle = self._goal_handle
        if not self._available or handle is None:
            return TriggerOutcome(False, False, "no active dashboard goal to cancel")
        try:
            res = await await_ros_future(handle.cancel_goal_async(), 5.0)
        except TimeoutError:
            return TriggerOutcome(True, False, "Nav2 did not answer the cancel request within 5 s")
        ok = len(res.goals_canceling) > 0
        return TriggerOutcome(True, ok, "cancel accepted by Nav2" if ok else "Nav2 refused to cancel the goal")
