"""Scenario Lab: run ONE allow-listed scenario at a time through the existing launch file.

The browser can only pick a scenario *name*; it is checked against the
``scenarios:`` keys of config/scenarios.yaml and turned into a fixed argv
(``ros2 launch adas_gazebo_bringup campus_sim.launch.py scenario:=<name> ...``).
No shell, no browser-supplied paths or arguments. A run is refused while
another run is active or while a simulator that this service did not start is
visible in the ROS graph.
"""
from __future__ import annotations

import asyncio
import json
import logging
import os
import re
import shutil
import time
from collections import deque
from collections.abc import Callable
from datetime import UTC, datetime
from pathlib import Path

import yaml

from ..config.interfaces import InterfaceConfig
from ..schemas.scenarios import RunLog, RunState, ScenarioInfo, ScenarioRunStatus
from ..state_store import StateStore
from .process_runner import ManagedProcess
from .results_service import ResultsService

log = logging.getLogger("adas_dashboard.scenarios")

LOG_LINE_MAX = 400
ANSI_ESCAPE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")


class ScenarioError(Exception):
    """Base class; ``kind`` maps to an HTTP status in the API layer."""

    kind = "validation"


class UnknownScenario(ScenarioError):
    kind = "not_found"


class ScenarioConflict(ScenarioError):
    kind = "conflict"


class ScenarioUnavailable(ScenarioError):
    kind = "unavailable"


def load_catalog(path: Path) -> list[ScenarioInfo]:
    data = yaml.safe_load(path.read_text())
    out = []
    for name, s in data["scenarios"].items():
        route = s.get("route")
        start = goal = None
        if isinstance(route, str):
            start, goal = f"route:{route}", None
        elif isinstance(route, dict):
            start = route["start"] if isinstance(route.get("start"), str) else "pose"
            g = route.get("goal")
            if isinstance(g, str):
                goal = g
            elif isinstance(g, dict):
                goal = f"({g['x']}, {g['y']})"
        out.append(ScenarioInfo(name=name, number=str(s.get("number", "")), purpose=str(s.get("purpose", "")),
                                expected=str(s.get("expected", "")), start=start, goal=goal,
                                fault=s.get("fault"), has_pedestrian="pedestrian" in s,
                                obstacle_count=len(s.get("obstacles", []) or [])))
    return out


class ScenarioService:
    def __init__(self, workspace: Path, cfg: InterfaceConfig, store: StateStore, results: ResultsService,
                 ros_available: Callable[[], bool], runtime_dir: Path,
                 ros2_executable: Callable[[], str | None] = lambda: shutil.which("ros2")) -> None:
        self._ws = workspace
        self._cfg = cfg
        self._store = store
        self._results = results
        self._ros_available = ros_available
        self._runtime = runtime_dir
        self._ros2 = ros2_executable
        self.catalog = load_catalog(workspace / cfg.assets.scenarios)
        self.allowlist = frozenset(s.name for s in self.catalog)
        self._lock = asyncio.Lock()
        self._proc: ManagedProcess | None = None
        self._monitor: asyncio.Task[None] | None = None
        self._state: RunState = "idle"
        self._run_id: str | None = None
        self._scenario: str | None = None
        self._started: float | None = None
        self._ended: float | None = None
        self._exit_code: int | None = None
        self._passed: bool | None = None
        self._report_id: str | None = None
        self._message = ""
        self._stop_requested = False

    # ------------------------------------------------------------- helpers
    def availability(self) -> tuple[bool, str]:
        if self._ros2() is None:
            return False, "the 'ros2' command is not on PATH (start the backend after 'source scripts/env.sh')"
        if not (self._ws / "install" / "adas_gazebo_bringup").is_dir():
            return False, "the colcon workspace is not built (run 'colcon build')"
        if not self._ros_available():
            return False, "ROS 2 gateway unavailable: cannot verify that no other simulator is running"
        return True, ""

    def build_command(self, name: str, results_dir: Path, gui: bool) -> list[str]:
        if name not in self.allowlist:
            raise UnknownScenario(f"scenario {name!r} is not in the allowlist (config/scenarios.yaml)")
        ros2 = self._ros2()
        if ros2 is None:
            raise ScenarioUnavailable("'ros2' not found on PATH")
        return [ros2, "launch", "adas_gazebo_bringup", "campus_sim.launch.py", f"scenario:={name}",
                f"gui:={'true' if gui else 'false'}", "rviz:=false", "exit_after_scenario:=true",
                f"results_dir:={results_dir}"]

    def _external_simulator_running(self) -> bool:
        graph = self._store.fresh_value("ros_graph", 3.0)
        if not graph:
            return False
        nodes = set(graph["nodes"])
        return any(n in nodes for n in self._cfg.peers.required_nodes)

    @property
    def active(self) -> bool:
        return self._state in ("starting", "running", "stopping")

    def status(self) -> ScenarioRunStatus:
        ok, reason = self.availability()
        if ok and not self.active and self._external_simulator_running():
            ok, reason = False, "a simulator is already running (its nodes are in the ROS graph); stop it first"
        return ScenarioRunStatus(
            state=self._state, run_id=self._run_id, scenario=self._scenario, started_wall_time=self._started,
            ended_wall_time=self._ended, exit_code=self._exit_code,
            pid=self._proc.pid if self._proc is not None and self.active else None, passed=self._passed,
            report_id=self._report_id, message=self._message, enabled=ok, disabled_reason=reason)

    # ------------------------------------------------------------- control
    async def start(self, name: str, gui: bool = False) -> ScenarioRunStatus:
        if name not in self.allowlist:
            raise UnknownScenario(f"scenario {name!r} is not in the allowlist (config/scenarios.yaml)")
        async with self._lock:
            if self.active:
                raise ScenarioConflict(f"scenario {self._scenario!r} is already {self._state}; stop it first")
            ok, reason = self.availability()
            if not ok:
                raise ScenarioUnavailable(reason)
            if self._external_simulator_running():
                raise ScenarioConflict("a simulator is already running (its nodes are in the ROS graph); stop it "
                                       "before starting a scenario so two simulations do not conflict")
            run_id = datetime.now(UTC).strftime("%Y%m%dT%H%M%SZ") + f"_{name}"
            run_dir = self._results.runs_dir / run_id
            run_dir.mkdir(parents=True, exist_ok=False)
            argv = self.build_command(name, run_dir, gui)
            (run_dir / "run.json").write_text(json.dumps({"scenario": name, "run_id": run_id, "gui": gui,
                                                          "started_utc": run_id[:16]}, indent=2))
            proc = ManagedProcess(argv, cwd=self._ws, log_path=run_dir / "run.log",
                                  pid_file=self._runtime / "scenario.pgid",
                                  env={**os.environ, "RCUTILS_COLORIZED_OUTPUT": "0"})
            proc.start()
            self._proc = proc
            self._state, self._run_id, self._scenario = "running", run_id, name
            self._started, self._ended, self._exit_code = time.time(), None, None
            self._passed, self._report_id, self._stop_requested = None, None, False
            self._message = "scenario launched (Gazebo + Nav2 + scenario_runner, headless)"
            self._monitor = asyncio.create_task(self._watch(proc, run_id), name=f"scenario-{run_id}")
            self._store.add_event("info", "scenario", f"scenario {name} started (run {run_id})")
            log.info("scenario started", extra={"scenario": name, "run_id": run_id, "pgid": proc.pgid})
            return self.status()

    async def stop(self, reason: str = "stopped by operator") -> ScenarioRunStatus:
        async with self._lock:
            proc = self._proc
            if proc is None or not self.active:
                raise ScenarioConflict("no scenario is running")
            self._state, self._stop_requested = "stopping", True
            self._message = reason
        via = await proc.stop()
        self._store.add_event("warn", "scenario", f"scenario {self._scenario} stopped ({reason}; {via})")
        return self.status()

    async def _watch(self, proc: ManagedProcess, run_id: str) -> None:
        timeout = self._cfg.results.scenario_timeout_s
        t0 = time.monotonic()
        while proc.running():
            if time.monotonic() - t0 > timeout and not self._stop_requested:
                self._stop_requested = True
                self._state = "stopping"
                self._message = f"timed out after {timeout:.0f} s"
                await proc.stop()
                break
            await asyncio.sleep(0.5)
        if proc.group_alive():                        # leader exited but children linger: clean them up
            await proc.stop(sigint_grace_s=10.0)
        proc.finalize()
        self._exit_code = proc.returncode()
        self._ended = time.time()
        summary = self._results.report_for_run(run_id)
        self._report_id = run_id if summary else None
        self._passed = summary.passed if summary else None
        if self._stop_requested:
            self._state = "stopped"
        elif summary is not None:
            self._state = "finished"
            verdict = "PASS" if summary.passed else "FAIL"
            self._message = f"{verdict} ({summary.checks_passed}/{summary.checks_total} checks)"
        else:
            self._state = "failed"
            self._message = f"launch exited with code {self._exit_code} and wrote no report (see the run log)"
        if self._passed:
            level = "info"
        elif self._state == "stopped":
            level = "warn"
        else:
            level = "error"
        self._store.add_event(level, "scenario",  # type: ignore[arg-type]
                              f"scenario {self._scenario} {self._state}: {self._message}")
        log.info("scenario ended", extra={"run_id": run_id, "state": self._state, "exit_code": self._exit_code})

    def log_tail(self, max_lines: int = 200) -> RunLog:
        if self._run_id is None:
            return RunLog(run_id=None, lines=[], truncated=False)
        path = self._results.runs_dir / self._run_id / "run.log"
        if not path.exists():
            return RunLog(run_id=self._run_id, lines=[], truncated=False)
        tail: deque[str] = deque(maxlen=max_lines)
        total = 0
        with path.open("r", errors="replace") as fh:
            for line in fh:
                total += 1
                tail.append(ANSI_ESCAPE.sub("", line.rstrip("\n"))[:LOG_LINE_MAX])
        return RunLog(run_id=self._run_id, lines=list(tail), truncated=total > max_lines)

    async def shutdown(self) -> None:
        if self._proc is not None and self.active:
            await self.stop("dashboard backend shutting down")
        if self._monitor is not None:
            try:
                await asyncio.wait_for(self._monitor, 30.0)
            except (TimeoutError, asyncio.CancelledError):
                self._monitor.cancel()
