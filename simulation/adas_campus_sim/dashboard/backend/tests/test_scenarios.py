"""Scenario Lab: allowlist, argv construction, conflicts, one-at-a-time runs, process cleanup, reports."""
from __future__ import annotations

import contextlib
import os
import subprocess
import sys
import textwrap
import time
from pathlib import Path

import pytest
import yaml
from conftest import WORKSPACE, ctx_of

from adas_dashboard.services.process_runner import ManagedProcess, parse_proc_stat
from adas_dashboard.services.scenario_service import ScenarioService, UnknownScenario

ALL = set(yaml.safe_load((WORKSPACE / "config" / "scenarios.yaml").read_text())["scenarios"])


def _fake_ros2(tmp_path: Path, child_pid_file: Path) -> Path:
    """An executable standing in for 'ros2': records argv, spawns a child (like gz sim) and waits."""
    script = tmp_path / "ros2"
    script.write_text(textwrap.dedent(f"""\
        #!{sys.executable}
        import json, subprocess, sys, time, pathlib
        child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(600)"])
        pathlib.Path({str(child_pid_file)!r}).write_text(str(child.pid))
        pathlib.Path({str(child_pid_file)!r} + ".argv").write_text(json.dumps(sys.argv[1:]))
        time.sleep(600)
        """))
    script.chmod(0o755)
    return script


def _alive(pid: int) -> bool:
    """True if ``pid`` exists and is not a zombie (killed orphans may stay zombies in containers)."""
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    with contextlib.suppress(ChildProcessError):
        if os.waitpid(pid, os.WNOHANG) != (0, 0):
            return False                   # our own child, just reaped
    stat = Path(f"/proc/{pid}/stat")
    if stat.exists():
        return parse_proc_stat(stat.read_text())[0] not in ("Z", "X")
    out = subprocess.run(["ps", "-o", "stat=", "-p", str(pid)], capture_output=True, text=True).stdout.strip()
    return bool(out) and not out.startswith("Z")


def test_catalog_is_the_scenarios_yaml_allowlist(client):
    cat = client.get("/api/scenarios").json()
    assert {s["name"] for s in cat["scenarios"]} == ALL
    assert len(ALL) == 25          # 12 safety regression scenarios + 13 pedestrian-behaviour scenarios
    assert "dashboard" in cat["result_sources"]


@pytest.mark.parametrize("name", ["rm -rf", "clear_road;ls", "../../etc", "CLEAR_ROAD", "a_block_to_c_block",
                                  "unknown_scenario"])
def test_non_allowlisted_names_rejected(client, name):
    r = client.post(f"/api/scenarios/{name}/start", json={"confirm": True})
    assert r.status_code in (404, 405, 422)       # "../../etc" is normalised to another (GET-only) route


def test_extra_start_arguments_rejected(client):
    r = client.post("/api/scenarios/clear_road/start", json={"confirm": True, "launch_args": "nav:=false"})
    assert r.status_code == 422


def test_start_needs_confirmation(client):
    assert client.post("/api/scenarios/clear_road/start", json={}).status_code == 428


def test_disabled_without_ros2(client):
    r = client.post("/api/scenarios/clear_road/start", json={"confirm": True})
    assert r.status_code == 503 and "ros2" in r.json()["detail"]
    assert client.get("/api/scenarios").json()["run"]["enabled"] is False


def test_build_command_is_fixed_argv(client, tmp_path):
    svc: ScenarioService = ctx_of(client).scenarios
    svc._ros2 = lambda: "/opt/ros/bin/ros2"
    argv = svc.build_command("lidar_loss", tmp_path / "run", gui=False)
    assert argv == ["/opt/ros/bin/ros2", "launch", "adas_gazebo_bringup", "campus_sim.launch.py",
                    "scenario:=lidar_loss", "gui:=false", "rviz:=false", "exit_after_scenario:=true",
                    f"results_dir:={tmp_path / 'run'}"]
    with pytest.raises(UnknownScenario):
        svc.build_command("clear_road gui:=true", tmp_path, gui=False)


def _enable(client, ros2: Path) -> ScenarioService:
    svc: ScenarioService = ctx_of(client).scenarios
    svc._ros2 = lambda: str(ros2)
    svc.availability = lambda: (True, "")  # type: ignore[method-assign]
    return svc


def test_refused_while_external_simulator_running(client, tmp_path):
    _enable(client, _fake_ros2(tmp_path, tmp_path / "child.pid"))
    ctx_of(client).store.update("ros_graph", {"nodes": ["safety_supervisor", "gz_bridge", "amcl"]})
    run = client.get("/api/scenarios").json()["run"]
    assert run["enabled"] is False and "already running" in run["disabled_reason"]
    r = client.post("/api/scenarios/clear_road/start", json={"confirm": True})
    assert r.status_code == 409 and "already running" in r.json()["detail"]


def test_one_run_at_a_time_and_clean_stop(client, tmp_path):
    child_pid_file = tmp_path / "child.pid"
    _enable(client, _fake_ros2(tmp_path, child_pid_file))
    r = client.post("/api/scenarios/clear_road/start", json={"confirm": True})
    assert r.status_code == 200, r.text
    run = r.json()
    assert run["state"] == "running" and run["scenario"] == "clear_road" and run["pid"]
    for _ in range(100):
        if child_pid_file.exists() and child_pid_file.read_text():
            break
        time.sleep(0.05)
    child = int(child_pid_file.read_text())
    leader = run["pid"]
    assert _alive(child) and _alive(leader)
    argv = (tmp_path / "child.pid.argv").read_text()
    assert "scenario:=clear_road" in argv and "results_dir:=" in argv

    assert client.post("/api/scenarios/lidar_loss/start", json={"confirm": True}).status_code == 409
    assert client.post("/api/scenarios/lidar_loss/stop", json={}).status_code == 409

    r = client.post("/api/scenarios/clear_road/stop", json={})
    assert r.status_code == 200
    for _ in range(100):
        if client.get("/api/scenarios").json()["run"]["state"] == "stopped":
            break
        time.sleep(0.05)
    assert client.get("/api/scenarios").json()["run"]["state"] == "stopped"
    assert not _alive(child), "child of the launch process survived the stop"
    assert not _alive(leader)
    log = client.get("/api/scenarios/runs/current/log").json()
    assert log["run_id"] == run["run_id"]


def test_process_group_cleanup_kills_grandchildren(tmp_path):
    import asyncio
    pid_file = tmp_path / "gc.pid"
    code = (f"import subprocess,sys,time,pathlib; c=subprocess.Popen([sys.executable,'-c','import time;"
            f"time.sleep(600)']); pathlib.Path({str(pid_file)!r}).write_text(str(c.pid)); time.sleep(600)")
    proc = ManagedProcess([sys.executable, "-c", code], cwd=tmp_path, log_path=tmp_path / "p.log",
                          pid_file=tmp_path / "group.pgid")
    proc.start()
    assert (tmp_path / "group.pgid").read_text().strip() == str(proc.pgid)
    for _ in range(100):
        if pid_file.exists() and pid_file.read_text():
            break
        time.sleep(0.05)
    grandchild = int(pid_file.read_text())
    via = asyncio.run(proc.stop(sigint_grace_s=3.0, sigterm_grace_s=2.0))
    assert via in ("SIGINT", "SIGTERM", "SIGKILL")
    assert not proc.group_alive()
    assert not _alive(grandchild)
    assert not (tmp_path / "group.pgid").exists()


def test_managed_process_refuses_shell_strings(tmp_path):
    with pytest.raises(ValueError):
        ManagedProcess([], cwd=tmp_path, log_path=tmp_path / "x.log")


def test_results_list_and_fetch(client):
    results = client.get("/api/scenarios/results").json()
    latest = {r["report_id"]: r for r in results if r["source"] == "latest"}
    assert set(latest) == ALL
    # 13 original checks + no_command_bypasses_the_supervisor (ROS-graph check added with the behaviour layer)
    assert latest["clear_road"]["checks_total"] == 14 and latest["clear_road"]["passed"] is True
    rep = client.get("/api/scenarios/results/latest/estop_reset").json()
    assert rep["scenario"] == "estop_reset" and rep["summary"]["checks_total"] == len(rep["checks"])
    assert rep["ground_truth_trajectory"] and rep["state_transitions"]


@pytest.mark.parametrize("path", ["/api/scenarios/results/latest/..%2F..%2Fconfig%2Fscenarios",
                                  "/api/scenarios/results/nosuch/clear_road",
                                  "/api/scenarios/results/latest/does_not_exist"])
def test_report_lookup_cannot_escape(client, path):
    assert client.get(path).status_code in (404, 422)


def test_parse_proc_stat_handles_odd_command_names():
    assert parse_proc_stat("4242 (python3) S 1 4242 4242 0 -1") == ("S", 4242)
    assert parse_proc_stat("77 (gz sim (server)) Z 1 70 70 0 -1") == ("Z", 70)


def test_zombie_members_do_not_count_as_alive(monkeypatch, tmp_path):
    from adas_dashboard.services import process_runner as pr
    proc_dir = tmp_path / "proc"
    stats = {"10": "10 (sleep) Z 1 10 10", "11": "11 (ros2 launch) S 1 10 10", "12": "12 (bash) S 1 99 99"}
    for pid, line in stats.items():
        (proc_dir / pid).mkdir(parents=True)
        (proc_dir / pid / "stat").write_text(line)
    (proc_dir / "self").mkdir()
    monkeypatch.setattr(pr, "PROC", proc_dir)
    assert pr.live_group_members(10) == 1          # the zombie is ignored
    (proc_dir / "11" / "stat").write_text("11 (ros2 launch) Z 1 10 10")
    assert pr.live_group_members(10) == 0
    assert pr.live_group_members(99) == 1
