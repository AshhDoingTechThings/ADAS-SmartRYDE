"""Start and stop ONE child process tree safely.

The child is started in a new session/process group (``start_new_session``),
so ``ros2 launch`` and everything it spawns (gz sim, Nav2, nodes) share one
process-group id. Stopping signals only that group (SIGINT -> SIGTERM ->
SIGKILL) - never a name pattern - so unrelated user processes are untouched.
The argv is always a list; no shell is involved.

A group counts as alive only while it has at least one non-zombie member. Killed
processes whose parent is gone are reaped by PID 1; in containers whose PID 1 does
not reap (e.g. a CI job container running ``tail -f``) they stay zombies, still
listed in the group but already dead.
"""
from __future__ import annotations

import asyncio
import contextlib
import logging
import os
import signal
import subprocess
from pathlib import Path
from typing import IO

log = logging.getLogger("adas_dashboard.process")

PROC = Path("/proc")


def parse_proc_stat(text: str) -> tuple[str, int]:
    """(state, process-group id) from a Linux /proc/<pid>/stat line. The command name is
    parenthesised and may itself contain spaces or ')', so split after the LAST ')'."""
    fields = text.rsplit(")", 1)[1].split()
    return fields[0], int(fields[2])


def live_group_members(pgid: int) -> int:
    """Number of members of process group ``pgid`` that are not zombies."""
    if PROC.is_dir():
        count = 0
        for entry in PROC.iterdir():
            if not entry.name.isdigit():
                continue
            try:
                state, pgrp = parse_proc_stat((entry / "stat").read_text())
            except (OSError, ValueError, IndexError):
                continue                       # process exited while scanning
            if pgrp == pgid and state not in ("Z", "X"):
                count += 1
        return count
    # macOS / BSD: no /proc - ask ps for every process's group and state.
    out = subprocess.run(["/bin/ps", "-A", "-o", "pgid=,stat="], capture_output=True, text=True, check=False).stdout
    return sum(1 for line in out.splitlines()
               if len(parts := line.split()) == 2 and parts[0] == str(pgid) and not parts[1].startswith("Z"))


class ManagedProcess:
    def __init__(self, argv: list[str], cwd: Path, log_path: Path, pid_file: Path | None = None,
                 env: dict[str, str] | None = None) -> None:
        if not argv or not all(isinstance(a, str) for a in argv):
            raise ValueError("argv must be a non-empty list of strings")
        self.argv = argv
        self.cwd = cwd
        self.log_path = log_path
        self.pid_file = pid_file
        self.env = env
        self.proc: subprocess.Popen[bytes] | None = None
        self.pgid: int | None = None
        self._log: IO[bytes] | None = None

    def start(self) -> int:
        if self.proc is not None:
            raise RuntimeError("process already started")
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        self._log = open(self.log_path, "ab")  # noqa: SIM115 - closed in _close_log
        self.proc = subprocess.Popen(self.argv, cwd=self.cwd, stdout=self._log, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, start_new_session=True, env=self.env)
        self.pgid = os.getpgid(self.proc.pid)
        if self.pid_file is not None:
            self.pid_file.parent.mkdir(parents=True, exist_ok=True)
            self.pid_file.write_text(f"{self.pgid}\n")
        log.info("process started", extra={"pid": self.proc.pid, "pgid": self.pgid, "argv0": self.argv[0]})
        return self.proc.pid

    @property
    def pid(self) -> int | None:
        return None if self.proc is None else self.proc.pid

    def running(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def returncode(self) -> int | None:
        return None if self.proc is None else self.proc.poll()

    def group_alive(self) -> bool:
        if self.pgid is None:
            return False
        try:
            os.killpg(self.pgid, 0)
        except ProcessLookupError:
            return False
        except PermissionError:
            return True
        return live_group_members(self.pgid) > 0

    def _signal_group(self, sig: signal.Signals) -> None:
        if self.pgid is not None and self.group_alive():
            with contextlib.suppress(ProcessLookupError):
                os.killpg(self.pgid, sig)

    async def _wait_group(self, timeout_s: float) -> bool:
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout_s
        while loop.time() < deadline:
            if self.proc is not None:
                self.proc.poll()                  # reap the leader so it does not linger as a zombie
            if not self.group_alive():
                return True
            await asyncio.sleep(0.2)
        return not self.group_alive()

    async def stop(self, sigint_grace_s: float = 20.0, sigterm_grace_s: float = 5.0) -> str:
        """Gracefully stop the whole process group. Returns which signal finished it."""
        if self.proc is None:
            return "not started"
        outcome = "already exited"
        for sig, grace in ((signal.SIGINT, sigint_grace_s), (signal.SIGTERM, sigterm_grace_s),
                           (signal.SIGKILL, 2.0)):
            if not self.group_alive():
                break
            self._signal_group(sig)
            outcome = sig.name
            if await self._wait_group(grace):
                break
        self.proc.poll()
        self._close_log()
        log.info("process stopped", extra={"pgid": self.pgid, "via": outcome, "returncode": self.proc.returncode})
        return outcome

    def finalize(self) -> None:
        """Release resources after the process exited by itself."""
        self._close_log()

    def _close_log(self) -> None:
        if self._log is not None:
            self._log.close()
            self._log = None
        if self.pid_file is not None:
            self.pid_file.unlink(missing_ok=True)
