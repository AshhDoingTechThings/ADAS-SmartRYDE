"""Read scenario_runner JSON reports (committed results and dashboard-started runs).

Reports are looked up through an index built from the configured directories;
browser-supplied identifiers are never joined into filesystem paths.
"""
from __future__ import annotations

import json
import logging
import re
from datetime import UTC, datetime
from pathlib import Path
from typing import Any

from ..config.interfaces import InterfaceConfig
from ..schemas.scenarios import ReportSummary, ScenarioReport

log = logging.getLogger("adas_dashboard.results")

DASHBOARD_SOURCE = "dashboard"
ID_PATTERN = re.compile(r"^[A-Za-z0-9_.-]{1,128}$")


class ReportNotFound(LookupError):
    pass


def _load(path: Path) -> dict[str, Any] | None:
    try:
        data = json.loads(path.read_text())
    except (OSError, ValueError):
        log.warning("unreadable report", extra={"file": path.name})
        return None
    if not isinstance(data, dict) or "scenario" not in data or not isinstance(data.get("checks"), list):
        return None
    return data


def summarise(source: str, report_id: str, path: Path, data: dict[str, Any]) -> ReportSummary:
    checks = data.get("checks", [])
    metrics = data.get("metrics") or {}
    number = data.get("number")
    return ReportSummary(
        source=source, report_id=report_id, scenario=str(data["scenario"]),
        number=None if number is None else str(number),
        passed=data.get("passed") if isinstance(data.get("passed"), bool) else None,
        checks_passed=sum(1 for c in checks if isinstance(c, dict) and c.get("passed") is True),
        checks_total=len(checks),
        sim_duration_s=metrics.get("sim_duration_s"), wall_duration_s=metrics.get("wall_duration_s"),
        file_time=datetime.fromtimestamp(path.stat().st_mtime, UTC).isoformat(timespec="seconds"))


class ResultsService:
    def __init__(self, workspace: Path, cfg: InterfaceConfig, runs_dir: Path) -> None:
        self._sources = {name: workspace / rel for name, rel in cfg.results.sources.items()}
        self.runs_dir = runs_dir

    @property
    def source_names(self) -> list[str]:
        return [*self._sources, DASHBOARD_SOURCE]

    def _index(self) -> dict[tuple[str, str], Path]:
        idx: dict[tuple[str, str], Path] = {}
        for name, d in self._sources.items():
            if d.is_dir():
                for f in sorted(d.glob("*.json")):
                    idx[(name, f.stem)] = f
        if self.runs_dir.is_dir():
            for run in sorted(self.runs_dir.iterdir()):
                if not run.is_dir() or not ID_PATTERN.match(run.name):
                    continue
                reports = [f for f in run.glob("*.json") if f.name != "run.json"]
                if reports:
                    idx[(DASHBOARD_SOURCE, run.name)] = reports[0]
        return idx

    def list(self) -> list[ReportSummary]:
        out = []
        for (source, rid), path in self._index().items():
            data = _load(path)
            if data is not None:
                out.append(summarise(source, rid, path, data))
        return out

    def get(self, source: str, report_id: str) -> ScenarioReport:
        if source not in self.source_names or not ID_PATTERN.match(report_id):
            raise ReportNotFound(f"no report {source}/{report_id}")
        path = self._index().get((source, report_id))
        data = _load(path) if path is not None else None
        if path is None or data is None:
            raise ReportNotFound(f"no report {source}/{report_id}")
        return ScenarioReport.model_validate({**data, "summary": summarise(source, report_id, path, data)})

    def report_for_run(self, run_id: str) -> ReportSummary | None:
        path = self._index().get((DASHBOARD_SOURCE, run_id))
        data = _load(path) if path is not None else None
        return None if path is None or data is None else summarise(DASHBOARD_SOURCE, run_id, path, data)
