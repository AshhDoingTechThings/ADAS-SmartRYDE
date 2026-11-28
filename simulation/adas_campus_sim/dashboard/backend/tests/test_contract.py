"""The TypeScript contract (frontend/src/types/api.ts) must match the Pydantic models field by field."""
from __future__ import annotations

import re
from pathlib import Path

import pytest
from pydantic import BaseModel

from adas_dashboard.schemas import commands, scenarios, system, telemetry

TS_FILE = Path(__file__).resolve().parents[2] / "frontend" / "src" / "types" / "api.ts"
MODULES = (telemetry, scenarios, commands, system)
# Models with an intentionally different TS shape (request bodies are partial on the client).
SKIP = {"ClientMessage", "SafetyCommandRequest", "NavCancelRequest", "ScenarioStartRequest", "ScenarioStopRequest",
        "CommandError", "NavGoalRequest"}


def _ts_interfaces() -> dict[str, set[str]]:
    text = TS_FILE.read_text()
    out: dict[str, set[str]] = {}
    for m in re.finditer(r"export interface (\w+) \{(.*?)\n\}", text, re.S):
        body = re.sub(r"\{[^{}]*\}", "{}", m.group(2))          # flatten inline object types
        out[m.group(1)] = set(re.findall(r"^\s*(\w+)\??:", body, re.M))
    return out


def _models() -> list[type[BaseModel]]:
    seen = []
    for mod in MODULES:
        for obj in vars(mod).values():
            if isinstance(obj, type) and issubclass(obj, BaseModel) and obj.__module__ == mod.__name__ \
                    and obj.__name__ not in SKIP:
                seen.append(obj)
    return seen


@pytest.mark.parametrize("model", _models(), ids=lambda m: m.__name__)
def test_typescript_interface_matches_model(model: type[BaseModel]):
    ts = _ts_interfaces()
    assert model.__name__ in ts, f"interface {model.__name__} missing from {TS_FILE.name}"
    py_fields = {f.alias or name for name, f in model.model_fields.items()}
    assert ts[model.__name__] == py_fields, f"{model.__name__}: TS {sorted(ts[model.__name__] ^ py_fields)} differ"
