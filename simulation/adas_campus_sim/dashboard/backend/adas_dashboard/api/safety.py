"""Safety supervisor status and its Trigger services.

Responses: 200 when the supervisor answered (``success`` may still be false,
e.g. arming refused while the E-stop is latched); 503 when the request never
reached the service; 428 when a motion-enabling command lacks confirm=true.
"""
from __future__ import annotations

from typing import Annotated

from fastapi import APIRouter, Depends
from fastapi.responses import JSONResponse

from ..config.interfaces import SafetyCommand
from ..schemas.commands import CommandError, SafetyCommandRequest, SafetyCommandResult
from ..schemas.responses import SafetyStatusResponse
from ..services.safety_service import ConfirmationRequired
from .deps import AppContext, get_ctx

router = APIRouter(prefix="/api/safety", tags=["safety"])
Ctx = Annotated[AppContext, Depends(get_ctx)]
RESPONSES: dict[int | str, dict[str, object]] = {428: {"model": CommandError}, 503: {"model": SafetyCommandResult}}


@router.get("/status", response_model=SafetyStatusResponse)
def safety_status(ctx: Ctx) -> SafetyStatusResponse:
    return SafetyStatusResponse(ros=ctx.builder.ros(), safety=ctx.builder.safety(),
                                services={k: s.name for k, s in ctx.cfg.services.items()})


async def _run(ctx: AppContext, command: SafetyCommand,
               req: SafetyCommandRequest) -> SafetyCommandResult | JSONResponse:
    try:
        res = await ctx.safety.execute(command, req.confirm)
    except ConfirmationRequired as exc:
        return JSONResponse(CommandError(detail=str(exc), kind="confirmation_required").model_dump(), status_code=428)
    if not res.called:
        return JSONResponse(res.model_dump(), status_code=503)
    return res


@router.post("/arm", response_model=SafetyCommandResult, responses=RESPONSES)
async def arm(ctx: Ctx, req: SafetyCommandRequest) -> SafetyCommandResult | JSONResponse:
    return await _run(ctx, "arm", req)


@router.post("/disarm", response_model=SafetyCommandResult, responses=RESPONSES)
async def disarm(ctx: Ctx, req: SafetyCommandRequest) -> SafetyCommandResult | JSONResponse:
    return await _run(ctx, "disarm", req)


@router.post("/estop", response_model=SafetyCommandResult, responses=RESPONSES)
async def estop(ctx: Ctx, req: SafetyCommandRequest) -> SafetyCommandResult | JSONResponse:
    return await _run(ctx, "estop", req)


@router.post("/reset-estop", response_model=SafetyCommandResult, responses=RESPONSES)
async def reset_estop(ctx: Ctx, req: SafetyCommandRequest) -> SafetyCommandResult | JSONResponse:
    return await _run(ctx, "reset_estop", req)
