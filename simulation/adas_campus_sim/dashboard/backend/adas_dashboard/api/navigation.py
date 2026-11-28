"""Navigation status and Nav2 goals."""
from __future__ import annotations

from typing import Annotated

from fastapi import APIRouter, Depends
from fastapi.responses import JSONResponse

from ..schemas.commands import GoalValidation, NavCancelRequest, NavCancelResult, NavGoalRequest, NavGoalResult
from ..schemas.responses import NavigationStatusResponse
from ..schemas.telemetry import PlanMessage
from .deps import AppContext, get_ctx

router = APIRouter(prefix="/api/navigation", tags=["navigation"])
Ctx = Annotated[AppContext, Depends(get_ctx)]


@router.get("/status", response_model=NavigationStatusResponse)
def navigation_status(ctx: Ctx) -> NavigationStatusResponse:
    plan_json = ctx.broadcaster.plan_message()
    return NavigationStatusResponse(ros=ctx.builder.ros(), navigation=ctx.builder.navigation(),
                                    plan=PlanMessage.model_validate_json(plan_json) if plan_json else None)


@router.post("/goal/validate", response_model=GoalValidation)
def validate_goal(ctx: Ctx, req: NavGoalRequest) -> GoalValidation:
    return ctx.navigation.validate(req)


@router.post("/goal", response_model=NavGoalResult,
             responses={422: {"model": NavGoalResult}, 428: {"model": NavGoalResult}, 503: {"model": NavGoalResult}})
async def send_goal(ctx: Ctx, req: NavGoalRequest) -> NavGoalResult | JSONResponse:
    validation = ctx.navigation.validate(req)
    if not validation.valid:
        res = NavGoalResult(accepted=False, goal_id=None, message=f"goal rejected: {validation.reason}",
                            validation=validation)
        return JSONResponse(res.model_dump(), status_code=422)
    if not req.confirm:
        res = NavGoalResult(accepted=False, goal_id=None, message="confirm=true is required to send a goal",
                            validation=validation)
        return JSONResponse(res.model_dump(), status_code=428)
    if not ctx.gateway.available:
        res = NavGoalResult(accepted=False, goal_id=None, message=f"ROS 2 unavailable: {ctx.gateway.detail}",
                            validation=validation)
        return JSONResponse(res.model_dump(), status_code=503)
    return await ctx.navigation.send(req)


@router.post("/cancel", response_model=NavCancelResult)
async def cancel_goal(ctx: Ctx, _req: NavCancelRequest) -> NavCancelResult:
    out = await ctx.navigation.cancel()
    return NavCancelResult(success=out.success, message=out.message)
