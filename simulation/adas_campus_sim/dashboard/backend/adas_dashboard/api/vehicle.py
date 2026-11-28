"""Vehicle and sensor status, latest camera frame."""
from __future__ import annotations

from typing import Annotated, Literal

from fastapi import APIRouter, Depends, HTTPException, Response

from ..schemas.responses import SensorsStatusResponse, VehicleStatusResponse
from ..state_store import frame_key
from .deps import AppContext, get_ctx

router = APIRouter(prefix="/api", tags=["vehicle"])
Ctx = Annotated[AppContext, Depends(get_ctx)]

VEHICLE_STREAMS = ("tf_pose", "odometry", "wheel_odometry", "amcl_pose", "steering_angle", "steering_command",
                   "throttle_position", "brake_position", "speed_command")


@router.get("/vehicle/status", response_model=VehicleStatusResponse)
def vehicle_status(ctx: Ctx) -> VehicleStatusResponse:
    return VehicleStatusResponse(ros=ctx.builder.ros(), vehicle=ctx.builder.vehicle(),
                                 health=[ctx.store.health(n) for n in VEHICLE_STREAMS])


@router.get("/sensors/status", response_model=SensorsStatusResponse)
def sensors_status(ctx: Ctx) -> SensorsStatusResponse:
    return SensorsStatusResponse(ros=ctx.builder.ros(), gazebo=ctx.builder.gazebo(), sensors=ctx.builder.sensors(),
                                 health=ctx.builder.streams())


@router.get("/camera/{stream}.jpg", responses={200: {"content": {"image/jpeg": {}}}, 404: {}})
def camera_frame(ctx: Ctx, stream: Literal["camera", "camera_annotated"]) -> Response:
    rec = ctx.store.record(frame_key(stream))
    if rec is None or rec.value is None or not ctx.store.is_fresh(stream):
        raise HTTPException(404, f"no live frame on {ctx.cfg.streams[stream].topic}")
    return Response(rec.value["jpeg"], media_type="image/jpeg", headers={"Cache-Control": "no-store"})
