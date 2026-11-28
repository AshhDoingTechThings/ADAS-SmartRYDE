"""Campus map metadata and raster layers."""
from __future__ import annotations

from typing import Annotated, Literal

from fastapi import APIRouter, Depends, Response

from ..schemas.system import MapMetadata
from .deps import AppContext, get_ctx

router = APIRouter(prefix="/api/map", tags=["map"])
Ctx = Annotated[AppContext, Depends(get_ctx)]


@router.get("", response_model=MapMetadata)
def map_metadata(ctx: Ctx) -> MapMetadata:
    return ctx.maps.metadata()


@router.get("/layers/{layer}.png", responses={200: {"content": {"image/png": {}}}})
def map_layer(ctx: Ctx, layer: Literal["occupancy", "keepout"]) -> Response:
    return Response(ctx.maps.layer_png(layer), media_type="image/png", headers={"Cache-Control": "max-age=300"})
