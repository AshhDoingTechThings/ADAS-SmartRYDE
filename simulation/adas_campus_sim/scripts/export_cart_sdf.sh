#!/usr/bin/env bash
# Export the provisional golf cart (xacro, single source of truth) to a standalone
# Gazebo SDF model in models/adas_golf_cart/ for inspection with `gz sim`.
WS="$(cd "$(dirname "$0")/.." && pwd)"
. "$WS/scripts/env.sh" >/dev/null || exit 2
OUT="$WS/models/adas_golf_cart"; mkdir -p "$OUT/meshes"
TMP_URDF="$(mktemp -t adas_golf_cart).urdf"   # intermediate only: xacro embeds absolute paths in a comment
xacro "$WS/src/adas_vehicle_description/urdf/adas_golf_cart.urdf.xacro" \
  vehicle_config:="$WS/config/vehicle_dimensions.yaml" sensor_config:="$WS/config/sensors.yaml" > "$TMP_URDF"
gz sdf -p "$TMP_URDF" 2>/dev/null > "$OUT/model.sdf"
rm -f "$TMP_URDF"
cat > "$OUT/model.config" <<CFG
<?xml version="1.0"?>
<model>
  <name>adas_golf_cart</name>
  <version>0.1</version>
  <sdf version="1.11">model.sdf</sdf>
  <description>PROVISIONAL 2-seat Ackermann golf cart (generated from src/adas_vehicle_description/urdf/adas_golf_cart.urdf.xacro). Dimensions are placeholders until the donor cart is measured. Primitive geometry only; meshes/ is intentionally empty.</description>
</model>
CFG
gz sdf -k "$OUT/model.sdf" && echo "[export_cart_sdf] wrote $OUT/model.sdf"
