import { deg, fmt, pct } from "../../lib/format";
import type { VehicleState } from "../../types/api";
import { Stat } from "../common/Stat";

export function VehicleTelemetry({ vehicle, maxSpeed }: { vehicle: VehicleState | null; maxSpeed: number | null }) {
  const v = vehicle;
  const loc = v?.localization_std_m ?? null;
  const locTone = loc === null ? "neutral" : v?.localization_ok ? "ok" : "warn";
  return (
    <div className="grid grid-cols-2 gap-2 xl:grid-cols-3" data-testid="vehicle-telemetry">
      <Stat label="Speed (EKF)" value={fmt(v?.speed_mps, 2)} unit="m/s" hint={maxSpeed ? `default cap ${fmt(maxSpeed, 2)} m/s (launch max_speed:= overrides)` : undefined} testId="stat-speed" />
      <Stat label="Speed cmd" value={fmt(v?.speed_command_mps, 2)} unit="m/s" hint="after supervisor gate" />
      <Stat label="Wheel odom" value={fmt(v?.wheel_speed_mps, 2)} unit="m/s" />
      <Stat label="Steering" value={deg(v?.steering_angle_rad)} hint={`cmd ${deg(v?.steering_command_rad)}`} />
      <Stat label="Throttle / brake" value={`${pct(v?.throttle)} / ${pct(v?.brake)}`} hint="simulated actuators" />
      <Stat
        label="Localization σ"
        value={fmt(loc, 2)}
        unit="m"
        tone={locTone}
        hint={v ? `AMCL, limit ${fmt(v.localization_threshold_m, 1)} m` : undefined}
      />
      <Stat
        label="Pose (map)"
        value={v?.pose_map ? `${fmt(v.pose_map.x, 1)}, ${fmt(v.pose_map.y, 1)}` : "—"}
        hint={v?.pose_map ? `heading ${deg(v.pose_map.yaw)}` : "TF map→base_footprint"}
      />
      <Stat label="Yaw rate" value={fmt(v?.yaw_rate_rps, 3)} unit="rad/s" />
      <Stat label="Odom (odom frame)" value={v?.pose_odom ? `${fmt(v.pose_odom.x, 1)}, ${fmt(v.pose_odom.y, 1)}` : "—"} hint="EKF /odometry/filtered" />
    </div>
  );
}
