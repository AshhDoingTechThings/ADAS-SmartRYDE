import { deg, fmt } from "../../lib/format";
import type { GnssReading, ImuReading } from "../../types/api";
import { KeyValue } from "../common/Stat";

export function ImuGnssPanel({ imu, gnss }: { imu: ImuReading | null; gnss: GnssReading | null }) {
  return (
    <div className="grid grid-cols-1 gap-4 md:grid-cols-2" data-testid="imu-gnss">
      <div>
        <h3 className="panel-title mb-1">IMU /imu/data</h3>
        {imu ? (
          <>
            <KeyValue k="Roll / pitch" v={`${deg(imu.roll)} / ${deg(imu.pitch)}`} />
            <KeyValue k="Yaw (IMU frame)" v={deg(imu.yaw)} />
            <KeyValue k="ω z" v={fmt(imu.angular_velocity_z, 3, "rad/s")} />
            <KeyValue k="Accel x, y, z" v={imu.linear_acceleration.map((a) => fmt(a, 2)).join(", ") + " m/s²"} />
            <KeyValue k="Frame" v={imu.frame} />
          </>
        ) : (
          <p className="text-xs text-warn">No fresh IMU data.</p>
        )}
      </div>
      <div>
        <h3 className="panel-title mb-1">GNSS /gps/fix</h3>
        {gnss ? (
          <>
            <KeyValue k="Status" v={gnss.status_text} />
            <KeyValue k="Lat / lon" v={`${fmt(gnss.latitude, 7)}, ${fmt(gnss.longitude, 7)}`} />
            <KeyValue k="Altitude" v={fmt(gnss.altitude, 2, "m")} />
            <KeyValue k="Horizontal σ" v={fmt(gnss.horizontal_std_m, 2, "m")} />
            <p className="mt-1 text-[11px] text-warn">
              Placeholder datum (lat 0 / lon 0): the simulated world has no surveyed VJIT control point. GNSS is not fused.
            </p>
          </>
        ) : (
          <p className="text-xs text-warn">No fresh GNSS data.</p>
        )}
      </div>
    </div>
  );
}
