/**
 * Interactive 2D campus map in the simulation `map` frame (metres).
 * Layers: Nav2 keep-out raster (from the map_server YAML origin/resolution), campus GeoJSON,
 * waypoints, Nav2 plan, LiDAR returns (transformed to `map` by the backend via TF), vehicle
 * footprint from config/vehicle_dimensions.yaml, goal, trail and recorded obstacles.
 */
import { Crosshair, Layers, LocateFixed, Maximize, Minus, Plus } from "lucide-react";
import { useCallback, useMemo, useRef, useState, type PointerEvent, type WheelEvent } from "react";
import type { PoseXY, BehaviorOverlay } from "../../hooks/useDisplayModel";
import { boundsToViewBox, cartOutline, centerViewBox, svgPoints, zoomViewBox, type ViewBox, type XY } from "../../lib/geometry";
import { mapLayerUrl } from "../../services/api";
import type { MapMetadata } from "../../types/api";
import { CampusLayers } from "./CampusLayers";

const TRACK_COLOR: Record<string, string> = { PERSON: "#ff7a3d", VEHICLE: "#4c8dff", STATIC_OBSTACLE: "#9aa6bb", UNKNOWN: "#e5c34a" };

export interface CampusMapProps {
  map: MapMetadata;
  pose: PoseXY | null;
  plan?: XY[];
  trail?: XY[];
  scanPoints?: XY[];
  goal?: PoseXY | null;
  candidate?: { x: number; y: number; valid: boolean | null } | null;
  obstacles?: XY[][];
  behavior?: BehaviorOverlay | null;
  source: "live" | "replay" | "none";
  selectable?: boolean;
  onSelect?: (x: number, y: number) => void;
  onWaypoint?: (name: string) => void;
  className?: string;
}

function Arrow({ x, y, yaw, color, size = 1.6 }: { x: number; y: number; yaw: number; color: string; size?: number }) {
  const deg = (-yaw * 180) / Math.PI;
  return (
    <g transform={`translate(${x} ${-y}) rotate(${deg})`}>
      <path d={`M ${size} 0 L ${-size * 0.6} ${size * 0.55} L ${-size * 0.3} 0 L ${-size * 0.6} ${-size * 0.55} Z`} fill={color} />
    </g>
  );
}

export function CampusMap(props: CampusMapProps) {
  const { map, pose, plan = [], trail = [], scanPoints = [], goal, candidate, obstacles = [], behavior = null, source, selectable, onSelect, onWaypoint, className = "" } = props;
  const svgRef = useRef<SVGSVGElement>(null);
  const home = useMemo(() => boundsToViewBox(map.bounds), [map.bounds]);
  const [vb, setVb] = useState<ViewBox>(home);
  const [follow, setFollow] = useState(false);
  const [showRaster, setShowRaster] = useState(true);
  const drag = useRef<{ x: number; y: number; vb: ViewBox; moved: boolean } | null>(null);

  // While following, the view is centred on the cart at render time (no state feedback loop).
  const view = follow && pose ? centerViewBox(vb, pose.x, pose.y) : vb;

  const toSvgCoords = useCallback((clientX: number, clientY: number): XY | null => {
    const svg = svgRef.current;
    const ctm = svg?.getScreenCTM?.();
    if (!svg || !ctm) return null;
    const pt = new DOMPoint(clientX, clientY).matrixTransform(ctm.inverse());
    return [pt.x, pt.y];
  }, []);

  const onWheel = (e: WheelEvent<SVGSVGElement>) => {
    const p = toSvgCoords(e.clientX, e.clientY);
    if (!p) return;
    setVb(zoomViewBox(view, e.deltaY > 0 ? 1.15 : 1 / 1.15, p[0], p[1]));
  };
  const onPointerDown = (e: PointerEvent<SVGSVGElement>) => {
    drag.current = { x: e.clientX, y: e.clientY, vb: view, moved: false };
    e.currentTarget.setPointerCapture?.(e.pointerId);
  };
  const onPointerMove = (e: PointerEvent<SVGSVGElement>) => {
    const d = drag.current;
    const svg = svgRef.current;
    if (!d || !svg) return;
    const dx = e.clientX - d.x;
    const dy = e.clientY - d.y;
    if (Math.abs(dx) + Math.abs(dy) > 4) d.moved = true;
    if (!d.moved) return;
    const scale = d.vb.w / svg.clientWidth;
    setFollow(false);
    setVb({ ...d.vb, x: d.vb.x - dx * scale, y: d.vb.y - dy * scale });
  };
  const onPointerUp = (e: PointerEvent<SVGSVGElement>) => {
    const d = drag.current;
    drag.current = null;
    if (!d || d.moved || !selectable || !onSelect) return;
    const p = toSvgCoords(e.clientX, e.clientY);
    if (p) onSelect(Math.round(p[0] * 10) / 10, Math.round(-p[1] * 10) / 10);
  };

  const k = map.keepout;
  const cartColor = source === "replay" ? "#a78bfa" : "#4c8dff";
  const zoomBy = (f: number) => setVb(zoomViewBox(view, f, view.x + view.w / 2, view.y + view.h / 2));

  return (
    <div className={`relative h-full min-h-64 overflow-hidden rounded-md bg-canvas ${className}`} data-testid="campus-map">
      <svg
        ref={svgRef}
        className={`h-full w-full touch-none select-none ${selectable ? "cursor-crosshair" : "cursor-grab"}`}
        viewBox={`${view.x} ${view.y} ${view.w} ${view.h}`}
        preserveAspectRatio="xMidYMid meet"
        onWheel={onWheel}
        onPointerDown={onPointerDown}
        onPointerMove={onPointerMove}
        onPointerUp={onPointerUp}
        role="img"
        aria-label="campus map"
      >
        {showRaster && (
          <image
            href={mapLayerUrl(k.url)}
            x={k.origin_x}
            y={-(k.origin_y + k.height_m)}
            width={k.width_m}
            height={k.height_m}
            opacity={0.18}
            preserveAspectRatio="none"
            style={{ imageRendering: "pixelated" }}
          />
        )}
        <CampusLayers geojson={map.geojson} showLabels />
        {obstacles.map((poly, i) => (
          <polygon key={`ob-${i}`} points={svgPoints(poly)} fill="#ef4b4b55" stroke="#ef4b4b" strokeWidth={0.15} />
        ))}
        {trail.length > 1 && <polyline points={svgPoints(trail)} fill="none" stroke={cartColor} strokeOpacity={0.45} strokeWidth={0.25} />}
        {behavior && behavior.originalRoute.length > 1 && (
          <polyline points={svgPoints(behavior.originalRoute)} fill="none" stroke="#9aa6bb" strokeOpacity={0.6} strokeWidth={0.2} data-testid="map-original-route" />
        )}
        {behavior?.candidates.filter((c) => c.points.length > 1).map((c) => (
          <polyline key={`cand-${c.name}`} points={svgPoints(c.points)} fill="none" data-testid={`map-candidate-${c.name}`}
            stroke={c.selected ? "#3ccf7a" : c.valid ? "#7fb2ff" : "#ef4b4b"} strokeOpacity={c.selected ? 1 : 0.55} strokeWidth={c.selected ? 0.35 : 0.15} />
        ))}
        {behavior?.tracks.map((t) => (
          <g key={`trk-${t.id}`} data-testid="map-track">
            {t.predicted && <circle cx={t.predicted[0]} cy={-t.predicted[1]} r={t.predicted[2]} fill="none" stroke={TRACK_COLOR[t.cls] ?? "#e5c34a"} strokeOpacity={0.4} strokeWidth={0.1} strokeDasharray="0.3 0.3" />}
            <circle cx={t.x} cy={-t.y} r={Math.max(t.r, 0.3)} fill={TRACK_COLOR[t.cls] ?? "#e5c34a"} fillOpacity={0.7} stroke={t.primary ? "#ffffff" : "none"} strokeWidth={0.12} />
          </g>
        ))}
        {plan.length > 1 && (
          <polyline points={svgPoints(plan)} fill="none" stroke="#4c8dff" strokeWidth={0.35} strokeDasharray="0.9 0.5" data-testid="map-plan" />
        )}
        {map.waypoints.map((w) => (
          <g
            key={w.name}
            className={onWaypoint ? "cursor-pointer" : ""}
            onPointerUp={(e) => {
              if (onWaypoint) {
                e.stopPropagation();
                onWaypoint(w.name);
              }
            }}
          >
            <circle cx={w.x} cy={-w.y} r={0.9} fill="none" stroke="#9aa3b2" strokeWidth={0.2} />
            <circle cx={w.x} cy={-w.y} r={0.25} fill="#9aa3b2" />
            <text x={w.x + 1.2} y={-w.y - 1} fontSize={1.5} fill="#9aa3b2" style={{ pointerEvents: "none" }}>
              {w.name}
            </text>
            <title>{`${w.name} (${w.x}, ${w.y})`}</title>
          </g>
        ))}
        {scanPoints.map(([x, y], i) => (
          <circle key={`s-${i}`} cx={x} cy={-y} r={0.12} fill="#f0a534" />
        ))}
        {goal && (
          <g data-testid="map-goal">
            <circle cx={goal.x} cy={-goal.y} r={1.3} fill="none" stroke="#2fbf71" strokeWidth={0.3} />
            <Arrow x={goal.x} y={goal.y} yaw={goal.yaw} color="#2fbf71" size={1} />
          </g>
        )}
        {candidate && (
          <g data-testid="map-candidate">
            <circle
              cx={candidate.x}
              cy={-candidate.y}
              r={1.1}
              fill="none"
              stroke={candidate.valid === false ? "#ef4b4b" : candidate.valid ? "#2fbf71" : "#e5e8ee"}
              strokeWidth={0.25}
              strokeDasharray="0.5 0.3"
            />
            <path d={`M ${candidate.x - 0.6} ${-candidate.y} h 1.2 M ${candidate.x} ${-candidate.y - 0.6} v 1.2`} stroke="#e5e8ee" strokeWidth={0.15} />
          </g>
        )}
        {pose && (
          <g data-testid="map-cart">
            <polygon points={svgPoints(cartOutline(pose, map.vehicle))} fill={cartColor} fillOpacity={0.85} stroke="#e5e8ee" strokeWidth={0.08} />
            <Arrow x={pose.x} y={pose.y} yaw={pose.yaw} color="#e5e8ee" size={0.6} />
          </g>
        )}
      </svg>

      <div className="pointer-events-none absolute left-2 top-2 flex flex-col gap-1">
        {map.provisional && (
          <span className="rounded border border-warn/60 bg-canvas/90 px-2 py-0.5 text-[10px] font-semibold tracking-wide text-warn" data-testid="provisional-map-warning">
            {map.warning}
          </span>
        )}
        {source === "replay" && (
          <span className="w-fit rounded border border-replay/60 bg-canvas/90 px-2 py-0.5 text-[10px] font-semibold tracking-wide text-replay">
            RECORDED GROUND TRUTH
          </span>
        )}
        {source === "none" && (
          <span className="w-fit rounded border border-line-strong bg-canvas/90 px-2 py-0.5 text-[10px] text-ink-muted">No live vehicle pose</span>
        )}
      </div>

      <div className="absolute right-2 top-2 flex flex-col gap-1">
        <button type="button" className="btn px-1.5 py-1" aria-label="zoom in" onClick={() => zoomBy(1 / 1.4)}>
          <Plus size={14} />
        </button>
        <button type="button" className="btn px-1.5 py-1" aria-label="zoom out" onClick={() => zoomBy(1.4)}>
          <Minus size={14} />
        </button>
        <button type="button" className="btn px-1.5 py-1" aria-label="fit map" onClick={() => { setFollow(false); setVb(home); }}>
          <Maximize size={14} />
        </button>
        <button
          type="button"
          className={`btn px-1.5 py-1 ${follow ? "btn-primary" : ""}`}
          aria-label="follow vehicle"
          aria-pressed={follow}
          disabled={!pose}
          onClick={() => {
            if (follow) setVb(view);
            else setVb(zoomViewBox(vb, Math.min(1, 40 / vb.w), vb.x + vb.w / 2, vb.y + vb.h / 2));
            setFollow(!follow);
          }}
        >
          <LocateFixed size={14} />
        </button>
        <button type="button" className={`btn px-1.5 py-1 ${showRaster ? "btn-primary" : ""}`} aria-label="toggle keep-out raster" aria-pressed={showRaster} onClick={() => setShowRaster((s) => !s)}>
          <Layers size={14} />
        </button>
      </div>

      <div className="pointer-events-none absolute bottom-2 left-2 flex flex-wrap items-center gap-3 rounded bg-canvas/85 px-2 py-1 text-[10px] text-ink-muted">
        <span className="flex items-center gap-1"><span className="h-2 w-3 rounded-sm" style={{ background: cartColor }} /> cart</span>
        <span className="flex items-center gap-1"><span className="h-0.5 w-4 bg-info" /> Nav2 plan</span>
        <span className="flex items-center gap-1"><span className="h-1.5 w-1.5 rounded-full bg-warn" /> LiDAR</span>
        {behavior && (
          <>
            <span className="flex items-center gap-1"><span className="h-0.5 w-4" style={{ background: "#9aa6bb" }} /> original route</span>
            <span className="flex items-center gap-1"><span className="h-0.5 w-4" style={{ background: "#3ccf7a" }} /> selected / <span style={{ color: "#ef4b4b" }}>rejected</span> candidate</span>
            <span className="flex items-center gap-1"><span className="h-2 w-2 rounded-full" style={{ background: "#ff7a3d" }} /> tracked obstacle</span>
          </>
        )}
        <span className="flex items-center gap-1"><span className="h-2 w-2 rounded-full border border-ok" /> goal</span>
        {selectable && (
          <span className="flex items-center gap-1 text-ink"><Crosshair size={11} /> click a road to pick a target</span>
        )}
        <span className="num">frame: {map.frame}</span>
      </div>
    </div>
  );
}
