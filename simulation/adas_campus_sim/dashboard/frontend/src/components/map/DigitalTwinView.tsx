import { Box, LocateFixed } from "lucide-react";
import { useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import type { DisplayModel } from "../../hooks/useDisplayModel";
import type { MapMetadata } from "../../types/api";
import { EmptyState } from "../common/EmptyState";
import { COLORS, buildCampus, buildCart, lineFrom, obstacleMesh, placeCart, pointsGeometry, toV3 } from "./twinScene";

interface SceneRefs {
  renderer: THREE.WebGLRenderer;
  scene: THREE.Scene;
  camera: THREE.PerspectiveCamera;
  controls: OrbitControls;
  cart: THREE.Group;
  plan: THREE.Line;
  trail: THREE.Line;
  lidar: THREE.Points;
  goal: THREE.Mesh;
  obstacles: THREE.Group;
  behavior: THREE.Group;
}

const TRACK_COLORS: Record<string, number> = { PERSON: 0xff7a3d, VEHICLE: 0x4c8dff, STATIC_OBSTACLE: 0x9aa6bb, UNKNOWN: 0xe5c34a };

/** Synchronous capability check (jsdom and some VMs have no WebGL). */
function webglSupport(): string | null {
  if (typeof WebGLRenderingContext === "undefined") return "this browser does not expose WebGL";
  const canvas = document.createElement("canvas");
  return canvas.getContext("webgl2") || canvas.getContext("webgl") ? null : "no WebGL context could be created";
}

export function DigitalTwinView({ map, model }: { map: MapMetadata; model: DisplayModel }) {
  const host = useRef<HTMLDivElement>(null);
  const refs = useRef<SceneRefs | null>(null);
  const [error, setError] = useState<string | null>(webglSupport);
  const [follow, setFollow] = useState(true);
  const followRef = useRef(follow);
  useEffect(() => {
    followRef.current = follow;
  }, [follow]);

  // Build the scene once per map.
  useEffect(() => {
    const el = host.current;
    if (!el || error) return;
    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true });
    } catch (e) {
      const msg = e instanceof Error ? e.message : "WebGL is not available";
      requestAnimationFrame(() => setError(msg));
      return;
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.shadowMap.enabled = true;
    el.appendChild(renderer.domElement);
    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0d1014);
    const b = map.bounds;
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(b.max_x - b.min_x, b.max_y - b.min_y), new THREE.MeshStandardMaterial({ color: COLORS.ground, roughness: 1 }));
    ground.rotation.x = -Math.PI / 2;
    ground.position.copy(toV3((b.min_x + b.max_x) / 2, (b.min_y + b.max_y) / 2, -0.01));
    ground.receiveShadow = true;
    scene.add(ground, buildCampus(map.geojson));
    const grid = new THREE.GridHelper(Math.max(b.max_x - b.min_x, b.max_y - b.min_y), 30, 0x2a313d, 0x1a1f28);
    grid.position.copy(toV3((b.min_x + b.max_x) / 2, (b.min_y + b.max_y) / 2, 0.001));
    scene.add(grid);
    scene.add(new THREE.HemisphereLight(0xdfe6f2, 0x1a1f28, 1.1));
    const sun = new THREE.DirectionalLight(0xffffff, 1.6);
    sun.position.set(40, 80, 30);
    sun.castShadow = true;
    sun.shadow.camera.left = sun.shadow.camera.bottom = -90;
    sun.shadow.camera.right = sun.shadow.camera.top = 90;
    sun.shadow.mapSize.set(2048, 2048);
    scene.add(sun);

    const cart = buildCart(map.vehicle, COLORS.cartBody);
    cart.visible = false;
    const plan = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: COLORS.plan }));
    const trail = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x8b9bb8, transparent: true, opacity: 0.5 }));
    const lidar = new THREE.Points(new THREE.BufferGeometry(), new THREE.PointsMaterial({ color: COLORS.lidar, size: 0.18 }));
    const goal = new THREE.Mesh(new THREE.ConeGeometry(0.6, 1.6, 16), new THREE.MeshStandardMaterial({ color: COLORS.goal }));
    goal.rotation.x = Math.PI;
    goal.visible = false;
    const obstacles = new THREE.Group();
    const behavior = new THREE.Group();
    scene.add(cart, plan, trail, lidar, goal, obstacles, behavior);

    const camera = new THREE.PerspectiveCamera(50, 1, 0.5, 2000);
    camera.position.set(map.waypoints[0]?.x ?? 0, 60, -(map.waypoints[0]?.y ?? 0) + 60);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.maxPolarAngle = Math.PI / 2.1;
    controls.target.copy(toV3((b.min_x + b.max_x) / 2, (b.min_y + b.max_y) / 2));
    refs.current = { renderer, scene, camera, controls, cart, plan, trail, lidar, goal, obstacles, behavior };

    const resize = () => {
      const w = el.clientWidth || 1;
      const h = el.clientHeight || 1;
      renderer.setSize(w, h);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    };
    resize();
    const ro = new ResizeObserver(resize);
    ro.observe(el);
    let raf = 0;
    const loop = () => {
      controls.update();
      renderer.render(scene, camera);
      raf = requestAnimationFrame(loop);
    };
    loop();
    return () => {
      cancelAnimationFrame(raf);
      ro.disconnect();
      controls.dispose();
      renderer.dispose();
      scene.traverse((o) => {
        const m = o as THREE.Mesh;
        m.geometry?.dispose();
        const mat = m.material as THREE.Material | THREE.Material[] | undefined;
        if (Array.isArray(mat)) mat.forEach((x) => x.dispose());
        else mat?.dispose();
      });
      el.removeChild(renderer.domElement);
      refs.current = null;
    };
  }, [map, error]);

  // Push live/replay state into the scene.
  useEffect(() => {
    const r = refs.current;
    if (!r) return;
    const { pose } = model;
    r.cart.visible = pose !== null;
    if (pose) {
      const prev = r.cart.position.clone();
      placeCart(r.cart, pose.x, pose.y, pose.yaw);
      (r.cart.userData.bodyMaterial as THREE.MeshStandardMaterial).color.setHex(
        model.source === "replay" ? COLORS.cartReplay : COLORS.cartBody,
      );
      if (followRef.current) {
        const delta = r.cart.position.clone().sub(prev);
        if (delta.length() < 20) r.camera.position.add(delta);
        else r.camera.position.copy(r.cart.position.clone().add(new THREE.Vector3(-14, 12, 14)));
        r.controls.target.copy(r.cart.position);
      }
    }
    r.plan.geometry.dispose();
    r.plan.geometry = lineFrom(model.plan, 0.08);
    r.trail.geometry.dispose();
    r.trail.geometry = lineFrom(model.trail, 0.05);
    r.lidar.geometry.dispose();
    r.lidar.geometry = pointsGeometry(model.scanPoints, 0.6);
    r.goal.visible = model.goal !== null;
    if (model.goal) r.goal.position.copy(toV3(model.goal.x, model.goal.y, 1.2));
    r.obstacles.clear();
    model.obstacles.forEach((p) => r.obstacles.add(obstacleMesh(p)));
    // behaviour layer: original route, local candidates (selected / valid / rejected) and tracked obstacles
    r.behavior.children.forEach((o) => {
      const m = o as THREE.Mesh;
      m.geometry?.dispose();
      (m.material as THREE.Material | undefined)?.dispose();
    });
    r.behavior.clear();
    const bh = model.behavior;
    if (bh) {
      if (bh.originalRoute.length > 1) {
        r.behavior.add(new THREE.Line(lineFrom(bh.originalRoute, 0.06), new THREE.LineBasicMaterial({ color: 0x9aa6bb, transparent: true, opacity: 0.6 })));
      }
      bh.candidates.forEach((c) => {
        if (c.points.length < 2) return;
        const color = c.selected ? 0x3ccf7a : c.valid ? 0x7fb2ff : 0xef4b4b;
        r.behavior.add(new THREE.Line(lineFrom(c.points, c.selected ? 0.14 : 0.1), new THREE.LineBasicMaterial({ color, transparent: true, opacity: c.selected ? 1 : 0.55 })));
      });
      bh.tracks.forEach((t) => {
        const color = TRACK_COLORS[t.cls] ?? 0xe5c34a;
        const body = new THREE.Mesh(new THREE.CylinderGeometry(Math.max(t.r, 0.25), Math.max(t.r, 0.25), 1.7, 16),
          new THREE.MeshStandardMaterial({ color, transparent: true, opacity: t.primary ? 0.95 : 0.7 }));
        body.position.copy(toV3(t.x, t.y, 0.85));
        r.behavior.add(body);
        if (t.predicted) {
          const ring = new THREE.Mesh(new THREE.RingGeometry(Math.max(t.predicted[2] - 0.05, 0), t.predicted[2], 32),
            new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.35, side: THREE.DoubleSide }));
          ring.rotation.x = -Math.PI / 2;
          ring.position.copy(toV3(t.predicted[0], t.predicted[1], 0.03));
          r.behavior.add(ring);
        }
      });
    }
  }, [model]);

  if (error) {
    return <EmptyState icon={<Box size={24} />} tone="warn" title="3D view unavailable" detail={`WebGL could not be initialised (${error}). The 2D map shows the same data.`} testId="twin-unavailable" />;
  }
  return (
    <div className="relative h-full min-h-96 overflow-hidden rounded-md" data-testid="digital-twin">
      <div ref={host} className="absolute inset-0" />
      <div className="pointer-events-none absolute left-2 top-2 flex flex-col gap-1 text-[10px] font-semibold tracking-wide">
        <span className="rounded border border-warn/60 bg-canvas/90 px-2 py-0.5 text-warn">{map.warning}</span>
        <span className="w-fit rounded border border-warn/60 bg-canvas/90 px-2 py-0.5 text-warn">PROVISIONAL CART GEOMETRY (unmeasured placeholder dimensions)</span>
        <span className="w-fit rounded border border-line-strong bg-canvas/90 px-2 py-0.5 text-ink-muted">
          VISUALISATION ONLY — physics runs in Gazebo · pose source: {model.source === "live" ? "live TF map→base_footprint" : model.source === "replay" ? "recorded ground truth" : "none"}
        </span>
      </div>
      <button type="button" className={`btn absolute right-2 top-2 px-2 py-1 ${follow ? "btn-primary" : ""}`} aria-pressed={follow} onClick={() => setFollow((f) => !f)}>
        <LocateFixed size={14} /> Follow cart
      </button>
    </div>
  );
}
