/**
 * Pure Three.js scene construction for the digital twin. Map frame (x east, y north, metres)
 * maps to Three.js as (x, z = -y) with y up. All geometry comes from the campus GeoJSON and
 * config/vehicle_dimensions.yaml (via /api/map); heights default to the values the world
 * generator uses when a feature has none. This is a visualisation, not a physics model.
 */
import * as THREE from "three";
import type { CampusGeoJson, GeoFeature, Position, VehicleGeometry } from "../../types/api";

export const COLORS = {
  ground: 0x10141a,
  road: 0x2c3340,
  drivable: 0x262d39,
  footpath: 0x283029,
  landmark: 0x1c2a22,
  building: 0x5b6475,
  wall: 0x6a7181,
  trunk: 0x5a4632,
  canopy: 0x2c5a3a,
  pole: 0x9aa3b2,
  parked: 0x6b7385,
  cartBody: 0x4c8dff,
  cartReplay: 0xa78bfa,
  cartRoof: 0xd7dbe3,
  wheel: 0x111111,
  plan: 0x4c8dff,
  lidar: 0xf0a534,
  goal: 0x2fbf71,
  obstacle: 0xef4b4b,
};

const toV3 = (x: number, y: number, h = 0) => new THREE.Vector3(x, h, -y);

function shapeFrom(ring: Position[]): THREE.Shape {
  const shape = new THREE.Shape();
  ring.forEach(([x, y], i) => (i === 0 ? shape.moveTo(x, y) : shape.lineTo(x, y)));
  return shape;
}

/** Flat polygon at height h (ShapeGeometry is in XY; rotating -90° about X maps (x, y) -> (x, 0, -y)). */
function flatPolygon(ring: Position[], color: number, h: number): THREE.Mesh {
  const geo = new THREE.ShapeGeometry(shapeFrom(ring));
  geo.rotateX(-Math.PI / 2);
  const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color, roughness: 1 }));
  mesh.position.y = h;
  mesh.receiveShadow = true;
  return mesh;
}

function extruded(ring: Position[], height: number, color: number): THREE.Mesh {
  const geo = new THREE.ExtrudeGeometry(shapeFrom(ring), { depth: height, bevelEnabled: false });
  geo.rotateX(-Math.PI / 2);
  const mesh = new THREE.Mesh(geo, new THREE.MeshStandardMaterial({ color, roughness: 0.85 }));
  mesh.castShadow = true;
  return mesh;
}

/** A polyline of given width/height as box segments (+ round joints for roads). */
function strip(coords: Position[], width: number, height: number, color: number, y0: number, joints: boolean): THREE.Group {
  const g = new THREE.Group();
  const mat = new THREE.MeshStandardMaterial({ color, roughness: 1 });
  for (let i = 1; i < coords.length; i++) {
    const [ax, ay] = coords[i - 1]!;
    const [bx, by] = coords[i]!;
    const len = Math.hypot(bx - ax, by - ay);
    const box = new THREE.Mesh(new THREE.BoxGeometry(len, height, width), mat);
    box.position.copy(toV3((ax + bx) / 2, (ay + by) / 2, y0 + height / 2));
    box.rotation.y = Math.atan2(by - ay, bx - ax);
    g.add(box);
  }
  if (joints) {
    for (const [x, y] of coords) {
      const disc = new THREE.Mesh(new THREE.CylinderGeometry(width / 2, width / 2, height, 24), mat);
      disc.position.copy(toV3(x, y, y0 + height / 2));
      g.add(disc);
    }
  }
  return g;
}

function featureObject(f: GeoFeature): THREE.Object3D | null {
  const p = f.properties;
  const g = f.geometry;
  switch (p.kind) {
    case "road":
      return g.type === "LineString" ? strip(g.coordinates, p.width ?? 6, 0.02, COLORS.road, 0.0, true) : null;
    case "footpath":
      return g.type === "LineString" ? strip(g.coordinates, p.width ?? 2, 0.04, COLORS.footpath, 0.0, false) : null;
    case "wall":
      return g.type === "LineString" ? strip(g.coordinates, p.width ?? 0.4, p.height ?? 2.0, COLORS.wall, 0, false) : null;
    case "drivable_area":
      return g.type === "Polygon" ? flatPolygon(g.coordinates[0]!, COLORS.drivable, 0.015) : null;
    case "landmark_area":
      return g.type === "Polygon" ? flatPolygon(g.coordinates[0]!, COLORS.landmark, 0.01) : null;
    case "building":
      return g.type === "Polygon" ? extruded(g.coordinates[0]!, p.height ?? 10, COLORS.building) : null;
    case "tree": {
      if (g.type !== "Point") return null;
      const grp = new THREE.Group();
      const r = p.radius ?? 0.3;
      const trunk = new THREE.Mesh(new THREE.CylinderGeometry(r, r, 3, 10), new THREE.MeshStandardMaterial({ color: COLORS.trunk }));
      trunk.position.y = 1.5;
      const canopy = new THREE.Mesh(new THREE.SphereGeometry(p.canopy_radius ?? 1.5, 14, 10), new THREE.MeshStandardMaterial({ color: COLORS.canopy, roughness: 1 }));
      canopy.position.y = 3.6;
      grp.add(trunk, canopy);
      grp.position.copy(toV3(g.coordinates[0], g.coordinates[1]));
      return grp;
    }
    case "pole": {
      if (g.type !== "Point") return null;
      const h = p.height ?? 6;
      const m = new THREE.Mesh(new THREE.CylinderGeometry(p.radius ?? 0.12, p.radius ?? 0.12, h, 8), new THREE.MeshStandardMaterial({ color: COLORS.pole }));
      m.position.copy(toV3(g.coordinates[0], g.coordinates[1], h / 2));
      return m;
    }
    case "parked_vehicle": {
      if (g.type !== "Point") return null;
      const h = p.height ?? 1.5;
      const m = new THREE.Mesh(new THREE.BoxGeometry(p.length ?? 4.2, h, p.width ?? 1.8), new THREE.MeshStandardMaterial({ color: COLORS.parked }));
      m.position.copy(toV3(g.coordinates[0], g.coordinates[1], h / 2));
      m.rotation.y = p.yaw ?? 0;
      return m;
    }
    default:
      return null;
  }
}

export function buildCampus(geojson: CampusGeoJson): THREE.Group {
  const group = new THREE.Group();
  group.name = "campus";
  for (const f of geojson.features) {
    const o = featureObject(f);
    if (o) {
      o.userData = { kind: f.properties.kind, name: f.properties.name };
      group.add(o);
    }
  }
  return group;
}

/** Cart from the (provisional) vehicle dimensions. Origin = base_footprint (rear-axle centre on the ground). */
export function buildCart(v: VehicleGeometry, color: number): THREE.Group {
  const cart = new THREE.Group();
  cart.name = "cart";
  const bodyMat = new THREE.MeshStandardMaterial({ color, roughness: 0.5 });
  const cx = v.body_length / 2 - v.rear_overhang;
  const chassis = new THREE.Mesh(new THREE.BoxGeometry(v.body_length, 0.3, v.body_width), bodyMat);
  chassis.position.set(cx, 0.4, 0);
  const cowl = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.45, v.body_width * 0.95), bodyMat);
  cowl.position.set(v.body_length - v.rear_overhang - 0.3, 0.75, 0);
  const seat = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.5, v.body_width * 0.9), new THREE.MeshStandardMaterial({ color: 0x2a313d }));
  seat.position.set(0.2, 0.8, 0);
  const roof = new THREE.Mesh(new THREE.BoxGeometry(v.body_length * 0.8, 0.06, v.body_width * 1.02), new THREE.MeshStandardMaterial({ color: COLORS.cartRoof }));
  roof.position.set(cx - 0.1, v.roof_height, 0);
  const postMat = new THREE.MeshStandardMaterial({ color: 0x9aa3b2 });
  for (const [px, pz] of [[-0.15, 0.5], [-0.15, -0.5], [v.wheelbase * 0.75, 0.5], [v.wheelbase * 0.75, -0.5]] as const) {
    const post = new THREE.Mesh(new THREE.CylinderGeometry(0.025, 0.025, v.roof_height - 0.55, 6), postMat);
    post.position.set(px, 0.55 + (v.roof_height - 0.55) / 2, pz * v.body_width);
    cart.add(post);
  }
  const wheelGeo = new THREE.CylinderGeometry(v.wheel_radius, v.wheel_radius, 0.2, 18);
  wheelGeo.rotateX(Math.PI / 2);
  const wheelMat = new THREE.MeshStandardMaterial({ color: COLORS.wheel });
  for (const [wx, wz] of [[0, v.track_rear / 2], [0, -v.track_rear / 2], [v.wheelbase, v.track_front / 2], [v.wheelbase, -v.track_front / 2]] as const) {
    const w = new THREE.Mesh(wheelGeo, wheelMat);
    w.position.set(wx, v.wheel_radius, wz);
    cart.add(w);
  }
  cart.add(chassis, cowl, seat, roof);
  cart.userData.bodyMaterial = bodyMat;
  cart.traverse((o) => {
    if ((o as THREE.Mesh).isMesh) o.castShadow = true;
  });
  return cart;
}

export function placeCart(cart: THREE.Object3D, x: number, y: number, yaw: number): void {
  cart.position.copy(toV3(x, y));
  cart.rotation.set(0, yaw, 0);
}

export function lineFrom(points: [number, number][], h: number): THREE.BufferGeometry {
  return new THREE.BufferGeometry().setFromPoints(points.map(([x, y]) => toV3(x, y, h)));
}

export function pointsGeometry(points: [number, number][], h: number): THREE.BufferGeometry {
  const arr = new Float32Array(points.length * 3);
  points.forEach(([x, y], i) => {
    arr[i * 3] = x;
    arr[i * 3 + 1] = h;
    arr[i * 3 + 2] = -y;
  });
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(arr, 3));
  return geo;
}

export function obstacleMesh(poly: [number, number][]): THREE.Mesh {
  const m = extruded(poly, 1.5, COLORS.obstacle);
  (m.material as THREE.MeshStandardMaterial).transparent = true;
  (m.material as THREE.MeshStandardMaterial).opacity = 0.6;
  return m;
}

export { toV3 };
