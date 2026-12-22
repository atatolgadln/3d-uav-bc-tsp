/**
 * Living 3D Campus World Props (InstancedMesh — Ultra-Fast 60 FPS)
 *
 * - Dashed lane markings on real OSM roads
 * - Low-poly 3D trees placed in open courtyards & roadsides (never inside buildings)
 * - Animated cars driving along real OSM road segments (with headlights/taillights)
 * - Animated pedestrians strolling along campus streets & plazas
 */

import * as THREE from "three";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";

function enuToThree(x, y, z) {
  return new THREE.Vector3(x, z, -y);
}

// Deterministik hızlı PRNG (her yüklemede tutarlı şehir)
function mulberry32(seed) {
  let a = seed >>> 0;
  return function () {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function pointInPoly(px, py, poly) {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i][0];
    const yi = poly[i][1];
    const xj = poly[j][0];
    const yj = poly[j][1];
    if (yi > py !== yj > py && px < ((xj - xi) * (py - yi)) / (yj - yi + 1e-12) + xi) {
      inside = !inside;
    }
  }
  return inside;
}

function isSpotClear(x, y, buildingIndex, minPadDist = 14) {
  // Bilinen yer pedlerini temiz tut
  const pads = [
    [0, 0], [300, 250], [450, 350], [200, 300], [480, 400],
  ];
  for (let i = 0; i < pads.length; i++) {
    if (Math.hypot(x - pads[i][0], y - pads[i][1]) < minPadDist) return false;
  }
  const near = buildingIndex.queryRadius(x, y, 8);
  for (let i = 0; i < near.length; i++) {
    const b = near[i];
    const [minX, minY, maxX, maxY] = b.bbox;
    if (x >= minX - 2.5 && x <= maxX + 2.5 && y >= minY - 2.5 && y <= maxY + 2.5) {
      if (pointInPoly(x, y, b.polygon)) return false;
      // Bina kenarına çok yapışmasın
      for (let k = 0; k < b.polygon.length; k++) {
        if (Math.hypot(x - b.polygon[k][0], y - b.polygon[k][1]) < 3.5) return false;
      }
    }
  }
  return true;
}

export class LivingWorldProps {
  constructor(scene) {
    this.group = new THREE.Group();
    scene.add(this.group);

    this.cars = [];
    this.pedestrians = [];
    this.carBodyMesh = null;
    this.carCabinMesh = null;
    this.carHeadlightMesh = null;
    this.pedBodyMesh = null;
    this.pedHeadMesh = null;
    this._dummy = new THREE.Object3D();
    this._time = 0;
    this.sampleTerrainZ = () => 0.0;
  }

  build(mapData, buildingIndex, sampleTerrainZ = null) {
    this.group.clear();
    this.cars = [];
    this.pedestrians = [];
    this.sampleTerrainZ = typeof sampleTerrainZ === "function" ? sampleTerrainZ : () => 0.0;

    const roads = mapData.roads || [];
    const rand = mulberry32(20261213);

    this._buildRoadMarkings(roads);
    this._buildTrees(roads, buildingIndex, rand);
    this._buildCars(roads, rand);
    this._buildPedestrians(roads, rand);
  }

  _buildRoadMarkings(roads) {
    const dashGeos = [];
    for (let i = 0; i < roads.length; i++) {
      const r = roads[i];
      if (r.type === "service" || r.type === "pedestrian") continue;
      const pts = r.points;
      if (!pts || pts.length < 2) continue;
      for (let k = 0; k < pts.length - 1; k++) {
        const [x1, y1] = pts[k];
        const [x2, y2] = pts[k + 1];
        const segLen = Math.hypot(x2 - x1, y2 - y1);
        if (segLen < 6.0) continue;
        const dx = (x2 - x1) / segLen;
        const dy = (y2 - y1) / segLen;
        const angle = Math.atan2(y2 - y1, x2 - x1);
        const step = 8.0;
        for (let d = 2.5; d < segLen - 2.5; d += step) {
          const cx = x1 + dx * d;
          const cy = y1 + dy * d;
          const gz = this.sampleTerrainZ(cx, cy);
          const g = new THREE.PlaneGeometry(3.2, 0.28);
          g.rotateX(-Math.PI / 2);
          g.rotateY(angle);
          g.translate(cx, gz + 0.22, -cy);
          const ni = g.index ? g.toNonIndexed() : g;
          if (ni.attributes.uv) ni.deleteAttribute("uv");
          dashGeos.push(ni);
        }
      }
    }
    if (dashGeos.length > 0) {
      const merged = mergeGeometries(dashGeos, false);
      dashGeos.forEach((g) => g.dispose());
      if (merged) {
        const mat = new THREE.MeshBasicMaterial({ color: 0xe2e8f0, transparent: true, opacity: 0.48 });
        this.group.add(new THREE.Mesh(merged, mat));
      }
    }
  }

  _buildTrees(roads, buildingIndex, rand) {
    const spots = [];

    // 1) Yol kenarlarına ağaç diz
    for (let i = 0; i < roads.length && spots.length < 260; i++) {
      const r = roads[i];
      const pts = r.points;
      if (!pts || pts.length < 2) continue;
      const offsetDist = (r.width || 5) * 0.5 + 3.2;
      for (let k = 0; k < pts.length - 1 && spots.length < 260; k++) {
        const [x1, y1] = pts[k];
        const [x2, y2] = pts[k + 1];
        const len = Math.hypot(x2 - x1, y2 - y1);
        if (len < 12) continue;
        const nx = -(y2 - y1) / len;
        const ny = (x2 - x1) / len;
        const side = rand() > 0.5 ? 1 : -1;
        const t = 0.25 + rand() * 0.5;
        const tx = x1 + (x2 - x1) * t + nx * offsetDist * side;
        const ty = y1 + (y2 - y1) * t + ny * offsetDist * side;
        if (isSpotClear(tx, ty, buildingIndex, 13)) {
          spots.push({ x: tx, y: ty, s: 0.75 + rand() * 0.65 });
        }
      }
    }

    // 2) Kampüs avluları ve açık alanlara ekstra ağaçlar
    for (let tries = 0; tries < 500 && spots.length < 400; tries++) {
      const tx = -160 + rand() * 820;
      const ty = -120 + rand() * 780;
      if (isSpotClear(tx, ty, buildingIndex, 14)) {
        spots.push({ x: tx, y: ty, s: 0.7 + rand() * 0.75 });
      }
    }

    if (spots.length === 0) return;

    const trunkGeo = new THREE.CylinderGeometry(0.35, 0.55, 2.8, 6);
    trunkGeo.translate(0, 1.4, 0);
    const trunkMat = new THREE.MeshStandardMaterial({ color: 0x5c4033, roughness: 0.95 });
    const trunkMesh = new THREE.InstancedMesh(trunkGeo, trunkMat, spots.length);

    const crownGeo = new THREE.DodecahedronGeometry(2.4, 0);
    crownGeo.translate(0, 4.2, 0);
    const crownMat = new THREE.MeshStandardMaterial({ color: 0x22c55e, roughness: 0.85, metalness: 0.04 });
    const crownMesh = new THREE.InstancedMesh(crownGeo, crownMat, spots.length);
    crownMesh.castShadow = true;
    crownMesh.receiveShadow = true;

    const color = new THREE.Color();
    const dummy = new THREE.Object3D();
    for (let i = 0; i < spots.length; i++) {
      const p = spots[i];
      const gz = this.sampleTerrainZ(p.x, p.y);
      dummy.position.set(p.x, gz - 0.15, -p.y);
      dummy.rotation.set(0, rand() * Math.PI * 2, 0);
      dummy.scale.set(p.s, p.s * (0.9 + rand() * 0.35), p.s);
      dummy.updateMatrix();
      trunkMesh.setMatrixAt(i, dummy.matrix);
      crownMesh.setMatrixAt(i, dummy.matrix);

      // Doğal yeşil ton çeşitliliği
      color.setHSL(0.32 + (rand() - 0.5) * 0.07, 0.52 + rand() * 0.15, 0.24 + rand() * 0.14);
      crownMesh.setColorAt(i, color);
    }
    trunkMesh.instanceMatrix.needsUpdate = true;
    crownMesh.instanceMatrix.needsUpdate = true;
    if (crownMesh.instanceColor) crownMesh.instanceColor.needsUpdate = true;

    this.group.add(trunkMesh);
    this.group.add(crownMesh);
  }

  _buildCars(roads, rand) {
    // Sürülebilir yeterince uzun yolları seç
    const drivable = [];
    for (let i = 0; i < roads.length; i++) {
      const r = roads[i];
      if (r.type === "pedestrian" || r.type === "footway") continue;
      const pts = r.points;
      if (!pts || pts.length < 2) continue;
      let totalLen = 0;
      const cum = [0];
      for (let k = 1; k < pts.length; k++) {
        totalLen += Math.hypot(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1]);
        cum.push(totalLen);
      }
      if (totalLen >= 45) {
        drivable.push({ pts, cum, totalLen, width: r.width || 6.0 });
      }
    }
    if (drivable.length === 0) return;

    const CAR_COUNT = Math.min(48, drivable.length * 2);
    const carColors = [0xe2e8f0, 0xef4444, 0x3b82f6, 0xf59e0b, 0x10b981, 0x94a3b8, 0xf97316, 0x8b5cf6];

    const bodyGeo = new THREE.BoxGeometry(2.1, 0.9, 4.4);
    bodyGeo.translate(0, 0.65, 0);
    const bodyMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.35, metalness: 0.45 });
    this.carBodyMesh = new THREE.InstancedMesh(bodyGeo, bodyMat, CAR_COUNT);
    this.carBodyMesh.castShadow = true;

    const cabinGeo = new THREE.BoxGeometry(1.75, 0.72, 2.2);
    cabinGeo.translate(0, 1.35, -0.15);
    const cabinMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.18, metalness: 0.75 });
    this.carCabinMesh = new THREE.InstancedMesh(cabinGeo, cabinMat, CAR_COUNT);

    const hlGeo = new THREE.BoxGeometry(1.6, 0.25, 0.18);
    hlGeo.translate(0, 0.72, -2.22);
    const hlMat = new THREE.MeshBasicMaterial({ color: 0xfef08a });
    this.carHeadlightMesh = new THREE.InstancedMesh(hlGeo, hlMat, CAR_COUNT);

    const col = new THREE.Color();
    for (let i = 0; i < CAR_COUNT; i++) {
      const road = drivable[Math.floor(rand() * drivable.length)];
      const dir = rand() > 0.5 ? 1 : -1;
      const laneOffset = Math.min(1.9, road.width * 0.24) * dir;
      this.cars.push({
        road,
        dist: rand() * road.totalLen,
        speed: 6.0 + rand() * 8.0, // 22 - 50 km/h
        dir,
        laneOffset,
      });
      col.setHex(carColors[i % carColors.length]);
      this.carBodyMesh.setColorAt(i, col);
    }
    if (this.carBodyMesh.instanceColor) this.carBodyMesh.instanceColor.needsUpdate = true;

    this.group.add(this.carBodyMesh);
    this.group.add(this.carCabinMesh);
    this.group.add(this.carHeadlightMesh);
  }

  _buildPedestrians(roads, rand) {
    const walkways = [];
    for (let i = 0; i < roads.length; i++) {
      const r = roads[i];
      const pts = r.points;
      if (!pts || pts.length < 2) continue;
      let totalLen = 0;
      const cum = [0];
      for (let k = 1; k < pts.length; k++) {
        totalLen += Math.hypot(pts[k][0] - pts[k - 1][0], pts[k][1] - pts[k - 1][1]);
        cum.push(totalLen);
      }
      if (totalLen >= 25) {
        walkways.push({ pts, cum, totalLen, width: r.width || 5.0 });
      }
    }
    if (walkways.length === 0) return;

    const PED_COUNT = 75;
    const shirtColors = [0x38bdf8, 0xf43f5e, 0xfacc15, 0x34d399, 0xc084fc, 0xfb923c, 0xf8fafc];

    const bodyGeo = new THREE.CylinderGeometry(0.32, 0.36, 1.35, 8);
    bodyGeo.translate(0, 0.72, 0);
    const bodyMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.85 });
    this.pedBodyMesh = new THREE.InstancedMesh(bodyGeo, bodyMat, PED_COUNT);

    const headGeo = new THREE.SphereGeometry(0.28, 8, 8);
    headGeo.translate(0, 1.68, 0);
    const headMat = new THREE.MeshStandardMaterial({ color: 0xf1c27d, roughness: 0.8 });
    this.pedHeadMesh = new THREE.InstancedMesh(headGeo, headMat, PED_COUNT);

    const col = new THREE.Color();
    for (let i = 0; i < PED_COUNT; i++) {
      const path = walkways[Math.floor(rand() * walkways.length)];
      const side = rand() > 0.5 ? 1 : -1;
      this.pedestrians.push({
        path,
        dist: rand() * path.totalLen,
        speed: 1.1 + rand() * 0.7,
        dir: rand() > 0.5 ? 1 : -1,
        sideOffset: (path.width * 0.5 + 1.1) * side,
        phase: rand() * Math.PI * 2,
      });
      col.setHex(shirtColors[i % shirtColors.length]);
      this.pedBodyMesh.setColorAt(i, col);
    }
    if (this.pedBodyMesh.instanceColor) this.pedBodyMesh.instanceColor.needsUpdate = true;

    this.group.add(this.pedBodyMesh);
    this.group.add(this.pedHeadMesh);
  }

  _samplePolyline(road, dist) {
    const { pts, cum } = road;
    let idx = 0;
    for (let i = 1; i < cum.length; i++) {
      if (cum[i] >= dist) {
        idx = i - 1;
        break;
      }
    }
    const segLen = Math.max(1e-5, cum[idx + 1] - cum[idx]);
    const t = Math.max(0, Math.min(1, (dist - cum[idx]) / segLen));
    const [x1, y1] = pts[idx];
    const [x2, y2] = pts[idx + 1];
    const dx = (x2 - x1) / segLen;
    const dy = (y2 - y1) / segLen;
    return {
      x: x1 + (x2 - x1) * t,
      y: y1 + (y2 - y1) * t,
      dx,
      dy,
    };
  }

  update(dt) {
    this._time += dt;
    const dummy = this._dummy;

    // Arabaları ilerlet
    if (this.carBodyMesh && this.cars.length > 0) {
      for (let i = 0; i < this.cars.length; i++) {
        const c = this.cars[i];
        c.dist += c.speed * c.dir * dt;
        if (c.dist > c.road.totalLen) {
          c.dist = c.road.totalLen;
          c.dir = -1;
          c.laneOffset = -Math.abs(c.laneOffset);
        } else if (c.dist < 0) {
          c.dist = 0;
          c.dir = 1;
          c.laneOffset = Math.abs(c.laneOffset);
        }
        const s = this._samplePolyline(c.road, c.dist);
        const vx = s.dx * c.dir;
        const vy = s.dy * c.dir;
        // Sağ şerit ofseti
        const rx = s.dy;
        const ry = -s.dx;
        const cx = s.x + rx * c.laneOffset;
        const cy = s.y + ry * c.laneOffset;
        const gz = this.sampleTerrainZ(cx, cy);

        dummy.position.copy(enuToThree(cx, cy, gz + 0.18));
        dummy.rotation.set(0, -Math.atan2(vx, vy), 0);
        dummy.scale.set(1, 1, 1);
        dummy.updateMatrix();
        this.carBodyMesh.setMatrixAt(i, dummy.matrix);
        this.carCabinMesh.setMatrixAt(i, dummy.matrix);
        this.carHeadlightMesh.setMatrixAt(i, dummy.matrix);
      }
      this.carBodyMesh.instanceMatrix.needsUpdate = true;
      this.carCabinMesh.instanceMatrix.needsUpdate = true;
      this.carHeadlightMesh.instanceMatrix.needsUpdate = true;
    }

    // Yayaları yürüt
    if (this.pedBodyMesh && this.pedestrians.length > 0) {
      for (let i = 0; i < this.pedestrians.length; i++) {
        const p = this.pedestrians[i];
        p.dist += p.speed * p.dir * dt;
        if (p.dist > p.path.totalLen) {
          p.dist = p.path.totalLen;
          p.dir = -1;
        } else if (p.dist < 0) {
          p.dist = 0;
          p.dir = 1;
        }
        const s = this._samplePolyline(p.path, p.dist);
        const rx = s.dy;
        const ry = -s.dx;
        const px = s.x + rx * p.sideOffset;
        const py = s.y + ry * p.sideOffset;
        const bob = Math.abs(Math.sin(this._time * 6.5 + p.phase)) * 0.16;
        const gz = this.sampleTerrainZ(px, py);

        dummy.position.copy(enuToThree(px, py, gz + 0.12 + bob));
        dummy.rotation.set(0, -Math.atan2(s.dx * p.dir, s.dy * p.dir), 0);
        dummy.scale.set(1, 1, 1);
        dummy.updateMatrix();
        this.pedBodyMesh.setMatrixAt(i, dummy.matrix);
        this.pedHeadMesh.setMatrixAt(i, dummy.matrix);
      }
      this.pedBodyMesh.instanceMatrix.needsUpdate = true;
      this.pedHeadMesh.instanceMatrix.needsUpdate = true;
    }
  }
}
