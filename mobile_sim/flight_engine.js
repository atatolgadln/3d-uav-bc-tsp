/**
 * Real-World 3D Drone Flight Physics & Autonomous Building-Avoidance Engine
 *
 * - Spatial Hash Grid over real OSM 3D building polygons
 * - 7-ray forward LiDAR + rooftop clearance scanner
 * - Dynamic Climb-Over + Lateral Tangent Dodge maneuvers (with hysteresis)
 * - 6-DOF inertial velocity/acceleration physics & physically coupled roll/pitch/yaw
 * - Hard anti-penetration shell (0% building clipping)
 * - MILP 3D asymmetric energy model (climb/descent/horizontal)
 */

const ALPHA_XY = 0.05;
const ALPHA_UP = 0.15;
const ALPHA_DOWN = 0.03;
const PAYLOAD_FACTOR = 0.10; // Her 1 kg kargo için +%10 enerji tüketimi (uav_bc_tsp_3d.py ile birebir aynı)
const DEFAULT_TARGET_WEIGHTS = {
  T1: 0.5,
  T2: 1.0,
  T3: 1.2,
  T4: 0.4,
  T5: 0.9,
};

function getWaypointPayloadKg(wp) {
  if (!wp || wp.node_type !== "target") return 0.0;
  if (typeof wp.payload_kg === "number" && wp.payload_kg >= 0) return wp.payload_kg;
  const label = String(wp.label || "");
  const match = label.match(/\b(T\d+)\b/i);
  if (match) {
    const key = match[1].toUpperCase();
    if (key in DEFAULT_TARGET_WEIGHTS) return DEFAULT_TARGET_WEIGHTS[key];
    // Rastgele senaryolardaki T6+ hedefler için deterministik ağırlık (her iki drone için aynı)
    const idx = parseInt(key.slice(1), 10) || 1;
    const pool = [0.5, 1.0, 1.2, 0.4, 0.9, 0.7, 1.1, 0.6];
    return pool[(idx - 1) % pool.length];
  }
  return 0.8;
}

const CELL_SIZE = 45.0;
const HORIZ_MARGIN = 6.5;   // Binalardan yatay güvenlik tamponu (m)
const ROOF_MARGIN = 7.5;    // Çatı üstü dikey güvenlik tamponu (m)
const LIDAR_RANGE = 56.0;   // İleri LiDAR tarama menzili (m)

// =============================================================================
// 1. 2D Geometri Yardımcıları (Poligon Çarpışma & Işın Kesişimi)
// =============================================================================

function pointInPolygon(px, py, poly) {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i][0];
    const yi = poly[i][1];
    const xj = poly[j][0];
    const yj = poly[j][1];
    const intersect = yi > py !== yj > py && px < ((xj - xi) * (py - yi)) / (yj - yi + 1e-12) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}

function closestPointOnSegment(px, py, ax, ay, bx, by) {
  const abx = bx - ax;
  const aby = by - ay;
  const lenSq = abx * abx + aby * aby;
  if (lenSq < 1e-9) return { x: ax, y: ay, distSq: (px - ax) ** 2 + (py - ay) ** 2 };
  const t = Math.max(0, Math.min(1, ((px - ax) * abx + (py - ay) * aby) / lenSq));
  const cx = ax + t * abx;
  const cy = ay + t * aby;
  return { x: cx, y: cy, distSq: (px - cx) ** 2 + (py - cy) ** 2 };
}

function distanceToPolygon(px, py, poly) {
  const inside = pointInPolygon(px, py, poly);
  let minDistSq = Infinity;
  let bestX = px;
  let bestY = py;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const res = closestPointOnSegment(px, py, poly[j][0], poly[j][1], poly[i][0], poly[i][1]);
    if (res.distSq < minDistSq) {
      minDistSq = res.distSq;
      bestX = res.x;
      bestY = res.y;
    }
  }
  const dist = Math.sqrt(minDistSq);
  // İçerideyse negatif mesafe, dışarıdaysa pozitif mesafe + dışarı bakan normal
  let nx = px - bestX;
  let ny = py - bestY;
  const nLen = Math.hypot(nx, ny);
  if (nLen > 1e-6) {
    nx /= nLen;
    ny /= nLen;
  } else {
    nx = 1;
    ny = 0;
  }
  if (inside) {
    nx = -nx;
    ny = -ny;
  }
  return { inside, dist: inside ? -dist : dist, absDist: dist, cx: bestX, cy: bestY, nx, ny };
}

function raySegmentIntersect(ox, oy, dx, dy, ax, ay, bx, by) {
  const sx = bx - ax;
  const sy = by - ay;
  const denom = dx * sy - dy * sx;
  if (Math.abs(denom) < 1e-9) return null;
  const qpx = ax - ox;
  const qpy = ay - oy;
  const t = (qpx * sy - qpy * sx) / denom;
  const u = (qpx * dy - qpy * dx) / denom;
  if (t >= 0 && u >= 0 && u <= 1) return t;
  return null;
}

function rayPolygonIntersect(ox, oy, dx, dy, poly, maxDist) {
  let minT = maxDist;
  let hit = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const t = raySegmentIntersect(ox, oy, dx, dy, poly[j][0], poly[j][1], poly[i][0], poly[i][1]);
    if (t !== null && t < minT) {
      minT = t;
      hit = true;
    }
  }
  return hit ? minT : null;
}

function wrapAngle(a) {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}

// =============================================================================
// 2. Uzamsal Bina İndeksi (Spatial Hash Grid)
// =============================================================================

export class SpatialBuildingIndex {
  constructor(buildings = []) {
    this.buildings = buildings;
    this.cells = new Map();
    this._queryStamp = 0;
    this._seen = new Int32Array(buildings.length);

    for (let i = 0; i < buildings.length; i++) {
      const b = buildings[i];
      b._idx = i;
      const [minX, minY, maxX, maxY] = b.bbox;
      const cMinX = Math.floor((minX - HORIZ_MARGIN) / CELL_SIZE);
      const cMaxX = Math.floor((maxX + HORIZ_MARGIN) / CELL_SIZE);
      const cMinY = Math.floor((minY - HORIZ_MARGIN) / CELL_SIZE);
      const cMaxY = Math.floor((maxY + HORIZ_MARGIN) / CELL_SIZE);
      for (let cx = cMinX; cx <= cMaxX; cx++) {
        for (let cy = cMinY; cy <= cMaxY; cy++) {
          const key = `${cx},${cy}`;
          let arr = this.cells.get(key);
          if (!arr) {
            arr = [];
            this.cells.set(key, arr);
          }
          arr.push(b);
        }
      }
    }
  }

  queryRadius(x, y, radius) {
    this._queryStamp++;
    const stamp = this._queryStamp;
    const out = [];
    const cMinX = Math.floor((x - radius) / CELL_SIZE);
    const cMaxX = Math.floor((x + radius) / CELL_SIZE);
    const cMinY = Math.floor((y - radius) / CELL_SIZE);
    const cMaxY = Math.floor((y + radius) / CELL_SIZE);

    for (let cx = cMinX; cx <= cMaxX; cx++) {
      for (let cy = cMinY; cy <= cMaxY; cy++) {
        const arr = this.cells.get(`${cx},${cy}`);
        if (!arr) continue;
        for (let k = 0; k < arr.length; k++) {
          const b = arr[k];
          if (this._seen[b._idx] === stamp) continue;
          this._seen[b._idx] = stamp;
          const [minX, minY, maxX, maxY] = b.bbox;
          if (maxX + radius < x || minX - radius > x || maxY + radius < y || minY - radius > y) continue;
          out.push(b);
        }
      }
    }
    return out;
  }
}

// =============================================================================
// 3. Gerçekçi 3D Uçuş Fiziği & Otonom Engelden Kaçınma Motoru
// =============================================================================

const LIDAR_ANGLES = [-1.05, -0.62, -0.26, 0.0, 0.26, 0.62, 1.05]; // -60° .. +60°

export class RealWorldFlightEngine {
  constructor() {
    this.index = new SpatialBuildingIndex([]);
    this.terrain = null;
    this.terrainEnabled = true;
    this.avoidanceEnabled = true;
    this.windEnabled = true;
    this.showLidar = true;

    this.simTime = 0;
    this.wpIndex = 1;
    this.holdTimer = 0;
    this.isDropping = false;
    this.droppedTargets = [];
    this.visitedWaypoints = new Map();
    this.finishTime = null;
    this.finished = false;
    this.dodgeSide = 0; // -1 sol, +1 sağ, 0 yok (salınımı önlemek için histerezis)
    this.dodgeHoldTimer = 0;
    this.activeBuildingIds = new Set();
    this.avoidedBuildingIds = new Set();
    this.lidarRays = [];
    this.maneuver = "IDLE";
    this.nearestObstacleDist = Infinity;
    this.nearestObstacleHeight = 0;
    this.collisionCount = 0;
    this.actualEnergyUsed = 0;
    this.plannedEnergy = 0;
    this.distanceFlown = 0;

    // Batarya güvenlik (failsafe) durumu
    this.failsafeActive = false;
    this.failsafeTarget = null;
    this.batteryDepleted = false;

    // 6-DOF durum
    this.vx = 0;
    this.vy = 0;
    this.vz = 0;
  }

  setBuildings(buildings) {
    this.index = new SpatialBuildingIndex(buildings || []);
  }

  setTerrain(terrain) {
    this.terrain = terrain || null;
  }

  getTerrainZ(x, y) {
    if (!this.terrainEnabled || !this.terrain) return 0.0;
    const t = this.terrain;
    const fx = Math.max(0, Math.min(t.nx - 1, (x - t.min_x) / t.step_m));
    const fy = Math.max(0, Math.min(t.ny - 1, (y - t.min_y) / t.step_m));
    const i0 = Math.floor(fx);
    const j0 = Math.floor(fy);
    const i1 = Math.min(i0 + 1, t.nx - 1);
    const j1 = Math.min(j0 + 1, t.ny - 1);
    const tx = fx - i0;
    const ty = fy - j0;
    const arr = t.rel_z;
    const z00 = arr[j0 * t.nx + i0];
    const z10 = arr[j0 * t.nx + i1];
    const z01 = arr[j1 * t.nx + i0];
    const z11 = arr[j1 * t.nx + i1];
    const z0 = z00 + (z10 - z00) * tx;
    const z1 = z01 + (z11 - z01) * tx;
    return z0 + (z1 - z0) * ty;
  }

  getTerrainSlopePct(x, y) {
    if (!this.terrainEnabled || !this.terrain) return 0.0;
    const d = 5.0;
    const dzdx = (this.getTerrainZ(x + d, y) - this.getTerrainZ(x - d, y)) / (2 * d);
    const dzdy = (this.getTerrainZ(x, y + d) - this.getTerrainZ(x, y - d)) / (2 * d);
    return Math.hypot(dzdx, dzdy) * 100.0;
  }

  getBuildingRoofZ(b) {
    if (!this.terrainEnabled || !this.terrain) return b.height;
    return b.roof_z !== undefined ? b.roof_z : this.getTerrainZ(b.cx, b.cy) + b.height;
  }

  _wpZ(wp) {
    if (!wp) return 0.0;
    return this.terrainEnabled ? wp.z : (wp.flat_z !== undefined ? wp.flat_z : wp.z);
  }

  _getTargetSurfaceZ(wp) {
    if (!wp) return 0.0;
    const gz = this.getTerrainZ(wp.x, wp.y);
    if (wp.node_type === "charger" || wp.node_type === "safe_land" || wp.node_type === "depot") {
      return gz;
    }
    if (wp.on_roof && wp.roof_z !== undefined) {
      if (this.terrainEnabled) return wp.roof_z;
      const baseGz = wp.ground_z !== undefined ? wp.ground_z : 0.0;
      return Math.max(0.0, wp.roof_z - baseGz);
    }
    const near = this.index.queryRadius(wp.x, wp.y, 10.0);
    let bestRoof = gz;
    for (let i = 0; i < near.length; i++) {
      const b = near[i];
      const info = distanceToPolygon(wp.x, wp.y, b.polygon);
      if (info.dist <= 5.5) {
        bestRoof = Math.max(bestRoof, this.getBuildingRoofZ(b));
      }
    }
    return bestRoof;
  }

  reset(droneState, mission) {
    this.simTime = 0;
    this.wpIndex = 1;
    this.holdTimer = 0;
    this.isDropping = false;
    this.droppedTargets = [];
    this.visitedWaypoints = new Map();
    this.visitedWaypoints.set(0, 0.0);
    this.finishTime = null;
    this.finished = false;
    this.dodgeSide = 0;
    this.dodgeHoldTimer = 0;
    this.activeBuildingIds.clear();
    this.avoidedBuildingIds.clear();
    this.lidarRays = [];
    this.maneuver = "READY";
    this.nearestObstacleDist = Infinity;
    this.nearestObstacleHeight = 0;
    this.collisionCount = 0;
    this.actualEnergyUsed = 0;
    this.distanceFlown = 0;
    this.initialPayloadKg = 0;
    this.currentPayloadKg = 0;
    this.failsafeActive = false;
    this.failsafeTarget = null;
    this.batteryDepleted = false;
    this.vx = 0;
    this.vy = 0;
    this.vz = 0;

    const home = mission?.home || { x: 0, y: 0, z: 0, lat: 38.3887, lon: 27.0449 };
    const profile = mission?.energy_profile || { b_max: 65, b_init: 65 };
    const wps = mission?.waypoints || [];
    // Her iki drone (Optimal & Naive) aynı hedef paket ağırlıklarıyla kalkar
    let totalPayload = 0;
    const seenTargets = new Set();
    for (const wp of wps) {
      if (wp.node_type === "target") {
        const key = wp.label || `WP${wp.seq}`;
        if (!seenTargets.has(key)) {
          seenTargets.add(key);
          totalPayload += getWaypointPayloadKg(wp);
        }
      }
    }
    this.initialPayloadKg = Math.round(totalPayload * 100) / 100;
    this.currentPayloadKg = this.initialPayloadKg;
    this.plannedEnergy = this._estimatePlannedEnergy(wps);
    const startGz = this.getTerrainZ(home.x, home.y);

    droneState.x = home.x;
    droneState.y = home.y;
    droneState.z = startGz;
    droneState.groundZ = startGz;
    droneState.alt = 0;
    droneState.lat = home.lat;
    droneState.lon = home.lon;
    droneState.roll = 0;
    droneState.pitch = 0;
    droneState.yaw = 0;
    droneState.speed = 0;
    droneState.armed = false;
    droneState.mode = "STANDBY";
    droneState.currentWp = 0;
    droneState.energyMax = profile.b_max;
    droneState.energyLeft = profile.b_init;
    droneState.battery = Math.round((100 * profile.b_init) / profile.b_max);
    droneState.voltage = 14.0 + (profile.b_init / profile.b_max) * 2.8;
    droneState.payloadKg = this.currentPayloadKg;
    droneState.initialPayloadKg = this.initialPayloadKg;
    droneState.charging = false;
    droneState.chargingStation = "";
  }

  _estimatePlannedEnergy(wps) {
    let total = 0;
    let carried = this.initialPayloadKg;
    for (let i = 1; i < wps.length; i++) {
      const a = wps[i - 1];
      const b = wps[i];
      const dxy = Math.hypot(b.x - a.x, b.y - a.y);
      const dz = this._wpZ(b) - this._wpZ(a);
      const base = ALPHA_XY * dxy + ALPHA_UP * Math.max(0, dz) + ALPHA_DOWN * Math.max(0, -dz);
      total += base * (1.0 + PAYLOAD_FACTOR * carried);
      if (b.node_type === "target") {
        carried = Math.max(0, carried - getWaypointPayloadKg(b));
      }
    }
    return total;
  }

  _windVector(t, agl) {
    if (!this.windEnabled || agl < 3.0) return { wx: 0, wy: 0, wz: 0 };
    const altFactor = Math.min(1.3, 0.4 + agl / 60.0);
    return {
      wx: (Math.sin(t * 0.43) * 0.9 + Math.cos(t * 1.17) * 0.45) * altFactor,
      wy: (Math.cos(t * 0.37) * 0.85 + Math.sin(t * 0.91) * 0.4) * altFactor,
      wz: Math.sin(t * 0.71) * 0.25 * altFactor,
    };
  }

  _scanLidar(x, y, z, heading, nearby) {
    const rays = [];
    let minFrontDist = Infinity;
    let frontBuilding = null;
    let leftClearance = 0;
    let rightClearance = 0;
    this.activeBuildingIds.clear();

    for (let i = 0; i < LIDAR_ANGLES.length; i++) {
      const offset = LIDAR_ANGLES[i];
      const angle = heading + offset;
      // ENU: yaw=0 -> Kuzey (+Y), yaw=PI/2 -> Doğu (+X)
      const dx = Math.sin(angle);
      const dy = Math.cos(angle);

      let bestT = LIDAR_RANGE;
      let hitBld = null;

      for (let j = 0; j < nearby.length; j++) {
        const b = nearby[j];
        // Drone zaten bu binanın çatısının güvenli üstündeyse ışın engellemez
        if (z >= this.getBuildingRoofZ(b) + ROOF_MARGIN) continue;
        const t = rayPolygonIntersect(x, y, dx, dy, b.polygon, bestT);
        if (t !== null && t < bestT) {
          bestT = t;
          hitBld = b;
        }
      }

      const hit = hitBld !== null;
      if (hit) {
        this.activeBuildingIds.add(hitBld.id);
        if (Math.abs(offset) <= 0.35 && bestT < minFrontDist) {
          minFrontDist = bestT;
          frontBuilding = hitBld;
        }
      }

      if (offset < -0.05) leftClearance += bestT;
      if (offset > 0.05) rightClearance += bestT;

      rays.push({
        offset,
        dx,
        dy,
        dist: bestT,
        hit,
        building: hitBld,
        severity: !hit ? 0 : bestT < 20 ? 2 : 1,
      });
    }

    this.lidarRays = rays;
    return { rays, minFrontDist, frontBuilding, leftClearance, rightClearance };
  }

  step(dt, speedMult, droneState, mission, onTrailPoint) {
    if (!mission || this.finished) return;
    const wps = mission.waypoints;
    if (!wps || wps.length < 2) return;

    // Fizik kararlılığı için alt adımlar (max 0.05s / alt adım)
    const totalSimDt = Math.min(dt * speedMult, 0.25);
    const subSteps = Math.max(1, Math.ceil(totalSimDt / 0.04));
    const subDt = totalSimDt / subSteps;

    for (let s = 0; s < subSteps; s++) {
      this._subStep(subDt, droneState, wps, mission);
      if (this.finished) break;
    }

    if (onTrailPoint) {
      onTrailPoint(droneState.x, droneState.y, droneState.z);
    }
  }

  _estimateEnergyTo(fromX, fromY, fromZ, toX, toY, toZ, safetyFactor = 1.22) {
    const dxy = Math.hypot(toX - fromX, toY - fromY);
    const dz = toZ - fromZ;
    const base = ALPHA_XY * dxy + ALPHA_UP * Math.max(0, dz) + ALPHA_DOWN * Math.max(0, -dz);
    const payloadMult = 1.0 + PAYLOAD_FACTOR * (this.currentPayloadKg || 0);
    return base * payloadMult * safetyFactor + 1.5;
  }

  _findBestFailsafePad(x, y, z, energyLeft, knownNodes, excludeDepot = false) {
    let bestReachableCharger = null;
    let bestChargerDist = Infinity;
    let bestFallback = null;
    let bestFallbackDist = Infinity;

    const entries = Object.entries(knownNodes || {});
    for (let i = 0; i < entries.length; i++) {
      const [key, n] = entries[i];
      if (n.type !== "charger" && n.type !== "safe_land" && n.type !== "depot") continue;
      if (excludeDepot && n.type === "depot") continue;

      const gz = this.getTerrainZ(n.x, n.y);
      const d = Math.hypot(n.x - x, n.y - y);
      const padObj = { key, x: n.x, y: n.y, z: gz, type: n.type, label: n.label || key };

      if (n.type === "charger") {
        const est = this._estimateEnergyTo(x, y, z, n.x, n.y, gz, 1.15);
        if (est <= energyLeft && d < bestChargerDist) {
          bestChargerDist = d;
          bestReachableCharger = padObj;
        }
      }

      if (d < bestFallbackDist) {
        bestFallbackDist = d;
        bestFallback = padObj;
      }
    }

    return bestReachableCharger || bestFallback;
  }

  _getRoofFloorAt(x, y, margin = HORIZ_MARGIN) {
    const near = this.index.queryRadius(x, y, margin + 15.0);
    let maxZ = this.getTerrainZ(x, y);
    for (let i = 0; i < near.length; i++) {
      const b = near[i];
      const info = distanceToPolygon(x, y, b.polygon);
      if (info.dist < margin) {
        maxZ = Math.max(maxZ, this.getBuildingRoofZ(b));
      }
    }
    return maxZ;
  }

  _subStep(dt, droneState, wps, mission) {
    const origin = mission?.origin;
    this.simTime += dt;

    // 0) Batarya %0 tükendi -> Motorlar acil kesilir, bulunduğu en yakın zemine/çatıya inip durur!
    if (this.batteryDepleted || (droneState.energyLeft <= 0 && !droneState.charging)) {
      this.batteryDepleted = true;
      droneState.energyLeft = 0;
      droneState.battery = 0;
      droneState.voltage = 13.4;
      this.vx *= Math.exp(-3.2 * dt);
      this.vy *= Math.exp(-3.2 * dt);
      const groundFloor = this._getRoofFloorAt(droneState.x, droneState.y, 2.5);
      const localGz = this.getTerrainZ(droneState.x, droneState.y);
      droneState.groundZ = localGz;
      if (droneState.z > groundFloor + 0.35) {
        this.vz = Math.max(-4.5, this.vz - 4.0 * dt);
        droneState.x += this.vx * dt;
        droneState.y += this.vy * dt;
        droneState.z = Math.max(groundFloor, droneState.z + this.vz * dt);
        droneState.alt = Math.max(0, droneState.z - this.getTerrainZ(droneState.x, droneState.y));
        droneState.speed = Math.hypot(this.vx, this.vy, this.vz);
        droneState.roll *= Math.exp(-5.0 * dt);
        droneState.pitch *= Math.exp(-5.0 * dt);
        droneState.mode = "BATT_EMPTY";
        this.maneuver = "BATTERY DEPLETED";
        this.lidarRays = [];
        return;
      }
      droneState.z = groundFloor;
      droneState.alt = Math.max(0, groundFloor - localGz);
      this.vx = 0;
      this.vy = 0;
      this.vz = 0;
      droneState.speed = 0;
      droneState.roll = 0;
      droneState.pitch = 0;
      droneState.armed = false;
      droneState.mode = "BATT_EMPTY";
      this.maneuver = "BATTERY DEPLETED";
      this.lidarRays = [];
      this.finished = true;
      if (this.finishTime === null) this.finishTime = this.simTime;
      return;
    }

    if (!this.failsafeActive && this.wpIndex >= wps.length) {
      this.finished = true;
      if (this.finishTime === null) this.finishTime = this.simTime;
      this.vx *= 0.8;
      this.vy *= 0.8;
      this.vz *= 0.8;
      droneState.armed = false;
      droneState.mode = "COMPLETE";
      droneState.speed = 0;
      droneState.roll *= 0.85;
      droneState.pitch *= 0.85;
      this.maneuver = "MISSION COMPLETE";
      this.lidarRays = [];
      return;
    }

    // Kritik batarya failsafe kontrolü:
    // - Mevcut hedefe (Depot/RTL dahil!) kalan enerji yetmeyecekse veya batarya <= %12 ise
    //   en yakın ulaşılabilir şarj istasyonuna (CS) yönlen; şarj olunca kaldığı yerden devam eder.
    const batRatio = droneState.energyMax > 0 ? droneState.energyLeft / droneState.energyMax : 1.0;
    const curWp = this.wpIndex < wps.length ? wps[this.wpIndex] : null;
    const headingToChargerOrSafe =
      curWp && (curWp.node_type === "charger" || curWp.node_type === "safe_land" || curWp.cmd === 21);
    const headingToDepot = curWp && (curWp.cmd === 20 || curWp.node_type === "depot");
    const currentAgl = droneState.z - this.getTerrainZ(droneState.x, droneState.y);

    if (!this.failsafeActive && !droneState.charging && curWp && !headingToChargerOrSafe && currentAgl > 2.0) {
      const needToCurWp = this._estimateEnergyTo(
        droneState.x,
        droneState.y,
        droneState.z,
        curWp.x,
        curWp.y,
        this._wpZ(curWp),
        1.22
      );
      const cantReachCurWp = droneState.energyLeft < needToCurWp;
      if (cantReachCurWp || (!headingToDepot && batRatio <= 0.12)) {
        const pad = this._findBestFailsafePad(
          droneState.x,
          droneState.y,
          droneState.z,
          droneState.energyLeft,
          mission?.known_nodes,
          headingToDepot
        );
        if (pad) {
          const distCurWp = Math.hypot(curWp.x - droneState.x, curWp.y - droneState.y);
          const distPad = Math.hypot(pad.x - droneState.x, pad.y - droneState.y);
          if (!headingToDepot || distPad < distCurWp) {
            this.failsafeActive = true;
            this.failsafeTarget = pad;
          }
        }
      }
    }

    const rawTarget = this.failsafeActive
      ? {
          seq: droneState.currentWp,
          cmd: 21,
          node_type: this.failsafeTarget.type,
          label: this.failsafeTarget.label,
          x: this.failsafeTarget.x,
          y: this.failsafeTarget.y,
          z: this.failsafeTarget.z,
          alt: 0.0,
          hold_sec: this.failsafeTarget.type === "charger" ? 10.0 : 0.0,
        }
      : wps[this.wpIndex];
    const target = { ...rawTarget, z: this._wpZ(rawTarget) };
    droneState.armed = true;
    droneState.currentWp = target.seq;

    const targetGroundZ = this.getTerrainZ(target.x, target.y);
    const targetSurfaceZ = this._getTargetSurfaceZ(rawTarget);

    // 1) Bekleme / Şarj / Çatıda Paket Bırakma (HOVER / CHARGING / DROP_PKG)
    if (this.holdTimer > 0) {
      this.holdTimer -= dt;
      this.vx *= Math.exp(-5.0 * dt);
      this.vy *= Math.exp(-5.0 * dt);
      this.vz *= Math.exp(-5.0 * dt);
      droneState.speed = Math.hypot(this.vx, this.vy, this.vz);
      droneState.roll *= Math.exp(-6.0 * dt);
      droneState.pitch *= Math.exp(-6.0 * dt);

      const isCharging =
        target.node_type === "charger" ||
        (target.alt <= 2.5 && target.hold_sec >= 5.0 && !this.isDropping);
      if (isCharging) {
        droneState.z = targetGroundZ + 0.25;
        droneState.groundZ = targetGroundZ;
        droneState.alt = 0.25;
        droneState.mode = "CHARGING";
        droneState.charging = true;
        droneState.chargingStation = target.label || "Şarj";
        this.maneuver = "CHARGING";
        droneState.energyLeft = Math.min(
          droneState.energyMax,
          droneState.energyLeft + dt * (droneState.energyMax / Math.max(4.0, (target.hold_sec || 6.0) * 0.85))
        );
        droneState.battery = Math.round((100 * droneState.energyLeft) / droneState.energyMax);
        droneState.voltage = 14.0 + (droneState.energyLeft / droneState.energyMax) * 2.8;
      } else if (this.isDropping) {
        droneState.z = targetSurfaceZ + 0.35;
        droneState.groundZ = targetGroundZ;
        droneState.alt = Math.max(0, droneState.z - targetGroundZ);
        droneState.mode = "DROP_PKG";
        droneState.charging = false;
        droneState.chargingStation = "";
        this.maneuver = "DROPPING PKG";
      } else {
        droneState.mode = "HOVER";
        droneState.charging = false;
        droneState.chargingStation = "";
        this.maneuver = "HOVERING";
        droneState.z = Math.max(targetGroundZ + 0.5, target.z + Math.sin(this.simTime * 2.2) * 0.25);
        droneState.groundZ = targetGroundZ;
        droneState.alt = Math.max(0, droneState.z - targetGroundZ);
      }
      this.lidarRays = [];
      if (this.holdTimer <= 0) {
        this.isDropping = false;
        if (!this.visitedWaypoints.has(target.seq)) {
          this.visitedWaypoints.set(target.seq, this.simTime);
        }
        if (this.failsafeActive) {
          this.failsafeActive = false;
          this.failsafeTarget = null;
        } else {
          this.wpIndex++;
        }
      }
      return;
    }

    droneState.charging = false;
    droneState.chargingStation = "";

    const dx = target.x - droneState.x;
    const dy = target.y - droneState.y;
    const distXY = Math.hypot(dx, dy);

    const isTakeoff = target.cmd === 22;
    const isTargetDrop = !this.failsafeActive && target.node_type === "target";
    const isLanding =
      this.failsafeActive ||
      target.cmd === 21 ||
      target.node_type === "charger" ||
      target.node_type === "safe_land" ||
      (target.cmd === 20 && distXY < 12.0) ||
      (target.alt <= 2.5 && !isTargetDrop && distXY < 12.0);

    const localRoofFloor = this._getRoofFloorAt(droneState.x, droneState.y, HORIZ_MARGIN);
    const descendingOntoPad = isLanding && distXY <= 8.5;
    const descendingToRoof = isTargetDrop && distXY <= 6.5;

    let effTargetZ;
    if (isLanding) {
      // Şarj istasyonuna/pede yatayda tam üstüne gelene kadar yüksekte kal, sonra dikey olarak yere in!
      effTargetZ = descendingOntoPad
        ? targetGroundZ + 0.25
        : Math.max(targetGroundZ + 22.0, localRoofFloor + ROOF_MARGIN, droneState.z);
    } else if (isTargetDrop) {
      // Waypoint hedefine üstten güvenli yaklaş, tam üstünde binanın çatısına/yüzeye temas için dikey alçal!
      effTargetZ = descendingToRoof
        ? targetSurfaceZ + 0.35
        : Math.max(targetSurfaceZ + 14.0, targetGroundZ + 22.0, localRoofFloor + ROOF_MARGIN);
    } else {
      const targetBldH = this._getRoofFloorAt(target.x, target.y, HORIZ_MARGIN);
      effTargetZ = Math.max(target.z, targetBldH > targetGroundZ + 0.5 ? targetBldH + ROOF_MARGIN : target.z);
    }

    const dz = effTargetZ - droneState.z;
    const dist3D = Math.hypot(dx, dy, dz);

    // Hedefe varış / temas kontrolü
    if (isLanding && distXY <= 3.5 && Math.abs(droneState.z - (targetGroundZ + 0.25)) <= 1.8) {
      droneState.x = target.x;
      droneState.y = target.y;
      droneState.z = targetGroundZ + 0.25;
      droneState.groundZ = targetGroundZ;
      droneState.alt = 0.25;
      this.vx = 0;
      this.vy = 0;
      this.vz = 0;
      if (!this.visitedWaypoints.has(target.seq)) {
        this.visitedWaypoints.set(target.seq, this.simTime);
      }
      const chargeHold = target.node_type === "charger" ? Math.max(target.hold_sec || 0, 5.0) : (target.hold_sec || 0);
      if (chargeHold > 0) {
        this.holdTimer = chargeHold;
      } else if (this.failsafeActive) {
        this.finished = true;
        if (this.finishTime === null) this.finishTime = this.simTime;
        droneState.armed = false;
        droneState.mode = "EMERG_LAND";
        droneState.speed = 0;
        this.maneuver = "EMERGENCY LANDED";
      } else {
        this.wpIndex++;
      }
      return;
    }

    if (isTargetDrop && distXY <= 3.5 && Math.abs(droneState.z - (targetSurfaceZ + 0.35)) <= 1.8) {
      droneState.x = target.x;
      droneState.y = target.y;
      droneState.z = targetSurfaceZ + 0.35;
      droneState.groundZ = targetGroundZ;
      droneState.alt = Math.max(0, droneState.z - targetGroundZ);
      this.vx = 0;
      this.vy = 0;
      this.vz = 0;
      if (!this.visitedWaypoints.has(target.seq)) {
        this.visitedWaypoints.set(target.seq, this.simTime);
      }
      this.isDropping = true;
      this.holdTimer = Math.max(target.hold_sec || 0, 1.4);
      const pkgKg = getWaypointPayloadKg(target);
      this.currentPayloadKg = Math.max(0, Math.round((this.currentPayloadKg - pkgKg) * 100) / 100);
      droneState.payloadKg = this.currentPayloadKg;
      this.droppedTargets.push({
        x: target.x,
        y: target.y,
        z: targetSurfaceZ,
        seq: target.seq,
        label: target.label || `WP${target.seq}`,
        payloadKg: pkgKg,
      });
      return;
    }

    const arriveTol = 4.5;
    if (!isLanding && !isTargetDrop && dist3D <= arriveTol) {
      if (!this.visitedWaypoints.has(target.seq)) {
        this.visitedWaypoints.set(target.seq, this.simTime);
      }
      if (target.hold_sec > 0) {
        this.holdTimer = target.hold_sec;
      } else {
        this.wpIndex++;
      }
      return;
    }

    // 2) Yakın binaları sorgula ve LiDAR tara
    const nearby = this.index.queryRadius(droneState.x, droneState.y, LIDAR_RANGE + 18.0);
    const desiredHeading = distXY > 1.0 ? Math.atan2(dx, dy) : droneState.yaw;
    const scanHeading = Math.hypot(this.vx, this.vy) > 2.5 ? Math.atan2(this.vx, this.vy) : desiredHeading;
    const scan = this.avoidanceEnabled
      ? this._scanLidar(droneState.x, droneState.y, droneState.z, scanHeading, nearby)
      : { rays: [], minFrontDist: Infinity, frontBuilding: null, leftClearance: 100, rightClearance: 100 };

    // En yakın bina ve çatı tabanı hesabı
    let nearestDist = Infinity;
    let nearestBld = null;
    let roofFloorZ = this.getTerrainZ(droneState.x, droneState.y);
    let repulseX = 0;
    let repulseY = 0;

    for (let i = 0; i < nearby.length; i++) {
      const b = nearby[i];
      const bRoof = this.getBuildingRoofZ(b);
      const info = distanceToPolygon(droneState.x, droneState.y, b.polygon);
      if (info.dist < nearestDist) {
        nearestDist = info.dist;
        nearestBld = b;
      }
      const isDropTargetBld =
        descendingToRoof && distanceToPolygon(target.x, target.y, b.polygon).dist <= 6.0;
      // Drone binanın yatay ayak izi üzerindeyse çatı güvenlik tabanı yükselsin
      if (info.dist < HORIZ_MARGIN && !descendingOntoPad && !isDropTargetBld) {
        roofFloorZ = Math.max(roofFloorZ, bRoof + ROOF_MARGIN);
      }
      // Yakın duvar itme kuvveti (Potential Field) — sadece drone bina yüksekliğinin altındaysa
      if (this.avoidanceEnabled && !isDropTargetBld && droneState.z < bRoof + ROOF_MARGIN && info.dist < 22.0) {
        const effDist = Math.max(0.5, info.dist);
        const strength = Math.pow((22.0 - effDist) / 22.0, 2) * 14.0;
        repulseX += info.nx * strength;
        repulseY += info.ny * strength;
        this.activeBuildingIds.add(b.id);
      }
    }

    this.nearestObstacleDist = nearestDist;
    this.nearestObstacleHeight = nearestBld ? nearestBld.height : 0;

    // 3) İstenen hız vektörü (Cruise + Approach Frenleme)
    const maxHorizSpeed = isTakeoff || descendingOntoPad || descendingToRoof ? 5.5 : 15.5;
    const approachFactor = Math.min(1.0, Math.max(0.22, distXY / 26.0));
    const targetSpeedXY = maxHorizSpeed * approachFactor;

    let cmdVx = distXY > 0.5 ? (dx / distXY) * targetSpeedXY : 0;
    let cmdVy = distXY > 0.5 ? (dy / distXY) * targetSpeedXY : 0;

    // Eğer bina çatısından yeni kalkıyorsak önce dikey güvenli yüksekliğe çık, sonra yatay hızlan
    if (!descendingToRoof && !descendingOntoPad && roofFloorZ > droneState.z + 2.0 && distXY > 8.0) {
      cmdVx *= 0.25;
      cmdVy *= 0.25;
    }

    // İrtifa hedefi: etkin hedef Z ile çatı güvenlik tabanının maksimumu
    const localGzNow = this.getTerrainZ(droneState.x, droneState.y);
    let desiredZ = Math.max(effTargetZ, descendingOntoPad || descendingToRoof ? targetSurfaceZ + 0.25 : roofFloorZ);
    // Düz seyirde arazinin ve binaların üstünden güvenli süzülme
    if (!isTakeoff && !descendingOntoPad && !descendingToRoof && distXY > 18.0) {
      desiredZ = Math.max(desiredZ, localGzNow + 20.0);
    }
    let cmdVz = Math.max(-5.8, Math.min(8.8, (desiredZ - droneState.z) * 1.25));

    // 4) Aktif 3D Engelden Kaçınma Manevrası (Yukarı Tırmanma + Yanal Dolasma)
    let maneuver = this.failsafeActive
      ? "LOW BATT FAILSAFE"
      : isTakeoff
      ? "TAKEOFF"
      : descendingOntoPad
      ? "LANDING"
      : descendingToRoof
      ? "TOUCHDOWN"
      : distXY < 24.0
      ? "APPROACH"
      : "CRUISE";
    if (this.dodgeHoldTimer > 0) this.dodgeHoldTimer -= dt;

    if (
      this.avoidanceEnabled &&
      !descendingOntoPad &&
      !descendingToRoof &&
      (scan.frontBuilding || Math.hypot(repulseX, repulseY) > 1.2)
    ) {
      const b = scan.frontBuilding || nearestBld;
      if (b) {
        this.avoidedBuildingIds.add(b.id);
        const neededZ = this.getBuildingRoofZ(b) + ROOF_MARGIN + 2.5;
        const climbGap = neededZ - droneState.z;

        if (this.dodgeHoldTimer <= 0) {
          this.dodgeSide = scan.leftClearance >= scan.rightClearance ? -1 : 1;
          this.dodgeHoldTimer = 1.6;
        }

        const sideAngle = scanHeading + this.dodgeSide * (Math.PI / 2);
        const sideX = Math.sin(sideAngle);
        const sideY = Math.cos(sideAngle);

        const urgency = Math.min(1.0, Math.max(0.2, (LIDAR_RANGE - Math.min(scan.minFrontDist, nearestDist)) / LIDAR_RANGE));

        if (climbGap > 0 && climbGap <= 34.0) {
          cmdVz = Math.max(cmdVz, Math.min(9.2, 5.0 + climbGap * 0.45));
          if (scan.minFrontDist < 26.0) {
            const slow = Math.max(0.18, scan.minFrontDist / 26.0);
            cmdVx *= slow;
            cmdVy *= slow;
          }
          cmdVx += sideX * 4.5 * urgency + repulseX * 0.7;
          cmdVy += sideY * 4.5 * urgency + repulseY * 0.7;
          maneuver = "CLIMB OVER";
        } else if (climbGap > 34.0) {
          cmdVx = cmdVx * 0.4 + sideX * 12.5 * urgency + repulseX;
          cmdVy = cmdVy * 0.4 + sideY * 12.5 * urgency + repulseY;
          cmdVz = Math.max(cmdVz, 4.2 * urgency);
          maneuver = this.dodgeSide < 0 ? "DODGE LEFT" : "DODGE RIGHT";
        } else {
          cmdVx += repulseX * 0.6;
          cmdVy += repulseY * 0.6;
          maneuver = "CLEARING ROOF";
        }
      }
    }

    // Rüzgar etkisi
    const wind = this._windVector(this.simTime, Math.max(0, droneState.z - localGzNow));
    cmdVx += wind.wx;
    cmdVy += wind.wy;
    cmdVz += wind.wz;

    // 5) 6-DOF Atalet / İvme Kısıtlı Fizik Entegrasyonu
    const maxAccelXY = 8.5;
    const maxAccelZ = 7.5;
    const tauXY = 0.65;
    const tauZ = 0.55;

    let ax = (cmdVx - this.vx) / tauXY;
    let ay = (cmdVy - this.vy) / tauXY;
    const aXY = Math.hypot(ax, ay);
    if (aXY > maxAccelXY) {
      ax = (ax / aXY) * maxAccelXY;
      ay = (ay / aXY) * maxAccelXY;
    }

    let az = (cmdVz - this.vz) / tauZ;
    az = Math.max(-maxAccelZ, Math.min(maxAccelZ, az));

    this.vx += ax * dt;
    this.vy += ay * dt;
    this.vz += az * dt;

    // Hız limitleri
    const spdXY = Math.hypot(this.vx, this.vy);
    const hardMaxXY = 17.0;
    if (spdXY > hardMaxXY) {
      this.vx = (this.vx / spdXY) * hardMaxXY;
      this.vy = (this.vy / spdXY) * hardMaxXY;
    }
    this.vz = Math.max(-6.0, Math.min(9.2, this.vz));

    const prevX = droneState.x;
    const prevY = droneState.y;
    const prevZ = droneState.z;

    let nextX = prevX + this.vx * dt;
    let nextY = prevY + this.vy * dt;
    const nextTerrainZ = this.getTerrainZ(nextX, nextY);
    let nextZ = Math.max(nextTerrainZ + 0.2, prevZ + this.vz * dt);

    // 6) Kesin Anti-Çarpışma Güvenlik Kabuğu (0% Bina İçi Geçiş Garantisi)
    if (this.avoidanceEnabled) {
      for (let i = 0; i < nearby.length; i++) {
        const b = nearby[i];
        const bRoof = this.getBuildingRoofZ(b);
        const isDropTargetBld =
          descendingToRoof && distanceToPolygon(target.x, target.y, b.polygon).dist <= 6.0;
        if (isDropTargetBld) {
          // Hedef bina çatısına dikey iniş: asla çatı içine gömülme
          if (pointInPolygon(nextX, nextY, b.polygon) && nextZ < bRoof + 0.3) {
            nextZ = bRoof + 0.3;
            this.vz = Math.max(0, this.vz);
          }
          continue;
        }
        if (nextZ >= bRoof + 3.5) continue;
        const info = distanceToPolygon(nextX, nextY, b.polygon);
        if (info.dist < 3.4) {
          if (nextZ >= bRoof - 2.5) {
            nextZ = bRoof + 4.4;
            this.vz = Math.max(this.vz, 3.2);
          } else {
            const push = 3.8 - info.dist;
            nextX += info.nx * push;
            nextY += info.ny * push;
            const vn = this.vx * info.nx + this.vy * info.ny;
            if (vn < 0) {
              this.vx -= vn * info.nx;
              this.vy -= vn * info.ny;
            }
            this.vz = Math.max(this.vz, 5.2);
          }
          maneuver = "SAFETY CLIMB";
        }
      }
    } else {
      for (let i = 0; i < nearby.length; i++) {
        const b = nearby[i];
        const bRoof = this.getBuildingRoofZ(b);
        if (nextZ < bRoof && pointInPolygon(nextX, nextY, b.polygon)) {
          this.collisionCount++;
          break;
        }
      }
    }

    const finalGz = this.getTerrainZ(nextX, nextY);
    if (nextZ < finalGz + 0.2) nextZ = finalGz + 0.2;

    droneState.x = nextX;
    droneState.y = nextY;
    droneState.z = nextZ;
    droneState.groundZ = finalGz;
    droneState.alt = Math.max(0, nextZ - finalGz);

    // GPS koordinatlarını güncelle
    if (origin) {
      const R = 6378137.0;
      droneState.lat = origin.lat + (nextY / R) * (180 / Math.PI);
      droneState.lon = origin.lon + (nextX / (R * Math.cos((origin.lat * Math.PI) / 180))) * (180 / Math.PI);
    }

    // 7) Fiziksel Olarak Bağlı Yaw, Pitch ve Roll (Banked Turns!)
    const targetYaw = spdXY > 1.2 ? Math.atan2(this.vx, this.vy) : desiredHeading;
    const yawErr = wrapAngle(targetYaw - droneState.yaw);
    const maxYawRate = 2.6;
    droneState.yaw = wrapAngle(droneState.yaw + Math.max(-maxYawRate * dt, Math.min(maxYawRate * dt, yawErr * 3.5 * dt)));

    // İvmeyi gövde eksenine projekte et (ileri/sağ)
    const fwdX = Math.sin(droneState.yaw);
    const fwdY = Math.cos(droneState.yaw);
    const rightX = fwdY;
    const rightY = -fwdX;

    const aFwd = ax * fwdX + ay * fwdY;
    const aRight = ax * rightX + ay * rightY;

    // İleri hız + ivme -> burun aşağı eğim (pitch); dönüş ivmesi -> yana yatış (roll)
    const targetPitch = Math.max(-0.42, Math.min(0.32, -(aFwd * 0.045 + spdXY * 0.012)));
    const targetRoll = Math.max(-0.45, Math.min(0.45, aRight * 0.065 + yawErr * 0.16));

    const attAlpha = 1 - Math.exp(-8.0 * dt);
    droneState.pitch += (targetPitch - droneState.pitch) * attAlpha;
    droneState.roll += (targetRoll - droneState.roll) * attAlpha;

    droneState.speed = Math.hypot(this.vx, this.vy, this.vz);
    droneState.mode = this.failsafeActive
      ? "FAILSAFE"
      : target.cmd === 20
      ? "RTL"
      : target.cmd === 21
      ? "LAND"
      : target.cmd === 22
      ? "TAKEOFF"
      : "AUTO";
    this.maneuver = maneuver;

    // 8) MILP 3D Asimetrik + Yüke Bağlı Enerji Tüketimi (paket bıraktıkça hafifler)
    const dxyStep = Math.hypot(nextX - prevX, nextY - prevY);
    const dzStep = nextZ - prevZ;
    this.distanceFlown += Math.hypot(dxyStep, dzStep);
    const baseConsumed = ALPHA_XY * dxyStep + ALPHA_UP * Math.max(0, dzStep) + ALPHA_DOWN * Math.max(0, -dzStep);
    const payloadMult = 1.0 + PAYLOAD_FACTOR * (this.currentPayloadKg || 0);
    const consumed = baseConsumed * payloadMult;
    this.actualEnergyUsed += consumed;
    droneState.energyLeft = Math.max(0, droneState.energyLeft - consumed);
    droneState.battery = Math.round((100 * droneState.energyLeft) / droneState.energyMax);
    droneState.voltage = 14.0 + (droneState.energyLeft / droneState.energyMax) * 2.8;
    droneState.payloadKg = this.currentPayloadKg;
  }
}
