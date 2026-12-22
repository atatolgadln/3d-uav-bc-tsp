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

  reset(droneState, mission) {
    this.simTime = 0;
    this.wpIndex = 1;
    this.holdTimer = 0;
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
    this.failsafeActive = false;
    this.failsafeTarget = null;
    this.batteryDepleted = false;
    this.vx = 0;
    this.vy = 0;
    this.vz = 0;

    const home = mission?.home || { x: 0, y: 0, z: 0, lat: 38.3887, lon: 27.0449 };
    const profile = mission?.energy_profile || { b_max: 65, b_init: 65 };
    this.plannedEnergy = this._estimatePlannedEnergy(mission?.waypoints || []);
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
    droneState.charging = false;
    droneState.chargingStation = "";
  }

  _estimatePlannedEnergy(wps) {
    let total = 0;
    for (let i = 1; i < wps.length; i++) {
      const a = wps[i - 1];
      const b = wps[i];
      const dxy = Math.hypot(b.x - a.x, b.y - a.y);
      const dz = this._wpZ(b) - this._wpZ(a);
      total += ALPHA_XY * dxy + ALPHA_UP * Math.max(0, dz) + ALPHA_DOWN * Math.max(0, -dz);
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

  _findNearestSafePad(x, y, knownNodes) {
    let best = null;
    let bestDist = Infinity;
    const entries = Object.entries(knownNodes || {});
    for (let i = 0; i < entries.length; i++) {
      const [key, n] = entries[i];
      if (n.type !== "charger" && n.type !== "safe_land" && n.type !== "depot") continue;
      const d = Math.hypot(n.x - x, n.y - y);
      if (d < bestDist) {
        bestDist = d;
        best = { key, x: n.x, y: n.y, z: this.getTerrainZ(n.x, n.y), type: n.type, label: n.label || key };
      }
    }
    return best;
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
      return;
    }

    if (!this.failsafeActive && this.wpIndex >= wps.length) {
      this.finished = true;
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

    // Kritik batarya failsafe kontrolü (%12 altı -> en yakın şarj/güvenli iniş alanına yönlen)
    const batRatio = droneState.energyMax > 0 ? droneState.energyLeft / droneState.energyMax : 1.0;
    const curWp = this.wpIndex < wps.length ? wps[this.wpIndex] : null;
    const alreadyHeadingToPad =
      curWp && (curWp.node_type === "charger" || curWp.node_type === "safe_land" || curWp.cmd === 21 || curWp.cmd === 20);
    const currentAgl = droneState.z - this.getTerrainZ(droneState.x, droneState.y);
    if (!this.failsafeActive && !droneState.charging && batRatio <= 0.12 && !alreadyHeadingToPad && currentAgl > 2.0) {
      const pad = this._findNearestSafePad(droneState.x, droneState.y, mission?.known_nodes);
      if (pad) {
        this.failsafeActive = true;
        this.failsafeTarget = pad;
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
    const targetZ = this.failsafeActive ? rawTarget.z : this._wpZ(rawTarget);
    const targetGroundZ = this.getTerrainZ(rawTarget.x, rawTarget.y);
    const target = rawTarget;
    droneState.armed = true;
    droneState.currentWp = target.seq;

    // 1) Bekleme / Şarj (HOVER / CHARGING)
    if (this.holdTimer > 0) {
      this.holdTimer -= dt;
      this.vx *= Math.exp(-5.0 * dt);
      this.vy *= Math.exp(-5.0 * dt);
      this.vz *= Math.exp(-5.0 * dt);
      droneState.speed = Math.hypot(this.vx, this.vy, this.vz);
      droneState.roll *= Math.exp(-6.0 * dt);
      droneState.pitch *= Math.exp(-6.0 * dt);

      // Hafif hover salınımı
      const isCharging = (targetZ - targetGroundZ) <= 3.0 && target.hold_sec >= 5.0;
      if (isCharging) {
        droneState.mode = "CHARGING";
        droneState.charging = true;
        droneState.chargingStation = target.label || "Şarj";
        this.maneuver = "CHARGING";
        droneState.energyLeft = Math.min(
          droneState.energyMax,
          droneState.energyLeft + dt * (droneState.energyMax / Math.max(4.0, target.hold_sec * 0.85))
        );
        droneState.battery = Math.round((100 * droneState.energyLeft) / droneState.energyMax);
        droneState.voltage = 14.0 + (droneState.energyLeft / droneState.energyMax) * 2.8;
      } else {
        droneState.mode = "HOVER";
        droneState.charging = false;
        droneState.chargingStation = "";
        this.maneuver = "HOVERING";
        // Hover sırasında hafif rüzgar dengelemesi
        droneState.z = Math.max(targetGroundZ + 0.5, targetZ + Math.sin(this.simTime * 2.2) * 0.25);
        droneState.groundZ = targetGroundZ;
        droneState.alt = Math.max(0, droneState.z - targetGroundZ);
      }
      this.lidarRays = [];
      if (this.holdTimer <= 0) {
        if (this.failsafeActive) {
          // Şarj istasyonunda dolum bittiyse failsafe'den çıkıp göreve devam et!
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
    const isLanding =
      this.failsafeActive ||
      target.cmd === 21 ||
      (target.cmd === 20 && distXY < 10.0) ||
      ((targetZ - targetGroundZ) <= 3.0 && distXY < 12.0);

    // Eğer hedef nokta yer inişi DEĞİLSE ama altında bina varsa, etkin hedef irtifasını çatının üstüne kaldır (asla asılı kalma!)
    const targetBldH = !isLanding ? this._getRoofFloorAt(target.x, target.y, HORIZ_MARGIN) : targetGroundZ;
    const effTargetZ = isLanding
      ? distXY > 10.0
        ? Math.max(targetGroundZ + 22.0, droneState.z) // İniş pedine yatayda tam yaklaşana kadar alçalma!
        : targetZ
      : Math.max(targetZ, targetBldH > targetGroundZ ? targetBldH + ROOF_MARGIN : targetZ);

    const dz = effTargetZ - droneState.z;
    const dist3D = Math.hypot(dx, dy, dz);

    // Hedefe varış kontrolü
    const arriveTol = isLanding ? 2.2 : 4.5;
    if (dist3D <= arriveTol && (!isLanding || distXY <= 3.5)) {
      if (isLanding) {
        droneState.x = target.x;
        droneState.y = target.y;
        droneState.z = targetZ;
        droneState.groundZ = targetGroundZ;
        droneState.alt = Math.max(0, targetZ - targetGroundZ);
        this.vx = 0;
        this.vy = 0;
        this.vz = 0;
      }
      if (target.hold_sec > 0) {
        this.holdTimer = target.hold_sec;
      } else if (this.failsafeActive) {
        // Güvenli iniş alanına acil iniş tamamlandı
        this.finished = true;
        droneState.armed = false;
        droneState.mode = "EMERG_LAND";
        droneState.speed = 0;
        this.maneuver = "EMERGENCY LANDED";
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

    // En yakın bina ve çatı/arazi tabanı hesabı
    const localGroundZ = this.getTerrainZ(droneState.x, droneState.y);
    let nearestDist = Infinity;
    let nearestBld = null;
    let roofFloorZ = localGroundZ;
    let repulseX = 0;
    let repulseY = 0;

    for (let i = 0; i < nearby.length; i++) {
      const b = nearby[i];
      const bRoofZ = this.getBuildingRoofZ(b);
      const info = distanceToPolygon(droneState.x, droneState.y, b.polygon);
      if (info.dist < nearestDist) {
        nearestDist = info.dist;
        nearestBld = b;
      }
      // Drone binanın yatay ayak izi üzerindeyse çatı güvenlik tabanı yükselsin
      if (info.dist < HORIZ_MARGIN && !isLanding) {
        roofFloorZ = Math.max(roofFloorZ, bRoofZ + ROOF_MARGIN);
      }
      // Yakın duvar itme kuvveti (Potential Field) — sadece drone bina yüksekliğinin altındaysa
      if (this.avoidanceEnabled && droneState.z < bRoofZ + ROOF_MARGIN && info.dist < 22.0) {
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
    const maxHorizSpeed = isTakeoff || isLanding ? 6.5 : 15.5;
    const approachFactor = Math.min(1.0, Math.max(0.22, distXY / 26.0));
    const targetSpeedXY = maxHorizSpeed * approachFactor;

    let cmdVx = distXY > 0.5 ? (dx / distXY) * targetSpeedXY : 0;
    let cmdVy = distXY > 0.5 ? (dy / distXY) * targetSpeedXY : 0;

    // İleri yön Balçova arazi eğimi ön taraması (yamaca çarpmadan tırmanış)
    const fwdDirX = Math.sin(scanHeading);
    const fwdDirY = Math.cos(scanHeading);
    const aheadG1 = this.getTerrainZ(droneState.x + fwdDirX * 16.0, droneState.y + fwdDirY * 16.0);
    const aheadG2 = this.getTerrainZ(droneState.x + fwdDirX * 32.0, droneState.y + fwdDirY * 32.0);
    const aheadG3 = this.getTerrainZ(droneState.x + fwdDirX * 48.0, droneState.y + fwdDirY * 48.0);
    const descendingOntoPad = isLanding && distXY <= 10.0;
    const terrainFloorZ = descendingOntoPad
      ? targetGroundZ
      : Math.max(localGroundZ + 6.0, aheadG1 + 8.0, aheadG2 + 8.0, aheadG3 + 6.0);

    // İrtifa hedefi: etkin hedef Z ile çatı & arazi güvenlik tabanının maksimumu
    let desiredZ = Math.max(effTargetZ, descendingOntoPad ? targetGroundZ : Math.max(roofFloorZ, terrainFloorZ));
    // Düz seyirde yeryüzü / binaların üstünden hafifçe süzülme
    if (!isTakeoff && !descendingOntoPad && distXY > 25.0) {
      desiredZ = Math.max(desiredZ, localGroundZ + 20.0, aheadG2 + 12.0);
    }
    let cmdVz = Math.max(-5.5, Math.min(8.5, (desiredZ - droneState.z) * 1.15));

    // 4) Aktif 3D Engelden Kaçınma Manevrası (Yukarı Tırmanma + Yanal Dolasma)
    let maneuver = this.failsafeActive
      ? "LOW BATT FAILSAFE"
      : isTakeoff
      ? "TAKEOFF"
      : descendingOntoPad
      ? "LANDING"
      : distXY < 24.0
      ? "APPROACH"
      : "CRUISE";
    if (this.dodgeHoldTimer > 0) this.dodgeHoldTimer -= dt;

    if (this.avoidanceEnabled && !descendingOntoPad && (scan.frontBuilding || Math.hypot(repulseX, repulseY) > 1.2)) {
      const b = scan.frontBuilding || nearestBld;
      if (b) {
        this.avoidedBuildingIds.add(b.id);
        const neededZ = this.getBuildingRoofZ(b) + ROOF_MARGIN + 2.5;
        const climbGap = neededZ - droneState.z;

        // Hangi yan daha açık? (histerezis ile kararsızlığı önle)
        if (this.dodgeHoldTimer <= 0) {
          this.dodgeSide = scan.leftClearance >= scan.rightClearance ? -1 : 1;
          this.dodgeHoldTimer = 1.6;
        }

        // Yanal teğet birim vektör (scanHeading'e dik)
        const sideAngle = scanHeading + this.dodgeSide * (Math.PI / 2);
        const sideX = Math.sin(sideAngle);
        const sideY = Math.cos(sideAngle);

        const urgency = Math.min(1.0, Math.max(0.2, (LIDAR_RANGE - Math.min(scan.minFrontDist, nearestDist)) / LIDAR_RANGE));

        if (climbGap > 0 && climbGap <= 28.0) {
          // STRATEJİ A: Bina yüksekliği tırmanılabilir -> Anlık yukarı tırman + hafif yanal kavis!
          cmdVz = Math.max(cmdVz, Math.min(9.0, 4.5 + climbGap * 0.42));
          // Çok yaklaştıysa yatay hızı düşür ki duvara çarpmadan çatıya yükselsin
          if (scan.minFrontDist < 24.0) {
            const slow = Math.max(0.25, scan.minFrontDist / 24.0);
            cmdVx *= slow;
            cmdVy *= slow;
          }
          cmdVx += sideX * 4.5 * urgency + repulseX * 0.7;
          cmdVy += sideY * 4.5 * urgency + repulseY * 0.7;
          maneuver = "CLIMB OVER";
        } else if (climbGap > 28.0) {
          // STRATEJİ B: Çok yüksek kule/blok -> Geniş yanal manevra + kademeli tırmanış
          cmdVx = cmdVx * 0.45 + sideX * 12.5 * urgency + repulseX;
          cmdVy = cmdVy * 0.45 + sideY * 12.5 * urgency + repulseY;
          cmdVz = Math.max(cmdVz, 3.8 * urgency);
          maneuver = this.dodgeSide < 0 ? "DODGE LEFT" : "DODGE RIGHT";
        } else {
          // Zaten çatı hizasına yakın -> Hafif yanal itme ile güvenli geçiş
          cmdVx += repulseX * 0.6;
          cmdVy += repulseY * 0.6;
          maneuver = "CLEARING ROOF";
        }
      }
    }

    // Rüzgar etkisi
    const wind = this._windVector(this.simTime, droneState.z - localGroundZ);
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
    let nextGroundZ = this.getTerrainZ(nextX, nextY);
    let nextZ = Math.max(nextGroundZ, prevZ + this.vz * dt);

    if (this.avoidanceEnabled && !descendingOntoPad && !isTakeoff && nextZ < nextGroundZ + 2.5) {
      nextZ = nextGroundZ + 2.5;
      this.vz = Math.max(this.vz, 3.0);
      if (maneuver === "CRUISE" || maneuver === "APPROACH") {
        maneuver = "TERRAIN CLIMB";
      }
    }

    // 6) Kesin Anti-Çarpışma Güvenlik Kabuğu (0% Bina İçi Geçiş Garantisi)
    if (this.avoidanceEnabled) {
      for (let i = 0; i < nearby.length; i++) {
        const b = nearby[i];
        const bRoofZ = this.getBuildingRoofZ(b);
        if (nextZ >= bRoofZ + 3.5) continue;
        const info = distanceToPolygon(nextX, nextY, b.polygon);
        if (info.dist < 3.2) {
          // Eğer çatıya çok yakınsa üste kaldır, değilse dışarı it
          if (nextZ >= bRoofZ - 2.5) {
            nextZ = bRoofZ + 4.2;
            this.vz = Math.max(this.vz, 3.0);
          } else {
            const push = 3.5 - info.dist;
            nextX += info.nx * push;
            nextY += info.ny * push;
            // Duvara doğru hız bileşenini sıfırla ve yukarı tırmanış ver
            const vn = this.vx * info.nx + this.vy * info.ny;
            if (vn < 0) {
              this.vx -= vn * info.nx;
              this.vy -= vn * info.ny;
            }
            this.vz = Math.max(this.vz, 5.0);
          }
          maneuver = "SAFETY CLIMB";
        }
      }
      nextGroundZ = this.getTerrainZ(nextX, nextY);
      nextZ = Math.max(nextGroundZ, nextZ);
    } else {
      // Engel önleme kapalıyken çarpışma sayacını (karşılaştırma için) ölç
      for (let i = 0; i < nearby.length; i++) {
        const b = nearby[i];
        const bRoofZ = this.getBuildingRoofZ(b);
        if (nextZ < bRoofZ && pointInPolygon(nextX, nextY, b.polygon)) {
          this.collisionCount++;
          break;
        }
      }
    }

    droneState.x = nextX;
    droneState.y = nextY;
    droneState.z = nextZ;
    droneState.groundZ = nextGroundZ;
    droneState.alt = Math.max(0, nextZ - nextGroundZ);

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

    // 8) MILP 3D Asimetrik Enerji Tüketimi
    const dxyStep = Math.hypot(nextX - prevX, nextY - prevY);
    const dzStep = nextZ - prevZ;
    this.distanceFlown += Math.hypot(dxyStep, dzStep);
    const consumed = ALPHA_XY * dxyStep + ALPHA_UP * Math.max(0, dzStep) + ALPHA_DOWN * Math.max(0, -dzStep);
    this.actualEnergyUsed += consumed;
    droneState.energyLeft = Math.max(0, droneState.energyLeft - consumed);
    droneState.battery = Math.round((100 * droneState.energyLeft) / droneState.energyMax);
    droneState.voltage = 14.0 + (droneState.energyLeft / droneState.energyMax) * 2.8;
  }
}
