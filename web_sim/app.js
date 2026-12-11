import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";
import { RealWorldFlightEngine } from "/static/flight_engine.js?v=5";

// =============================================================================
// 1. Yardımcı Dönüşümler: ENU (x=Doğu, y=Kuzey, z=İrtifa) -> Three.js (Y-Up)
// =============================================================================
function enuToThree(x, y, z) {
  return new THREE.Vector3(x, z, -y);
}

function radToDeg(r) {
  return (r * 180) / Math.PI;
}

// =============================================================================
// 2. Three.js Sahne, Kamera, Atmosfer ve Işıklar
// =============================================================================
const container = document.getElementById("viewport");
const scene = new THREE.Scene();

const NIGHT_BG = 0x070d1a;
const DAY_BG = 0xb8d4f0;
scene.background = new THREE.Color(NIGHT_BG);
scene.fog = new THREE.FogExp2(NIGHT_BG, 0.00052);

const camera = new THREE.PerspectiveCamera(55, window.innerWidth / window.innerHeight, 0.5, 4500);
camera.position.set(220, 220, 220);

const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.1;
container.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.07;
controls.target.set(240, 25, -240);
controls.maxPolarAngle = Math.PI / 2 - 0.02;
controls.update();

// Işıklar
const hemiLight = new THREE.HemisphereLight(0x93c5fd, 0x0f172a, 0.95);
scene.add(hemiLight);

const dirLight = new THREE.DirectionalLight(0xffffff, 1.25);
dirLight.position.set(420, 560, 240);
dirLight.castShadow = true;
dirLight.shadow.mapSize.set(2048, 2048);
dirLight.shadow.camera.left = -620;
dirLight.shadow.camera.right = 620;
dirLight.shadow.camera.top = 620;
dirLight.shadow.camera.bottom = -620;
dirLight.shadow.camera.near = 50;
dirLight.shadow.camera.far = 1600;
dirLight.shadow.bias = -0.0005;
scene.add(dirLight);

// Zemin ve Izgara
const groundMat = new THREE.MeshStandardMaterial({
  color: 0x0b1324,
  roughness: 0.94,
  metalness: 0.04,
});
const ground = new THREE.Mesh(new THREE.PlaneGeometry(2400, 2400), groundMat);
ground.rotation.x = -Math.PI / 2;
ground.position.set(250, -0.08, -260);
ground.receiveShadow = true;
scene.add(ground);

const gridMajor = new THREE.GridHelper(1200, 24, 0x1e3a5f, 0x111d32);
gridMajor.position.set(250, 0.01, -260);
scene.add(gridMajor);

function applyTheme(isDay) {
  const bg = isDay ? DAY_BG : NIGHT_BG;
  scene.background.setHex(bg);
  scene.fog.color.setHex(bg);
  scene.fog.density = isDay ? 0.00034 : 0.00052;
  groundMat.color.setHex(isDay ? 0xcad6c3 : 0x0b1324);
  hemiLight.color.setHex(isDay ? 0xe0f2fe : 0x93c5fd);
  hemiLight.groundColor.setHex(isDay ? 0x64748b : 0x0f172a);
  hemiLight.intensity = isDay ? 1.15 : 0.95;
  dirLight.intensity = isDay ? 1.65 : 1.25;
  gridMajor.visible = !isDay;
}

// =============================================================================
// 3. Metin Etiketi (Canvas Sprite) Oluşturucu
// =============================================================================
function makeLabelSprite(text, bgColor = "rgba(15, 23, 42, 0.85)", borderColor = "#38bdf8") {
  const canvas = document.createElement("canvas");
  const ctx = canvas.getContext("2d");
  canvas.width = 256;
  canvas.height = 64;

  ctx.fillStyle = bgColor;
  ctx.strokeStyle = borderColor;
  ctx.lineWidth = 4;
  ctx.beginPath();
  ctx.roundRect(6, 8, 244, 48, 12);
  ctx.fill();
  ctx.stroke();

  ctx.fillStyle = "#f8fafc";
  ctx.font = "bold 24px Segoe UI, sans-serif";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(text, 128, 33);

  const tex = new THREE.CanvasTexture(canvas);
  tex.needsUpdate = true;
  const mat = new THREE.SpriteMaterial({ map: tex, depthTest: false });
  const sprite = new THREE.Sprite(mat);
  sprite.scale.set(34, 8.5, 1);
  return sprite;
}

const compassPoints = [
  { text: "KUZEY (N)", pos: enuToThree(250, 680, 6) },
  { text: "GÜNEY (S)", pos: enuToThree(250, -160, 6) },
  { text: "DOĞU (E)", pos: enuToThree(710, 250, 6) },
  { text: "BATI (W)", pos: enuToThree(-210, 250, 6) },
];
compassPoints.forEach((c) => {
  const sp = makeLabelSprite(c.text, "rgba(15,23,42,0.7)", "#475569");
  sp.position.copy(c.pos);
  sp.scale.set(42, 10.5, 1);
  scene.add(sp);
});

// =============================================================================
// 4. Gerçek OSM 3D Kampüs Binaları ve Yolları
// =============================================================================
const cityGroup = new THREE.Group();
scene.add(cityGroup);

const highlightGroup = new THREE.Group();
scene.add(highlightGroup);

let buildingById = new Map();
let highlightMeshes = new Map(); // id -> LineSegments

function getBuildingColor(b) {
  const c = new THREE.Color();
  if (b.type === "university" || b.type === "dormitory") {
    c.setHex(0x7c93b0);
  } else if (b.type === "apartments") {
    c.setHex(0x647a96);
  } else if (b.type === "school" || b.type === "public") {
    c.setHex(0x6c829e);
  } else if (b.height >= 32) {
    c.setHex(0x526b8c); // Yüksek bloklar
  } else if (b.height >= 18) {
    c.setHex(0x415673);
  } else {
    c.setHex(0x33445c);
  }
  const v = ((b.id * 37) % 100) / 1000 - 0.04;
  c.offsetHSL(0, 0, v);
  return c;
}

function buildCampusGeometry(mapData) {
  cityGroup.clear();
  highlightGroup.clear();
  buildingById.clear();
  highlightMeshes.clear();

  const bGeos = [];
  const buildings = mapData.buildings || [];

  for (let i = 0; i < buildings.length; i++) {
    const b = buildings[i];
    buildingById.set(b.id, b);
    const poly = b.polygon;
    if (!poly || poly.length < 3) continue;

    // Shape 2D (x, y) -> rotateX(-PI/2) yaptığımızda (x, 0, -y) olur!
    // Yani Three.js Y-up ENU dönüşümü ile birebir hizalanır!
    const shape = new THREE.Shape();
    shape.moveTo(poly[0][0], poly[0][1]);
    for (let k = 1; k < poly.length; k++) {
      shape.lineTo(poly[k][0], poly[k][1]);
    }
    shape.closePath();

    let geo;
    try {
      geo = new THREE.ExtrudeGeometry(shape, {
        depth: b.height,
        bevelEnabled: false,
        steps: 1,
      });
    } catch {
      continue;
    }

    // Extrude +Z yönünde uzar; rotateX(-PI/2) ile (x, y, z) -> (x, z, -y) olur (ENU -> Three.js!)
    geo.rotateX(-Math.PI / 2);

    const nonIndexed = geo.index ? geo.toNonIndexed() : geo;
    const pos = nonIndexed.attributes.position;
    const colors = new Float32Array(pos.count * 3);
    const baseCol = getBuildingColor(b);
    const roofCol = baseCol.clone().offsetHSL(0, 0, 0.1);

    for (let v = 0; v < pos.count; v++) {
      const vy = pos.getY(v);
      const col = vy > b.height - 0.4 ? roofCol : baseCol;
      colors[v * 3] = col.r;
      colors[v * 3 + 1] = col.g;
      colors[v * 3 + 2] = col.b;
    }
    nonIndexed.setAttribute("color", new THREE.BufferAttribute(colors, 3));
    if (nonIndexed.attributes.uv) nonIndexed.deleteAttribute("uv");
    bGeos.push(nonIndexed);
  }

  if (bGeos.length > 0) {
    const merged = mergeGeometries(bGeos, false);
    bGeos.forEach((g) => g.dispose());
    if (merged) {
      const mat = new THREE.MeshStandardMaterial({
        vertexColors: true,
        roughness: 0.78,
        metalness: 0.16,
      });
      const cityMesh = new THREE.Mesh(merged, mat);
      cityMesh.castShadow = true;
      cityMesh.receiveShadow = true;
      cityGroup.add(cityMesh);

      // Binaların konturları gece modunda da net seçilsin
      const edgeGeo = new THREE.EdgesGeometry(merged, 28);
      const edgeMat = new THREE.LineBasicMaterial({
        color: 0x60a5fa,
        transparent: true,
        opacity: 0.22,
      });
      cityGroup.add(new THREE.LineSegments(edgeGeo, edgeMat));
    }
  }

  // Yolları çiz (OSM highway)
  const roads = mapData.roads || [];
  const roadGeos = [];
  for (let i = 0; i < roads.length; i++) {
    const r = roads[i];
    const pts = r.points;
    if (!pts || pts.length < 2) continue;
    const hw = (r.width || 5.0) * 0.5;
    for (let k = 0; k < pts.length - 1; k++) {
      const [x1, y1] = pts[k];
      const [x2, y2] = pts[k + 1];
      const len = Math.hypot(x2 - x1, y2 - y1);
      if (len < 0.5) continue;
      const g = new THREE.PlaneGeometry(len, hw * 2);
      g.rotateX(-Math.PI / 2);
      const angle = Math.atan2(y2 - y1, x2 - x1);
      g.rotateY(angle);
      g.translate((x1 + x2) * 0.5, 0.06, -(y1 + y2) * 0.5);
      const ni = g.index ? g.toNonIndexed() : g;
      if (ni.attributes.uv) ni.deleteAttribute("uv");
      roadGeos.push(ni);
    }
  }
  if (roadGeos.length > 0) {
    const mergedRoads = mergeGeometries(roadGeos, false);
    roadGeos.forEach((g) => g.dispose());
    const roadMat = new THREE.MeshStandardMaterial({
      color: 0x172133,
      roughness: 0.95,
      metalness: 0.05,
    });
    const roadMesh = new THREE.Mesh(mergedRoads, roadMat);
    roadMesh.receiveShadow = true;
    cityGroup.add(roadMesh);
  }
}

function updateBuildingHighlights(activeIds) {
  // Artık aktif olmayan vurguları kaldır
  for (const [id, mesh] of highlightMeshes.entries()) {
    if (!activeIds.has(id)) {
      highlightGroup.remove(mesh);
      mesh.geometry.dispose();
      mesh.material.dispose();
      highlightMeshes.delete(id);
    }
  }
  // Yeni algılanan binalara parlayan uyarı çerçevesi ekle
  for (const id of activeIds) {
    if (highlightMeshes.has(id)) continue;
    const b = buildingById.get(id);
    if (!b || !b.polygon || b.polygon.length < 3) continue;

    const shape = new THREE.Shape();
    shape.moveTo(b.polygon[0][0], b.polygon[0][1]);
    for (let k = 1; k < b.polygon.length; k++) shape.lineTo(b.polygon[k][0], b.polygon[k][1]);
    shape.closePath();

    const ext = new THREE.ExtrudeGeometry(shape, { depth: b.height + 0.4, bevelEnabled: false });
    ext.rotateX(-Math.PI / 2);
    const edges = new THREE.EdgesGeometry(ext);
    ext.dispose();

    const line = new THREE.LineSegments(
      edges,
      new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.95 })
    );
    highlightGroup.add(line);
    highlightMeshes.set(id, line);
  }
}

// =============================================================================
// 5. 3D Quadcopter Drone Modeli & Canlı LiDAR Lazer Işınları
// =============================================================================
const droneGroup = new THREE.Group();
const droneBodyGroup = new THREE.Group();
droneGroup.add(droneBodyGroup);

const bodyMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.65, roughness: 0.28 });
const armMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.5, roughness: 0.4 });
const accentMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8, emissive: 0x0284c7, emissiveIntensity: 0.65 });

const core = new THREE.Mesh(new THREE.BoxGeometry(3.4, 1.2, 4.4), bodyMat);
core.castShadow = true;
droneBodyGroup.add(core);

const dome = new THREE.Mesh(new THREE.CylinderGeometry(1.1, 1.5, 0.8, 16), accentMat);
dome.position.y = 0.9;
droneBodyGroup.add(dome);

const frontLed = new THREE.Mesh(new THREE.SphereGeometry(0.45, 12, 12), new THREE.MeshBasicMaterial({ color: 0x22c55e }));
frontLed.position.set(0, 0.2, -2.5);
droneBodyGroup.add(frontLed);

const rearLed = new THREE.Mesh(new THREE.SphereGeometry(0.45, 12, 12), new THREE.MeshBasicMaterial({ color: 0xef4444 }));
rearLed.position.set(0, 0.2, 2.5);
droneBodyGroup.add(rearLed);

const rotors = [];
const armAngles = [Math.PI / 4, (3 * Math.PI) / 4, (5 * Math.PI) / 4, (7 * Math.PI) / 4];
armAngles.forEach((angle, idx) => {
  const arm = new THREE.Mesh(new THREE.BoxGeometry(0.55, 0.4, 7.6), armMat);
  arm.rotation.y = angle;
  arm.castShadow = true;
  droneBodyGroup.add(arm);

  const rx = Math.sin(angle) * 3.6;
  const rz = Math.cos(angle) * 3.6;

  const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.55, 0.55, 0.75, 12), bodyMat);
  motor.position.set(rx, 0.38, rz);
  droneBodyGroup.add(motor);

  const rotorGroup = new THREE.Group();
  rotorGroup.position.set(rx, 0.8, rz);

  const blade = new THREE.Mesh(
    new THREE.BoxGeometry(3.8, 0.1, 0.34),
    new THREE.MeshBasicMaterial({ color: idx < 2 ? 0x38bdf8 : 0xe2e8f0 })
  );
  rotorGroup.add(blade);

  const disc = new THREE.Mesh(
    new THREE.RingGeometry(1.3, 1.95, 24),
    new THREE.MeshBasicMaterial({
      color: idx < 2 ? 0x38bdf8 : 0x94a3b8,
      transparent: true,
      opacity: 0.28,
      side: THREE.DoubleSide,
    })
  );
  disc.rotation.x = -Math.PI / 2;
  rotorGroup.add(disc);

  droneBodyGroup.add(rotorGroup);
  rotors.push(rotorGroup);
});

scene.add(droneGroup);

// Yere İrtifa Lazeri & Gölge Halkası
const altLineGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
const altLine = new THREE.Line(
  altLineGeo,
  new THREE.LineDashedMaterial({ color: 0x38bdf8, dashSize: 3, gapSize: 2, transparent: true, opacity: 0.55 })
);
scene.add(altLine);

const groundRing = new THREE.Mesh(
  new THREE.RingGeometry(2.2, 3.2, 32),
  new THREE.MeshBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.55, side: THREE.DoubleSide })
);
groundRing.rotation.x = -Math.PI / 2;
groundRing.position.y = 0.15;
scene.add(groundRing);

// LiDAR Lazer Işınları Havuzu (7 ışın + 7 temas noktası)
const lidarGroup = new THREE.Group();
scene.add(lidarGroup);
const lidarLines = [];
const lidarHits = [];
const LIDAR_COLORS = [0x22c55e, 0xf59e0b, 0xef4444]; // clear, caution, danger

for (let i = 0; i < 7; i++) {
  const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
  const mat = new THREE.LineBasicMaterial({ color: 0x22c55e, transparent: true, opacity: 0.5 });
  const line = new THREE.Line(geo, mat);
  line.visible = false;
  lidarGroup.add(line);
  lidarLines.push(line);

  const hitSphere = new THREE.Mesh(
    new THREE.SphereGeometry(0.95, 10, 10),
    new THREE.MeshBasicMaterial({ color: 0xef4444 })
  );
  hitSphere.visible = false;
  lidarGroup.add(hitSphere);
  lidarHits.push(hitSphere);
}

function updateLidarVisuals(x, y, z, rays, visible) {
  if (!visible || !rays || rays.length === 0) {
    for (let i = 0; i < lidarLines.length; i++) {
      lidarLines[i].visible = false;
      lidarHits[i].visible = false;
    }
    return;
  }
  const start = enuToThree(x, y, z);
  for (let i = 0; i < lidarLines.length; i++) {
    const r = rays[i];
    if (!r) {
      lidarLines[i].visible = false;
      lidarHits[i].visible = false;
      continue;
    }
    const end = enuToThree(x + r.dx * r.dist, y + r.dy * r.dist, z);
    lidarLines[i].geometry.setFromPoints([start, end]);
    lidarLines[i].material.color.setHex(LIDAR_COLORS[r.severity] || 0x22c55e);
    lidarLines[i].material.opacity = r.hit ? 0.85 : 0.24;
    lidarLines[i].visible = true;

    if (r.hit) {
      lidarHits[i].position.copy(end);
      lidarHits[i].material.color.setHex(LIDAR_COLORS[r.severity]);
      lidarHits[i].visible = true;
    } else {
      lidarHits[i].visible = false;
    }
  }
}

// =============================================================================
// 6. Görev Rotası (Planlanan vs. Gerçek İz) & Sahne İşaretçileri
// =============================================================================
const markersGroup = new THREE.Group();
scene.add(markersGroup);

const routeGroup = new THREE.Group();
scene.add(routeGroup);

const MAX_TRAIL_PTS = 3000;
const trailPositions = new Float32Array(MAX_TRAIL_PTS * 3);
const trailGeo = new THREE.BufferGeometry();
trailGeo.setAttribute("position", new THREE.BufferAttribute(trailPositions, 3));
trailGeo.setDrawRange(0, 0);
const trailLine = new THREE.Line(
  trailGeo,
  new THREE.LineBasicMaterial({ color: 0x2dd4bf, linewidth: 2 })
);
scene.add(trailLine);
let trailCount = 0;

function clearTrail() {
  trailCount = 0;
  trailGeo.setDrawRange(0, 0);
}

function appendTrail(vec3) {
  if (trailCount > 0) {
    const lx = trailPositions[(trailCount - 1) * 3];
    const ly = trailPositions[(trailCount - 1) * 3 + 1];
    const lz = trailPositions[(trailCount - 1) * 3 + 2];
    if (Math.hypot(vec3.x - lx, vec3.y - ly, vec3.z - lz) < 1.2) return;
  }
  if (trailCount >= MAX_TRAIL_PTS) {
    trailPositions.copyWithin(0, 3);
    trailCount = MAX_TRAIL_PTS - 1;
  }
  trailPositions[trailCount * 3] = vec3.x;
  trailPositions[trailCount * 3 + 1] = vec3.y;
  trailPositions[trailCount * 3 + 2] = vec3.z;
  trailCount++;
  trailGeo.attributes.position.needsUpdate = true;
  trailGeo.setDrawRange(0, trailCount);
}

const NODE_COLORS = {
  depot: 0x3b82f6,
  target: 0x38bdf8,
  charger: 0x22c55e,
  safe_land: 0xf97316,
};

function renderKnownNodes(knownNodes) {
  markersGroup.clear();
  Object.entries(knownNodes || {}).forEach(([key, n]) => {
    const color = NODE_COLORS[n.type] || 0x94a3b8;
    const pos = enuToThree(n.x, n.y, n.z);

    if (n.type === "target") {
      // Halka + parlayan küre hedef
      const sphere = new THREE.Mesh(
        new THREE.SphereGeometry(4.2, 20, 20),
        new THREE.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: 0.55 })
      );
      sphere.position.copy(pos);
      markersGroup.add(sphere);

      const halo = new THREE.Mesh(
        new THREE.TorusGeometry(6.8, 0.45, 10, 28),
        new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.65 })
      );
      halo.position.copy(pos);
      halo.rotation.x = Math.PI / 2;
      markersGroup.add(halo);

      const poleGeo = new THREE.BufferGeometry().setFromPoints([enuToThree(n.x, n.y, 0), pos]);
      const pole = new THREE.Line(
        poleGeo,
        new THREE.LineDashedMaterial({ color, dashSize: 2.5, gapSize: 2, transparent: true, opacity: 0.45 })
      );
      pole.computeLineDistances();
      markersGroup.add(pole);

      const sp = makeLabelSprite(`${key} (${n.z}m)`, "rgba(15,23,42,0.88)", "#38bdf8");
      sp.position.copy(enuToThree(n.x, n.y, n.z + 11));
      markersGroup.add(sp);
    } else {
      // Yer pedi (Depot / Şarj / Acil İniş)
      const pad = new THREE.Mesh(
        new THREE.CylinderGeometry(8.5, 9.5, 0.7, 28),
        new THREE.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: 0.35 })
      );
      pad.position.copy(enuToThree(n.x, n.y, 0.35));
      markersGroup.add(pad);

      const ring = new THREE.Mesh(
        new THREE.RingGeometry(10.5, 12.2, 32),
        new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.6, side: THREE.DoubleSide })
      );
      ring.rotation.x = -Math.PI / 2;
      ring.position.copy(enuToThree(n.x, n.y, 0.2));
      markersGroup.add(ring);

      const borderHex = "#" + color.toString(16).padStart(6, "0");
      const sp = makeLabelSprite(key, "rgba(15,23,42,0.9)", borderHex);
      sp.position.copy(enuToThree(n.x, n.y, 12));
      markersGroup.add(sp);
    }
  });
}

function renderMissionRoute(waypoints) {
  routeGroup.clear();
  if (!waypoints || waypoints.length < 2) return;

  const pts = waypoints.map((wp) => enuToThree(wp.x, wp.y, wp.z));
  const lineGeo = new THREE.BufferGeometry().setFromPoints(pts);
  const line = new THREE.Line(
    lineGeo,
    new THREE.LineDashedMaterial({ color: 0xa855f7, dashSize: 6, gapSize: 4, transparent: true, opacity: 0.62 })
  );
  line.computeLineDistances();
  routeGroup.add(line);

  waypoints.forEach((wp) => {
    const dot = new THREE.Mesh(
      new THREE.SphereGeometry(2.0, 12, 12),
      new THREE.MeshBasicMaterial({ color: 0xc084fc })
    );
    dot.position.copy(enuToThree(wp.x, wp.y, wp.z));
    routeGroup.add(dot);
  });
}

// =============================================================================
// 7. Simülasyon Durumu & Uçuş Motoru
// =============================================================================
const flightEngine = new RealWorldFlightEngine();

let currentMission = null;
let liveConnected = false;
let cameraMode = "orbit";
let playing = false;
let speedMult = 1;

const droneState = {
  x: 0, y: 0, z: 0,
  lat: 38.3887, lon: 27.0449, alt: 0,
  roll: 0, pitch: 0, yaw: 0,
  speed: 0, battery: 100, voltage: 16.8,
  energyMax: 65, energyLeft: 65,
  charging: false, chargingStation: "",
  armed: false, mode: "STANDBY", currentWp: 0,
};

function resetSim() {
  playing = false;
  flightEngine.reset(droneState, currentMission);
  clearTrail();
  updateBuildingHighlights(new Set());
  updateLidarVisuals(0, 0, 0, [], false);
  updatePlayButton();
  highlightActiveWp(0);
}

// =============================================================================
// 8. DOM Elemanları ve Kontroller
// =============================================================================
const missionSelect = document.getElementById("mission-select");
const btnRandomMission = document.getElementById("btn-random-mission");
const wpListEl = document.getElementById("wp-list");
const chkAvoidance = document.getElementById("chk-avoidance");
const chkLidar = document.getElementById("chk-lidar");
const chkWind = document.getElementById("chk-wind");
const chkDay = document.getElementById("chk-day");
const connInput = document.getElementById("conn-input");
const btnConnect = document.getElementById("btn-connect");
const btnDisconnect = document.getElementById("btn-disconnect");
const btnUpload = document.getElementById("btn-upload");
const btnAuto = document.getElementById("btn-auto");
const btnRtl = document.getElementById("btn-rtl");
const btnLand = document.getElementById("btn-land");
const statusBox = document.getElementById("status-box");
const sourceBadge = document.getElementById("source-badge");
const armBadge = document.getElementById("arm-badge");
const btnPlay = document.getElementById("btn-play");
const btnReset = document.getElementById("btn-reset");
const speedSelect = document.getElementById("speed-select");
const btnClearTrail = document.getElementById("btn-clear-trail");
const maneuverBanner = document.getElementById("maneuver-banner");
const maneuverText = document.getElementById("maneuver-text");
const mapStatsPill = document.getElementById("map-stats-pill");

function setStatus(msg) {
  statusBox.textContent = msg;
}

function updatePlayButton() {
  btnPlay.textContent = playing ? "⏸ Duraklat" : "▶ Oynat";
  btnPlay.disabled = liveConnected;
}

function renderWpList() {
  wpListEl.innerHTML = "";
  if (!currentMission) return;
  currentMission.waypoints.forEach((wp) => {
    const row = document.createElement("div");
    row.className = "wp-row" + (wp.seq === droneState.currentWp ? " current" : "");
    row.dataset.seq = wp.seq;
    const title = wp.label || wp.cmd_name;
    row.innerHTML = `<span>#${wp.seq} ${title}</span><span>${wp.alt.toFixed(0)}m${wp.hold_sec > 0 ? ` · ${wp.hold_sec}s` : ""}</span>`;
    wpListEl.appendChild(row);
  });
}

function highlightActiveWp(seq) {
  wpListEl.querySelectorAll(".wp-row").forEach((el) => {
    el.classList.toggle("current", Number(el.dataset.seq) === seq);
  });
}

async function loadCampusMap() {
  try {
    const res = await fetch("/api/map/campus");
    const data = await res.json();
    buildCampusGeometry(data);
    flightEngine.setBuildings(data.buildings || []);
    mapStatsPill.textContent = `${data.building_count} Gerçek OSM Bina · ${data.road_count} Yol`;
  } catch (err) {
    mapStatsPill.textContent = "OSM Harita Yüklenemedi";
    setStatus("OSM harita yükleme hatası: " + err.message);
  }
}

async function loadMissionsList() {
  const res = await fetch("/api/missions");
  const data = await res.json();
  missionSelect.innerHTML = "";
  data.missions.forEach((name) => {
    const opt = document.createElement("option");
    opt.value = name;
    opt.textContent = name;
    missionSelect.appendChild(opt);
  });
  if (data.missions.length > 0) {
    const preferred =
      data.missions.find((m) => m === "scenario2_with_charging.plan") ||
      data.missions.find((m) => m.includes("scenario2")) ||
      data.missions[0];
    missionSelect.value = preferred;
    await loadMission(preferred);
  }
}

async function loadMission(filename) {
  const res = await fetch(`/api/missions/${encodeURIComponent(filename)}`);
  if (!res.ok) return;
  currentMission = await res.json();
  renderKnownNodes(currentMission.known_nodes);
  renderMissionRoute(currentMission.waypoints);
  fetch(`/api/energy/reset?filename=${encodeURIComponent(filename)}`, { method: "POST" }).catch(() => {});
  if (!liveConnected) resetSim();
  renderWpList();
  setStatus(`Görev yüklendi: ${filename} (${currentMission.waypoints.length} nokta)`);
}

missionSelect.addEventListener("change", () => loadMission(missionSelect.value));

btnRandomMission.addEventListener("click", async () => {
  const prevText = btnRandomMission.textContent;
  btnRandomMission.disabled = true;
  btnRandomMission.textContent = "⏳ Yeni Rota Çözülüyor...";
  setStatus("3D BC-TSP MILP çözücüsü ile yeni rastgele hedefler & batarya hesaplanıyor...");
  try {
    const res = await fetch("/api/missions/random", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({}),
    });
    const data = await res.json();
    if (!res.ok) throw new Error(data.detail || "Rastgele görev üretilemedi.");
    currentMission = data;
    renderKnownNodes(currentMission.known_nodes);
    renderMissionRoute(currentMission.waypoints);
    resetSim();
    renderWpList();
    // Listeyi güncelle ama mevcut rastgele görevi seçili tut
    const listRes = await fetch("/api/missions");
    const listData = await listRes.json();
    missionSelect.innerHTML = "";
    listData.missions.forEach((name) => {
      const opt = document.createElement("option");
      opt.value = name;
      opt.textContent = name;
      missionSelect.appendChild(opt);
    });
    missionSelect.value = "random_scenario.plan";
    const meta = data.random_meta;
    setStatus(`Yeni rastgele senaryo! Seed #${meta.seed} · Batarya: %${meta.b_init_pct} (Max ${meta.b_max}) · Rota: ${meta.route.join(" → ")}`);
    playing = true;
    updatePlayButton();
  } catch (err) {
    setStatus("Hata: " + err.message);
  } finally {
    btnRandomMission.textContent = prevText;
    btnRandomMission.disabled = false;
  }
});

chkAvoidance.addEventListener("change", () => {
  flightEngine.avoidanceEnabled = chkAvoidance.checked;
  setStatus(chkAvoidance.checked ? "3D LiDAR Bina Kaçınma AKTİF." : "Uyarı: Bina kaçınma kapalı (çarpışma karşılaştırma modu).");
});
chkLidar.addEventListener("change", () => {
  flightEngine.showLidar = chkLidar.checked;
});
chkWind.addEventListener("change", () => {
  flightEngine.windEnabled = chkWind.checked;
});
chkDay.addEventListener("change", () => {
  applyTheme(chkDay.checked);
});

btnPlay.addEventListener("click", () => {
  if (flightEngine.finished) resetSim();
  playing = !playing;
  updatePlayButton();
});

btnReset.addEventListener("click", () => resetSim());
speedSelect.addEventListener("change", () => {
  speedMult = Number(speedSelect.value);
});
btnClearTrail.addEventListener("click", () => clearTrail());

// Kamera Modları
const camButtons = {
  orbit: document.getElementById("cam-orbit"),
  follow: document.getElementById("cam-follow"),
  fpv: document.getElementById("cam-fpv"),
  top: document.getElementById("cam-top"),
};
Object.entries(camButtons).forEach(([mode, btn]) => {
  btn.addEventListener("click", () => {
    cameraMode = mode;
    Object.values(camButtons).forEach((b) => b.classList.remove("active-cam"));
    btn.classList.add("active-cam");
    if (mode === "top") {
      camera.position.set(250, 740, -250);
      controls.target.set(250, 0, -250);
      controls.update();
    }
  });
});

// =============================================================================
// 9. MAVLink SITL Bağlantı & WebSocket (Opsiyonel Canlı Köprü)
// =============================================================================
async function postJson(url, body = {}) {
  const res = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  const data = await res.json();
  if (!res.ok) throw new Error(data.detail || "İstek başarısız.");
  return data;
}

btnConnect.addEventListener("click", async () => {
  btnConnect.disabled = true;
  setStatus("SITL MAVLink bağlantısı kuruluyor...");
  try {
    await postJson("/api/mavlink/connect", { connection_str: connInput.value.trim() });
    setStatus("SITL bağlantısı başarılı!");
  } catch (err) {
    setStatus("Bağlantı hatası: " + err.message);
    btnConnect.disabled = false;
  }
});

btnDisconnect.addEventListener("click", async () => {
  await postJson("/api/mavlink/disconnect");
  setStatus("SITL bağlantısı kesildi. Otonom 3D moda dönüldü.");
});

btnUpload.addEventListener("click", async () => {
  if (!currentMission) return;
  setStatus("Görev SITL'e yükleniyor...");
  try {
    const res = await postJson(`/api/mavlink/upload/${encodeURIComponent(currentMission.filename)}`);
    setStatus(`${res.count} waypoint SITL'e yüklendi.`);
  } catch (err) {
    setStatus("Yükleme hatası: " + err.message);
  }
});

btnAuto.addEventListener("click", async () => {
  try {
    const res = await postJson("/api/mavlink/command", { action: "start_auto" });
    setStatus(res.message);
  } catch (err) {
    setStatus("Komut hatası: " + err.message);
  }
});
btnRtl.addEventListener("click", async () => {
  try {
    const res = await postJson("/api/mavlink/command", { action: "rtl" });
    setStatus(res.message);
  } catch (err) {
    setStatus("Komut hatası: " + err.message);
  }
});
btnLand.addEventListener("click", async () => {
  try {
    const res = await postJson("/api/mavlink/command", { action: "land" });
    setStatus(res.message);
  } catch (err) {
    setStatus("Komut hatası: " + err.message);
  }
});

function setLiveUi(connected) {
  if (liveConnected === connected) return;
  liveConnected = connected;
  sourceBadge.textContent = connected ? "SITL CANLI" : "OTONOM 3D";
  sourceBadge.className = "badge " + (connected ? "live" : "demo");
  btnConnect.disabled = connected;
  btnDisconnect.disabled = !connected;
  btnUpload.disabled = !connected;
  btnAuto.disabled = !connected;
  btnRtl.disabled = !connected;
  btnLand.disabled = !connected;
  if (connected) {
    playing = false;
    clearTrail();
  }
  updatePlayButton();
}

function connectWebSocket() {
  const proto = location.protocol === "https:" ? "wss:" : "ws:";
  const ws = new WebSocket(`${proto}//${location.host}/ws`);
  ws.onmessage = (ev) => {
    const data = JSON.parse(ev.data);
    setLiveUi(Boolean(data.connected));
    if (data.connected) {
      droneState.x = data.x;
      droneState.y = data.y;
      droneState.z = Math.max(0, data.z);
      droneState.lat = data.lat;
      droneState.lon = data.lon;
      droneState.alt = data.alt;
      droneState.roll = data.roll;
      droneState.pitch = data.pitch;
      droneState.yaw = data.yaw;
      droneState.speed = data.groundspeed;
      droneState.battery = data.battery_remaining;
      droneState.voltage = data.voltage;
      droneState.charging = Boolean(data.charging);
      droneState.chargingStation = data.charging_station || "";
      droneState.armed = data.armed;
      droneState.mode = data.mode;
      droneState.currentWp = data.current_wp;
      appendTrail(enuToThree(droneState.x, droneState.y, droneState.z));
    }
  };
  ws.onclose = () => setTimeout(connectWebSocket, 1500);
}

// =============================================================================
// 10. HUD Güncelleme & Ana Render Döngüsü
// =============================================================================
const mMode = document.getElementById("m-mode");
const mWp = document.getElementById("m-wp");
const mAlt = document.getElementById("m-alt");
const mSpd = document.getElementById("m-spd");
const mBat = document.getElementById("m-bat");
const mVolt = document.getElementById("m-volt");
const mYaw = document.getElementById("m-yaw");
const mAtt = document.getElementById("m-att");
const mXyz = document.getElementById("m-xyz");
const mGps = document.getElementById("m-gps");
const mObsDist = document.getElementById("m-obs-dist");
const mObsAvoided = document.getElementById("m-obs-avoided");
const mObsColl = document.getElementById("m-obs-coll");
const mEPlan = document.getElementById("m-e-plan");
const mEReal = document.getElementById("m-e-real");

let lastHighlightedWp = -1;

const MANEUVER_LABELS = {
  IDLE: "HAZIR · OTONOM 3D UÇUŞ",
  READY: "HAZIR · OTONOM 3D UÇUŞ",
  TAKEOFF: "KALKIŞ · DİKEY TIRMANIŞ",
  CRUISE: "SEYİR · OTONOM UÇUŞ",
  APPROACH: "YAKLAŞMA · HIZ DENGELENİYOR",
  "CLIMB OVER": "ENGEL ALGILANDI · BİNA ÜSTÜNE TIRMANIYOR ▲",
  "DODGE LEFT": "ENGEL ALGILANDI · SOLA MANEVRA ◄",
  "DODGE RIGHT": "ENGEL ALGILANDI · SAĞA MANEVRA ►",
  "CLEARING ROOF": "ÇATI ÜSTÜ GÜVENLİ GEÇİŞ",
  "SAFETY CLIMB": "ACİL GÜVENLİK TIRMANIŞI ▲",
  HOVERING: "HEDEF ÜZERİNDE ASILI BEKLEME",
  CHARGING: "ŞARJ İSTASYONUNDA BATARYA DOLUYOR ⚡",
  LANDING: "İNİŞ MANEVRASI",
  "LOW BATT FAILSAFE": "KRİTİK BATARYA · EN YAKIN GÜVENLİ ALANA YÖNLENİYOR ⚠",
  "EMERGENCY LANDED": "ACİL İNİŞ TAMAMLANDI · MOTORLAR KAPATILDI",
  "BATTERY DEPLETED": "BATARYA %0 · ACİL İNİŞ YAPILDI & MOTORLAR KESİLDİ ⛔",
  "MISSION COMPLETE": "GÖREV BAŞARIYLA TAMAMLANDI ✓",
};

function updateHud() {
  const totalWp = currentMission ? currentMission.waypoints.length - 1 : 0;
  mMode.textContent = droneState.charging ? "CHARGING ⚡" : droneState.mode;
  mMode.style.color = droneState.charging ? "#4ade80" : "#f8fafc";
  mWp.textContent = `${droneState.currentWp} / ${totalWp}`;
  mAlt.textContent = `${droneState.alt.toFixed(1)} m`;
  mSpd.textContent = `${droneState.speed.toFixed(1)} m/s`;
  mBat.textContent = `${droneState.battery}%`;
  mBat.style.color = droneState.battery <= 20 ? "#f87171" : droneState.battery <= 45 ? "#fbbf24" : "#4ade80";
  mVolt.textContent = droneState.charging
    ? `⚡ Şarj: ${droneState.chargingStation || "CS"}`
    : `${droneState.voltage.toFixed(1)} V`;

  const yawDeg = ((radToDeg(droneState.yaw) % 360) + 360) % 360;
  mYaw.textContent = `${yawDeg.toFixed(0)}°`;
  mAtt.textContent = `R:${radToDeg(droneState.roll).toFixed(0)}° P:${radToDeg(droneState.pitch).toFixed(0)}°`;
  mXyz.textContent = `X: ${droneState.x.toFixed(1)}m  Y: ${droneState.y.toFixed(1)}m  Z: ${droneState.z.toFixed(1)}m`;
  mGps.textContent = `${droneState.lat.toFixed(6)}, ${droneState.lon.toFixed(6)}`;

  armBadge.textContent = droneState.armed ? "ARMED" : "DISARMED";
  armBadge.className = "badge " + (droneState.armed ? "armed" : "");

  // Manevra banner
  const man = flightEngine.maneuver || "IDLE";
  maneuverText.textContent = MANEUVER_LABELS[man] || man;
  const isDanger = man === "BATTERY DEPLETED" || man === "LOW BATT FAILSAFE" || man === "EMERGENCY LANDED";
  const isAvoiding = !isDanger && (man.includes("CLIMB") || man.includes("DODGE") || man.includes("CLEARING"));
  maneuverBanner.classList.toggle("danger", isDanger);
  maneuverBanner.classList.toggle("avoiding", isAvoiding);
  maneuverBanner.classList.toggle("charging", man === "CHARGING");

  // Engel & Enerji metrikleri
  if (Number.isFinite(flightEngine.nearestObstacleDist) && flightEngine.nearestObstacleDist < 75) {
    mObsDist.textContent = `${Math.max(0, flightEngine.nearestObstacleDist).toFixed(1)} m (H:${flightEngine.nearestObstacleHeight.toFixed(0)}m)`;
    mObsDist.style.color = flightEngine.nearestObstacleDist < 16 ? "#f87171" : flightEngine.nearestObstacleDist < 32 ? "#fbbf24" : "#e2e8f0";
  } else {
    mObsDist.textContent = "Açık (>75m)";
    mObsDist.style.color = "#4ade80";
  }
  mObsAvoided.textContent = String(flightEngine.avoidedBuildingIds.size);
  mObsColl.textContent = String(flightEngine.collisionCount);
  mObsColl.style.color = flightEngine.collisionCount > 0 ? "#ef4444" : "#22c55e";

  mEPlan.textContent = `${flightEngine.plannedEnergy.toFixed(1)} br`;
  mEReal.textContent = `${flightEngine.actualEnergyUsed.toFixed(1)} br`;

  if (droneState.currentWp !== lastHighlightedWp) {
    lastHighlightedWp = droneState.currentWp;
    highlightActiveWp(droneState.currentWp);
  }
}

const clock = new THREE.Clock();
const smoothCamPos = new THREE.Vector3(220, 220, 220);
const smoothLookAt = new THREE.Vector3(240, 25, -240);

function animate() {
  requestAnimationFrame(animate);
  const dt = Math.min(clock.getDelta(), 0.08);

  if (!liveConnected && playing) {
    flightEngine.step(dt, speedMult, droneState, currentMission, (x, y, z) => {
      appendTrail(enuToThree(x, y, z));
    });
    if (flightEngine.finished) {
      playing = false;
      updatePlayButton();
    }
  }

  // Drone 3D pozisyon ve fiziksel eğim
  const dPos = enuToThree(droneState.x, droneState.y, droneState.z);
  droneGroup.position.copy(dPos);
  droneBodyGroup.rotation.order = "YXZ";
  droneBodyGroup.rotation.y = -droneState.yaw;
  droneBodyGroup.rotation.x = droneState.pitch;
  droneBodyGroup.rotation.z = -droneState.roll;

  // Pervane hızı (tırmanışta daha hızlı)
  const spinSpeed = droneState.armed || droneState.z > 0.3 ? 28 + Math.max(0, flightEngine.vz) * 2.2 : 1.5;
  rotors.forEach((r, idx) => {
    r.rotation.y += (idx % 2 === 0 ? 1 : -1) * spinSpeed * dt;
  });

  // İrtifa lazeri ve gölge halkası
  altLineGeo.setFromPoints([dPos, new THREE.Vector3(dPos.x, 0.15, dPos.z)]);
  altLine.computeLineDistances();
  groundRing.position.set(dPos.x, 0.15, dPos.z);

  // LiDAR ışınları & algılanan bina vurgusu
  updateLidarVisuals(droneState.x, droneState.y, droneState.z, flightEngine.lidarRays, !liveConnected && flightEngine.showLidar);
  updateBuildingHighlights(flightEngine.activeBuildingIds);

  // Kamera modları
  if (cameraMode === "follow") {
    const backX = -Math.sin(droneState.yaw) * 48;
    const backZ = Math.cos(droneState.yaw) * 48;
    const desiredCam = new THREE.Vector3(dPos.x + backX, Math.max(12, dPos.y + 22), dPos.z + backZ);
    smoothCamPos.lerp(desiredCam, 1 - Math.exp(-4.5 * dt));
    smoothLookAt.lerp(new THREE.Vector3(dPos.x, dPos.y + 2, dPos.z), 1 - Math.exp(-6.0 * dt));
    camera.position.copy(smoothCamPos);
    controls.target.copy(smoothLookAt);
  } else if (cameraMode === "fpv") {
    const fwdX = Math.sin(droneState.yaw);
    const fwdZ = -Math.cos(droneState.yaw);
    const eyePos = new THREE.Vector3(dPos.x + fwdX * 3.0, dPos.y + 1.4, dPos.z + fwdZ * 3.0);
    const lookTarget = new THREE.Vector3(
      dPos.x + fwdX * 65,
      dPos.y + 1.0 + Math.sin(droneState.pitch) * 35,
      dPos.z + fwdZ * 65
    );
    camera.position.lerp(eyePos, 1 - Math.exp(-16 * dt));
    controls.target.lerp(lookTarget, 1 - Math.exp(-14 * dt));
  }

  controls.update();
  updateHud();
  renderer.render(scene, camera);
}

window.addEventListener("resize", () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

// Başlangıç
(async () => {
  await Promise.all([loadCampusMap(), loadMissionsList()]);
  connectWebSocket();
  animate();
})();
