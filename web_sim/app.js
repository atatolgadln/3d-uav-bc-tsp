import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";
import { RealWorldFlightEngine } from "/static/flight_engine.js?v=10";
import { LivingWorldProps } from "/static/world_props.js?v=10";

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
  { text: "NORTH (N)", pos: enuToThree(250, 680, 6) },
  { text: "SOUTH (S)", pos: enuToThree(250, -160, 6) },
  { text: "EAST (E)", pos: enuToThree(710, 250, 6) },
  { text: "WEST (W)", pos: enuToThree(-210, 250, 6) },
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

const worldProps = new LivingWorldProps(scene);

// Kamera-Drone arasındaki binaları anlık şeffaflaştıran (X-Ray) shader uniform'ları
const xrayUniforms = {
  uCamPos: { value: new THREE.Vector3() },
  uDronePos: { value: new THREE.Vector3() },
  uDronePos2: { value: new THREE.Vector3() },
  uDualXray: { value: 0.0 },
};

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
      // Kamera ile drone arasına giren binaları anlık X-Ray şeffaf yap (sıfır alpha-sorting hatası!)
      mat.onBeforeCompile = (shader) => {
        shader.uniforms.uCamPos = xrayUniforms.uCamPos;
        shader.uniforms.uDronePos = xrayUniforms.uDronePos;
        shader.uniforms.uDronePos2 = xrayUniforms.uDronePos2;
        shader.uniforms.uDualXray = xrayUniforms.uDualXray;
        shader.vertexShader = shader.vertexShader
          .replace(
            "#include <common>",
            "#include <common>\nvarying vec3 vXrayWorldPos;"
          )
          .replace(
            "#include <worldpos_vertex>",
            "#include <worldpos_vertex>\nvXrayWorldPos = (modelMatrix * vec4(transformed, 1.0)).xyz;"
          );
        shader.fragmentShader = shader.fragmentShader
          .replace(
            "#include <common>",
            `#include <common>
            uniform vec3 uCamPos;
            uniform vec3 uDronePos;
            uniform vec3 uDronePos2;
            uniform float uDualXray;
            varying vec3 vXrayWorldPos;
            bool hitsCorridor(vec3 p, vec3 a, vec3 b, float radius) {
              vec3 ab = b - a;
              float lenSq = max(dot(ab, ab), 0.001);
              float t = dot(p - a, ab) / lenSq;
              if (t <= 0.02 || t >= 0.96) return false;
              vec3 closest = a + t * ab;
              return length(p - closest) < radius;
            }`
          )
          .replace(
            "#include <dithering_fragment>",
            `float distToCam = length(vXrayWorldPos - uCamPos);
            bool block1 = hitsCorridor(vXrayWorldPos, uCamPos, uDronePos, 17.5);
            bool block2 = uDualXray > 0.5 && hitsCorridor(vXrayWorldPos, uCamPos, uDronePos2, 17.5);
            if (block1 || block2 || distToCam < 11.0) {
              vec2 cell = mod(floor(gl_FragCoord.xy), 4.0);
              float keep = step(3.5, cell.x + cell.y * 0.25);
              if (keep < 0.5) discard;
              gl_FragColor.rgb = mix(gl_FragColor.rgb, vec3(0.22, 0.74, 0.97), 0.28);
            }
            #include <dithering_fragment>`
          );
      };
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
      color: 0x1f2b3d,
      roughness: 0.92,
      metalness: 0.06,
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
// 5. 3D Quadcopter Drone Fabrikası (Optimal + Naive İkili Yarış) & LiDAR
// =============================================================================
const bodyMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, metalness: 0.65, roughness: 0.28 });
const armMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.5, roughness: 0.4 });
const armAngles = [Math.PI / 4, (3 * Math.PI) / 4, (5 * Math.PI) / 4, (7 * Math.PI) / 4];

function createDroneRig(accentHex, borderHex, tagText) {
  const group = new THREE.Group();
  const bodyGroup = new THREE.Group();
  group.add(bodyGroup);

  const accMat = new THREE.MeshStandardMaterial({
    color: accentHex,
    emissive: accentHex,
    emissiveIntensity: 0.55,
  });

  const core = new THREE.Mesh(new THREE.BoxGeometry(3.4, 1.2, 4.4), bodyMat);
  core.castShadow = true;
  bodyGroup.add(core);

  const dome = new THREE.Mesh(new THREE.CylinderGeometry(1.1, 1.5, 0.8, 16), accMat);
  dome.position.y = 0.9;
  bodyGroup.add(dome);

  const frontLed = new THREE.Mesh(new THREE.SphereGeometry(0.45, 12, 12), new THREE.MeshBasicMaterial({ color: accentHex }));
  frontLed.position.set(0, 0.2, -2.5);
  bodyGroup.add(frontLed);

  const rearLed = new THREE.Mesh(new THREE.SphereGeometry(0.45, 12, 12), new THREE.MeshBasicMaterial({ color: 0xef4444 }));
  rearLed.position.set(0, 0.2, 2.5);
  bodyGroup.add(rearLed);

  const rigRotors = [];
  armAngles.forEach((angle, idx) => {
    const arm = new THREE.Mesh(new THREE.BoxGeometry(0.55, 0.4, 7.6), armMat);
    arm.rotation.y = angle;
    arm.castShadow = true;
    bodyGroup.add(arm);

    const rx = Math.sin(angle) * 3.6;
    const rz = Math.cos(angle) * 3.6;

    const motor = new THREE.Mesh(new THREE.CylinderGeometry(0.55, 0.55, 0.75, 12), bodyMat);
    motor.position.set(rx, 0.38, rz);
    bodyGroup.add(motor);

    const rotorGroup = new THREE.Group();
    rotorGroup.position.set(rx, 0.8, rz);

    const blade = new THREE.Mesh(
      new THREE.BoxGeometry(3.8, 0.1, 0.34),
      new THREE.MeshBasicMaterial({ color: idx < 2 ? accentHex : 0xe2e8f0 })
    );
    rotorGroup.add(blade);

    const disc = new THREE.Mesh(
      new THREE.RingGeometry(1.3, 1.95, 24),
      new THREE.MeshBasicMaterial({
        color: idx < 2 ? accentHex : 0x94a3b8,
        transparent: true,
        opacity: 0.3,
        side: THREE.DoubleSide,
      })
    );
    disc.rotation.x = -Math.PI / 2;
    rotorGroup.add(disc);

    bodyGroup.add(rotorGroup);
    rigRotors.push(rotorGroup);
  });

  // Drone üstü mini etiket (OPTIMAL / NAIVE)
  const tag = makeLabelSprite(tagText, "rgba(15,23,42,0.88)", borderHex);
  tag.position.set(0, 7.5, 0);
  tag.scale.set(22, 5.5, 1);
  group.add(tag);

  const altGeo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
  const altL = new THREE.Line(
    altGeo,
    new THREE.LineDashedMaterial({ color: accentHex, dashSize: 3, gapSize: 2, transparent: true, opacity: 0.5 })
  );
  scene.add(altL);

  const gRing = new THREE.Mesh(
    new THREE.RingGeometry(2.2, 3.2, 32),
    new THREE.MeshBasicMaterial({ color: accentHex, transparent: true, opacity: 0.55, side: THREE.DoubleSide })
  );
  gRing.rotation.x = -Math.PI / 2;
  gRing.position.y = 0.15;
  scene.add(gRing);

  scene.add(group);
  return { group, bodyGroup, rotors: rigRotors, altGeo, altLine: altL, groundRing: gRing };
}

const optRig = createDroneRig(0x2dd4bf, "#2dd4bf", "⚡ OPTIMAL");
const naiveRig = createDroneRig(0xfb7185, "#fb7185", "🐌 NAIVE");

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

const compareRouteGroup = new THREE.Group();
scene.add(compareRouteGroup);

const MAX_TRAIL_PTS = 3000;
function createTrailBuffer(colorHex) {
  const positions = new Float32Array(MAX_TRAIL_PTS * 3);
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.BufferAttribute(positions, 3));
  geo.setDrawRange(0, 0);
  const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: colorHex, linewidth: 2 }));
  scene.add(line);
  return { positions, geo, line, count: 0 };
}

const optTrail = createTrailBuffer(0x2dd4bf);
const naiveTrail = createTrailBuffer(0xfb7185);

function clearTrailBuffer(tb) {
  tb.count = 0;
  tb.geo.setDrawRange(0, 0);
}

function clearTrail() {
  clearTrailBuffer(optTrail);
  clearTrailBuffer(naiveTrail);
}

function appendTrailTo(tb, vec3) {
  if (tb.count > 0) {
    const lx = tb.positions[(tb.count - 1) * 3];
    const ly = tb.positions[(tb.count - 1) * 3 + 1];
    const lz = tb.positions[(tb.count - 1) * 3 + 2];
    if (Math.hypot(vec3.x - lx, vec3.y - ly, vec3.z - lz) < 1.2) return;
  }
  if (tb.count >= MAX_TRAIL_PTS) {
    tb.positions.copyWithin(0, 3);
    tb.count = MAX_TRAIL_PTS - 1;
  }
  tb.positions[tb.count * 3] = vec3.x;
  tb.positions[tb.count * 3 + 1] = vec3.y;
  tb.positions[tb.count * 3 + 2] = vec3.z;
  tb.count++;
  tb.geo.attributes.position.needsUpdate = true;
  tb.geo.setDrawRange(0, tb.count);
}

function appendTrail(vec3) {
  appendTrailTo(optTrail, vec3);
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

function renderMissionRoute(waypoints, naiveWaypoints, activeMode, showCompare) {
  routeGroup.clear();
  compareRouteGroup.clear();
  if (!waypoints || waypoints.length < 2) return;

  const isNaive = activeMode === "naive";
  const mainColor = isNaive ? 0xf43f5e : 0xa855f7;
  const dotColor = isNaive ? 0xfb7185 : 0xc084fc;

  const pts = waypoints.map((wp) => enuToThree(wp.x, wp.y, wp.z));
  const lineGeo = new THREE.BufferGeometry().setFromPoints(pts);
  const line = new THREE.Line(
    lineGeo,
    new THREE.LineDashedMaterial({ color: mainColor, dashSize: 6, gapSize: 4, transparent: true, opacity: 0.78 })
  );
  line.computeLineDistances();
  routeGroup.add(line);

  waypoints.forEach((wp) => {
    const dot = new THREE.Mesh(
      new THREE.SphereGeometry(2.0, 12, 12),
      new THREE.MeshBasicMaterial({ color: dotColor })
    );
    dot.position.copy(enuToThree(wp.x, wp.y, wp.z));
    routeGroup.add(dot);
  });

  // Karşılaştırma rotası (diğer modun kesikli izi)
  if (showCompare && naiveWaypoints && naiveWaypoints.length >= 2) {
    const cmpColor = isNaive ? 0xa855f7 : 0xf43f5e;
    const cPts = naiveWaypoints.map((wp) => enuToThree(wp.x, wp.y, wp.z));
    const cGeo = new THREE.BufferGeometry().setFromPoints(cPts);
    const cLine = new THREE.Line(
      cGeo,
      new THREE.LineDashedMaterial({ color: cmpColor, dashSize: 4, gapSize: 5, transparent: true, opacity: 0.42 })
    );
    cLine.computeLineDistances();
    compareRouteGroup.add(cLine);
  }
}

// =============================================================================
// 7. Simülasyon Durumu & Uçuş Motoru
// =============================================================================
const flightEngine = new RealWorldFlightEngine();
const naiveEngine = new RealWorldFlightEngine();

let currentMission = null;
let routeMode = "race"; // "race" | "optimal" | "naive"
let showCompareRoute = true;
let liveConnected = false;
let cameraMode = "orbit";
let playing = false;
let speedMult = 1;

function makeBlankDroneState() {
  return {
    x: 0, y: 0, z: 0,
    lat: 38.3887, lon: 27.0449, alt: 0,
    roll: 0, pitch: 0, yaw: 0,
    speed: 0, battery: 100, voltage: 16.8,
    energyMax: 65, energyLeft: 65,
    charging: false, chargingStation: "",
    armed: false, mode: "STANDBY", currentWp: 0,
  };
}

const droneState = makeBlankDroneState();
const naiveState = makeBlankDroneState();

function getOptimalMissionView() {
  return currentMission;
}

function getNaiveMissionView() {
  if (!currentMission) return null;
  const wps =
    currentMission.naive_waypoints && currentMission.naive_waypoints.length >= 2
      ? currentMission.naive_waypoints
      : currentMission.waypoints;
  return { ...currentMission, waypoints: wps };
}

function getActiveMissionView() {
  return routeMode === "naive" ? getNaiveMissionView() : getOptimalMissionView();
}

function setRigVisible(rig, vis) {
  rig.group.visible = vis;
  rig.altLine.visible = vis;
  rig.groundRing.visible = vis;
}

function resetSim() {
  playing = false;
  flightEngine.reset(droneState, getOptimalMissionView());
  naiveEngine.reset(naiveState, getNaiveMissionView());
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
const btnModeRace = document.getElementById("btn-mode-race");
const btnModeOptimal = document.getElementById("btn-mode-optimal");
const btnModeNaive = document.getElementById("btn-mode-naive");
const wpListEl = document.getElementById("wp-list");
const chkAvoidance = document.getElementById("chk-avoidance");
const chkLidar = document.getElementById("chk-lidar");
const chkWind = document.getElementById("chk-wind");
const chkCompareRoute = document.getElementById("chk-compare-route");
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
  btnPlay.textContent = playing ? "⏸ Pause" : "▶ Play";
  btnPlay.disabled = liveConnected;
}

function renderWpList() {
  wpListEl.innerHTML = "";
  const active = getActiveMissionView();
  if (!active) return;
  active.waypoints.forEach((wp) => {
    const row = document.createElement("div");
    row.className = "wp-row" + (wp.seq === droneState.currentWp ? " current" : "");
    row.dataset.seq = wp.seq;
    const title = wp.label || wp.cmd_name;
    row.innerHTML = `<span>#${wp.seq} ${title}</span><span>${wp.alt.toFixed(0)}m${wp.hold_sec > 0 ? ` · ${wp.hold_sec}s` : ""}</span>`;
    wpListEl.appendChild(row);
  });
}

function applyRouteModeUI() {
  btnModeRace.classList.toggle("active-race", routeMode === "race");
  btnModeOptimal.classList.toggle("active-opt", routeMode === "optimal");
  btnModeNaive.classList.toggle("active-naive", routeMode === "naive");
  if (!liveConnected) {
    sourceBadge.textContent =
      routeMode === "race" ? "DUAL RACE" : routeMode === "naive" ? "NAIVE ROUTE" : "OPTIMAL MILP";
    sourceBadge.className = "badge " + (routeMode === "naive" ? "armed" : "demo");
  }
  const showOpt = liveConnected || routeMode === "race" || routeMode === "optimal";
  const showNaive = !liveConnected && (routeMode === "race" || routeMode === "naive");
  setRigVisible(optRig, showOpt);
  setRigVisible(naiveRig, showNaive);
  optTrail.line.visible = showOpt;
  naiveTrail.line.visible = showNaive;

  if (!currentMission) return;
  const primary = routeMode === "naive" ? currentMission.naive_waypoints : currentMission.waypoints;
  const secondary = routeMode === "naive" ? currentMission.waypoints : currentMission.naive_waypoints;
  renderMissionRoute(primary, secondary, routeMode === "naive" ? "naive" : "optimal", routeMode === "race" || showCompareRoute);
  if (!liveConnected) resetSim();
  renderWpList();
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
    naiveEngine.setBuildings(data.buildings || []);
    worldProps.build(data, flightEngine.index);
    mapStatsPill.textContent = `${data.building_count} Buildings · ${data.road_count} Roads · Living City`;
  } catch (err) {
    mapStatsPill.textContent = "OSM Map Failed";
    setStatus("OSM map loading error: " + err.message);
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
  fetch(`/api/energy/reset?filename=${encodeURIComponent(filename)}`, { method: "POST" }).catch(() => {});
  applyRouteModeUI();
  const cmp = currentMission.comparison;
  const cmpText = cmp && cmp.savings_pct > 0 ? ` · MILP Savings: -${cmp.savings_pct}%` : "";
  setStatus(`Mission loaded: ${filename}${cmpText}`);
}

btnModeRace.addEventListener("click", () => {
  routeMode = "race";
  applyRouteModeUI();
  setStatus("⚔️ Dual Race active — Optimal (Teal) and Unoptimized Naive (Red) UAVs flying simultaneously!");
});

btnModeOptimal.addEventListener("click", () => {
  routeMode = "optimal";
  applyRouteModeUI();
  setStatus("⚡ Optimal (MILP) route only.");
});

btnModeNaive.addEventListener("click", () => {
  routeMode = "naive";
  applyRouteModeUI();
  const cmp = currentMission?.comparison;
  setStatus(
    `🐌 Unoptimized (FIFO Naive) route only (${cmp ? cmp.naive_energy.toFixed(1) + " u" : ""}).`
  );
});

chkCompareRoute.addEventListener("change", () => {
  showCompareRoute = chkCompareRoute.checked;
  if (!currentMission) return;
  const primary = routeMode === "naive" ? currentMission.naive_waypoints : currentMission.waypoints;
  const secondary = routeMode === "naive" ? currentMission.waypoints : currentMission.naive_waypoints;
  renderMissionRoute(primary, secondary, routeMode, showCompareRoute);
});

missionSelect.addEventListener("change", () => loadMission(missionSelect.value));

btnRandomMission.addEventListener("click", async () => {
  const prevText = btnRandomMission.textContent;
  btnRandomMission.disabled = true;
  btnRandomMission.textContent = "⏳ Solving MILP...";
  setStatus("Solving new random 3D BC-TSP scenario with PuLP/CBC...");
  try {
    const res = await fetch("/api/missions/random", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({}),
    });
    const data = await res.json();
    if (!res.ok) throw new Error(data.detail || "Failed to generate random mission.");
    currentMission = data;
    renderKnownNodes(currentMission.known_nodes);
    applyRouteModeUI();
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
    setStatus(`New random scenario! Seed #${meta.seed} · Init Battery: ${meta.b_init_pct}% (Max ${meta.b_max}) · Route: ${meta.route.join(" → ")}`);
    playing = true;
    updatePlayButton();
  } catch (err) {
    setStatus("Error: " + err.message);
  } finally {
    btnRandomMission.textContent = prevText;
    btnRandomMission.disabled = false;
  }
});

chkAvoidance.addEventListener("change", () => {
  flightEngine.avoidanceEnabled = chkAvoidance.checked;
  naiveEngine.avoidanceEnabled = chkAvoidance.checked;
  setStatus(chkAvoidance.checked ? "3D LiDAR Building Avoidance ENABLED." : "Warning: Obstacle avoidance disabled (collision test mode).");
});
chkLidar.addEventListener("change", () => {
  flightEngine.showLidar = chkLidar.checked;
  naiveEngine.showLidar = chkLidar.checked;
});
chkWind.addEventListener("change", () => {
  flightEngine.windEnabled = chkWind.checked;
  naiveEngine.windEnabled = chkWind.checked;
});
chkDay.addEventListener("change", () => {
  applyTheme(chkDay.checked);
});

btnPlay.addEventListener("click", () => {
  const allDone =
    routeMode === "race"
      ? flightEngine.finished && naiveEngine.finished
      : routeMode === "naive"
      ? naiveEngine.finished
      : flightEngine.finished;
  if (allDone) resetSim();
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
const mESave = document.getElementById("m-e-save");
const rOptBat = document.getElementById("r-opt-bat");
const rOptEng = document.getElementById("r-opt-eng");
const rOptStat = document.getElementById("r-opt-stat");
const rNaiveBat = document.getElementById("r-naive-bat");
const rNaiveEng = document.getElementById("r-naive-eng");
const rNaiveStat = document.getElementById("r-naive-stat");

let lastHighlightedWp = -1;

const MANEUVER_LABELS = {
  IDLE: "READY · AUTONOMOUS 3D FLIGHT",
  READY: "READY · AUTONOMOUS 3D FLIGHT",
  TAKEOFF: "TAKEOFF · VERTICAL CLIMB",
  CRUISE: "CRUISE · AUTONOMOUS NAVIGATION",
  APPROACH: "APPROACH · DECELERATING TO WAYPOINT",
  "CLIMB OVER": "OBSTACLE DETECTED · CLIMBING OVER BUILDING ▲",
  "DODGE LEFT": "OBSTACLE DETECTED · LATERAL DODGE LEFT ◄",
  "DODGE RIGHT": "OBSTACLE DETECTED · LATERAL DODGE RIGHT ►",
  "CLEARING ROOF": "CLEARING ROOFTOP SAFELY",
  "SAFETY CLIMB": "EMERGENCY SAFETY CLIMB ▲",
  HOVERING: "HOVERING AT TARGET NODE",
  CHARGING: "RECHARGING BATTERY AT STATION ⚡",
  LANDING: "LANDING DESCENT",
  "LOW BATT FAILSAFE": "LOW BATTERY FAILSAFE · DIVERTING TO SAFE PAD ⚠",
  "EMERGENCY LANDED": "EMERGENCY LANDING COMPLETE · MOTORS DISARMED",
  "BATTERY DEPLETED": "BATTERY 0% · EMERGENCY TOUCHDOWN & CUTOFF ⛔",
  "MISSION COMPLETE": "MISSION COMPLETED SUCCESSFULLY ✓",
};

function updateHud() {
  const focusState = routeMode === "naive" ? naiveState : droneState;
  const focusEng = routeMode === "naive" ? naiveEngine : flightEngine;
  const activeMission = getActiveMissionView();
  const totalWp = activeMission ? activeMission.waypoints.length - 1 : 0;
  mMode.textContent = focusState.charging ? "CHARGING ⚡" : focusState.mode;
  mMode.style.color = focusState.charging ? "#4ade80" : "#f8fafc";
  mWp.textContent = `${focusState.currentWp} / ${totalWp}`;
  mAlt.textContent = `${focusState.alt.toFixed(1)} m`;
  mSpd.textContent = `${focusState.speed.toFixed(1)} m/s`;
  mBat.textContent = `${focusState.battery}%`;
  mBat.style.color = focusState.battery <= 20 ? "#f87171" : focusState.battery <= 45 ? "#fbbf24" : "#4ade80";
  mVolt.textContent = focusState.charging
    ? `⚡ Charging: ${focusState.chargingStation || "CS"}`
    : `${focusState.voltage.toFixed(1)} V`;

  const yawDeg = ((radToDeg(focusState.yaw) % 360) + 360) % 360;
  mYaw.textContent = `${yawDeg.toFixed(0)}°`;
  mAtt.textContent = `R:${radToDeg(focusState.roll).toFixed(0)}° P:${radToDeg(focusState.pitch).toFixed(0)}°`;
  mXyz.textContent = `X: ${focusState.x.toFixed(1)}m  Y: ${focusState.y.toFixed(1)}m  Z: ${focusState.z.toFixed(1)}m`;
  mGps.textContent = `${focusState.lat.toFixed(6)}, ${focusState.lon.toFixed(6)}`;

  armBadge.textContent = focusState.armed ? "ARMED" : "DISARMED";
  armBadge.className = "badge " + (focusState.armed ? "armed" : "");

  // Manevra banner
  const man = focusEng.maneuver || "IDLE";
  maneuverText.textContent = MANEUVER_LABELS[man] || man;
  const isDanger = man === "BATTERY DEPLETED" || man === "LOW BATT FAILSAFE" || man === "EMERGENCY LANDED";
  const isAvoiding = !isDanger && (man.includes("CLIMB") || man.includes("DODGE") || man.includes("CLEARING"));
  maneuverBanner.classList.toggle("danger", isDanger);
  maneuverBanner.classList.toggle("avoiding", isAvoiding);
  maneuverBanner.classList.toggle("charging", man === "CHARGING");

  // Engel & Enerji metrikleri
  if (Number.isFinite(focusEng.nearestObstacleDist) && focusEng.nearestObstacleDist < 75) {
    mObsDist.textContent = `${Math.max(0, focusEng.nearestObstacleDist).toFixed(1)} m (H:${focusEng.nearestObstacleHeight.toFixed(0)}m)`;
    mObsDist.style.color = focusEng.nearestObstacleDist < 16 ? "#f87171" : focusEng.nearestObstacleDist < 32 ? "#fbbf24" : "#e2e8f0";
  } else {
    mObsDist.textContent = "Clear (>75m)";
    mObsDist.style.color = "#4ade80";
  }
  mObsAvoided.textContent = String(focusEng.avoidedBuildingIds.size);
  mObsColl.textContent = String(focusEng.collisionCount);
  mObsColl.style.color = focusEng.collisionCount > 0 ? "#ef4444" : "#22c55e";

  // Live Dual Comparison Card
  rOptBat.textContent = `${droneState.battery}%`;
  rOptBat.style.color = droneState.battery <= 20 ? "#f87171" : "#4ade80";
  rOptEng.textContent = `${flightEngine.actualEnergyUsed.toFixed(1)} u`;
  rOptStat.textContent = droneState.mode;

  rNaiveBat.textContent = `${naiveState.battery}%`;
  rNaiveBat.style.color = naiveState.battery <= 20 ? "#f87171" : "#fda4af";
  rNaiveEng.textContent = `${naiveEngine.actualEnergyUsed.toFixed(1)} u`;
  rNaiveStat.textContent = naiveState.mode;

  const cmp = currentMission?.comparison;
  mEPlan.textContent = cmp ? `${cmp.optimal_energy.toFixed(1)} / ${cmp.naive_energy.toFixed(1)} u` : "-";
  mESave.textContent = cmp
    ? cmp.savings_pct > 0
      ? `-${cmp.savings_pct.toFixed(1)}% energy`
      : cmp.naive_feasible === false
      ? "Feasible w/ CS ✓"
      : "0%"
    : "-";

  if (focusState.currentWp !== lastHighlightedWp) {
    lastHighlightedWp = focusState.currentWp;
    highlightActiveWp(focusState.currentWp);
  }
}

function updateRigTransform(rig, st, eng, dt) {
  const pos = enuToThree(st.x, st.y, st.z);
  rig.group.position.copy(pos);
  rig.bodyGroup.rotation.order = "YXZ";
  rig.bodyGroup.rotation.y = -st.yaw;
  rig.bodyGroup.rotation.x = st.pitch;
  rig.bodyGroup.rotation.z = -st.roll;

  const spinSpeed = st.armed || st.z > 0.3 ? 28 + Math.max(0, eng.vz) * 2.2 : 1.5;
  rig.rotors.forEach((r, idx) => {
    r.rotation.y += (idx % 2 === 0 ? 1 : -1) * spinSpeed * dt;
  });

  rig.altGeo.setFromPoints([pos, new THREE.Vector3(pos.x, 0.15, pos.z)]);
  rig.altLine.computeLineDistances();
  rig.groundRing.position.set(pos.x, 0.15, pos.z);
  return pos;
}

const clock = new THREE.Clock();
const smoothCamPos = new THREE.Vector3(220, 220, 220);
const smoothLookAt = new THREE.Vector3(240, 25, -240);

function animate() {
  requestAnimationFrame(animate);
  const dt = Math.min(clock.getDelta(), 0.08);

  if (!liveConnected && playing) {
    if (routeMode === "race" || routeMode === "optimal") {
      flightEngine.step(dt, speedMult, droneState, getOptimalMissionView(), (x, y, z) => {
        appendTrailTo(optTrail, enuToThree(x, y, z));
      });
    }
    if (routeMode === "race" || routeMode === "naive") {
      naiveEngine.step(dt, speedMult, naiveState, getNaiveMissionView(), (x, y, z) => {
        appendTrailTo(naiveTrail, enuToThree(x, y, z));
      });
    }
    const allDone =
      routeMode === "race"
        ? flightEngine.finished && naiveEngine.finished
        : routeMode === "naive"
        ? naiveEngine.finished
        : flightEngine.finished;
    if (allDone) {
      playing = false;
      updatePlayButton();
    }
  }

  // İki drone'un da 3D pozisyon ve eğimini güncelle
  const optPos = updateRigTransform(optRig, droneState, flightEngine, dt);
  const naivePos = updateRigTransform(naiveRig, naiveState, naiveEngine, dt);

  // LiDAR & algılanan bina vurgusu (yarış modunda ikisinin birleşimi!)
  const focusState = routeMode === "naive" ? naiveState : droneState;
  const focusEng = routeMode === "naive" ? naiveEngine : flightEngine;
  const focusPos = routeMode === "naive" ? naivePos : optPos;

  updateLidarVisuals(focusState.x, focusState.y, focusState.z, focusEng.lidarRays, !liveConnected && focusEng.showLidar);
  if (routeMode === "race") {
    const unionIds = new Set([...flightEngine.activeBuildingIds, ...naiveEngine.activeBuildingIds]);
    updateBuildingHighlights(unionIds);
  } else {
    updateBuildingHighlights(focusEng.activeBuildingIds);
  }

  // Şehirdeki arabalar & yayalar (canlı trafik)
  worldProps.update(dt * Math.min(speedMult, 3));

  // Kamera-drone X-Ray şeffaflaştırma uniform'larını güncelle (yarışta her iki drone için!)
  xrayUniforms.uCamPos.value.copy(camera.position);
  xrayUniforms.uDronePos.value.copy(focusPos);
  xrayUniforms.uDronePos2.value.copy(naivePos);
  xrayUniforms.uDualXray.value = !liveConnected && routeMode === "race" ? 1.0 : 0.0;

  // Kamera modları
  if (cameraMode === "follow") {
    if (!liveConnected && routeMode === "race") {
      // İkili Yarış Dinamik Kadraj Kamerası: İki drone'u birden her zaman ekranda tutar!
      const mid = new THREE.Vector3().addVectors(optPos, naivePos).multiplyScalar(0.5);
      const sep = optPos.distanceTo(naivePos);
      // İki drone arasındaki çizgiye dik bir yayın açısı hesapla (yan yana net görünsünler)
      let dirX = naivePos.x - optPos.x;
      let dirZ = naivePos.z - optPos.z;
      const hLen = Math.hypot(dirX, dirZ);
      let sideX = -Math.sin(droneState.yaw);
      let sideZ = Math.cos(droneState.yaw);
      if (hLen > 6.0) {
        // İki drone'un eksenine dik, güneye bakan stabil yayın açısı
        sideX = -dirZ / hLen;
        sideZ = dirX / hLen;
        if (sideZ < 0) {
          sideX = -sideX;
          sideZ = -sideZ;
        }
      }
      const distBack = Math.min(420, Math.max(62, sep * 0.85 + 38));
      const camH = Math.min(340, Math.max(mid.y + 38, sep * 0.5 + 32));
      const desiredCam = new THREE.Vector3(mid.x + sideX * distBack, camH, mid.z + sideZ * distBack);
      smoothCamPos.lerp(desiredCam, 1 - Math.exp(-2.8 * dt));
      smoothLookAt.lerp(new THREE.Vector3(mid.x, Math.max(6, mid.y), mid.z), 1 - Math.exp(-4.0 * dt));
      camera.position.copy(smoothCamPos);
      controls.target.copy(smoothLookAt);
    } else {
      const backX = -Math.sin(focusState.yaw) * 44;
      const backZ = Math.cos(focusState.yaw) * 44;
      const camHeight = focusPos.y < 14 ? Math.max(28, focusPos.y + 26) : Math.max(14, focusPos.y + 22);
      const desiredCam = new THREE.Vector3(focusPos.x + backX, camHeight, focusPos.z + backZ);
      smoothCamPos.lerp(desiredCam, 1 - Math.exp(-4.5 * dt));
      smoothLookAt.lerp(new THREE.Vector3(focusPos.x, focusPos.y + 2, focusPos.z), 1 - Math.exp(-6.0 * dt));
      camera.position.copy(smoothCamPos);
      controls.target.copy(smoothLookAt);
    }
  } else if (cameraMode === "fpv") {
    const fwdX = Math.sin(focusState.yaw);
    const fwdZ = -Math.cos(focusState.yaw);
    const eyePos = new THREE.Vector3(focusPos.x + fwdX * 3.0, focusPos.y + 1.4, focusPos.z + fwdZ * 3.0);
    const lookTarget = new THREE.Vector3(
      focusPos.x + fwdX * 65,
      focusPos.y + 1.0 + Math.sin(focusState.pitch) * 35,
      focusPos.z + fwdZ * 65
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
