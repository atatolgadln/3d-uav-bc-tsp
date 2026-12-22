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

// Zemin, Balçova Arazi Eğimi (DEM) ve Uyumlu 3D Izgara
const terrainGroup = new THREE.Group();
scene.add(terrainGroup);

let campusMapData = null;
let terrainEnabled = true;

function sampleTerrainZ(x, y) {
  const t = campusMapData?.terrain;
  if (!terrainEnabled || !t) return 0.0;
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

function getTerrainSlopePct(x, y) {
  if (!terrainEnabled || !campusMapData?.terrain) return 0.0;
  const d = 5.0;
  const dzdx = (sampleTerrainZ(x + d, y) - sampleTerrainZ(x - d, y)) / (2 * d);
  const dzdy = (sampleTerrainZ(x, y + d) - sampleTerrainZ(x, y - d)) / (2 * d);
  return Math.hypot(dzdx, dzdy) * 100.0;
}

function disposeGroup(group) {
  while (group.children.length > 0) {
    const child = group.children[0];
    group.remove(child);
    if (child.geometry) child.geometry.dispose();
    if (child.material) {
      if (Array.isArray(child.material)) child.material.forEach((m) => m.dispose());
      else child.material.dispose();
    }
  }
}

function terrainColorForHeight(gz, isDay) {
  const c = new THREE.Color();
  const t = Math.max(0, Math.min(1, (gz + 55) / 150));
  if (isDay) {
    const low = new THREE.Color(0x9cb89f);
    const mid = new THREE.Color(0xc5ceb0);
    const high = new THREE.Color(0xb69c77);
    if (t < 0.42) c.lerpColors(low, mid, t / 0.42);
    else c.lerpColors(mid, high, (t - 0.42) / 0.58);
  } else {
    const low = new THREE.Color(0x071222);
    const mid = new THREE.Color(0x0e1c33);
    const high = new THREE.Color(0x20304c);
    if (t < 0.42) c.lerpColors(low, mid, t / 0.42);
    else c.lerpColors(mid, high, (t - 0.42) / 0.58);
  }
  return c;
}

function buildTerrainMeshAndGrid(isDay) {
  disposeGroup(terrainGroup);

  const centerX = 250;
  const centerY = 260;
  const planeW = 1800;
  const planeH = 1800;
  const segs = 120;

  const geo = new THREE.PlaneGeometry(planeW, planeH, segs, segs);
  geo.rotateX(-Math.PI / 2);
  geo.translate(centerX, 0, -centerY);

  const pos = geo.attributes.position;
  const colors = new Float32Array(pos.count * 3);
  for (let i = 0; i < pos.count; i++) {
    const enuX = pos.getX(i);
    const enuY = -pos.getZ(i);
    const gz = sampleTerrainZ(enuX, enuY);
    pos.setY(i, gz - 0.08);

    const col = terrainColorForHeight(gz, isDay);
    colors[i * 3] = col.r;
    colors[i * 3 + 1] = col.g;
    colors[i * 3 + 2] = col.b;
  }
  geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  geo.computeVertexNormals();

  const groundMat = new THREE.MeshStandardMaterial({
    vertexColors: true,
    roughness: 0.92,
    metalness: 0.04,
  });
  const terrainMesh = new THREE.Mesh(geo, groundMat);
  terrainMesh.receiveShadow = true;
  terrainGroup.add(terrainMesh);

  // Eğime tam oturan 3D Konformal Grid
  const gridMinX = -350;
  const gridMaxX = 850;
  const gridMinY = -340;
  const gridMaxY = 860;
  const gridStep = 50;
  const subStep = 12.5;
  const majorPts = [];
  const minorPts = [];
  const isMajorLine = (val) => Math.abs(Math.round(val) % 200) < 1;

  for (let gx = gridMinX; gx <= gridMaxX + 0.1; gx += gridStep) {
    const target = isMajorLine(gx) ? majorPts : minorPts;
    for (let gy = gridMinY; gy < gridMaxY - 0.1; gy += subStep) {
      const gy2 = Math.min(gridMaxY, gy + subStep);
      const z1 = sampleTerrainZ(gx, gy) + 0.18;
      const z2 = sampleTerrainZ(gx, gy2) + 0.18;
      target.push(gx, z1, -gy, gx, z2, -gy2);
    }
  }
  for (let gy = gridMinY; gy <= gridMaxY + 0.1; gy += gridStep) {
    const target = isMajorLine(gy) ? majorPts : minorPts;
    for (let gx = gridMinX; gx < gridMaxX - 0.1; gx += subStep) {
      const gx2 = Math.min(gridMaxX, gx + subStep);
      const z1 = sampleTerrainZ(gx, gy) + 0.18;
      const z2 = sampleTerrainZ(gx2, gy) + 0.18;
      target.push(gx, z1, -gy, gx2, z2, -gy);
    }
  }
  if (minorPts.length > 0) {
    const minorGeo = new THREE.BufferGeometry();
    minorGeo.setAttribute("position", new THREE.Float32BufferAttribute(minorPts, 3));
    const minorMat = new THREE.LineBasicMaterial({
      color: isDay ? 0x64748b : 0x1b355c,
      transparent: true,
      opacity: isDay ? 0.35 : 0.72,
    });
    terrainGroup.add(new THREE.LineSegments(minorGeo, minorMat));
  }
  if (majorPts.length > 0) {
    const majorGeo = new THREE.BufferGeometry();
    majorGeo.setAttribute("position", new THREE.Float32BufferAttribute(majorPts, 3));
    const majorMat = new THREE.LineBasicMaterial({
      color: isDay ? 0x334155 : 0x38bdf8,
      transparent: true,
      opacity: isDay ? 0.52 : 0.42,
    });
    terrainGroup.add(new THREE.LineSegments(majorGeo, majorMat));
  }
}

function applyTheme(isDay) {
  const bg = isDay ? DAY_BG : NIGHT_BG;
  scene.background.setHex(bg);
  scene.fog.color.setHex(bg);
  scene.fog.density = isDay ? 0.00034 : 0.00052;
  hemiLight.color.setHex(isDay ? 0xe0f2fe : 0x93c5fd);
  hemiLight.groundColor.setHex(isDay ? 0x64748b : 0x0f172a);
  hemiLight.intensity = isDay ? 1.15 : 0.95;
  dirLight.intensity = isDay ? 1.65 : 1.25;
  buildTerrainMeshAndGrid(isDay);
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

const compassDefs = [
  { text: "NORTH (N)", x: 250, y: 680 },
  { text: "SOUTH (S)", x: 250, y: -160 },
  { text: "EAST (E)", x: 710, y: 250 },
  { text: "WEST (W)", x: -210, y: 250 },
];
const compassSprites = compassDefs.map((def) => {
  const sp = makeLabelSprite(def.text, "rgba(15,23,42,0.7)", "#475569");
  sp.position.copy(enuToThree(def.x, def.y, 12));
  sp.scale.set(42, 10.5, 1);
  scene.add(sp);
  return { def, sp };
});

function updateCompassPositions() {
  compassSprites.forEach(({ def, sp }) => {
    const gz = sampleTerrainZ(def.x, def.y);
    sp.position.copy(enuToThree(def.x, def.y, gz + 12));
  });
}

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

    const baseZ = terrainEnabled ? (b.base_z ?? (b.ground_z ?? 0) - 2.0) : 0;
    const roofZ = terrainEnabled ? (b.roof_z ?? (b.ground_z ?? 0) + b.height) : b.height;
    const extDepth = Math.max(1.5, roofZ - baseZ);

    let geo;
    try {
      geo = new THREE.ExtrudeGeometry(shape, {
        depth: extDepth,
        bevelEnabled: false,
        steps: 1,
      });
    } catch {
      continue;
    }

    // Extrude +Z yönünde uzar; rotateX(-PI/2) ile (x, y, z) -> (x, z, -y) olur (ENU -> Three.js!)
    geo.rotateX(-Math.PI / 2);
    if (baseZ !== 0) {
      geo.translate(0, baseZ, 0);
    }

    const nonIndexed = geo.index ? geo.toNonIndexed() : geo;
    const pos = nonIndexed.attributes.position;
    const colors = new Float32Array(pos.count * 3);
    const baseCol = getBuildingColor(b);
    const roofCol = baseCol.clone().offsetHSL(0, 0, 0.1);

    for (let v = 0; v < pos.count; v++) {
      const vy = pos.getY(v);
      const col = vy > roofZ - 0.4 ? roofCol : baseCol;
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

  // Yolları çiz (OSM highway — Balçova arazi eğimine tam oturan 3D şeritler)
  const roads = mapData.roads || [];
  const roadVerts = [];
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
      const nx = -(y2 - y1) / len;
      const ny = (x2 - x1) / len;
      const subSegs = Math.max(1, Math.ceil(len / 14.0));
      for (let s = 0; s < subSegs; s++) {
        const t0 = s / subSegs;
        const t1 = (s + 1) / subSegs;
        const ax = x1 + (x2 - x1) * t0;
        const ay = y1 + (y2 - y1) * t0;
        const bx = x1 + (x2 - x1) * t1;
        const by = y1 + (y2 - y1) * t1;

        const aLx = ax + nx * hw, aLy = ay + ny * hw;
        const aRx = ax - nx * hw, aRy = ay - ny * hw;
        const bLx = bx + nx * hw, bLy = by + ny * hw;
        const bRx = bx - nx * hw, bRy = by - ny * hw;

        const zAL = sampleTerrainZ(aLx, aLy) + 0.14;
        const zAR = sampleTerrainZ(aRx, aRy) + 0.14;
        const zBL = sampleTerrainZ(bLx, bLy) + 0.14;
        const zBR = sampleTerrainZ(bRx, bRy) + 0.14;

        roadVerts.push(
          aLx, zAL, -aLy, aRx, zAR, -aRy, bLx, zBL, -bLy,
          bLx, zBL, -bLy, aRx, zAR, -aRy, bRx, zBR, -bRy
        );
      }
    }
  }
  if (roadVerts.length > 0) {
    const roadGeo = new THREE.BufferGeometry();
    roadGeo.setAttribute("position", new THREE.Float32BufferAttribute(roadVerts, 3));
    roadGeo.computeVertexNormals();
    const roadMat = new THREE.MeshStandardMaterial({
      color: 0x1f2b3d,
      roughness: 0.92,
      metalness: 0.06,
      side: THREE.DoubleSide,
    });
    const roadMesh = new THREE.Mesh(roadGeo, roadMat);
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

    const baseZ = terrainEnabled ? (b.base_z ?? (b.ground_z ?? 0) - 2.0) : 0;
    const roofZ = terrainEnabled ? (b.roof_z ?? (b.ground_z ?? 0) + b.height) : b.height;
    const ext = new THREE.ExtrudeGeometry(shape, { depth: Math.max(1.5, roofZ - baseZ) + 0.4, bevelEnabled: false });
    ext.rotateX(-Math.PI / 2);
    if (baseZ !== 0) ext.translate(0, baseZ, 0);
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

const droppedPackagesGroup = new THREE.Group();
scene.add(droppedPackagesGroup);
let renderedDroppedCount = 0;

function syncDroppedPackages(engine) {
  const list = engine.droppedTargets || [];
  if (list.length < renderedDroppedCount) {
    disposeGroup(droppedPackagesGroup);
    renderedDroppedCount = 0;
  }
  while (renderedDroppedCount < list.length) {
    const d = list[renderedDroppedCount];
    const pkg = new THREE.Mesh(
      new THREE.BoxGeometry(2.4, 1.8, 2.4),
      new THREE.MeshStandardMaterial({ color: 0xf97316, emissive: 0xc2410c, emissiveIntensity: 0.35, roughness: 0.45 })
    );
    pkg.position.copy(enuToThree(d.x, d.y, d.z + 0.9));
    pkg.castShadow = true;
    droppedPackagesGroup.add(pkg);
    renderedDroppedCount++;
  }
}

const NODE_COLORS = {
  depot: 0x3b82f6,
  target: 0x38bdf8,
  charger: 0x22c55e,
  safe_land: 0xf97316,
};

function getNodeDisplayZ(n) {
  const gz = sampleTerrainZ(n.x, n.y);
  if (n.type === "depot" || n.type === "charger" || n.type === "safe_land") {
    return gz;
  }
  if (n.on_roof && n.roof_z !== undefined) {
    return terrainEnabled ? n.roof_z : Math.max(0, n.roof_z - (n.ground_z ?? 0));
  }
  return terrainEnabled ? (n.z ?? gz) : (n.flat_z !== undefined ? n.flat_z : (n.z ?? 0));
}

function getWpDisplayZ(wp) {
  const gz = sampleTerrainZ(wp.x, wp.y);
  if (wp.node_type === "depot" || wp.node_type === "charger" || wp.node_type === "safe_land") {
    return gz;
  }
  if (wp.on_roof && wp.roof_z !== undefined) {
    return terrainEnabled ? wp.roof_z : Math.max(0, wp.roof_z - (wp.ground_z ?? 0));
  }
  return terrainEnabled ? wp.z : (wp.flat_z !== undefined ? wp.flat_z : wp.z);
}

function renderKnownNodes(knownNodes) {
  markersGroup.clear();
  Object.entries(knownNodes || {}).forEach(([key, n]) => {
    const color = NODE_COLORS[n.type] || 0x94a3b8;
    const gz = sampleTerrainZ(n.x, n.y);
    const displayZ = getNodeDisplayZ(n);

    if (n.type === "target") {
      // Bina çatısına veya zemine tam oturan hedef temas noktası!
      const pos = enuToThree(n.x, n.y, displayZ + 0.4);
      const pad = new THREE.Mesh(
        new THREE.CylinderGeometry(4.6, 5.2, 0.5, 24),
        new THREE.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: 0.55 })
      );
      pad.position.copy(pos);
      markersGroup.add(pad);

      const halo = new THREE.Mesh(
        new THREE.TorusGeometry(6.2, 0.42, 10, 28),
        new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.72 })
      );
      halo.position.copy(enuToThree(n.x, n.y, displayZ + 0.55));
      halo.rotation.x = Math.PI / 2;
      markersGroup.add(halo);

      const roofTag = n.on_roof ? " [ROOF]" : "";
      const sp = makeLabelSprite(`${key}${roofTag} (${displayZ.toFixed(0)}m)`, "rgba(15,23,42,0.88)", "#38bdf8");
      sp.position.copy(enuToThree(n.x, n.y, displayZ + 11));
      markersGroup.add(sp);
    } else {
      // Yer pedi (Depot / Şarj / Acil İniş) — KESİNLİKLE GERÇEK ARAZİ YÜZEYİNE (gz) OTURUR!
      const pad = new THREE.Mesh(
        new THREE.CylinderGeometry(8.5, 9.5, 0.7, 28),
        new THREE.MeshStandardMaterial({ color, emissive: color, emissiveIntensity: 0.35 })
      );
      pad.position.copy(enuToThree(n.x, n.y, gz + 0.35));
      markersGroup.add(pad);

      const ring = new THREE.Mesh(
        new THREE.RingGeometry(10.5, 12.2, 32),
        new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.6, side: THREE.DoubleSide })
      );
      ring.rotation.x = -Math.PI / 2;
      ring.position.copy(enuToThree(n.x, n.y, gz + 0.2));
      markersGroup.add(ring);

      const borderHex = "#" + color.toString(16).padStart(6, "0");
      const kotStr = terrainEnabled && Math.abs(gz) > 0.5 ? ` (${gz >= 0 ? "+" : ""}${gz.toFixed(0)}m)` : "";
      const sp = makeLabelSprite(`${key}${kotStr}`, "rgba(15,23,42,0.9)", borderHex);
      sp.position.copy(enuToThree(n.x, n.y, gz + 12));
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

  // Optimal modda backend'in bina üstü güvenli flight_path profilini çiz
  const fp = !isNaive && terrainEnabled && currentMission?.flight_path?.length >= 2 ? currentMission.flight_path : null;
  const pts = fp
    ? fp.map((p) => enuToThree(p.x, p.y, p.z))
    : waypoints.map((wp) => enuToThree(wp.x, wp.y, getWpDisplayZ(wp)));
  const lineGeo = new THREE.BufferGeometry().setFromPoints(pts);
  const line = new THREE.Line(
    lineGeo,
    new THREE.LineDashedMaterial({ color: mainColor, dashSize: 6, gapSize: 4, transparent: true, opacity: 0.78 })
  );
  line.computeLineDistances();
  routeGroup.add(line);

  waypoints.forEach((wp) => {
    const dot = new THREE.Mesh(
      new THREE.SphereGeometry(1.8, 12, 12),
      new THREE.MeshBasicMaterial({ color: dotColor })
    );
    dot.position.copy(enuToThree(wp.x, wp.y, getWpDisplayZ(wp) + 0.6));
    routeGroup.add(dot);
  });

  if (showCompare && naiveWaypoints && naiveWaypoints.length >= 2) {
    const cmpColor = isNaive ? 0xa855f7 : 0xf43f5e;
    const cPts = naiveWaypoints.map((wp) => enuToThree(wp.x, wp.y, getWpDisplayZ(wp)));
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
  disposeGroup(droppedPackagesGroup);
  renderedDroppedCount = 0;
  updateBuildingHighlights(new Set());
  updateLidarVisuals(0, 0, 0, [], false);
  updatePlayButton();
  highlightActiveWp(0);
}

// =============================================================================
// 8. DOM Elemanları ve Kontroller
// =============================================================================
const leftPanel = document.getElementById("left-panel");
const btnToggleMenu = document.getElementById("btn-toggle-menu");
const optTelemetryPanel = document.getElementById("opt-telemetry-panel");
const rightPanel = document.getElementById("right-panel");
const rightPanelTitle = document.getElementById("right-panel-title");
const rightWpTitle = document.getElementById("right-wp-title");
const optWpListEl = document.getElementById("opt-wp-list");
const rightWpListEl = document.getElementById("right-wp-list");

const missionSelect = document.getElementById("mission-select");
const btnRandomMission = document.getElementById("btn-random-mission");
const btnModeRace = document.getElementById("btn-mode-race");
const btnModeOptimal = document.getElementById("btn-mode-optimal");
const btnModeNaive = document.getElementById("btn-mode-naive");
const wpListEl = document.getElementById("wp-list");
const chkAvoidance = document.getElementById("chk-avoidance");
const chkLidar = document.getElementById("chk-lidar");
const chkWind = document.getElementById("chk-wind");
const chkTerrain = document.getElementById("chk-terrain");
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

let menuCollapsed = false;
let lastOptWpSig = "";
let lastRightWpSig = "";

function setMenuCollapsed(collapsed) {
  menuCollapsed = Boolean(collapsed);
  if (leftPanel) leftPanel.classList.toggle("collapsed", menuCollapsed);
  if (btnToggleMenu) btnToggleMenu.textContent = menuCollapsed ? "⚙ ▾" : "▴";
  const showDualSides = menuCollapsed && routeMode === "race" && !liveConnected;
  if (optTelemetryPanel) optTelemetryPanel.classList.toggle("hidden", !showDualSides);
  if (rightPanel) {
    rightPanel.classList.toggle("naive-panel", !liveConnected && (routeMode === "naive" || showDualSides));
  }
  if (rightPanelTitle) {
    if (showDualSides || (!liveConnected && routeMode === "naive")) {
      rightPanelTitle.textContent = "🐌 Naive (Non-Optimal)";
      rightPanelTitle.style.color = "#fda4af";
    } else if (!liveConnected && routeMode === "optimal") {
      rightPanelTitle.textContent = "⚡ Optimal (MILP)";
      rightPanelTitle.style.color = "#5eead4";
    } else {
      rightPanelTitle.textContent = "Live Telemetry";
      rightPanelTitle.style.color = "#f8fafc";
    }
  }
  if (rightWpTitle) {
    rightWpTitle.textContent =
      showDualSides || (!liveConnected && routeMode === "naive")
        ? "Naive Waypoints (✓ Arrival Time)"
        : "Optimal Waypoints (✓ Arrival Time)";
  }
  lastOptWpSig = "";
  lastRightWpSig = "";
}

if (btnToggleMenu) {
  btnToggleMenu.addEventListener("click", () => setMenuCollapsed(!menuCollapsed));
}

function buildWpListDom(containerEl, waypoints, currentSeq, visitedMap, isNaive, finished) {
  if (!containerEl || !waypoints) return;
  containerEl.innerHTML = "";
  waypoints.forEach((wp) => {
    const row = document.createElement("div");
    const isVisited = visitedMap && visitedMap.has(wp.seq);
    const isCurrent = !finished && wp.seq === currentSeq;
    row.className =
      "wp-row" +
      (isVisited ? " visited" : "") +
      (isCurrent ? (isNaive ? " current naive-cur" : " current") : "");
    row.dataset.seq = wp.seq;
    const title = wp.label || wp.cmd_name;
    const rightText = isVisited
      ? `<span class="wp-time-badge">✓ ${visitedMap.get(wp.seq).toFixed(1)}s</span>`
      : `<span>${wp.alt.toFixed(0)}m${wp.hold_sec > 0 ? ` · ${wp.hold_sec}s` : ""}</span>`;
    row.innerHTML = `<span>${isVisited ? "✓ " : ""}#${wp.seq} ${title}</span>${rightText}`;
    containerEl.appendChild(row);
  });
}

function renderWpList() {
  const active = getActiveMissionView();
  if (!active) return;
  const eng = routeMode === "naive" ? naiveEngine : flightEngine;
  const st = routeMode === "naive" ? naiveState : droneState;
  buildWpListDom(wpListEl, active.waypoints, st.currentWp, eng.visitedWaypoints, routeMode === "naive", eng.finished);
  lastOptWpSig = "";
  lastRightWpSig = "";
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
  setMenuCollapsed(menuCollapsed);
}

function highlightActiveWp(seq) {
  wpListEl.querySelectorAll(".wp-row").forEach((el) => {
    el.classList.toggle("current", Number(el.dataset.seq) === seq);
  });
}

function updateMapStatsPill() {
  if (!campusMapData) return;
  const t = campusMapData.terrain;
  const demTag =
    terrainEnabled && t
      ? `Balçova DEM (${t.min_rel_z}m..+${t.max_rel_z}m)`
      : "Flat Ground";
  mapStatsPill.textContent = `${campusMapData.building_count} Buildings · ${campusMapData.road_count} Roads · ${demTag}`;
}

async function loadCampusMap() {
  try {
    const res = await fetch("/api/map/campus");
    const data = await res.json();
    campusMapData = data;
    flightEngine.setBuildings(data.buildings || []);
    naiveEngine.setBuildings(data.buildings || []);
    flightEngine.setTerrain(data.terrain || null);
    naiveEngine.setTerrain(data.terrain || null);
    flightEngine.terrainEnabled = terrainEnabled;
    naiveEngine.terrainEnabled = terrainEnabled;
    buildTerrainMeshAndGrid(chkDay.checked);
    updateCompassPositions();
    buildCampusGeometry(data);
    worldProps.build(data, flightEngine.index, sampleTerrainZ);
    updateMapStatsPill();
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
    setMenuCollapsed(true);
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
if (chkTerrain) {
  chkTerrain.addEventListener("change", () => {
    terrainEnabled = chkTerrain.checked;
    flightEngine.terrainEnabled = terrainEnabled;
    naiveEngine.terrainEnabled = terrainEnabled;
    buildTerrainMeshAndGrid(chkDay.checked);
    updateCompassPositions();
    if (campusMapData) {
      buildCampusGeometry(campusMapData);
      worldProps.build(campusMapData, flightEngine.index, sampleTerrainZ);
      updateMapStatsPill();
    }
    if (currentMission) {
      renderKnownNodes(currentMission.known_nodes);
      applyRouteModeUI();
    }
    setStatus(terrainEnabled ? "Balçova EU-DEM 3D Terrain Slope ENABLED." : "Flat ground mode enabled.");
  });
}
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
  if (playing) setMenuCollapsed(true);
  updatePlayButton();
});

btnReset.addEventListener("click", () => {
  resetSim();
  setMenuCollapsed(false);
});
speedSelect.addEventListener("change", () => {
  speedMult = Number(speedSelect.value);
});
btnClearTrail.addEventListener("click", () => clearTrail());

// Kamera Modları
const camButtons = {
  orbit: document.getElementById("cam-orbit"),
  follow: document.getElementById("cam-follow"),
  "follow-opt": document.getElementById("cam-follow-opt"),
  "follow-naive": document.getElementById("cam-follow-naive"),
  fpv: document.getElementById("cam-fpv"),
  top: document.getElementById("cam-top"),
};
Object.entries(camButtons).forEach(([mode, btn]) => {
  if (!btn) return;
  btn.addEventListener("click", () => {
    cameraMode = mode;
    Object.values(camButtons).forEach((b) => b && b.classList.remove("active-cam"));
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
const mTerrain = document.getElementById("m-terrain");
const rightTime = document.getElementById("right-time");
const mObsDist = document.getElementById("m-obs-dist");
const mObsAvoided = document.getElementById("m-obs-avoided");
const mObsColl = document.getElementById("m-obs-coll");
const mRightEng = document.getElementById("m-right-eng");
const mESave = document.getElementById("m-e-save");

// Sol Optimal Panel Elemanları
const optTime = document.getElementById("opt-time");
const optArmBadge = document.getElementById("opt-arm-badge");
const optMode = document.getElementById("opt-mode");
const optWp = document.getElementById("opt-wp");
const optAlt = document.getElementById("opt-alt");
const optSpd = document.getElementById("opt-spd");
const optBat = document.getElementById("opt-bat");
const optVolt = document.getElementById("opt-volt");
const optYaw = document.getElementById("opt-yaw");
const optAtt = document.getElementById("opt-att");
const optObsDist = document.getElementById("opt-obs-dist");
const optObsAvoided = document.getElementById("opt-obs-avoided");
const optObsColl = document.getElementById("opt-obs-coll");
const optEng = document.getElementById("opt-eng");
const optXyz = document.getElementById("opt-xyz");
const optTerrain = document.getElementById("opt-terrain");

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
  TOUCHDOWN: "DESCENDING TO ROOFTOP / TARGET SURFACE ▼",
  "DROPPING PKG": "TOUCHDOWN · DROPPING PAYLOAD ON ROOFTOP 📦",
  CHARGING: "RECHARGING BATTERY ON GROUND PAD ⚡",
  LANDING: "LANDING DESCENT",
  "LOW BATT FAILSAFE": "LOW BATTERY FAILSAFE · DIVERTING TO SAFE PAD ⚠",
  "EMERGENCY LANDED": "EMERGENCY LANDING COMPLETE · MOTORS DISARMED",
  "BATTERY DEPLETED": "BATTERY 0% · EMERGENCY TOUCHDOWN & CUTOFF ⛔",
  "MISSION COMPLETE": "MISSION COMPLETED SUCCESSFULLY ✓",
};

function updateHud() {
  const dualSplit = menuCollapsed && routeMode === "race" && !liveConnected;
  const rightShowsNaive = dualSplit || (!liveConnected && routeMode === "naive");

  // 1) Sol Panel: Optimal (MILP) Tam Telemetri & Waypoint Tik/Süre
  const optMission = getOptimalMissionView();
  const optTotalWp = optMission ? optMission.waypoints.length - 1 : 0;
  if (optMode) {
    const optElapsed = flightEngine.finishTime !== null ? flightEngine.finishTime : flightEngine.simTime;
    if (optTime) optTime.textContent = `${optElapsed.toFixed(1)}s`;
    if (optArmBadge) {
      optArmBadge.textContent = droneState.armed ? "ARMED" : "DISARMED";
      optArmBadge.className = "badge " + (droneState.armed ? "armed" : "");
    }
    optMode.textContent = droneState.charging ? "CHARGING ⚡" : droneState.mode;
    optMode.style.color = droneState.charging ? "#4ade80" : "#f8fafc";
    optWp.textContent = `${droneState.currentWp} / ${optTotalWp}`;
    optAlt.textContent = `${droneState.alt.toFixed(1)} m`;
    optSpd.textContent = `${droneState.speed.toFixed(1)} m/s`;
    optBat.textContent = `${droneState.battery}%`;
    optBat.style.color = droneState.battery <= 20 ? "#f87171" : droneState.battery <= 45 ? "#fbbf24" : "#4ade80";
    optVolt.textContent = droneState.charging
      ? `⚡ ${droneState.chargingStation || "CS"}`
      : `${droneState.voltage.toFixed(1)} V`;
    const optYawDeg = ((radToDeg(droneState.yaw) % 360) + 360) % 360;
    optYaw.textContent = `${optYawDeg.toFixed(0)}°`;
    optAtt.textContent = `R:${radToDeg(droneState.roll).toFixed(0)}° P:${radToDeg(droneState.pitch).toFixed(0)}°`;
    if (Number.isFinite(flightEngine.nearestObstacleDist) && flightEngine.nearestObstacleDist < 75) {
      optObsDist.textContent = `${Math.max(0, flightEngine.nearestObstacleDist).toFixed(1)} m (H:${flightEngine.nearestObstacleHeight.toFixed(0)}m)`;
      optObsDist.style.color = flightEngine.nearestObstacleDist < 16 ? "#f87171" : flightEngine.nearestObstacleDist < 32 ? "#fbbf24" : "#e2e8f0";
    } else {
      optObsDist.textContent = "Clear (>75m)";
      optObsDist.style.color = "#4ade80";
    }
    optObsAvoided.textContent = String(flightEngine.avoidedBuildingIds.size);
    optObsColl.textContent = String(flightEngine.collisionCount);
    optObsColl.style.color = flightEngine.collisionCount > 0 ? "#ef4444" : "#22c55e";
    optEng.textContent = `${flightEngine.actualEnergyUsed.toFixed(1)} u`;
    optXyz.textContent = `X: ${droneState.x.toFixed(1)}m  Y: ${droneState.y.toFixed(1)}m  Z: ${droneState.z.toFixed(1)}m`;
    const optGz = sampleTerrainZ(droneState.x, droneState.y);
    const originAmsl = campusMapData?.terrain?.origin_amsl ?? 72.1;
    optTerrain.textContent = `Elev: ${(originAmsl + optGz).toFixed(1)} m AMSL · Slope: ${getTerrainSlopePct(droneState.x, droneState.y).toFixed(1)}%`;

    const optSig = `${droneState.currentWp}|${flightEngine.visitedWaypoints.size}|${flightEngine.finished}`;
    if (optMission && optSig !== lastOptWpSig) {
      lastOptWpSig = optSig;
      buildWpListDom(optWpListEl, optMission.waypoints, droneState.currentWp, flightEngine.visitedWaypoints, false, flightEngine.finished);
    }
  }

  // 2) Sağ Panel: Dual Race'te Naive, tekli modda aktif drone
  const rightState = rightShowsNaive ? naiveState : droneState;
  const rightEng = rightShowsNaive ? naiveEngine : flightEngine;
  const rightMission = rightShowsNaive ? getNaiveMissionView() : optMission;
  const totalWp = rightMission ? rightMission.waypoints.length - 1 : 0;

  if (rightTime) {
    const rElapsed = rightEng.finishTime !== null ? rightEng.finishTime : rightEng.simTime;
    rightTime.textContent = `${rElapsed.toFixed(1)}s`;
  }
  mMode.textContent = rightState.charging ? "CHARGING ⚡" : rightState.mode;
  mMode.style.color = rightState.charging ? "#4ade80" : "#f8fafc";
  mWp.textContent = `${rightState.currentWp} / ${totalWp}`;
  mAlt.textContent = `${rightState.alt.toFixed(1)} m`;
  mSpd.textContent = `${rightState.speed.toFixed(1)} m/s`;
  mBat.textContent = `${rightState.battery}%`;
  mBat.style.color = rightState.battery <= 20 ? "#f87171" : rightState.battery <= 45 ? "#fbbf24" : "#4ade80";
  mVolt.textContent = rightState.charging
    ? `⚡ Charging: ${rightState.chargingStation || "CS"}`
    : `${rightState.voltage.toFixed(1)} V`;

  const yawDeg = ((radToDeg(rightState.yaw) % 360) + 360) % 360;
  mYaw.textContent = `${yawDeg.toFixed(0)}°`;
  mAtt.textContent = `R:${radToDeg(rightState.roll).toFixed(0)}° P:${radToDeg(rightState.pitch).toFixed(0)}°`;
  mXyz.textContent = `X: ${rightState.x.toFixed(1)}m  Y: ${rightState.y.toFixed(1)}m  Z: ${rightState.z.toFixed(1)}m`;
  mGps.textContent = `${rightState.lat.toFixed(6)}, ${rightState.lon.toFixed(6)}`;
  if (mTerrain) {
    const gz = sampleTerrainZ(rightState.x, rightState.y);
    const originAmsl = campusMapData?.terrain?.origin_amsl ?? 72.1;
    const amsl = originAmsl + gz;
    const slope = getTerrainSlopePct(rightState.x, rightState.y);
    mTerrain.textContent = `Elev: ${amsl.toFixed(1)} m AMSL · Slope: ${slope.toFixed(1)}%`;
  }

  armBadge.textContent = rightState.armed ? "ARMED" : "DISARMED";
  armBadge.className = "badge " + (rightState.armed ? "armed" : "");

  // Sağ paneldeki Waypoint tik/süre listesi + Sol ayar panelindeki liste
  const rightSig = `${rightShowsNaive}|${rightState.currentWp}|${rightEng.visitedWaypoints.size}|${rightEng.finished}`;
  if (rightMission && rightSig !== lastRightWpSig) {
    lastRightWpSig = rightSig;
    buildWpListDom(rightWpListEl, rightMission.waypoints, rightState.currentWp, rightEng.visitedWaypoints, rightShowsNaive, rightEng.finished);
    if (!menuCollapsed) {
      const setupEng = routeMode === "naive" ? naiveEngine : flightEngine;
      const setupSt = routeMode === "naive" ? naiveState : droneState;
      const setupMission = getActiveMissionView();
      if (setupMission) {
        buildWpListDom(wpListEl, setupMission.waypoints, setupSt.currentWp, setupEng.visitedWaypoints, routeMode === "naive", setupEng.finished);
      }
    }
  }

  // Manevra banner (odağı koru)
  const focusEng = routeMode === "naive" ? naiveEngine : flightEngine;
  const man = focusEng.maneuver || "IDLE";
  maneuverText.textContent = MANEUVER_LABELS[man] || man;
  const isDanger = man === "BATTERY DEPLETED" || man === "LOW BATT FAILSAFE" || man === "EMERGENCY LANDED";
  const isAvoiding = !isDanger && (man.includes("CLIMB") || man.includes("DODGE") || man.includes("CLEARING"));
  maneuverBanner.classList.toggle("danger", isDanger);
  maneuverBanner.classList.toggle("avoiding", isAvoiding);
  maneuverBanner.classList.toggle("charging", man === "CHARGING");

  // Sağ Panel Engel & Enerji metrikleri
  if (Number.isFinite(rightEng.nearestObstacleDist) && rightEng.nearestObstacleDist < 75) {
    mObsDist.textContent = `${Math.max(0, rightEng.nearestObstacleDist).toFixed(1)} m (H:${rightEng.nearestObstacleHeight.toFixed(0)}m)`;
    mObsDist.style.color = rightEng.nearestObstacleDist < 16 ? "#f87171" : rightEng.nearestObstacleDist < 32 ? "#fbbf24" : "#e2e8f0";
  } else {
    mObsDist.textContent = "Clear (>75m)";
    mObsDist.style.color = "#4ade80";
  }
  mObsAvoided.textContent = String(rightEng.avoidedBuildingIds.size);
  mObsColl.textContent = String(rightEng.collisionCount);
  mObsColl.style.color = rightEng.collisionCount > 0 ? "#ef4444" : "#22c55e";
  if (mRightEng) {
    mRightEng.textContent = `${rightEng.actualEnergyUsed.toFixed(1)} u`;
    mRightEng.style.color = rightShowsNaive ? "#fda4af" : "#2dd4bf";
  }

  const cmp = currentMission?.comparison;
  if (mESave) {
    mESave.textContent = cmp
      ? cmp.savings_pct > 0
        ? `MILP: -${cmp.savings_pct.toFixed(1)}% energy`
        : cmp.naive_feasible === false
        ? "MILP: Feasible w/ CS ✓"
        : "MILP: 0%"
      : "MILP: -";
  }
}

function updateRigTransform(rig, st, eng, dt) {
  const pos = enuToThree(st.x, st.y, st.z);
  rig.group.position.copy(pos);
  rig.bodyGroup.rotation.order = "YXZ";
  rig.bodyGroup.rotation.y = -st.yaw;
  rig.bodyGroup.rotation.x = st.pitch;
  rig.bodyGroup.rotation.z = -st.roll;

  const gz = sampleTerrainZ(st.x, st.y);
  const motorsCutoff =
    !st.armed ||
    eng.batteryDepleted ||
    st.mode === "BATT_EMPTY" ||
    st.mode === "EMERG_LAND" ||
    st.mode === "COMPLETE" ||
    st.mode === "STANDBY";
  const spinSpeed = motorsCutoff ? 0 : 28 + Math.max(0, eng.vz) * 2.2;
  if (spinSpeed > 0) {
    rig.rotors.forEach((r, idx) => {
      r.rotation.y += (idx % 2 === 0 ? 1 : -1) * spinSpeed * dt;
    });
  }

  rig.altGeo.setFromPoints([pos, new THREE.Vector3(pos.x, gz + 0.15, pos.z)]);
  rig.altLine.computeLineDistances();
  rig.groundRing.position.set(pos.x, gz + 0.15, pos.z);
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

  // Bırakılan paketleri 3D sahnede senkronize et
  syncDroppedPackages(routeMode === "naive" ? naiveEngine : flightEngine);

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
  if (cameraMode === "follow-opt" || cameraMode === "follow-naive") {
    const tState = cameraMode === "follow-naive" ? naiveState : droneState;
    const tPos = cameraMode === "follow-naive" ? naivePos : optPos;
    const backX = -Math.sin(tState.yaw) * 44;
    const backZ = Math.cos(tState.yaw) * 44;
    const camX = tPos.x + backX;
    const camZ = tPos.z + backZ;
    const camGround = sampleTerrainZ(camX, -camZ);
    const camHeight = Math.max(camGround + 16, tPos.y + 22);
    const desiredCam = new THREE.Vector3(camX, camHeight, camZ);
    smoothCamPos.lerp(desiredCam, 1 - Math.exp(-4.5 * dt));
    smoothLookAt.lerp(new THREE.Vector3(tPos.x, tPos.y + 2, tPos.z), 1 - Math.exp(-6.0 * dt));
    camera.position.copy(smoothCamPos);
    controls.target.copy(smoothLookAt);
  } else if (cameraMode === "follow") {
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

// Başlangıç (önce harita & Balçova DEM, sonra görevler!)
(async () => {
  await loadCampusMap();
  await loadMissionsList();
  connectWebSocket();
  animate();
})();
