/**
 * Yer altı metro istasyonlarının yüzeydeki parçaları (Çağdaş İstasyonu, Balçova)
 *
 * Konum ve ölçüler OSM'den gelir (osm_map.py -> metro_stations). Görünüm gerçek girişe göredir:
 * beyaz germe membran kanopi, girişte büyük kemer, merdiven + yürüyen merdiven, mavi istasyon
 * tabelası, "M" totemi, cam asansör kabinleri ve istasyonun üstündeki park.
 * Parkın yolları ve yeşil adaları uydu görüntüsünden; bank / çalı yerleşimi temsilidir.
 */

import * as THREE from "three";

const MAX_WELLS = 4;
const WELL_START = 1.2;   // merdivenin girişten itibaren başladığı mesafe (m)
const WELL_HALF_W = 2.0;  // merdiven boşluğunun yarı genişliği (m)
const WELL_DEPTH = 6.2;

const cutoutUniforms = {
  uWellCount: { value: 0 },
  uWellRect: { value: Array.from({ length: MAX_WELLS }, () => new THREE.Vector4()) }, // cx, cy, yarı boy, yarı en (ENU)
  uWellDir: { value: Array.from({ length: MAX_WELLS }, () => new THREE.Vector2(1, 0)) },
};

/** Kanopinin yerel ekseni: s = girişten içeri, t = yana (ENU metre). */
function canopyFrame(c) {
  const [ex, ey] = c.entrance;
  const xs = c.polygon.map((p) => p[0]);
  const ys = c.polygon.map((p) => p[1]);
  const cx = (Math.min(...xs) + Math.max(...xs)) / 2;
  const cy = (Math.min(...ys) + Math.max(...ys)) / 2;
  const len = Math.hypot(cx - ex, cy - ey) || 1;
  const dx = (cx - ex) / len;
  const dy = (cy - ey) / len;
  let L = 0;
  let halfW = 0;
  for (const [x, y] of c.polygon) {
    L = Math.max(L, (x - ex) * dx + (y - ey) * dy);
    halfW = Math.max(halfW, Math.abs(-(x - ex) * dy + (y - ey) * dx));
  }
  return { ex, ey, dx, dy, L, halfW };
}

export function setMetroCutouts(stations) {
  let n = 0;
  for (const st of stations) {
    for (const c of st.canopies) {
      if (n >= MAX_WELLS) break;
      const f = canopyFrame(c);
      const mid = (WELL_START + f.L) / 2;
      cutoutUniforms.uWellRect.value[n].set(
        f.ex + f.dx * mid, f.ey + f.dy * mid, (f.L - WELL_START) / 2, WELL_HALF_W
      );
      cutoutUniforms.uWellDir.value[n].set(f.dx, f.dy);
      n++;
    }
  }
  cutoutUniforms.uWellCount.value = n;
}

/** Zemin malzemesinde merdiven boşluklarına denk gelen pikselleri atar. */
export function applyMetroCutouts(mat) {
  mat.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, cutoutUniforms);
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying vec2 vWellEnu;")
      .replace(
        "#include <project_vertex>",
        `#include <project_vertex>
        vec4 wellWorld = modelMatrix * vec4(transformed, 1.0);
        vWellEnu = vec2(wellWorld.x, -wellWorld.z);`
      );
    shader.fragmentShader = shader.fragmentShader
      .replace(
        "#include <common>",
        `#include <common>
        varying vec2 vWellEnu;
        uniform int uWellCount;
        uniform vec4 uWellRect[${MAX_WELLS}];
        uniform vec2 uWellDir[${MAX_WELLS}];`
      )
      .replace(
        "#include <clipping_planes_fragment>",
        `#include <clipping_planes_fragment>
        for (int i = 0; i < ${MAX_WELLS}; i++) {
          if (i >= uWellCount) break;
          vec2 d = vWellEnu - uWellRect[i].xy;
          if (abs(dot(d, uWellDir[i])) < uWellRect[i].z &&
              abs(dot(d, vec2(-uWellDir[i].y, uWellDir[i].x))) < uWellRect[i].w) discard;
        }`
      );
  };
  mat.customProgramCacheKey = () => "metro-cutout";
  return mat;
}

// Park zemini gece, çevredeki arazi gibi koyulaşır
const GROUND_COLORS = { ground: [0x56647a, 0xffffff] };
let groundMats = null;
let isDayTheme = false;

export function setMetroTheme(isDay) {
  isDayTheme = isDay;
  if (!groundMats) return;
  for (const key of Object.keys(GROUND_COLORS)) groundMats[key].color.setHex(GROUND_COLORS[key][isDay ? 1 : 0]);
}

function signTexture(w, h, draw) {
  const canvas = document.createElement("canvas");
  canvas.width = w;
  canvas.height = h;
  draw(canvas.getContext("2d"), w, h);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 4;
  return tex;
}

function stationSignTexture(name, opened) {
  return signTexture(1024, 256, (g, w, h) => {
    g.fillStyle = "#1e3a9a";
    g.fillRect(0, 0, w, h);
    g.fillStyle = "#ffffff";
    g.textAlign = "center";
    g.textBaseline = "middle";
    g.font = "bold 92px Segoe UI, sans-serif";
    g.fillText(`${name.toLocaleUpperCase("tr")} İSTASYONU`, w / 2, h * 0.38, w * 0.92);
    g.font = "56px Segoe UI, sans-serif";
    g.fillText(opened, w / 2, h * 0.78);
  });
}

function metroCubeTexture() {
  return signTexture(128, 128, (g, w, h) => {
    g.fillStyle = "#1e3a9a";
    g.fillRect(0, 0, w, h);
    g.fillStyle = "#ffffff";
    g.textAlign = "center";
    g.textBaseline = "middle";
    g.font = "bold 92px Segoe UI, sans-serif";
    g.fillText("M", w / 2, h / 2 + 6);
  });
}

function createMaterials() {
  const std = (color, roughness, metalness, extra = {}) =>
    new THREE.MeshStandardMaterial({ color, roughness, metalness, ...extra });
  return {
    membrane: std(0xf6f1e4, 0.7, 0.0, { side: THREE.DoubleSide, emissive: 0xf6f1e4, emissiveIntensity: 0.14 }),
    whiteSteel: std(0xf1f5f9, 0.45, 0.25),
    steel: std(0xb6bec8, 0.3, 0.75),
    stone: std(0xc9c7c1, 0.88, 0.02),
    step: std(0xa9a8a3, 0.9, 0.02, { emissive: 0xa9a8a3, emissiveIntensity: 0.08 }),
    escalator: std(0x3b424c, 0.5, 0.6),
    dark: new THREE.MeshBasicMaterial({ color: 0x0b1018 }),
    glass: std(0x9cc7dd, 0.1, 0.2, { transparent: true, opacity: 0.42, depthWrite: false }),
    blue: std(0x1e3a9a, 0.5, 0.1, { emissive: 0x1e3a9a, emissiveIntensity: 0.35 }),
    wood: std(0x9a6a3f, 0.8, 0.0),
    shrub: std(0x3f7d3a, 0.9, 0.0),
    ground: applyMetroCutouts(std(0xffffff, 0.94, 0.0, { polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -4 })),
  };
}

/** Araziyi izleyen dörtgen yüzey: köşeler ENU [sw, se, ne, nw]. */
function drapedQuad(corners, lift, sampleZ, mat, step = 3) {
  const [a, b, c, d] = corners;
  const nu = Math.max(1, Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / step));
  const nv = Math.max(1, Math.ceil(Math.hypot(d[0] - a[0], d[1] - a[1]) / step));
  const pos = [];
  const idx = [];
  for (let j = 0; j <= nv; j++) {
    for (let i = 0; i <= nu; i++) {
      const u = i / nu;
      const v = j / nv;
      const x = (a[0] * (1 - u) + b[0] * u) * (1 - v) + (d[0] * (1 - u) + c[0] * u) * v;
      const y = (a[1] * (1 - u) + b[1] * u) * (1 - v) + (d[1] * (1 - u) + c[1] * u) * v;
      pos.push(x, sampleZ(x, y) + lift, -y);
      if (i < nu && j < nv) {
        const k = j * (nu + 1) + i;
        idx.push(k, k + 1, k + nu + 1, k + 1, k + nu + 2, k + nu + 1);
      }
    }
  }
  const geo = new THREE.BufferGeometry();
  geo.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  geo.setIndex(idx);
  geo.computeVertexNormals();
  const mesh = new THREE.Mesh(geo, mat);
  mesh.receiveShadow = true;
  return mesh;
}

function addBox(parent, mat, sx, sy, sz, x, y, z, shadow = true) {
  const m = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), mat);
  m.position.set(x, y, z);
  m.castShadow = shadow;
  m.receiveShadow = true;
  parent.add(m);
  return m;
}

/** İki nokta arasında boru (korkuluk, direk, küpeşte). */
function addBar(parent, mat, p, q, r) {
  const a = new THREE.Vector3(...p);
  const b = new THREE.Vector3(...q);
  const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, a.distanceTo(b), 8), mat);
  m.position.copy(a).lerp(b, 0.5);
  m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), b.clone().sub(a).normalize());
  m.castShadow = true;
  parent.add(m);
}

function buildTotem(mats, cubeTex, signTex) {
  const g = new THREE.Group();
  addBar(g, mats.steel, [0, 0, 0], [0, 5.6, 0], 0.09);
  const cube = new THREE.Mesh(
    new THREE.BoxGeometry(1.05, 1.05, 1.05),
    new THREE.MeshStandardMaterial({ map: cubeTex, emissive: 0xffffff, emissiveMap: cubeTex, emissiveIntensity: 0.4, roughness: 0.5 })
  );
  cube.position.y = 6.2;
  cube.rotation.set(0.25, Math.PI / 4, 0.25);
  cube.castShadow = true;
  g.add(cube);
  const sign = new THREE.Mesh(
    new THREE.BoxGeometry(2.2, 0.55, 0.1),
    new THREE.MeshStandardMaterial({ map: signTex, emissive: 0xffffff, emissiveMap: signTex, emissiveIntensity: 0.4, roughness: 0.5 })
  );
  sign.position.set(1.2, 4.7, 0); // direğin yanında: yazı iki yönden de okunur
  g.add(sign);
  addBox(g, mats.blue, 1.0, 0.7, 0.1, 0.6, 3.9, 0);
  return g;
}

/** Yerel eksenler: +x = girişten içeri (s), y = yukarı, z = yana. */
function buildEntrance(L, halfW, mats, signTex) {
  const g = new THREE.Group();
  const wellLen = L - WELL_START;
  const slope = WELL_DEPTH / (wellLen - 0.8);
  const floorY = (s) => -Math.min(WELL_DEPTH, Math.max(0, (s - WELL_START) * slope));

  // Taş kaplı yan duvarlar (yer altından 1 m parapete kadar) ve arka duvar
  const wallH = WELL_DEPTH + 1.4;
  for (const side of [-1, 1]) {
    addBox(g, mats.stone, wellLen + 0.3, wallH, 0.3, WELL_START + wellLen / 2, 1.0 - wallH / 2, side * (WELL_HALF_W + 0.15));
  }
  addBox(g, mats.stone, 0.3, wallH, WELL_HALF_W * 2 + 0.6, L + 0.15, 1.0 - wallH / 2, 0);

  // Arka duvardaki istasyon geçidi (karanlık açıklık) ve üstündeki mavi tabela
  addBox(g, mats.dark, 0.06, 3.0, WELL_HALF_W * 2, L - 0.04, -WELL_DEPTH + 1.5, 0, false);
  const sign = new THREE.Mesh(
    new THREE.PlaneGeometry(WELL_HALF_W * 2, 1.0),
    new THREE.MeshStandardMaterial({ map: signTex, emissive: 0xffffff, emissiveMap: signTex, emissiveIntensity: 0.45, roughness: 0.5 })
  );
  sign.position.set(L - 0.08, -WELL_DEPTH + 3.55, 0);
  sign.rotation.y = -Math.PI / 2;
  g.add(sign);

  // Merdiven (sol) ve yürüyen merdiven (sağ)
  const nSteps = Math.round(WELL_DEPTH / 0.17);
  const run = (wellLen - 0.8) / nSteps;
  const steps = new THREE.InstancedMesh(new THREE.BoxGeometry(run, 0.5, 2.2), mats.step, nSteps);
  const treads = new THREE.InstancedMesh(new THREE.BoxGeometry(run * 0.92, 0.5, 1.0), mats.escalator, nSteps);
  const m4 = new THREE.Matrix4();
  for (let i = 0; i < nSteps; i++) {
    const s = WELL_START + run * (i + 0.5);
    const y = -(i + 1) * (WELL_DEPTH / nSteps) - 0.25;
    steps.setMatrixAt(i, m4.makeTranslation(s, y, -0.9));
    treads.setMatrixAt(i, m4.makeTranslation(s, y, 1.15));
  }
  steps.receiveShadow = true;
  treads.receiveShadow = true;
  g.add(steps, treads);
  addBox(g, mats.step, 1.2, 0.3, WELL_HALF_W * 2, L - 0.5, -WELL_DEPTH - 0.15, 0, false);

  const s0 = WELL_START - 0.5;
  const s1 = L - 0.8;
  for (const z of [0.42, 1.85]) { // yürüyen merdiven korkulukları
    const from = new THREE.Vector3(s0, 0.45, z);
    const to = new THREE.Vector3(s1, floorY(s1) + 0.45, z);
    const panel = new THREE.Mesh(new THREE.BoxGeometry(from.distanceTo(to), 0.95, 0.16), mats.steel);
    panel.position.copy(from).lerp(to, 0.5);
    panel.rotation.z = Math.atan2(to.y - from.y, to.x - from.x);
    g.add(panel);
  }
  addBar(g, mats.steel, [s0, 0.95, -1.85], [s1, floorY(s1) + 0.95, -1.85], 0.04); // küpeşte

  // Parapet üstü beyaz korkuluk
  for (const side of [-1, 1]) {
    const z = side * (WELL_HALF_W + 0.15);
    for (const y of [1.35, 1.75]) addBar(g, mats.whiteSteel, [WELL_START, y, z], [L, y, z], 0.03);
    for (let s = WELL_START; s <= L; s += 1.1) addBar(g, mats.whiteSteel, [s, 1.0, z], [s, 1.75, z], 0.025);
  }

  // Germe membran: girişte yüksek kemer, içeri doğru alçalan eyer formu
  const edgeY = (u) => 2.7 - 0.25 * u + 0.3 * Math.sin(Math.PI * u);
  const crown = (u) => 0.75 + 1.75 * Math.pow(1 - u, 1.5);
  const NU = 20;
  const NV = 12;
  const pos = [];
  const idx = [];
  for (let i = 0; i <= NU; i++) {
    const u = i / NU;
    for (let j = 0; j <= NV; j++) {
      const v = (j / NV) * 2 - 1;
      const pinch = 1 - 0.1 * Math.sin(Math.PI * u); // kenarlar gergi halatlarında içe çekilir
      pos.push(u * L, edgeY(u) + crown(u) * (1 - v * v), v * halfW * pinch);
      if (i < NU && j < NV) {
        const k = i * (NV + 1) + j;
        idx.push(k, k + 1, k + NV + 1, k + 1, k + NV + 2, k + NV + 1);
      }
    }
  }
  const memGeo = new THREE.BufferGeometry();
  memGeo.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  memGeo.setIndex(idx);
  memGeo.computeVertexNormals();
  const membrane = new THREE.Mesh(memGeo, mats.membrane);
  membrane.castShadow = true;
  g.add(membrane);

  // Girişteki büyük beyaz kemer
  const hoopPts = [];
  for (let k = 0; k <= 28; k++) {
    const a = Math.PI * (k / 28);
    hoopPts.push(new THREE.Vector3(0.9 - 0.9 * Math.sin(a), 5.3 * Math.sin(a), Math.cos(a) * (halfW + 0.05)));
  }
  const hoop = new THREE.Mesh(
    new THREE.TubeGeometry(new THREE.CatmullRomCurve3(hoopPts), 48, 0.13, 8), mats.whiteSteel
  );
  hoop.castShadow = true;
  g.add(hoop);

  // Yan direkler
  for (const u of [0.3, 0.53, 0.76, 0.99]) {
    const pinch = 1 - 0.1 * Math.sin(Math.PI * u);
    for (const side of [-1, 1]) {
      addBar(g, mats.whiteSteel, [u * L, 0.9, side * (WELL_HALF_W + 0.15)], [u * L, edgeY(u), side * halfW * pinch], 0.06);
    }
  }
  return g;
}

function buildElevator(poly, sampleZ, mats) {
  const xs = poly.map((p) => p[0]);
  const ys = poly.map((p) => p[1]);
  const cx = (Math.min(...xs) + Math.max(...xs)) / 2;
  const cy = (Math.min(...ys) + Math.max(...ys)) / 2;
  const w = Math.hypot(poly[1][0] - poly[0][0], poly[1][1] - poly[0][1]);
  const d = Math.hypot(poly[2][0] - poly[1][0], poly[2][1] - poly[1][1]);
  const g = new THREE.Group();
  addBox(g, mats.stone, w, 0.5, d, 0, -0.1, 0);
  addBox(g, mats.glass, w - 0.12, 2.7, d - 0.12, 0, 1.5, 0, false);
  addBox(g, mats.steel, w * 0.55, 2.1, d * 0.5, 0, 1.2, 0);
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) addBox(g, mats.steel, 0.12, 2.8, 0.12, sx * (w / 2 - 0.06), 1.5, sz * (d / 2 - 0.06));
  }
  addBox(g, mats.steel, w + 0.3, 0.18, d + 0.3, 0, 2.98, 0);
  addBox(g, mats.blue, w * 0.8, 0.35, 0.08, 0, 2.65, d / 2 + 0.02);
  g.position.set(cx, sampleZ(cx, cy), -cy);
  g.rotation.y = Math.atan2(poly[1][1] - poly[0][1], poly[1][0] - poly[0][0]);
  return g;
}

// Parkın gerçek yeşil adaları (uydu görüntüsünden, ENU metre). Aralarda kalan her yer taş döşeli.
const PARK_ISLANDS = {
  Çağdaş: [
    [[18.5, 693.2], [22.9, 693.2], [42.3, 671.7], [41.9, 669.2], [19.1, 668.7], [17.8, 672.3]],
    [[27.6, 694.3], [45.2, 694.3], [45.2, 677.2], [43.2, 676.4], [27.9, 690.4]],
    [[47.4, 694.3], [63.5, 696.5], [68.4, 690.4], [48.9, 677.2], [47.4, 678.9]],
    [[49.2, 675.6], [66.8, 686.0], [78.1, 684.4], [78.1, 656.3], [76.1, 654.7], [55.3, 661.3]],
    [[17.8, 666.2], [31.2, 666.2], [20.2, 644.2], [17.5, 644.8]],
    [[28.4, 649.2], [30.4, 647.0], [30.4, 637.1], [27.9, 635.7], [21.1, 637.6]],
    [[38.6, 657.4], [43.4, 655.8], [43.4, 636.0], [38.6, 635.7]],
    [[57.5, 652.7], [70.1, 651.4], [70.4, 636.0], [49.2, 635.7], [48.9, 640.4]],
    [[75.5, 640.0], [85.1, 640.0], [85.1, 637.3], [75.5, 637.3]],
  ],
};

function parkTexture(st, box) {
  const [x0, y0, w, h] = box;
  return signTexture(1024, 1024, (g, W, H) => {
    const X = (x) => ((x - x0) / w) * W;
    const Y = (y) => H - ((y - y0) / h) * H;
    g.fillStyle = "#d3cab8";
    g.fillRect(0, 0, W, H);
    g.strokeStyle = "rgba(120,110,95,0.22)"; // taş derzleri
    g.lineWidth = 1;
    g.beginPath();
    for (let k = 0; k < W; k += 22) {
      g.moveTo(k, 0); g.lineTo(k, H);
      g.moveTo(0, k); g.lineTo(W, k);
    }
    g.stroke();
    for (const isl of PARK_ISLANDS[st.name] || []) {
      g.beginPath();
      isl.forEach(([x, y], i) => (i ? g.lineTo(X(x), Y(y)) : g.moveTo(X(x), Y(y))));
      g.closePath();
      g.fillStyle = "#7d9458";
      g.fill();
      g.strokeStyle = "#efe9dc"; // bordür
      g.lineWidth = 5;
      g.stroke();
    }
  });
}

function buildPark(st, sampleZ, mats) {
  const g = new THREE.Group();
  const [nw, sw, se, ne] = st.park; // OSM sırası: KB, GB, GD, KD
  const xs = st.park.map((p) => p[0]), ys = st.park.map((p) => p[1]);
  const box = [Math.min(...xs), Math.min(...ys), Math.max(...xs) - Math.min(...xs), Math.max(...ys) - Math.min(...ys)];
  const ground = drapedQuad([sw, se, ne, nw], 0.12, sampleZ, mats.ground);
  const pos = ground.geometry.attributes.position;
  const uv = [];
  for (let i = 0; i < pos.count; i++) uv.push((pos.getX(i) - box[0]) / box[2], (-pos.getZ(i) - box[1]) / box[3]);
  ground.geometry.setAttribute("uv", new THREE.Float32BufferAttribute(uv, 2));
  mats.ground.map = parkTexture(st, box);
  mats.ground.needsUpdate = true;
  g.add(ground);

  // Yeşil adalarda çalılar, kenarlarında banklar (temsili yerleşim)
  const shrubs = [];
  for (const isl of PARK_ISLANDS[st.name] || []) {
    const cx = isl.reduce((s, p) => s + p[0], 0) / isl.length;
    const cy = isl.reduce((s, p) => s + p[1], 0) / isl.length;
    isl.forEach(([x, y], k) => {
      shrubs.push([x + (cx - x) * 0.3, y + (cy - y) * 0.3, 0.5 + (k % 3) * 0.14]);
      shrubs.push([x + (cx - x) * 0.6, y + (cy - y) * 0.6, 0.45 + (k % 2) * 0.2]);
    });
  }
  for (const [x, y, rot] of [[46.4, 668.5, 0.6], [53.5, 664.5, 0.35], [34.5, 667.4, Math.PI / 2], [46.3, 685, 0], [72.5, 654, 1.2], [46.2, 652, 0]]) {
    const bench = new THREE.Group();
    addBox(bench, mats.wood, 0.5, 0.08, 1.8, 0, 0.48, 0);
    addBox(bench, mats.wood, 0.08, 0.45, 1.8, -0.25, 0.8, 0);
    for (const z of [-0.7, 0.7]) addBox(bench, mats.escalator, 0.45, 0.45, 0.08, 0, 0.23, z);
    bench.position.set(x, sampleZ(x, y) + 0.12, -y);
    bench.rotation.y = rot;
    g.add(bench);
  }
  const shrubMesh = new THREE.InstancedMesh(new THREE.IcosahedronGeometry(1, 1), mats.shrub, shrubs.length);
  const dummy = new THREE.Object3D();
  shrubs.forEach(([x, y, r], i) => {
    dummy.position.set(x, sampleZ(x, y) + 0.25 + r * 0.6, -y);
    dummy.scale.setScalar(r);
    dummy.updateMatrix();
    shrubMesh.setMatrixAt(i, dummy.matrix);
  });
  shrubMesh.castShadow = true;
  g.add(shrubMesh);
  return g;
}

export function buildMetroStations(stations, sampleTerrainZ) {
  const group = new THREE.Group();
  if (stations.length === 0) return group;
  const mats = createMaterials();
  groundMats = mats;
  setMetroTheme(isDayTheme);
  const cubeTex = metroCubeTexture();

  for (const st of stations) {
    const signTex = stationSignTexture(st.name, st.opened);
    group.add(buildPark(st, sampleTerrainZ, mats));
    for (const poly of st.elevators) group.add(buildElevator(poly, sampleTerrainZ, mats));

    for (const c of st.canopies) {
      const f = canopyFrame(c);
      const gz = sampleTerrainZ(f.ex, f.ey) + 0.12;
      const rotY = Math.atan2(f.dy, f.dx);
      const entrance = buildEntrance(f.L, f.halfW, mats, signTex);
      entrance.position.set(f.ex, gz, -f.ey);
      entrance.rotation.y = rotY;
      group.add(entrance);

      const totem = buildTotem(mats, cubeTex, signTex);
      const tx = f.ex + f.dx * 0.5 - f.dy * 4.6;
      const ty = f.ey + f.dy * 0.5 + f.dx * 4.6;
      totem.position.set(tx, sampleTerrainZ(tx, ty), -ty);
      totem.rotation.y = rotY + Math.PI / 2;
      group.add(totem);
    }
  }
  return group;
}
