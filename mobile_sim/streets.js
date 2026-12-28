/**
 * Balçova sokakları: gerçek genişlikli asfalt, kaldırım, şerit çizgisi, yaya geçidi, üst geçit,
 * yola yazılı sokak adları, köşe tabelaları ve yukarıdan bakınca harita etiketleri.
 *
 * Geometri osm_map.py / city_model.py'den gelir. Her yolun `profile` listesi istasyon başına
 * [x, y, tx, ty, solAsfalt, sağAsfalt, solKaldırım, sağKaldırım] taşır (ENU metre).
 */

import * as THREE from "three";

const WALK_TYPES = new Set(["footway", "steps", "pedestrian", "path", "cycleway"]);
const LANE_TYPES = new Set(["primary", "secondary", "tertiary"]);

// [gece, gündüz]
const COLORS = {
  asphalt: [0x1f2630, 0x7b7974],
  sidewalk: [0x3b4553, 0xb9b4aa],
  walk: [0x343f4e, 0xc4bba9],
  steps: [0x424c5a, 0xa9a294],
  paint: [0x9aa5b4, 0xf4f4ef],
  deck: [0x4b5563, 0xa8adb3],
  roadText: [0xc3cddb, 0xffffff],
};
const mats = {};
let dayTheme = false;

function mat(key, layer, extra = {}) {
  // polygonOffset katmanları: çim < kaldırım < asfalt < çizgi < yazı
  mats[key] = new THREE.MeshStandardMaterial({
    color: COLORS[key][dayTheme ? 1 : 0], roughness: 0.94, metalness: 0.0,
    polygonOffset: true, polygonOffsetFactor: -layer, polygonOffsetUnits: -layer * 2, ...extra,
  });
  return mats[key];
}

export function setStreetTheme(isDay) {
  dayTheme = isDay;
  for (const k of Object.keys(mats)) mats[k].color.setHex(COLORS[k][isDay ? 1 : 0]);
  if (lampMat) lampMat.color.setHex(isDay ? 0xd8dde3 : 0xffe2a8);
}

/** Üçgenleri biriktirip tek mesh'e çevirir. */
class Soup {
  constructor() { this.v = []; this.uv = []; }
  quad(a, b, c, d) { this.v.push(...a, ...b, ...c, ...a, ...c, ...d); }
  mesh(material, shadow = true) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(this.v, 3));
    if (this.uv.length) g.setAttribute("uv", new THREE.Float32BufferAttribute(this.uv, 2));
    g.computeVertexNormals();
    const m = new THREE.Mesh(g, material);
    m.receiveShadow = shadow;
    return m;
  }
}

/** İstasyonun soluna `lat` metre kaydırılmış nokta (Three.js koordinatı). */
function side(s, lat, sampleZ, lift) {
  const x = s[0] - s[3] * lat;
  const y = s[1] + s[2] * lat;
  return [x, sampleZ(x, y) + lift, -y];
}

function strip(soup, prof, latA, latB, sampleZ, lift) {
  for (let i = 0; i < prof.length - 1; i++) {
    const p = prof[i];
    const q = prof[i + 1];
    const a0 = latA(p), b0 = latB(p), a1 = latA(q), b1 = latB(q);
    if (a0 - b0 < 0.02 && a1 - b1 < 0.02) continue;
    // Geniş şeritleri enine böl: eğimli arazide zemin yolun içinden çıkmasın
    const n = Math.max(1, Math.ceil((a0 - b0) / 3.5));
    for (let k = 0; k < n; k++) {
      const t0 = k / n, t1 = (k + 1) / n;
      soup.quad(
        side(p, a0 + (b0 - a0) * t0, sampleZ, lift), side(p, a0 + (b0 - a0) * t1, sampleZ, lift),
        side(q, a1 + (b1 - a1) * t1, sampleZ, lift), side(q, a1 + (b1 - a1) * t0, sampleZ, lift)
      );
    }
  }
}

function disc(soup, x, y, r, sampleZ, lift) {
  const c = [x, sampleZ(x, y) + lift, -y];
  const N = 14;
  const at = (k) => {
    const px = x + r * Math.cos((k / N) * Math.PI * 2);
    const py = y + r * Math.sin((k / N) * Math.PI * 2);
    return [px, sampleZ(px, py) + lift, -py];
  };
  for (let k = 0; k < N; k++) soup.v.push(...c, ...at(k), ...at(k + 1));
}

function buildFootbridge(road, sampleZ, material) {
  const g = new THREE.Group();
  const p = road.profile;
  const deckH = 5.6;
  const zA = sampleZ(p[0][0], p[0][1]);
  const zB = sampleZ(p[p.length - 1][0], p[p.length - 1][1]);
  const deckZ = Math.max(zA, zB) + deckH;
  const a = new THREE.Vector3(p[0][0], deckZ, -p[0][1]);
  const b = new THREE.Vector3(p[p.length - 1][0], deckZ, -p[p.length - 1][1]);
  const len = a.distanceTo(b);
  const w = 3.0;
  const box = (sx, sy, sz, x, y, z) => {
    const m = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), material);
    m.position.set(x, y, z);
    m.castShadow = true;
    m.receiveShadow = true;
    g.add(m);
  };
  // yerel eksen: x = köprü boyunca
  box(len + 3, 0.4, w, 0, 0, 0);
  for (const s of [-1, 1]) {
    box(len + 3, 0.08, 0.08, 0, 1.25, (s * w) / 2);
    box(len + 3, 0.7, 0.05, 0, 0.65, (s * w) / 2);
  }
  for (const e of [-1, 1]) {
    box(0.8, deckH + 1.5, w * 0.8, (e * len) / 2, -(deckH + 1.5) / 2, 0); // ayak
    const steps = 18; // köprü başından yana inen merdiven
    for (let i = 0; i < steps; i++) {
      box(2.2, 0.35, 0.5, e * (len / 2 + 0.4), -0.2 - (i + 1) * (deckH / steps), w / 2 + 0.25 + i * 0.5);
    }
  }
  g.position.copy(a).lerp(b, 0.5);
  g.rotation.y = -Math.atan2(b.z - a.z, b.x - a.x);
  return g;
}

// --------------------------------------------------------------------------- yazı atlası
const ATLAS_W = 2048;
const ROW_H = 40;
function buildNameAtlas(names) {
  const cols = 2;
  const rows = Math.max(1, Math.ceil(names.length / cols));
  const canvas = document.createElement("canvas");
  canvas.width = ATLAS_W;
  canvas.height = THREE.MathUtils.ceilPowerOfTwo(rows * ROW_H);
  const c = canvas.getContext("2d");
  c.font = "600 30px 'Segoe UI', Arial, sans-serif";
  c.textBaseline = "middle";
  c.fillStyle = "#ffffff";
  const map = new Map();
  names.forEach((name, i) => {
    const x = (i % cols) * (ATLAS_W / cols) + 8;
    const y = Math.floor(i / cols) * ROW_H;
    const w = Math.min(ATLAS_W / cols - 16, c.measureText(name).width);
    c.fillText(name, x, y + ROW_H / 2 + 1, ATLAS_W / cols - 16);
    map.set(name, {
      u0: (x - 4) / canvas.width, u1: (x + w + 4) / canvas.width,
      v0: 1 - (y + ROW_H) / canvas.height, v1: 1 - y / canvas.height, aspect: (w + 8) / ROW_H,
    });
  });
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = 8;
  return { tex, map };
}

/** Sokak adını asfaltın üstüne, yol yönünde yazar. */
function roadTexts(labels, atlas, sampleZ) {
  const s = new Soup();
  for (const l of labels) {
    const a = atlas.map.get(l.name);
    if (!a) continue;
    let h = Math.min(3.4, l.half * 1.25);
    if (h * a.aspect > l.room) h = l.room / a.aspect;
    if (h < 0.9) continue;
    const w = h * a.aspect;
    const dx = Math.cos(l.angle), dy = Math.sin(l.angle);
    const n = Math.max(2, Math.ceil(w / 4));
    const P = (u, v) => {
      const x = l.x + dx * (u - 0.5) * w - dy * (v - 0.5) * h;
      const y = l.y + dy * (u - 0.5) * w + dx * (v - 0.5) * h;
      return [x, sampleZ(x, y) + 0.2, -y];
    };
    for (let i = 0; i < n; i++) {
      const t0 = i / n, t1 = (i + 1) / n;
      s.quad(P(t0, 0), P(t1, 0), P(t1, 1), P(t0, 1));
      const U0 = a.u0 + (a.u1 - a.u0) * t0, U1 = a.u0 + (a.u1 - a.u0) * t1;
      s.uv.push(U0, a.v0, U1, a.v0, U1, a.v1, U0, a.v0, U1, a.v1, U0, a.v1);
    }
  }
  return s.mesh(mat("roadText", 5, { map: atlas.tex, transparent: true, alphaTest: 0.25, depthWrite: false }));
}

/** Köşe başı mavi sokak tabelaları (her sokak için sokağın yönünde bir levha). */
function streetSigns(signs, atlas, sampleZ) {
  const g = new THREE.Group();
  if (!signs.length) return g;
  const poleGeo = new THREE.CylinderGeometry(0.05, 0.06, 3.4, 6);
  poleGeo.translate(0, 1.7, 0);
  const poles = new THREE.InstancedMesh(poleGeo, new THREE.MeshStandardMaterial({ color: 0x8b95a1, metalness: 0.6, roughness: 0.4 }), signs.length);
  const plates = new Soup();
  const texts = new Soup();
  const m4 = new THREE.Matrix4();
  signs.forEach((s, i) => {
    const z = sampleZ(s.x, s.y);
    poles.setMatrixAt(i, m4.makeTranslation(s.x, z, -s.y));
    s.plates.forEach((p, k) => {
      const a = atlas.map.get(p.name);
      if (!a) return;
      const h = 0.42;
      const w = Math.max(1.1, h * 0.8 * a.aspect + 0.16);
      const cy = z + 3.1 - k * 0.5;
      const dx = Math.cos(p.angle), dy = Math.sin(p.angle);
      for (const f of [1, -1]) { // iki yüz de okunur
        const P = (u, v, off) => [
          s.x + dx * u * f - dy * -off * f, cy + v, -(s.y + dy * u * f + dx * -off * f),
        ];
        plates.quad(P(-w / 2, -h / 2, 0.06), P(w / 2, -h / 2, 0.06), P(w / 2, h / 2, 0.06), P(-w / 2, h / 2, 0.06));
        const tw = w / 2 - 0.08, th = h * 0.4;
        texts.quad(P(-tw, -th, 0.08), P(tw, -th, 0.08), P(tw, th, 0.08), P(-tw, th, 0.08));
        texts.uv.push(a.u0, a.v0, a.u1, a.v0, a.u1, a.v1, a.u0, a.v0, a.u1, a.v1, a.u0, a.v1);
      }
    });
  });
  g.add(poles);
  g.add(plates.mesh(new THREE.MeshStandardMaterial({ color: 0x1d4fa3, emissive: 0x1d4fa3, emissiveIntensity: 0.3, roughness: 0.5 })));
  g.add(texts.mesh(new THREE.MeshBasicMaterial({ map: atlas.tex, transparent: true, alphaTest: 0.2 }), false));
  return g;
}

let lampMat = null;
function streetLamps(roads, sampleZ, isFree) {
  const spots = [];
  for (const r of roads) {
    if (r.bridge || !["primary", "secondary", "tertiary"].includes(r.type)) continue;
    for (let i = 4; i < r.profile.length; i += 9) {
      const s = r.profile[i];
      const right = s[7] > 0 ? s[5] + Math.min(0.5, s[7] / 2) : 0;
      if (!right) continue;
      const x = s[0] + s[3] * right, y = s[1] - s[2] * right;
      if (isFree(x, y) && !spots.some((q) => Math.hypot(q[0] - x, q[1] - y) < 16)) spots.push([x, y, Math.atan2(s[3], s[2])]);
    }
  }
  const g = new THREE.Group();
  if (!spots.length) return g;
  const poleGeo = new THREE.CylinderGeometry(0.07, 0.12, 8, 6);
  poleGeo.translate(0, 4, 0);
  const headGeo = new THREE.BoxGeometry(0.35, 0.14, 1.6);
  headGeo.translate(0, 8, -0.7);
  lampMat = new THREE.MeshBasicMaterial({ color: dayTheme ? 0xd8dde3 : 0xffe2a8 });
  const poles = new THREE.InstancedMesh(poleGeo, new THREE.MeshStandardMaterial({ color: 0x6b7480, metalness: 0.5, roughness: 0.5 }), spots.length);
  const heads = new THREE.InstancedMesh(headGeo, lampMat, spots.length);
  const d = new THREE.Object3D();
  spots.forEach(([x, y, a], i) => {
    d.position.set(x, sampleZ(x, y), -y);
    d.rotation.set(0, a, 0);
    d.updateMatrix();
    poles.setMatrixAt(i, d.matrix);
    heads.setMatrixAt(i, d.matrix);
  });
  g.add(poles, heads);
  return g;
}

function busStop(stop, sampleZ) {
  const g = new THREE.Group();
  const steel = new THREE.MeshStandardMaterial({ color: 0x55606d, metalness: 0.6, roughness: 0.4 });
  const glass = new THREE.MeshStandardMaterial({ color: 0x9cc7dd, transparent: true, opacity: 0.4, depthWrite: false });
  const add = (m, sx, sy, sz, x, y, z) => {
    const b = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), m);
    b.position.set(x, y, z);
    b.castShadow = m === steel;
    g.add(b);
  };
  add(steel, 4.2, 0.12, 1.6, 0, 2.55, 0);
  add(glass, 4.0, 2.1, 0.06, 0, 1.4, 0.7);
  for (const x of [-2, 2]) add(steel, 0.1, 2.5, 0.1, x, 1.25, 0.7);
  add(steel, 2.6, 0.08, 0.45, 0, 0.5, 0.4);
  g.position.set(stop.x, sampleZ(stop.x, stop.y) + 0.1, -stop.y);
  g.rotation.y = Math.atan2(stop.ty, stop.tx) + (stop.side > 0 ? Math.PI : 0);
  return g;
}

export function buildStreets(map, sampleZ, isFree) {
  const root = new THREE.Group();
  const roads = map.roads.filter((r) => r.profile && r.profile.length >= 2);
  const asphalt = new Soup(), sidewalk = new Soup(), walk = new Soup(), steps = new Soup(), paint = new Soup();
  const ends = new Map();
  const deckMat = mat("deck", 0);

  for (const r of roads) {
    const p = r.profile;
    if (r.bridge && WALK_TYPES.has(r.type)) {
      const len = Math.hypot(p[0][0] - p[p.length - 1][0], p[0][1] - p[p.length - 1][1]);
      if (r.type === "footway" && len > 15) root.add(buildFootbridge(r, sampleZ, deckMat));
      continue;
    }
    if (WALK_TYPES.has(r.type)) {
      strip(r.type === "steps" ? steps : walk, p, (s) => s[4], (s) => -s[5], sampleZ, 0.08);
      continue;
    }
    strip(sidewalk, p, (s) => s[4] + s[6], (s) => (s[6] ? s[4] - 0.1 : s[4]), sampleZ, 0.11);
    strip(sidewalk, p, (s) => (s[7] ? -s[5] + 0.1 : -s[5]), (s) => -s[5] - s[7], sampleZ, 0.11);
    strip(asphalt, p, (s) => s[4], (s) => -s[5], sampleZ, 0.15);
    for (const s of [p[0], p[p.length - 1]]) {
      const key = `${s[0]},${s[1]}`;
      const e = ends.get(key) || { x: s[0], y: s[1], r: 0, n: 0 };
      e.r = Math.max(e.r, Math.min(s[4], s[5]));
      e.n++;
      ends.set(key, e);
    }
    // Kesik şerit çizgisi yalnızca ana caddelerde (ara sokaklarda gerçekte çizgi yok)
    if (LANE_TYPES.has(r.type)) {
      for (let i = 1; i < p.length - 2; i += 2) {
        // Yola yazılı adın üstünden çizgi geçmesin
        if ((map.street_labels || []).some((l) => l.name === r.name && Math.hypot(l.x - p[i][0], l.y - p[i][1]) < 19)) continue;
        const mid = (s) => (s[4] - s[5]) / 2;
        strip(paint, [p[i], p[i + 1]], (s) => mid(s) + 0.08, (s) => mid(s) - 0.08, sampleZ, 0.19);
      }
    }
  }
  for (const e of ends.values()) disc(asphalt, e.x, e.y, e.r, sampleZ, 0.15);

  for (const c of map.crossings || []) {
    for (let lat = -c.right + 0.4; lat < c.left - 0.4; lat += 1.0) {
      const s0 = [c.x - c.tx * 1.6, c.y - c.ty * 1.6, c.tx, c.ty];
      const s1 = [c.x + c.tx * 1.6, c.y + c.ty * 1.6, c.tx, c.ty];
      strip(paint, [s0, s1], () => lat + 0.5, () => lat, sampleZ, 0.19);
    }
  }

  root.add(walk.mesh(mat("walk", 1)), steps.mesh(mat("steps", 1)), sidewalk.mesh(mat("sidewalk", 2)));
  root.add(asphalt.mesh(mat("asphalt", 3)), paint.mesh(mat("paint", 4)));
  root.add(streetLamps(roads, sampleZ, isFree));
  for (const b of map.bus_stops || []) root.add(busStop(b, sampleZ));

  const names = [...new Set([...(map.street_labels || []).map((l) => l.name), ...(map.street_signs || []).flatMap((s) => s.plates.map((p) => p.name))])];
  const namesGroup = new THREE.Group();
  if (names.length) {
    const atlas = buildNameAtlas(names);
    namesGroup.add(roadTexts(map.street_labels || [], atlas, sampleZ), streetSigns(map.street_signs || [], atlas, sampleZ));
  }
  root.add(namesGroup);
  setStreetTheme(dayTheme);
  return { group: root, namesGroup };
}

// --------------------------------------------------------------------------- harita etiketleri
const STYLES = {
  major: { bg: "rgba(253,224,130,0.95)", fg: "#1f2937", px: 10 },
  minor: { bg: "rgba(255,255,255,0.92)", fg: "#1f2937", px: 9 },
  place: { bg: "rgba(88,28,135,0.88)", fg: "#ffffff", px: 10 },
  park: { bg: "rgba(21,94,55,0.9)", fg: "#ffffff", px: 10 },
  slope: { bg: "rgba(180,83,9,0.92)", fg: "#ffffff", px: 10 },
};

/** Ekranda sabit boyutlu, üst üste binmeyen etiketler (yüksekten bakınca okunur). */
export class MapLabels {
  constructor(scene) {
    this.group = new THREE.Group();
    scene.add(this.group);
    this.items = [];
    this.enabled = true;
    this._next = 0;
    this._v = new THREE.Vector3();
    this._textures = new Map();
  }

  _texture(text, style) {
    const key = `${style}|${text}`;
    if (this._textures.has(key)) return this._textures.get(key);
    const st = STYLES[style];
    const k = 3;
    const c = document.createElement("canvas");
    let g = c.getContext("2d");
    const font = `600 ${st.px * k}px 'Segoe UI', Arial, sans-serif`;
    g.font = font;
    c.width = Math.ceil(g.measureText(text).width) + 10 * k;
    c.height = (st.px + 6) * k;
    g = c.getContext("2d");
    g.fillStyle = st.bg;
    g.beginPath();
    g.roundRect(0, 0, c.width, c.height, 5 * k);
    g.fill();
    g.font = font;
    g.fillStyle = st.fg;
    g.textAlign = "center";
    g.textBaseline = "middle";
    g.fillText(text, c.width / 2, c.height / 2 + k);
    const tex = new THREE.CanvasTexture(c);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.minFilter = THREE.LinearFilter;
    tex.generateMipmaps = false;
    const out = { tex, w: c.width / k, h: c.height / k };
    this._textures.set(key, out);
    return out;
  }

  /** labels: [{text, x, y, z, style, priority, near}] */
  set(labels) {
    this.group.children.forEach((s) => s.material.dispose());
    this.group.clear();
    this.items = labels.map((l) => {
      const t = this._texture(l.text, l.style);
      const sp = new THREE.Sprite(new THREE.SpriteMaterial({ map: t.tex, depthTest: false, depthWrite: false, sizeAttenuation: false, fog: false, toneMapped: false }));
      sp.position.set(l.x, l.z, -l.y);
      sp.renderOrder = 20;
      sp.visible = false;
      this.group.add(sp);
      return { ...l, sp, w: t.w, h: t.h };
    });
    this.items.sort((a, b) => b.priority - a.priority);
  }

  update(camera, viewH, viewW, groundZ, now) {
    this.group.visible = this.enabled;
    if (!this.enabled || now < this._next) return;
    this._next = now + 200;
    const unit = (2 * Math.tan(THREE.MathUtils.degToRad(camera.fov / 2))) / viewH;
    const height = camera.position.y - groundZ;
    const low = height < 45; // sokak seviyesinde yola yazılı adlar ve tabelalar yeterli
    const reach = Math.max(260, height * 2.6);
    const taken = [];
    for (const it of this.items) {
      it.sp.visible = false;
      if (!this.zoomed && it.priority < 95) continue; // uzaktan yalnızca metro ve kampüs
      const d = this._v.copy(it.sp.position).distanceTo(camera.position);
      if (d > (low ? 220 : reach * (it.near || 1)) || taken.length > 70) continue;
      this._v.project(camera);
      if (this._v.z > 1 || Math.abs(this._v.x) > 1.05 || Math.abs(this._v.y) > 1.05) continue;
      const x = (this._v.x * viewW) / 2, y = (this._v.y * viewH) / 2;
      const hw = it.w / 2 + 5, hh = it.h / 2 + 4;
      // Üst üste binen ya da aynı adı yakında tekrarlayan etiketi atla
      if (taken.some((t) => (Math.abs(t.x - x) < t.hw + hw && Math.abs(t.y - y) < t.hh + hh) ||
        (t.text === it.text && Math.hypot(t.x - x, t.y - y) < 420))) continue;
      taken.push({ x, y, hw, hh, text: it.text });
      it.sp.scale.set(it.w * unit, it.h * unit, 1);
      it.sp.visible = true;
    }
  }
}

/** Sokak, bina, park ve yokuş etiketlerini önceliklerine göre listeler. */
export function collectMapLabels(map, sampleZ) {
  const out = [];
  const seen = new Set();
  for (const l of map.street_labels || []) {
    const major = LANE_TYPES.has(l.type);
    const first = !seen.has(l.name);
    seen.add(l.name);
    out.push({ text: l.name, x: l.x, y: l.y, z: sampleZ(l.x, l.y) + 3, style: major ? "major" : "minor", priority: (major ? 60 : 30) + (first ? 10 : 0) + Math.min(9, l.room / 6), near: major ? 1.6 : 1 });
  }
  for (const b of map.buildings || []) {
    if (!b.name) continue;
    const [x0, y0, x1, y1] = b.bbox;
    const area = (x1 - x0) * (y1 - y0);
    out.push({ text: b.name, x: b.cx, y: b.cy, z: b.roof_z + 5, style: "place", priority: 50 + Math.min(35, Math.sqrt(area) / 3) + (b.height > 40 ? 20 : 0), near: 1.5 });
  }
  for (const a of map.areas || []) {
    if (!a.name) continue;
    const x = a.polygon.reduce((s, p) => s + p[0], 0) / a.polygon.length;
    const y = a.polygon.reduce((s, p) => s + p[1], 0) / a.polygon.length;
    out.push({ text: a.name, x, y, z: sampleZ(x, y) + 6, style: a.kind === "school" ? "place" : "park", priority: 45, near: 1.2 });
  }
  for (const st of map.metro_stations || []) {
    const x = st.park.reduce((s, p) => s + p[0], 0) / 4, y = st.park.reduce((s, p) => s + p[1], 0) / 4;
    out.push({ text: `Ⓜ ${st.name} İstasyonu`, x, y, z: sampleZ(x, y) + 8, style: "place", priority: 95, near: 1.8 });
  }
  if (map.terrain) {
    // Copernicus EU-DEM kotlarından hesaplanan gerçek yokuşlar
    out.push({ text: "Çağdaş Cd. %20,5 yokuş", x: -18, y: 320, z: sampleZ(-18, 320) + 12, style: "slope", priority: 58 });
    out.push({ text: "Çağdaş Cd. %20,3 yokuş", x: 78, y: -17, z: sampleZ(78, -17) + 12, style: "slope", priority: 58 });
    out.push({ text: "İEÜ Kampüsü", x: -45, y: 20, z: sampleZ(-45, 20) + 30, style: "place", priority: 96, near: 2 });
  }
  return out;
}
