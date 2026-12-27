/**
 * Realistic Procedural 3D Buildings Builder (60 FPS, Single-Pass Shader + Instanced Rooftop Props)
 *
 * - Procedural facade shader (windows, floor slabs, ground-floor lobby, roof membrane, ground AO)
 * - Dynamic Day / Night window lighting (warm/cool emissive interiors at night, reflective glass by day)
 * - Preserves X-Ray camera-to-drone corridor transparency
 * - Architectural roof parapets (merged geometry)
 * - InstancedMesh rooftop details: HVAC units, elevator penthouses, solar panels, antennas & red aviation beacons
 * - Hipped terracotta roofs / measured flat-roof colours (satellite), balconies, solar water heaters,
 *   mall facades, mosque domes and minarets
 *
 * Style ids: 0 campus, 1 residential, 2 office/tower, 3 tiled roof, 4 mall / hall, 5 plain wall
 */

import * as THREE from "three";
import { mergeGeometries } from "three/addons/utils/BufferGeometryUtils.js";

function detHash(n) {
  let x = (n ^ 0x9e3779b9) >>> 0;
  x = Math.imul(x ^ (x >>> 16), 0x85ebca6b) >>> 0;
  x = Math.imul(x ^ (x >>> 13), 0xc2b2ae35) >>> 0;
  return ((x ^ (x >>> 16)) >>> 0) / 4294967296;
}

function getBuildingStyle(b) {
  const r = detHash(b.id * 17 + 3);
  const c = new THREE.Color();
  const pick = (palette) => c.setHex(palette[Math.floor(r * palette.length) % palette.length]);
  let styleId = 1.0;

  if (b.use === "mosque" || b.type === "mosque") {
    styleId = 4.0;
    pick([0xe9e4d8, 0xe4ddcd]);
  } else if (b.use === "mall") {
    styleId = 4.0;
    pick([0xd9d5cc, 0xcfd3d8, 0xddd3c2]);
  } else if (b.type === "university" || b.type === "dormitory" || b.type === "school" || b.type === "public") {
    styleId = 0.0;
    pick([0xd6dbe1, 0xcdd3da, 0xddd6ca, 0xc9d1db]);
  } else if (b.type === "commercial" || b.type === "retail" || b.height >= 34) {
    styleId = 2.0;
    pick([0x94a3b8, 0x8899ad, 0xa8b3c2, 0x7c8ea3]);
  } else {
    // Balçova konut paleti: beyaz, krem, bej, soluk sarı, somon, açık gri
    pick([0xe9e4da, 0xe6dcc8, 0xddcfb8, 0xe8dcae, 0xdcb9a0, 0xd3d5d6, 0xefece5, 0xd9c3a5]);
  }
  c.offsetHSL(0, 0, (detHash(b.id * 31 + 7) - 0.5) * 0.06);
  return { color: c, styleId, seed: r };
}

function signedArea(p) {
  let a = 0;
  for (let i = 0; i < p.length; i++) {
    const q = p[(i + 1) % p.length];
    a += p[i][0] * q[1] - q[0] * p[i][1];
  }
  return a / 2;
}

/** Saat yönü tersine çevirir ve neredeyse doğrusal köşeleri atar. */
function cleanRing(poly) {
  let p = signedArea(poly) < 0 ? [...poly].reverse() : [...poly];
  p = p.filter((v, i) => {
    const a = p[(i + p.length - 1) % p.length];
    const b = p[(i + 1) % p.length];
    const ux = v[0] - a[0], uy = v[1] - a[1], wx = b[0] - v[0], wy = b[1] - v[1];
    const l = Math.hypot(ux, uy) * Math.hypot(wx, wy);
    return l > 1e-6 && (Math.abs(ux * wy - uy * wx) / l > 0.14 || ux * wx + uy * wy < 0);
  });
  return p;
}

/** Poligonu d kadar içeri kaydırır; bozulursa null döner. */
function insetRing(p, d) {
  const n = p.length;
  const out = [];
  for (let i = 0; i < n; i++) {
    const a = p[(i + n - 1) % n], v = p[i], b = p[(i + 1) % n];
    const l1 = Math.hypot(v[0] - a[0], v[1] - a[1]), l2 = Math.hypot(b[0] - v[0], b[1] - v[1]);
    const n1 = [-(v[1] - a[1]) / l1, (v[0] - a[0]) / l1], n2 = [-(b[1] - v[1]) / l2, (b[0] - v[0]) / l2];
    const k = 1 + n1[0] * n2[0] + n1[1] * n2[1];
    if (k < 0.25) return null;
    out.push([v[0] + ((n1[0] + n2[0]) * d) / k, v[1] + ((n1[1] + n2[1]) * d) / k]);
  }
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    if ((p[j][0] - p[i][0]) * (out[j][0] - out[i][0]) + (p[j][1] - p[i][1]) * (out[j][1] - out[i][1]) <= 0) return null;
  }
  return out;
}

/**
 * Kiremit çatı: dörtgen binada kırma çatı (mahya roofZ'de), diğerlerinde eğimli kenar + üst düzlük.
 * En yüksek nokta roofZ'yi aşmaz; böylece çarpışma ve çatıya iniş yüksekliği aynı kalır.
 */
function hippedRoof(poly, roofZ, height) {
  const p = cleanRing(poly);
  const n = p.length;
  if (n < 4) return null;
  const V = [];
  const push = (z, ...pts) => pts.forEach((q, i) => V.push(q[0], z[i], -q[1]));
  const len = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  const mid = (a, b) => [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
  const eaves = insetRing(p, -0.4) || p; // saçak

  if (n === 4) {
    const e = len(p[0], p[1]) + len(p[2], p[3]) >= len(p[1], p[2]) + len(p[3], p[0]) ? eaves : [eaves[1], eaves[2], eaves[3], eaves[0]];
    const m0 = mid(e[3], e[0]), m1 = mid(e[1], e[2]);
    const L = len(m0, m1);
    const half = (len(e[3], e[0]) + len(e[1], e[2])) / 4;
    const inset = Math.min(half, L * 0.48);
    const dx = (m1[0] - m0[0]) / L, dy = (m1[1] - m0[1]) / L;
    const r0 = [m0[0] + dx * inset, m0[1] + dy * inset], r1 = [m1[0] - dx * inset, m1[1] - dy * inset];
    const rise = Math.min(half * 0.42, height * 0.35, 3.0);
    const E = roofZ - rise;
    push([E, E, roofZ], e[0], e[1], r1);
    push([E, roofZ, roofZ], e[0], r1, r0);
    push([E, E, roofZ], e[2], e[3], r0);
    push([E, roofZ, roofZ], e[2], r0, r1);
    push([E, E, roofZ], e[1], e[2], r1);
    push([E, E, roofZ], e[3], e[0], r0);
    return { verts: V, eaveZ: E, ridge: [r0, r1] };
  }
  const area = Math.abs(signedArea(p));
  for (const d of [3.2, 2.2, 1.4]) {
    const top = insetRing(p, d);
    if (!top || signedArea(top) < area * 0.12) continue;
    const rise = Math.min(d * 0.45, height * 0.35);
    const E = roofZ - rise;
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      push([E, E, roofZ], eaves[i], eaves[j], top[j]);
      push([E, roofZ, roofZ], eaves[i], top[j], top[i]);
    }
    const tri = THREE.ShapeUtils.triangulateShape(top.map((q) => new THREE.Vector2(q[0], q[1])), []);
    for (const [a, b, c] of tri) push([roofZ, roofZ, roofZ], top[a], top[b], top[c]);
    return { verts: V, eaveZ: E, ridge: null };
  }
  return null;
}

/** Ana mesh'e eklenecek parçaya renk ve cephe bilgisi yazar. */
function tagGeometry(geo, wall, roof, base, top, styleId, seed) {
  const n = geo.attributes.position.count;
  const nor = geo.attributes.normal;
  const colors = new Float32Array(n * 3);
  const meta = new Float32Array(n * 4);
  for (let v = 0; v < n; v++) {
    const c = nor && nor.getY(v) > 0.65 ? roof : wall;
    colors.set([c.r, c.g, c.b], v * 3);
    meta.set([base, top, styleId, seed], v * 4);
  }
  geo.setAttribute("color", new THREE.BufferAttribute(colors, 3));
  geo.setAttribute("aBldgMeta", new THREE.BufferAttribute(meta, 4));
  if (geo.attributes.uv) geo.deleteAttribute("uv");
  return geo;
}

/** Drone ile kamera arasında kalan küçük parçaları da (balkon vb.) ana bina gibi saydamlaştırır. */
function xrayInstanced(mat, xrayUniforms) {
  mat.onBeforeCompile = (shader) => {
    for (const k of ["uCamPos", "uDronePos", "uDronePos2", "uDualXray"]) shader.uniforms[k] = xrayUniforms[k];
    shader.vertexShader = shader.vertexShader
      .replace("#include <common>", "#include <common>\nvarying vec3 vXrayPos;")
      .replace("#include <project_vertex>", `#include <project_vertex>
        vXrayPos = (modelMatrix * instanceMatrix * vec4(transformed, 1.0)).xyz;`);
    shader.fragmentShader = shader.fragmentShader
      .replace("#include <common>", `#include <common>
        varying vec3 vXrayPos;
        uniform vec3 uCamPos; uniform vec3 uDronePos; uniform vec3 uDronePos2; uniform float uDualXray;
        bool xrayHit(vec3 b) {
          vec3 ab = b - uCamPos;
          float t = dot(vXrayPos - uCamPos, ab) / max(dot(ab, ab), 0.001);
          return t > 0.02 && t < 0.96 && length(vXrayPos - uCamPos - t * ab) < 17.5;
        }`)
      .replace("#include <clipping_planes_fragment>", `#include <clipping_planes_fragment>
        if (xrayHit(uDronePos) || (uDualXray > 0.5 && xrayHit(uDronePos2)) || length(vXrayPos - uCamPos) < 11.0) discard;`);
  };
  mat.customProgramCacheKey = () => "xray-instanced";
  return mat;
}

function buildMinaret(b, terrainEnabled) {
  const g = new THREE.Group();
  const H = b.height;
  const stone = new THREE.MeshStandardMaterial({ color: 0xe6e0d2, roughness: 0.85 });
  const lead = new THREE.MeshStandardMaterial({ color: 0x6f7f8a, roughness: 0.5, metalness: 0.4 });
  const cyl = (r0, r1, h, y, m, seg = 14) => {
    const mesh = new THREE.Mesh(new THREE.CylinderGeometry(r1, r0, h, seg), m);
    mesh.position.y = y + h / 2;
    mesh.castShadow = true;
    g.add(mesh);
  };
  cyl(1.2, 1.2, H * 0.24 + 2, -2, stone, 8);
  cyl(0.85, 0.8, H * 0.46, H * 0.24, stone);
  cyl(0.8, 1.2, 0.8, H * 0.68, stone);
  cyl(1.2, 1.2, 0.9, H * 0.68 + 0.8, stone);
  cyl(0.62, 0.6, H * 0.13, H * 0.68 + 1.7, stone);
  cyl(0.8, 0.02, H * 0.19 - 1.7, H * 0.81 + 1.7, lead);
  g.position.set(b.cx, terrainEnabled ? b.max_ground_z : 0, -b.cy);
  return g;
}

function polygonCentroidAndArea(poly) {
  let area = 0;
  let cx = 0;
  let cy = 0;
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const [x1, y1] = poly[i];
    const [x2, y2] = poly[(i + 1) % n];
    const cross = x1 * y2 - x2 * y1;
    area += cross;
    cx += (x1 + x2) * cross;
    cy += (y1 + y2) * cross;
  }
  area *= 0.5;
  if (Math.abs(area) < 1e-3) {
    let sx = 0, sy = 0;
    for (let i = 0; i < n; i++) { sx += poly[i][0]; sy += poly[i][1]; }
    return { cx: sx / n, cy: sy / n, area: 0 };
  }
  return { cx: cx / (6 * area), cy: cy / (6 * area), area: Math.abs(area) };
}

function pointInPoly(px, py, poly) {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i][0], yi = poly[i][1];
    const xj = poly[j][0], yj = poly[j][1];
    if (yi > py !== yj > py && px < ((xj - xi) * (py - yi)) / (yj - yi + 1e-12) + xi) {
      inside = !inside;
    }
  }
  return inside;
}

function createParapetGeometry(poly, roofZ, parapetH = 0.75, thickness = 0.42) {
  // Bina çevresine ince parapet şeridi (duvar kenarları boyunca kutular)
  const geos = [];
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const [x1, y1] = poly[i];
    const [x2, y2] = poly[(i + 1) % n];
    const dx = x2 - x1;
    const dy = y2 - y1;
    const len = Math.hypot(dx, dy);
    if (len < 1.2) continue;

    const mx = (x1 + x2) * 0.5;
    const my = (y1 + y2) * 0.5;
    const angle = Math.atan2(dy, dx);

    const g = new THREE.BoxGeometry(len + thickness * 0.5, parapetH, thickness);
    g.rotateY(angle);
    g.translate(mx, roofZ + parapetH * 0.5 - 0.05, -my);
    const ni = g.index ? g.toNonIndexed() : g;
    if (ni.attributes.uv) ni.deleteAttribute("uv");
    geos.push(ni);
  }
  if (geos.length === 0) return null;
  const merged = mergeGeometries(geos, false);
  geos.forEach((g) => g.dispose());
  return merged;
}

export function buildRealisticBuildings({
  buildings,
  terrainEnabled,
  xrayUniforms,
  buildingThemeUniforms,
  buildingById,
}) {
  const group = new THREE.Group();
  const bGeos = [];

  // Çatı objeleri için yerleşim listeleri
  const hvacTransforms = [];
  const penthouseTransforms = [];
  const solarTransforms = [];
  const beaconTransforms = [];
  const balconies = [];
  const heaters = [];
  const domes = [];

  for (let i = 0; i < buildings.length; i++) {
    const b = buildings[i];
    if (buildingById) buildingById.set(b.id, b);
    const poly = b.polygon;
    if (!poly || poly.length < 3) continue;
    if (b.model === "minaret") group.add(buildMinaret(b, terrainEnabled));
    if (b.model) continue; // özel 3D modeli var (minare burada, metro parçaları metro_station.js'de)

    const shape = new THREE.Shape();
    shape.moveTo(poly[0][0], poly[0][1]);
    for (let k = 1; k < poly.length; k++) {
      shape.lineTo(poly[k][0], poly[k][1]);
    }
    shape.closePath();

    // OSM multipolygon inner avluları / boşlukları
    if (Array.isArray(b.holes)) {
      for (let h = 0; h < b.holes.length; h++) {
        const hole = b.holes[h];
        if (!hole || hole.length < 3) continue;
        const holePath = new THREE.Path();
        holePath.moveTo(hole[0][0], hole[0][1]);
        for (let k = 1; k < hole.length; k++) {
          holePath.lineTo(hole[k][0], hole[k][1]);
        }
        holePath.closePath();
        shape.holes.push(holePath);
      }
    }

    const baseZ = terrainEnabled ? (b.base_z ?? (b.ground_z ?? 0) - 2.0) : 0;
    const roofZ = terrainEnabled ? (b.roof_z ?? (b.ground_z ?? 0) + b.height) : b.height;
    const refZ = terrainEnabled ? b.min_ground_z ?? baseZ : 0; // kat çizgileri zeminden başlar
    const { color: baseCol, styleId, seed } = getBuildingStyle(b);
    const isMosque = b.use === "mosque" || b.type === "mosque";
    const tiled = (b.roof === "tile" || b.roof === "red") && !isMosque;
    const roofCol = new THREE.Color(0.42, 0.42, 0.42);
    if (b.roof_rgb) {
      const k = tiled ? 0.92 : 0.84; // görüntüdeki parlaklık güneş ışığını da içerir
      roofCol.setRGB((b.roof_rgb[0] / 255) * k, (b.roof_rgb[1] / 255) * k, (b.roof_rgb[2] / 255) * k, THREE.SRGBColorSpace);
    }
    const hip = tiled && !b.holes ? hippedRoof(poly, roofZ, roofZ - refZ) : null;
    let topZ = hip ? hip.eaveZ : roofZ;
    if (isMosque) {
      const [x0, y0, x1, y1] = b.bbox;
      const R = Math.min(x1 - x0, y1 - y0) * 0.34;
      const rise = Math.min(R * 0.8, (roofZ - refZ) * 0.45);
      topZ = roofZ - rise;
      domes.push({ x: b.cx, y: topZ, z: -b.cy, r: R, h: rise });
    }
    const extDepth = Math.max(1.5, topZ - baseZ);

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

    // ENU -> Three.js Y-up
    geo.rotateX(-Math.PI / 2);
    if (baseZ !== 0) {
      geo.translate(0, baseZ, 0);
    }

    const nonIndexed = geo.index ? geo.toNonIndexed() : geo;
    bGeos.push(tagGeometry(nonIndexed, baseCol, roofCol, refZ, topZ, styleId, seed));

    if (hip) {
      const hg = new THREE.BufferGeometry();
      hg.setAttribute("position", new THREE.Float32BufferAttribute(hip.verts, 3));
      hg.computeVertexNormals();
      bGeos.push(tagGeometry(hg, roofCol, roofCol, refZ, topZ, 3.0, seed));
    }

    const { cx, cy, area } = polygonCentroidAndArea(poly);
    if (!hip && !isMosque && area > 45 && b.height >= 6.0) {
      const pGeo = createParapetGeometry(poly, roofZ, b.height >= 20 ? 0.9 : 0.65, 0.3);
      if (pGeo) bGeos.push(tagGeometry(pGeo, baseCol, baseCol, refZ, topZ, 5.0, seed));
    }

    // Sokağa bakan cephede balkonlar (konutlar; yerleşim temsilidir)
    const floors = Math.max(1, Math.round((topZ - refZ) / 3.0));
    const floorH = (topZ - refZ) / floors;
    if (styleId === 1.0 && b.front !== undefined && floors >= 2 && area > 55 && area < 900) {
      const p = poly[b.front], q = poly[(b.front + 1) % poly.length];
      const L = Math.hypot(q[0] - p[0], q[1] - p[1]);
      const ccw = signedArea(poly) > 0 ? 1 : -1;
      const ux = (q[0] - p[0]) / L, uy = (q[1] - p[1]) / L;
      const nx = uy * ccw, ny = -ux * ccw;
      const w = Math.min(3.4, L * 0.42);
      const minZ = (terrainEnabled ? b.max_ground_z : 0) + 2.2;
      for (const t of L > 10 ? [0.26, 0.74] : [0.5]) {
        for (let f = 1; f < floors; f++) {
          const y = refZ + f * floorH;
          if (y < minZ) continue;
          balconies.push({ x: p[0] + ux * L * t + nx * 0.55, y, z: -(p[1] + uy * L * t + ny * 0.55), rotY: Math.atan2(uy, ux), w, color: baseCol });
        }
      }
    }

    // Çatı güneş enerjili su ısıtıcıları (İzmir konutlarında yaygın; yerleri temsilidir)
    if (styleId === 1.0 && area > 60 && area < 700 && detHash(b.id * 13 + 5) > 0.3) {
      const n = Math.min(3, 1 + Math.floor(area / 130));
      for (let h = 0; h < n; h++) {
        let x, y;
        if (hip && hip.ridge) {
          const t = (h + 0.5) / n;
          x = hip.ridge[0][0] * (1 - t) + hip.ridge[1][0] * t;
          y = hip.ridge[0][1] * (1 - t) + hip.ridge[1][1] * t;
        } else {
          const a = detHash(b.id * 7 + h) * 6.28;
          x = cx + Math.cos(a) * Math.sqrt(area) * 0.27;
          y = cy + Math.sin(a) * Math.sqrt(area) * 0.27;
          if (!pointInPoly(x, y, poly)) continue;
        }
        heaters.push({ x, y: roofZ - (hip ? 0.15 : 0), z: -y });
      }
    }

    if (area > 75 && b.height >= 8.0 && !tiled && !isMosque && pointInPoly(cx, cy, poly)) {
      const r1 = detHash(b.id * 43 + 11);
      const r2 = detHash(b.id * 59 + 23);
      const r3 = detHash(b.id * 71 + 37);

      // Ana kenar açısını bul (çatı objelerini binaya hizala)
      let mainAngle = 0;
      let maxEdge = 0;
      for (let k = 0; k < poly.length; k++) {
        const [x1, y1] = poly[k];
        const [x2, y2] = poly[(k + 1) % poly.length];
        const l = Math.hypot(x2 - x1, y2 - y1);
        if (l > maxEdge) {
          maxEdge = l;
          mainAngle = Math.atan2(y2 - y1, x2 - x1);
        }
      }

      const cosA = Math.cos(mainAngle);
      const sinA = Math.sin(mainAngle);

      // 1) Asansör / Merdiven Çatı Kulesi (Penthouse)
      if (area > 120 && r1 > 0.35) {
        const offX = (r2 - 0.5) * 4.0;
        const offY = (r3 - 0.5) * 4.0;
        const px = cx + offX * cosA - offY * sinA;
        const py = cy + offX * sinA + offY * cosA;
        if (pointInPoly(px, py, poly)) {
          penthouseTransforms.push({
            x: px,
            y: roofZ,
            z: -py,
            rotY: mainAngle,
            sx: 3.4 + r2 * 2.4,
            sy: 2.3 + r1 * 1.4,
            sz: 3.0 + r3 * 2.0,
          });
        }
      }

      // 2) HVAC / Klima Üniteleri (1-3 adet)
      const hvacCount = area > 350 ? 3 : area > 160 ? 2 : 1;
      for (let h = 0; h < hvacCount; h++) {
        const hr1 = detHash(b.id * 83 + h * 19);
        const hr2 = detHash(b.id * 97 + h * 29);
        const offX = (hr1 - 0.5) * Math.min(12, Math.sqrt(area) * 0.42);
        const offY = (hr2 - 0.5) * Math.min(12, Math.sqrt(area) * 0.42);
        const hx = cx + offX * cosA - offY * sinA;
        const hy = cy + offX * sinA + offY * cosA;
        if (pointInPoly(hx, hy, poly)) {
          hvacTransforms.push({
            x: hx,
            y: roofZ,
            z: -hy,
            rotY: mainAngle + (h % 2 === 0 ? 0 : Math.PI / 2),
            sx: 1.5 + hr1 * 1.1,
            sy: 0.9 + hr2 * 0.65,
            sz: 1.1 + hr2 * 0.8,
          });
        }
      }

      // 3) Güneş Panelleri (özellikle üniversite/kamu ve geniş çatılar)
      if ((styleId === 0.0 || area > 400) && r2 > 0.5) {
        const rows = area > 450 ? 3 : 2;
        for (let rIdx = 0; rIdx < rows; rIdx++) {
          const offY = (rIdx - (rows - 1) * 0.5) * 2.6;
          const sx = cx - offY * sinA;
          const sy = cy + offY * cosA;
          if (pointInPoly(sx, sy, poly)) {
            solarTransforms.push({
              x: sx,
              y: roofZ + 0.35,
              z: -sy,
              rotY: mainAngle,
              sx: Math.min(6.5, Math.sqrt(area) * 0.25),
              sy: 0.12,
              sz: 1.55,
            });
          }
        }
      }

      // 4) Yüksek binalara anten + kırmızı uçuş ikaz ışığı (Aviation Beacon)
      if (b.height >= 25.0) {
        beaconTransforms.push({
          x: cx,
          y: roofZ,
          z: -cy,
          h: 3.5 + r3 * 3.0,
        });
      }
    }
  }

  // Ana Bina Mesh'i (Tek Draw Call + Prosedürel Cephe + X-Ray Shader)
  if (bGeos.length > 0) {
    const merged = mergeGeometries(bGeos, false);
    bGeos.forEach((g) => g.dispose());
    if (merged) {
      merged.computeVertexNormals();
      const mat = new THREE.MeshStandardMaterial({
        vertexColors: true,
        roughness: 0.76,
        metalness: 0.12,
      });

      mat.onBeforeCompile = (shader) => {
        shader.uniforms.uCamPos = xrayUniforms.uCamPos;
        shader.uniforms.uDronePos = xrayUniforms.uDronePos;
        shader.uniforms.uDronePos2 = xrayUniforms.uDronePos2;
        shader.uniforms.uDualXray = xrayUniforms.uDualXray;
        shader.uniforms.uIsDay = buildingThemeUniforms.uIsDay;

        shader.vertexShader = shader.vertexShader
          .replace(
            "#include <common>",
            `#include <common>
            attribute vec4 aBldgMeta;
            varying vec3 vXrayWorldPos;
            varying vec3 vWorldNormal;
            varying vec4 vBldgMeta;`
          )
          .replace(
            "#include <worldpos_vertex>",
            `#include <worldpos_vertex>
            vXrayWorldPos = (modelMatrix * vec4(transformed, 1.0)).xyz;
            vWorldNormal = normalize(mat3(modelMatrix) * objectNormal);
            vBldgMeta = aBldgMeta;`
          );

        shader.fragmentShader = shader.fragmentShader
          .replace(
            "#include <common>",
            `#include <common>
            uniform vec3 uCamPos;
            uniform vec3 uDronePos;
            uniform vec3 uDronePos2;
            uniform float uDualXray;
            uniform float uIsDay;
            varying vec3 vXrayWorldPos;
            varying vec3 vWorldNormal;
            varying vec4 vBldgMeta;

            float bldgHash21(vec2 p) {
              p = fract(p * vec2(123.34, 456.21));
              p += dot(p, p + 45.32);
              return fract(p.x * p.y);
            }

            bool hitsCorridor(vec3 p, vec3 a, vec3 b, float radius) {
              vec3 ab = b - a;
              float lenSq = max(dot(ab, ab), 0.001);
              float t = dot(p - a, ab) / lenSq;
              if (t <= 0.02 || t >= 0.96) return false;
              vec3 closest = a + t * ab;
              return length(p - closest) < radius;
            }`
          )
          // Prosedürel cephe ve çatı rengi
          .replace(
            "#include <color_fragment>",
            `#include <color_fragment>
            float bBaseZ = vBldgMeta.x;
            float bRoofZ = vBldgMeta.y;
            float bStyle = vBldgMeta.z;
            float bSeed  = floor(vBldgMeta.w * 512.0 + 0.5) / 512.0; // interpolasyon titremesi camlarda karlanma yapmasin
            bool isTile = bStyle > 2.5 && bStyle < 3.5;
            float isRoof = isTile ? 1.0 : step(0.65, vWorldNormal.y);
            float hAboveBase = max(0.0, vXrayWorldPos.y - bBaseZ);
            float hBelowRoof = max(0.0, bRoofZ - vXrayWorldPos.y);

            float isWindowPixel = 0.0;
            vec3 winEmissive = vec3(0.0);

            if (isRoof > 0.5) {
              // Çatı yüzeyi: gerçekçi membran / çakıl dokusu
              float grain = bldgHash21(floor(vXrayWorldPos.xz * 1.4));
              vec3 roofBase = diffuseColor.rgb * mix(vec3(0.26, 0.29, 0.36), vec3(1.0), uIsDay);
              float pattern = 0.92 + grain * 0.12;
              if (isTile && vWorldNormal.y < 0.995) {
                // Kiremit sıraları; uzaktan titreşmesin diye türevle söner
                float rowC = dot(vXrayWorldPos.xz, normalize(vWorldNormal.xz)) / 0.38;
                float fade = 1.0 - clamp(fwidth(rowC) * 1.6, 0.0, 1.0);
                pattern = (0.94 + 0.1 * bldgHash21(floor(vXrayWorldPos.xz * 0.8))) * (1.0 - 0.32 * fade * smoothstep(0.62, 1.0, fract(rowC)));
              }
              diffuseColor.rgb = roofBase * pattern;
            } else {
              // Yan duvarlar: triplanar yatay koordinat
              // Cephe boyunca koordinat (duvar hangi yöne bakarsa baksın pencere oranı bozulmaz)
              vec2 wallN = normalize(vWorldNormal.xz + vec2(1e-6));
              float uCoord = vXrayWorldPos.z * wallN.x - vXrayWorldPos.x * wallN.y;

              // Gece duvar tonu hafifçe daha koyu ve soğuk, gündüz sıcak ve aydınlık
              vec3 wallTint = mix(diffuseColor.rgb * 0.42, diffuseColor.rgb * 0.96, uIsDay);

              // Zemin kat (ilk 3.6m): koyu taş / bazalt kaplama
              float isGroundFloor = 1.0 - smoothstep(3.4, 3.8, hAboveBase);
              vec3 lobbyColor = wallTint * 0.62;
              wallTint = mix(wallTint, lobbyColor, isGroundFloor);

              // Çatı altı saçak/cornice şeridi
              float isCornice = 1.0 - smoothstep(0.22, 0.34, hBelowRoof);
              wallTint = mix(wallTint, wallTint * 0.72, isCornice);

              // Kat ve pencere ızgarası
              float floorH = (bStyle < 0.5) ? 3.6 : (bStyle > 1.5 ? 3.5 : 3.0);
              float wallH = max(1.0, bRoofZ - bBaseZ);
              floorH = wallH / max(1.0, floor(wallH / floorH + 0.5)); // tam sayıda kat
              float winW   = (bStyle < 0.5) ? 2.4 : (bStyle > 1.5 ? 2.8 : 2.35);

              float floorIdx = floor(hAboveBase / floorH);
              float colIdx   = floor(uCoord / winW);
              float fy = fract(hAboveBase / floorH);
              float fx = fract(uCoord / winW);

              // Kat döşeme bandı (hafif gölge çizgisi)
              float slabLine = 1.0 - smoothstep(0.0, 0.08, fy);
              wallTint *= (1.0 - slabLine * 0.16);

              // Pencere açıklık oranları (stile göre)
              float wxMin = (bStyle < 0.5) ? 0.10 : (bStyle > 1.5 ? 0.08 : 0.18);
              float wxMax = 1.0 - wxMin;
              float wyMin = (bStyle < 0.5) ? 0.18 : (bStyle > 1.5 ? 0.22 : 0.28);
              float wyMax = (bStyle < 0.5) ? 0.88 : (bStyle > 1.5 ? 0.86 : 0.82);

              // Zemin kat vitrinleri daha geniş
              if (isGroundFloor > 0.5) {
                wxMin = 0.14; wxMax = 0.86;
                wyMin = 0.12; wyMax = 0.78;
              }

              float inWinX = step(wxMin, fx) * step(fx, wxMax);
              float inWinY = step(wyMin, fy) * step(fy, wyMax);
              float notTopBand = step(0.45, hBelowRoof);
              float notBottomEdge = step(0.45, hAboveBase);
              isWindowPixel = inWinX * inWinY * notTopBand * notBottomEdge;
              if (bStyle > 4.5) {
                isWindowPixel = 0.0; // parapet / düz duvar
              } else if (bStyle > 3.5) {
                isWindowPixel *= isGroundFloor; // AVM: yalnızca zemin kat vitrini, üstü cephe paneli
                float seam = step(fract(uCoord / 6.0), 0.02) + step(fract(hAboveBase / 3.0), 0.03);
                wallTint *= 1.0 - 0.14 * min(1.0, seam);
              }

              // Pencere camı + gece iç mekan ışığı
              if (isWindowPixel > 0.5) {
                float cellRnd = bldgHash21(vec2(colIdx + bSeed * 97.0, floorIdx + bSeed * 53.0));
                float lightChance = (bStyle < 0.5) ? 0.42 : (bStyle > 1.5 ? 0.48 : 0.36);
                float isLit = step(1.0 - lightChance, cellRnd) * (1.0 - uIsDay);

                // Gündüz koyu yansıtıcı cam, gece karanlık cam
                vec3 glassDay = mix(vec3(0.18, 0.29, 0.42), vec3(0.28, 0.42, 0.56), fy);
                vec3 glassNight = vec3(0.05, 0.09, 0.15);
                vec3 glassCol = mix(glassNight, glassDay, uIsDay);

                // İç mekan sıcak/soğuk ışık tonu
                vec3 warmLight = vec3(1.0, 0.82, 0.52);
                vec3 softWhite = vec3(0.96, 0.93, 0.82);
                vec3 coolOffice = vec3(0.68, 0.86, 1.0);
                float toneRnd = fract(cellRnd * 13.7);
                vec3 interiorCol = toneRnd < 0.55 ? warmLight : (toneRnd < 0.85 ? softWhite : coolOffice);

                // Perde / tavan derinliği için pencere içi dikey gradyan
                float shadeGrad = 0.68 + 0.32 * smoothstep(wyMin, wyMax, fy);
                winEmissive = interiorCol * isLit * shadeGrad * 0.92;
                wallTint = mix(glassCol, interiorCol * 0.45, isLit);
              }

              // Taban Ambient Occlusion (bina yere oturmuş hissi)
              float groundAO = smoothstep(0.0, 3.2, hAboveBase);
              wallTint *= (0.72 + 0.28 * groundAO);

              diffuseColor.rgb = wallTint;
            }`
          )
          // Cam piksellerinde roughness düşür (parlak yansıma)
          .replace(
            "#include <roughnessmap_fragment>",
            `#include <roughnessmap_fragment>
            roughnessFactor = mix(roughnessFactor, 0.18, isWindowPixel);`
          )
          // Gece yanan pencerelere emissive ekle
          .replace(
            "#include <emissivemap_fragment>",
            `#include <emissivemap_fragment>
            totalEmissiveRadiance += winEmissive;`
          )
          // X-Ray kamera-drone koridoru (mevcut özellik korundu)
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
      group.add(cityMesh);
    }
  }

  // InstancedMesh Çatı Ekipmanları
  const dummy = new THREE.Object3D();

  // 1) Asansör / Merdiven Çatı Kuleleri
  if (penthouseTransforms.length > 0) {
    const geo = new THREE.BoxGeometry(1, 1, 1);
    geo.translate(0, 0.5, 0);
    const mat = new THREE.MeshStandardMaterial({ color: 0x7c8a99, roughness: 0.82, metalness: 0.12 });
    const mesh = new THREE.InstancedMesh(geo, mat, penthouseTransforms.length);
    mesh.castShadow = true;
    mesh.receiveShadow = true;
    for (let i = 0; i < penthouseTransforms.length; i++) {
      const t = penthouseTransforms[i];
      dummy.position.set(t.x, t.y, t.z);
      dummy.rotation.set(0, t.rotY, 0);
      dummy.scale.set(t.sx, t.sy, t.sz);
      dummy.updateMatrix();
      mesh.setMatrixAt(i, dummy.matrix);
    }
    mesh.instanceMatrix.needsUpdate = true;
    group.add(mesh);
  }

  // 2) HVAC / Klima Üniteleri
  if (hvacTransforms.length > 0) {
    const geo = new THREE.BoxGeometry(1, 1, 1);
    geo.translate(0, 0.5, 0);
    const mat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, roughness: 0.55, metalness: 0.45 });
    const mesh = new THREE.InstancedMesh(geo, mat, hvacTransforms.length);
    mesh.castShadow = true;
    for (let i = 0; i < hvacTransforms.length; i++) {
      const t = hvacTransforms[i];
      dummy.position.set(t.x, t.y, t.z);
      dummy.rotation.set(0, t.rotY, 0);
      dummy.scale.set(t.sx, t.sy, t.sz);
      dummy.updateMatrix();
      mesh.setMatrixAt(i, dummy.matrix);
    }
    mesh.instanceMatrix.needsUpdate = true;
    group.add(mesh);
  }

  // 3) Güneş Panelleri (Solar Arrays)
  if (solarTransforms.length > 0) {
    const geo = new THREE.BoxGeometry(1, 1, 1);
    const mat = new THREE.MeshStandardMaterial({
      color: 0x1e3a5f,
      roughness: 0.22,
      metalness: 0.65,
    });
    const mesh = new THREE.InstancedMesh(geo, mat, solarTransforms.length);
    for (let i = 0; i < solarTransforms.length; i++) {
      const t = solarTransforms[i];
      dummy.position.set(t.x, t.y, t.z);
      dummy.rotation.set(0.32, t.rotY, 0);
      dummy.scale.set(t.sx, t.sy, t.sz);
      dummy.updateMatrix();
      mesh.setMatrixAt(i, dummy.matrix);
    }
    mesh.instanceMatrix.needsUpdate = true;
    group.add(mesh);
  }

  // 4) Yüksek Bina Antenleri & Kırmızı Uçuş İkaz Işıkları (Aviation Beacons)
  if (beaconTransforms.length > 0) {
    const mastGeo = new THREE.CylinderGeometry(0.08, 0.14, 1.0, 6);
    mastGeo.translate(0, 0.5, 0);
    const mastMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.7, roughness: 0.3 });
    const mastMesh = new THREE.InstancedMesh(mastGeo, mastMat, beaconTransforms.length);

    const bulbGeo = new THREE.SphereGeometry(0.32, 8, 8);
    const bulbMat = new THREE.MeshBasicMaterial({ color: 0xff2a2a });
    const bulbMesh = new THREE.InstancedMesh(bulbGeo, bulbMat, beaconTransforms.length);

    for (let i = 0; i < beaconTransforms.length; i++) {
      const t = beaconTransforms[i];
      dummy.position.set(t.x, t.y, t.z);
      dummy.rotation.set(0, 0, 0);
      dummy.scale.set(1, t.h, 1);
      dummy.updateMatrix();
      mastMesh.setMatrixAt(i, dummy.matrix);

      dummy.position.set(t.x, t.y + t.h + 0.15, t.z);
      dummy.scale.set(1, 1, 1);
      dummy.updateMatrix();
      bulbMesh.setMatrixAt(i, dummy.matrix);
    }
    mastMesh.instanceMatrix.needsUpdate = true;
    bulbMesh.instanceMatrix.needsUpdate = true;
    group.add(mastMesh);
    group.add(bulbMesh);
  }

  // 5) Balkonlar
  if (balconies.length > 0) {
    const slab = new THREE.BoxGeometry(1, 0.16, 1.15);
    const front = new THREE.BoxGeometry(1, 0.85, 0.08);
    front.translate(0, 0.5, 0.53);
    const back = new THREE.BoxGeometry(1, 0.85, 0.08);
    back.translate(0, 0.5, -0.53);
    const geo = mergeGeometries([slab, front, back], false); // iki yüz de korkuluk: cephe yönünden bağımsız
    const mat = xrayInstanced(new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.8 }), xrayUniforms);
    const mesh = new THREE.InstancedMesh(geo, mat, balconies.length);
    const c = new THREE.Color();
    balconies.forEach((t, i) => {
      dummy.position.set(t.x, t.y, t.z);
      dummy.rotation.set(0, t.rotY, 0);
      dummy.scale.set(t.w, 1, 1);
      dummy.updateMatrix();
      mesh.setMatrixAt(i, dummy.matrix);
      mesh.setColorAt(i, c.copy(t.color).offsetHSL(0, 0, 0.03));
    });
    mesh.receiveShadow = true;
    mesh.onBeforeRender = () => mat.color.setScalar(buildingThemeUniforms.uIsDay.value > 0.5 ? 1 : 0.42);
    group.add(mesh);
  }

  // 6) Güneş enerjili su ısıtıcıları (güneye bakan panel + yatay depo)
  if (heaters.length > 0) {
    const paint = (g, hex) => {
      const c = new THREE.Color(hex);
      const n = g.attributes.position.count;
      const a = new Float32Array(n * 3);
      for (let i = 0; i < n; i++) a.set([c.r, c.g, c.b], i * 3);
      g.setAttribute("color", new THREE.BufferAttribute(a, 3));
      return g;
    };
    const panel = new THREE.BoxGeometry(1.9, 0.08, 1.7);
    panel.rotateX(0.72);
    panel.translate(0, 0.75, 0.3);
    const tank = new THREE.CylinderGeometry(0.28, 0.28, 1.7, 10);
    tank.rotateZ(Math.PI / 2);
    tank.translate(0, 1.55, -0.45);
    const geo = mergeGeometries([paint(panel, 0x1c2f4a), paint(tank, 0xe5e9ee)], false);
    const mat = xrayInstanced(new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.35, metalness: 0.3 }), xrayUniforms);
    const mesh = new THREE.InstancedMesh(geo, mat, heaters.length);
    heaters.forEach((t, i) => mesh.setMatrixAt(i, dummy.matrix.makeTranslation(t.x, t.y, t.z)));
    group.add(mesh);
  }

  // 7) Cami kubbeleri
  for (const d of domes) {
    const mesh = new THREE.Mesh(
      new THREE.SphereGeometry(1, 28, 14, 0, Math.PI * 2, 0, Math.PI / 2),
      new THREE.MeshStandardMaterial({ color: 0x7d8d97, roughness: 0.45, metalness: 0.35 })
    );
    mesh.scale.set(d.r, d.h, d.r);
    mesh.position.set(d.x, d.y, d.z);
    mesh.castShadow = true;
    group.add(mesh);
  }

  return group;
}
