/**
 * Zemin dokusu: uydu görüntüsünden çıkarılan yeşil örtü + OSM park, okul, saha ve otopark alanları
 * tek bir kanvasa boyanır. Kanvasın dışı (harita penceresinin ötesi) düz zemin rengiyle devam eder.
 */

import * as THREE from "three";

const SIZE = 2048;
const BASE = [190, 182, 164]; // kuru toprak / beton karışımı
const AREA_FILL = {
  park: "rgba(116,150,84,0.62)", grass: "rgba(122,154,86,0.85)", orchard: "rgba(132,146,86,0.7)",
  forest: "rgba(78,110,62,0.8)", heath: "rgba(160,150,104,0.7)", parking: "rgba(120,123,128,0.95)",
  school: "rgba(186,172,150,0.75)", playground: "rgba(196,120,84,0.95)", pitch: "rgba(80,132,88,1)",
};

function hash(i, j) {
  let h = Math.imul(i, 374761393) + Math.imul(j, 668265263);
  h = Math.imul(h ^ (h >>> 13), 1274126177);
  return ((h ^ (h >>> 16)) >>> 0) / 4294967296;
}

/** Dönen nesne: {texture, window:{minX, minY, size}} */
export function paintGround(map) {
  const g = map.green;
  if (!g) return null;
  const win = { minX: g.min_x, minY: g.min_y, w: g.nx * g.cell, h: g.ny * g.cell };

  // 1) Yeşil oran ızgarası: küçük kanvasa yazılıp yumuşatılarak büyütülür
  const small = document.createElement("canvas");
  small.width = g.nx;
  small.height = g.ny;
  const sc = small.getContext("2d");
  const img = sc.createImageData(g.nx, g.ny);
  for (let j = 0; j < g.ny; j++) {
    for (let i = 0; i < g.nx; i++) {
      const v = g.rows.charCodeAt(j * g.nx + i) - 48;
      const k = ((g.ny - 1 - j) * g.nx + i) * 4;
      const f = Math.min(1, v / 7);
      const n = (hash(i, j) - 0.5) * 16;
      img.data[k] = BASE[0] + (98 - BASE[0]) * f + n;
      img.data[k + 1] = BASE[1] + (126 - BASE[1]) * f + n;
      img.data[k + 2] = BASE[2] + (70 - BASE[2]) * f + n * 0.7;
      img.data[k + 3] = 255;
    }
  }
  sc.putImageData(img, 0, 0);

  const canvas = document.createElement("canvas");
  canvas.width = SIZE;
  canvas.height = SIZE;
  const c = canvas.getContext("2d");
  c.imageSmoothingEnabled = true;
  c.imageSmoothingQuality = "high";
  c.drawImage(small, 0, 0, SIZE, SIZE);
  const sx = SIZE / win.w, sy = SIZE / win.h;
  const X = (x) => (x - win.minX) * sx;
  const Y = (y) => SIZE - (y - win.minY) * sy;

  // 2) OSM alanları
  const path = (poly) => {
    c.beginPath();
    poly.forEach(([x, y], i) => (i ? c.lineTo(X(x), Y(y)) : c.moveTo(X(x), Y(y))));
    c.closePath();
  };
  for (const a of map.areas || []) {
    path(a.polygon);
    c.fillStyle = a.kind === "pitch" && a.sport === "basketball" ? "rgba(168,84,62,1)" : AREA_FILL[a.kind];
    c.fill();
    if (a.kind === "pitch") {
      c.strokeStyle = "rgba(255,255,255,0.9)";
      c.lineWidth = 1.2;
      c.stroke();
      if (a.polygon.length === 4) { // orta çizgi: uzun kenarların ortalarını birleştirir
        const p = a.polygon;
        const d = (u, v) => Math.hypot(u[0] - v[0], u[1] - v[1]);
        const k = d(p[0], p[1]) > d(p[1], p[2]) ? 0 : 1;
        const m = (u, v) => [(u[0] + v[0]) / 2, (u[1] + v[1]) / 2];
        const q0 = m(p[k], p[k + 1]), q1 = m(p[k + 2], p[(k + 3) % 4]);
        c.beginPath();
        c.moveTo(X(q0[0]), Y(q0[1]));
        c.lineTo(X(q1[0]), Y(q1[1]));
        c.stroke();
        c.beginPath();
        c.arc(X((q0[0] + q1[0]) / 2), Y((q0[1] + q1[1]) / 2), 2.2 * sx, 0, Math.PI * 2);
        c.stroke();
      }
    } else if (a.kind === "parking") {
      c.save();
      c.clip();
      c.strokeStyle = "rgba(235,235,230,0.55)";
      c.lineWidth = 0.6;
      const xs = a.polygon.map((p) => p[0]), ys = a.polygon.map((p) => p[1]);
      for (let y = Math.min(...ys) + 2; y < Math.max(...ys); y += 11) {
        for (let x = Math.min(...xs); x < Math.max(...xs); x += 2.6) {
          c.beginPath();
          c.moveTo(X(x), Y(y));
          c.lineTo(X(x), Y(y + 4.8));
          c.stroke();
        }
      }
      c.restore();
    }
  }

  // 3) Kenarlarda düz zemine geçiş (doku dışı bölge kenar pikselini sürdürür)
  const edge = SIZE * 0.035;
  const solid = `rgb(${BASE.join(",")})`, clear = `rgba(${BASE.join(",")},0)`;
  for (const [x0, y0, x1, y1] of [[0, 0, edge, 0], [SIZE, 0, SIZE - edge, 0], [0, 0, 0, edge], [0, SIZE, 0, SIZE - edge]]) {
    const gr = c.createLinearGradient(x0, y0, x1, y1);
    gr.addColorStop(0, solid);
    gr.addColorStop(0.12, solid);
    gr.addColorStop(1, clear);
    c.fillStyle = gr;
    c.fillRect(0, 0, SIZE, SIZE);
  }

  const texture = new THREE.CanvasTexture(canvas);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  return { texture, win };
}

/** Zemin geometrisine ENU koordinatından doku koordinatı yazar. */
export function setGroundUv(geo, win) {
  const pos = geo.attributes.position;
  const uv = new Float32Array(pos.count * 2);
  for (let i = 0; i < pos.count; i++) {
    uv[i * 2] = (pos.getX(i) - win.minX) / win.w;
    uv[i * 2 + 1] = (-pos.getZ(i) - win.minY) / win.h;
  }
  geo.setAttribute("uv", new THREE.BufferAttribute(uv, 2));
}
