/**
 * Realistic Procedural 3D Buildings Builder (60 FPS, Single-Pass Shader + Instanced Rooftop Props)
 *
 * - Procedural facade shader (windows, floor slabs, ground-floor lobby, roof membrane, ground AO)
 * - Dynamic Day / Night window lighting (warm/cool emissive interiors at night, reflective glass by day)
 * - Preserves X-Ray camera-to-drone corridor transparency
 * - Architectural roof parapets (merged geometry)
 * - InstancedMesh rooftop details: HVAC units, elevator penthouses, solar panels, antennas & red aviation beacons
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
  let styleId = 1.0; // 0 = glass/campus, 1 = residential plaster, 2 = commercial/office

  if (b.type === "university" || b.type === "dormitory" || b.type === "school" || b.type === "public") {
    styleId = 0.0;
    // Modern kampüs cepheleri (açık taş grisi, soğuk gümüş, sıcak kum grisi)
    const palette = [0xcbd5e1, 0xbfc9d6, 0xd4cfc7, 0xb8c4d4];
    c.setHex(palette[Math.floor(r * palette.length) % palette.length]);
  } else if (b.type === "commercial" || b.type === "retail" || b.height >= 34) {
    styleId = 2.0;
    // Yüksek bloklar / ticari (antrasit, çelik mavi, modern gri)
    const palette = [0x94a3b8, 0x8899ad, 0xa8b3c2, 0x7c8ea3];
    c.setHex(palette[Math.floor(r * palette.length) % palette.length]);
  } else {
    styleId = 1.0;
    // Balçova / İzmir konut & apartman paleti (krem, kırık beyaz, kum beji, açık terracotta, sıcak gri)
    const palette = [0xdcd5c9, 0xd4c7b4, 0xcfc4b8, 0xc8b5a6, 0xd8d2c7, 0xc2c8d1, 0xd6bfa9];
    c.setHex(palette[Math.floor(r * palette.length) % palette.length]);
  }

  // Hafif ton varyasyonu
  const v = (detHash(b.id * 31 + 7) - 0.5) * 0.08;
  c.offsetHSL(0, 0, v);
  return { color: c, styleId, seed: r };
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
  const parapetGeos = [];

  // Çatı objeleri için yerleşim listeleri
  const hvacTransforms = [];
  const penthouseTransforms = [];
  const solarTransforms = [];
  const beaconTransforms = [];

  for (let i = 0; i < buildings.length; i++) {
    const b = buildings[i];
    if (buildingById) buildingById.set(b.id, b);
    const poly = b.polygon;
    if (!poly || poly.length < 3) continue;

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

    // ENU -> Three.js Y-up
    geo.rotateX(-Math.PI / 2);
    if (baseZ !== 0) {
      geo.translate(0, baseZ, 0);
    }

    const nonIndexed = geo.index ? geo.toNonIndexed() : geo;
    const pos = nonIndexed.attributes.position;
    const count = pos.count;

    const { color: baseCol, styleId, seed } = getBuildingStyle(b);
    const colors = new Float32Array(count * 3);
    const meta = new Float32Array(count * 4);

    for (let v = 0; v < count; v++) {
      colors[v * 3] = baseCol.r;
      colors[v * 3 + 1] = baseCol.g;
      colors[v * 3 + 2] = baseCol.b;

      meta[v * 4] = baseZ;
      meta[v * 4 + 1] = roofZ;
      meta[v * 4 + 2] = styleId;
      meta[v * 4 + 3] = seed;
    }

    nonIndexed.setAttribute("color", new THREE.BufferAttribute(colors, 3));
    nonIndexed.setAttribute("aBldgMeta", new THREE.BufferAttribute(meta, 4));
    if (nonIndexed.attributes.uv) nonIndexed.deleteAttribute("uv");
    bGeos.push(nonIndexed);

    // Çatı parapet ve çatı ekipmanları (yeterince büyük binalar için)
    const { cx, cy, area } = polygonCentroidAndArea(poly);
    if (area > 45 && b.height >= 7.0) {
      const pGeo = createParapetGeometry(poly, roofZ, b.height >= 20 ? 0.9 : 0.65, 0.38);
      if (pGeo) parapetGeos.push(pGeo);
    }

    if (area > 75 && b.height >= 8.0 && pointInPoly(cx, cy, poly)) {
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
      if ((b.type === "university" || b.type === "dormitory" || b.type === "school" || area > 260) && r2 > 0.3) {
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
            float bSeed  = vBldgMeta.w;
            float isRoof = step(0.65, vWorldNormal.y);
            float hAboveBase = max(0.0, vXrayWorldPos.y - bBaseZ);
            float hBelowRoof = max(0.0, bRoofZ - vXrayWorldPos.y);

            float isWindowPixel = 0.0;
            vec3 winEmissive = vec3(0.0);

            if (isRoof > 0.5) {
              // Çatı yüzeyi: gerçekçi membran / çakıl dokusu
              float grain = bldgHash21(floor(vXrayWorldPos.xz * 1.4));
              vec3 roofBase = mix(vec3(0.14, 0.17, 0.22), vec3(0.46, 0.48, 0.51), uIsDay);
              diffuseColor.rgb = roofBase * (0.9 + grain * 0.18);
            } else {
              // Yan duvarlar: triplanar yatay koordinat
              float uCoord = abs(vWorldNormal.x) > abs(vWorldNormal.z)
                ? vXrayWorldPos.z
                : vXrayWorldPos.x;

              // Gece duvar tonu hafifçe daha koyu ve soğuk, gündüz sıcak ve aydınlık
              vec3 wallTint = mix(diffuseColor.rgb * 0.42, diffuseColor.rgb * 0.96, uIsDay);

              // Zemin kat (ilk 3.6m): koyu taş / bazalt kaplama
              float isGroundFloor = 1.0 - smoothstep(3.4, 3.8, hAboveBase);
              vec3 lobbyColor = wallTint * 0.62;
              wallTint = mix(wallTint, lobbyColor, isGroundFloor);

              // Çatı altı saçak/cornice şeridi
              float isCornice = 1.0 - smoothstep(0.55, 0.85, hBelowRoof);
              wallTint = mix(wallTint, wallTint * 0.72, isCornice);

              // Kat ve pencere ızgarası
              float floorH = (bStyle < 0.5) ? 3.6 : (bStyle > 1.5 ? 3.5 : 3.15);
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
              float notTopBand = step(0.95, hBelowRoof);
              float notBottomEdge = step(0.45, hAboveBase);
              isWindowPixel = inWinX * inWinY * notTopBand * notBottomEdge;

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

  // Çatı Parapetleri (Tek Draw Call)
  if (parapetGeos.length > 0) {
    const mergedParapet = mergeGeometries(parapetGeos, false);
    parapetGeos.forEach((g) => g.dispose());
    if (mergedParapet) {
      const pMat = new THREE.MeshStandardMaterial({
        color: 0x64748b,
        roughness: 0.85,
        metalness: 0.12,
      });
      const pMesh = new THREE.Mesh(mergedParapet, pMat);
      pMesh.castShadow = true;
      pMesh.receiveShadow = true;
      group.add(pMesh);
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

  return group;
}
