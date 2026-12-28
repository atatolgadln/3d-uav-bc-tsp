/**
 * Kalın rota çizgileri (ekran pikseli cinsinden sabit kalınlık) ve ekran boyutu sınırlı etiketler.
 * Her çizgi üç kattır: binaların arkasından görünen soluk iz, koyu kenar, renkli çekirdek.
 */
import * as THREE from "three";
import { LineSegments2 } from "three/addons/lines/LineSegments2.js";
import { LineSegmentsGeometry } from "three/addons/lines/LineSegmentsGeometry.js";
import { LineMaterial } from "three/addons/lines/LineMaterial.js";

export const OPT_COLOR = 0x00e0c6;
export const NAIVE_COLOR = 0xff2d55;
const EDGE = 0x08111f;

export class RouteLine {
  constructor(parent, color, width, capacity, order) {
    this.capacity = capacity;
    this.data = new Float32Array(capacity * 6);
    this.buffer = new THREE.InstancedInterleavedBuffer(this.data, 6, 1);
    this.buffer.setUsage(THREE.DynamicDrawUsage);
    this.geo = new LineSegmentsGeometry();
    this.geo.setAttribute("instanceStart", new THREE.InterleavedBufferAttribute(this.buffer, 3, 0));
    this.geo.setAttribute("instanceEnd", new THREE.InterleavedBufferAttribute(this.buffer, 3, 3));
    this.group = new THREE.Group();
    const layer = (c, w, opacity, depthTest, k) => {
      const mat = new LineMaterial({ color: c, linewidth: w, transparent: true, opacity, depthTest, depthWrite: false });
      mat.toneMapped = false;
      const mesh = new LineSegments2(this.geo, mat);
      mesh.frustumCulled = false;
      mesh.renderOrder = order + k;
      this.group.add(mesh);
    };
    layer(color, width, 0.45, false, 0);
    layer(EDGE, width + 2.5, 0.8, true, 1);
    layer(color, width, 1, true, 2);
    parent.add(this.group);
    this.shown = true;
    this.clear();
  }

  clear() {
    this.last = null;
    this.count = 0;
    this._sync();
  }

  _sync() {
    this.geo.instanceCount = this.count;
    this.group.visible = this.shown && this.count > 0;
  }

  setShown(v) {
    this.shown = v;
    this._sync();
  }

  add(p, minStep = 0) {
    if (this.last && this.last.distanceTo(p) < minStep) return;
    if (this.last) {
      if (this.count >= this.capacity) {
        this.data.copyWithin(0, 6);
        this.count = this.capacity - 1;
      }
      const o = this.count * 6;
      this.last.toArray(this.data, o);
      p.toArray(this.data, o + 3);
      this.count++;
      this.buffer.needsUpdate = true;
      this._sync();
    }
    this.last = p.clone();
  }

  setPoints(points) {
    this.clear();
    // Uzun bacaklar bölünür: kameranın arkasına uzanan tek parça çizgi yanlış kalınlıkta çiziliyor
    points.forEach((p, i) => {
      const from = points[i - 1];
      const n = from ? Math.ceil(from.distanceTo(p) / 12) : 1;
      for (let k = 1; k < n; k++) this.add(from.clone().lerp(p, k / n));
      this.add(p, 0.01);
    });
  }
}

/** Etiketin ekrandaki yüksekliğini maxPx ile sınırlar (yakınlaşınca ekranı kaplamasın). */
const _w = new THREE.Vector3();
export function capSprite(sprite, camera, viewH, minPx, maxPx) {
  const base = (sprite.userData.base ??= sprite.scale.clone());
  sprite.getWorldPosition(_w).applyMatrix4(camera.matrixWorldInverse);
  const pxPerUnit = viewH / (2 * Math.tan((camera.fov * Math.PI) / 360) * Math.max(0.5, -_w.z));
  const k = THREE.MathUtils.clamp(base.y * pxPerUnit, minPx, maxPx) / (base.y * pxPerUnit);
  sprite.scale.set(base.x * k, base.y * k, 1);
}
