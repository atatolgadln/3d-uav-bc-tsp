"""
Balçova haritası için bina / bitki örtüsü ayrıntılarını uydu görüntüsünden çıkarır.

OSM'de Balçova binalarının neredeyse hiçbirinde kat sayısı ve çatı bilgisi yok. Bu araç her binayı
tek tek inceleyip missions/balcova_details.json dosyasını üretir (görüntünün kendisi saklanmaz):

  - çatı türü ve rengi : çatı poligonunun içindeki piksellerden (kiremit / kırmızı / beton / gri metal)
  - yükseklik          : çatının kuzey-batısına düşen gölgenin uzunluğundan. Gölge komşu binaya
                         çarpıyorsa yalnızca alt sınır bilinir ("shadow_min").
  - ağaçlar, yeşil alan: yeşil piksellerden

Çekim: Esri World Imagery (Vantor WV02, 2025-10-12, 0.5 m). Güneş yönü gölgelerden, güneş yüksekliği
tarih + enlem + yönden hesaplandı. Yükseklikler TAHMİNDİR; ölçülmüş kabul edilmemelidir.

Kullanım:  python tools/extract_city_details.py <görüntü önbelleği klasörü>
"""
import io
import json
import math
import sys
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))
from osm_map import DEFAULT_ORIGIN_LAT, DEFAULT_ORIGIN_LON, EARTH_RADIUS_M, load_campus_map  # noqa: E402
from terrain import get_terrain_elevation, load_terrain_dem  # noqa: E402

X0, X1, Y0, Y1 = -260.0, 760.0, -200.0, 800.0  # incelenen pencere (ENU metre)
ZOOM = 19
SHADOW_AZ = math.radians(21.0)      # gölge yönü: kuzeyden batıya
SUN_COT = 1.13                      # cot(güneş yüksekliği ~41.5°)
LEAN = (0.07, 0.40)                 # çatının görüntüde metre yükseklik başına kayması
GROUND_SHIFT = (3.0, 1.0)           # zemin seviyesinde görüntü - OSM kayması (m)
REL = (-math.sin(SHADOW_AZ) * SUN_COT - LEAN[0], math.cos(SHADOW_AZ) * SUN_COT - LEAN[1])
REL_LEN = math.hypot(*REL)          # 1 m yükseklik = çatı kenarından bu kadar görünür gölge


def fetch_mosaic(cache: Path) -> Image.Image:
    out = cache / "mosaic.png"
    if out.is_file():
        return Image.open(out).convert("RGB")

    def pixel(x, y):
        lat = DEFAULT_ORIGIN_LAT + math.degrees(y / EARTH_RADIUS_M)
        lon = DEFAULT_ORIGIN_LON + math.degrees(x / (EARTH_RADIUS_M * math.cos(math.radians(DEFAULT_ORIGIN_LAT))))
        n = 256 * 2 ** ZOOM
        return (lon + 180) / 360 * n, (1 - math.asinh(math.tan(math.radians(lat))) / math.pi) / 2 * n

    a, b = pixel(X0, Y1), pixel(X1, Y0)
    tx = range(int(a[0] // 256), int(b[0] // 256) + 1)
    ty = range(int(a[1] // 256), int(b[1] // 256) + 1)

    def get(t):
        url = f"https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{ZOOM}/{t[1]}/{t[0]}"
        with urllib.request.urlopen(url, timeout=30) as r:
            return t, Image.open(io.BytesIO(r.read())).convert("RGB")

    im = Image.new("RGB", (len(tx) * 256, len(ty) * 256))
    with ThreadPoolExecutor(6) as ex:
        for t, tile in ex.map(get, [(i, j) for i in tx for j in ty]):
            im.paste(tile, ((t[0] - tx[0]) * 256, (t[1] - ty[0]) * 256))
    ox, oy = tx[0] * 256, ty[0] * 256
    im = im.crop((int(a[0] - ox), int(a[1] - oy), int(b[0] - ox), int(b[1] - oy)))
    im.save(out)
    return im


def main() -> None:
    cache = Path(sys.argv[1])
    cache.mkdir(parents=True, exist_ok=True)
    im = fetch_mosaic(cache)
    W, H = im.size
    sx, sy = W / (X1 - X0), H / (Y1 - Y0)
    rgb = np.asarray(im.filter(ImageFilter.GaussianBlur(1.0))).astype(np.float32)
    R, G, B = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    lum = rgb.mean(2)
    gy, gx = np.gradient(lum)
    gy = -gy
    green = (G > R + 2) & (G > B + 8) & (lum < 125)
    dark = (lum < 52) & ~((G > R + 10) & (G > B + 14))

    def col(x):
        return np.clip(((x - X0) * sx).astype(int), 0, W - 1)

    def row(y):
        return np.clip(((Y1 - y) * sy).astype(int), 0, H - 1)

    def to_px(p, off=(0.0, 0.0)):
        return ((p[0] + off[0] - X0) * sx, (Y1 - p[1] - off[1]) * sy)

    terrain = load_terrain_dem(ROOT / "missions" / "balcova_dem.json")
    city = load_campus_map(ROOT / "missions" / "ieu_campus_3d.osm")
    blds = [b for b in city["buildings"] if not b.get("model")]

    # --- 1) Her çatının görüntüdeki yerini bul (poligon kenarı - görüntü kenarı eşleştirme) ---
    dxs, dys = np.meshgrid(np.arange(-3, 8.1, 0.5), np.arange(-4, 13.1, 0.5), indexing="ij")
    dxs, dys = dxs.ravel(), dys.ravel()
    prior = np.exp(-0.5 * (((dxs - 3.5) / 3.0) ** 2 + ((dys - 2.5) / 4.0) ** 2))
    info = []
    for b in blds:
        q = b["polygon"]
        signed = sum(u[0] * v[1] - v[0] * u[1] for u, v in zip(q, q[1:] + q[:1]))
        pts, nrm = [], []
        for u, v in zip(q, q[1:] + q[:1]):
            L = math.dist(u, v)
            n = int(L / 0.6)
            for i in range(n):
                t = (i + 0.5) / n
                pts.append((u[0] + (v[0] - u[0]) * t, u[1] + (v[1] - u[1]) * t))
                nrm.append(((v[1] - u[1]) / L, -(v[0] - u[0]) / L))
        pts, nrm = np.array(pts), np.array(nrm) * (1 if signed > 0 else -1)
        step = max(1, len(pts) // 220)
        P, N = pts[::step], nrm[::step]
        ix, iy = col(P[:, :1] + dxs), row(P[:, 1:] + dys)
        s = np.minimum(np.abs(gx[iy, ix] * N[:, :1] + gy[iy, ix] * N[:, 1:]), 30).mean(0)
        k = int((s / s.mean() * (0.75 + 0.25 * prior)).argmax())
        info.append({"b": b, "P": pts, "N": nrm, "off": (float(dxs[k]), float(dys[k])), "area": abs(signed) / 2})

    owner = Image.new("I", (W, H), 0)
    draw = ImageDraw.Draw(owner)
    for i, it in enumerate(info):
        draw.polygon([to_px(p, it["off"]) for p in it["b"]["polygon"]], fill=i + 1)
    owner = np.asarray(owner)

    # --- 2) Çatı sınıfı + gölge uzunluğu ---
    out = {}
    d = (REL[0] / REL_LEN, REL[1] / REL_LEN)
    ls = np.arange(0.5, 48, 0.4)
    for i, it in enumerate(info):
        b, off = it["b"], it["off"]
        xs = [p[0] + off[0] for p in b["polygon"]]
        ys = [p[1] + off[1] for p in b["polygon"]]
        c0, c1 = int(col(np.array(min(xs)))), int(col(np.array(max(xs)))) + 1
        r0, r1 = int(row(np.array(max(ys)))), int(row(np.array(min(ys)))) + 1
        px = rgb[r0:r1, c0:c1][(owner[r0:r1, c0:c1] == i + 1)]
        lit = px[px.mean(1) > 60] if len(px) else px
        rec = {}
        if len(lit) >= 12:
            r, g, bl = lit[:, 0], lit[:, 1], lit[:, 2]
            warm = (r - bl > 38) & (r - g > 16)
            red = warm & (r - g > 45) & (g - bl < 14)
            f_warm, f_red = float(warm.mean()), float(red.mean())
            if f_warm > 0.45:
                cls = "red" if f_red > 0.5 * f_warm else "tile"
                c = np.median(lit[warm], 0)
            else:
                c = np.median(lit, 0)
                L = float(c.mean())
                cls = "white" if L > 168 else "metal" if (c[2] >= c[0] - 2 and L < 150) else "flat"
            rec["roof"] = cls
            rec["warm"] = round(f_warm, 2)
            rec["rgb"] = [int(v) for v in c]

        face = it["N"][:, 0] * d[0] + it["N"][:, 1] * d[1] > 0.55
        E = it["P"][face][::2]
        if len(E) >= 4:
            ix, iy = col(E[:, :1] + off[0] + d[0] * ls), row(E[:, 1:] + off[1] + d[1] * ls)
            dk, ow = dark[iy, ix], owner[iy, ix]
            runs, cens = [], []
            for a in range(len(E)):
                gap, last = 0.0, 0.0
                blocked = False
                for j, l in enumerate(ls):
                    if ow[a, j] not in (0, i + 1):
                        blocked = True
                        break
                    if dk[a, j]:
                        gap, last = 0.0, l
                    else:
                        gap += 0.4
                        if gap > 1.8:
                            break
                runs.append(last)
                cens.append(blocked)
            runs, cens = np.array(runs), np.array(cens)
            free = runs[~cens]
            sl = 10.0
            gz0 = get_terrain_elevation(b["cx"], b["cy"], terrain)
            gz1 = get_terrain_elevation(b["cx"] - math.sin(SHADOW_AZ) * sl, b["cy"] + math.cos(SHADOW_AZ) * sl, terrain)
            fall = max(-0.25, min(0.25, (gz0 - gz1) / sl))  # yokuş aşağı gölge uzar
            conv = (1 - SUN_COT * fall) / REL_LEN
            if len(free) >= max(4, 0.35 * len(runs)) and np.median(free) > 1.5:
                rec["h"] = round(float(np.percentile(free, 60)) * conv, 1)
                rec["src"] = "shadow"
            elif len(runs) and np.percentile(runs, 75) > 1.5:
                rec["h"] = round(float(np.percentile(runs, 75)) * conv, 1)
                rec["src"] = "shadow_min"
        out[b["osm_id"]] = rec

    # --- 3) Ağaçlar ve yeşil alan ızgarası (zemin koordinatına kaydırılmış) ---
    solid = Image.new("L", (W, H), 0)
    draw = ImageDraw.Draw(solid)
    for b in city["buildings"]:
        draw.polygon([to_px(p) for p in b["polygon"]], fill=255)
    for r in city["roads"]:
        if r["type"] not in ("footway", "steps", "path"):
            draw.line([to_px(p) for p in r["points"]], fill=255, width=int((r["width"] + 1.0) * sx))
    solid = np.asarray(solid.filter(ImageFilter.MaxFilter(5))) > 0

    gsum = np.pad(green.astype(np.int32).cumsum(0).cumsum(1), ((1, 0), (1, 0)))
    dsum = np.pad((lum * green).cumsum(0, dtype=np.float64).cumsum(1), ((1, 0), (1, 0)))

    def box(S, x, y, half):
        a, c = int(col(np.array(x - half))), int(col(np.array(x + half)))
        t, e = int(row(np.array(y + half))), int(row(np.array(y - half)))
        n = max(1, (c - a) * (e - t))
        return (S[e, c] - S[t, c] - S[e, a] + S[t, a]) / n

    rng = np.random.default_rng(20251012)
    trees = []
    for gyy in np.arange(Y0 + 5, Y1 - 5, 5.0):
        for gxx in np.arange(X0 + 5, X1 - 5, 5.0):
            x, y = gxx + rng.uniform(-1.7, 1.7), gyy + rng.uniform(-1.7, 1.7)
            if solid[int(row(np.array(y))), int(col(np.array(x)))]:
                continue
            ix, iy = x + GROUND_SHIFT[0], y + GROUND_SHIFT[1]
            f = box(gsum, ix, iy, 2.0)
            if f > 0.62 and box(dsum, ix, iy, 2.0) / f < 82:  # koyu yeşil = ağaç, açık yeşil = çim
                trees.append([round(x, 1), round(y, 1), round(0.7 + 0.5 * box(gsum, ix, iy, 4.0) + rng.uniform(-0.1, 0.15), 2)])

    cell = 5.0
    nx, ny = int((X1 - X0) / cell), int((Y1 - Y0) / cell)
    cover = "".join(
        str(min(9, int(10 * box(gsum, X0 + (i + 0.5) * cell + GROUND_SHIFT[0], Y0 + (j + 0.5) * cell + GROUND_SHIFT[1], 3.5))))
        for j in range(ny) for i in range(nx)
    )
    res = {
        "source": "Esri World Imagery (Vantor WV02, 2025-10-12) görüntüsünden türetilmiş tahminler",
        "buildings": out,
        "trees": trees,
        "green": {"min_x": X0, "min_y": Y0, "cell": cell, "nx": nx, "ny": ny, "rows": cover},
    }
    (ROOT / "missions" / "balcova_details.json").write_text(json.dumps(res, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")

    from collections import Counter
    print("bina", len(out), Counter(v.get("roof") for v in out.values()), Counter(v.get("src") for v in out.values()))
    print("agac", len(trees))
    for src in ("shadow", "shadow_min"):
        h = [v["h"] for v in out.values() if v.get("src") == src]
        print(src, [round(float(np.percentile(h, p)), 1) for p in (5, 25, 50, 75, 95)])
    by = {it["b"]["osm_id"]: it for it in info}
    for k, v in out.items():
        it = by[k]
        if it["b"]["name"] or it["area"] > 800:
            print(k, it["b"]["name"], round(it["area"]), it["off"], v)


if __name__ == "__main__":
    main()
