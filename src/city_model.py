"""
Balçova şehir ayrıntıları: bina yükseklik/çatıları, isimli sokaklar, kaldırımlar, parklar, ağaçlar

osm_map.py'nin ürettiği haritayı iki kaynakla zenginleştirir:
  - OSM (.osm)             : sokak adı, tek yön, köprü, park / okul / saha / otopark alanları, durak, yaya geçidi
  - balcova_details.json   : uydu görüntüsünden çıkarılan çatı türü, çatı rengi, gölgeden yükseklik, ağaçlar
                             (tools/extract_city_details.py üretir; yükseklikler TAHMİNDİR)
"""

from __future__ import annotations

import json
import math
from collections import defaultdict
from pathlib import Path
from statistics import median
from typing import Any, Dict, Iterable, List, Optional, Tuple

Pt = Tuple[float, float]

STATION_STEP_M = 4.0
WALK_TYPES = {"footway", "steps", "pedestrian", "path", "cycleway"}
MAJOR_TYPES = {"primary", "secondary", "tertiary"}

# Hedef asfalt genişliği (m, tek OSM çizgisi için). Bina araları daha darsa yol daralır.
ASPHALT_WIDTHS = {
    "motorway": 11.5, "motorway_link": 7.0, "primary": 9.5, "primary_link": 6.0, "secondary": 8.0,
    "secondary_link": 6.0, "tertiary": 7.0, "tertiary_link": 5.5, "residential": 6.4,
    "living_street": 5.0, "unclassified": 6.0, "service": 4.4, "track": 3.2,
    "pedestrian": 4.2, "footway": 2.2, "steps": 2.4, "path": 1.8, "cycleway": 2.2,
}
SIDEWALK_WIDTHS = {
    "primary": 2.6, "secondary": 2.2, "tertiary": 1.9, "residential": 1.6, "living_street": 1.4, "unclassified": 1.5,
}

# Görüntüde elle incelenen, otomatik gölge ölçümünün yanıldığı yapılar (m, tahmini)
HEIGHT_OVERRIDES = {
    "402048814": 65.0,   # Ramada Encore kulesi (gölge + çatı kaymasından)
    "6031617_0": 14.0,   # Ege Park (kulenin gölgesi AVM ölçümünü bozuyor)
    "402048814_0": 65.0,
}
SHOP_NAMES = ("AVM", "Alışveriş", "Ege Park", "Koçtaş", "CarrefourSA", "Batıgöz")

AREA_KINDS = {
    ("leisure", "park"): "park", ("leisure", "garden"): "park", ("leisure", "playground"): "playground",
    ("leisure", "pitch"): "pitch", ("landuse", "grass"): "grass", ("landuse", "meadow"): "grass",
    ("landuse", "orchard"): "orchard", ("landuse", "forest"): "forest", ("natural", "wood"): "forest",
    ("natural", "heath"): "heath", ("amenity", "parking"): "parking", ("amenity", "school"): "school",
}


def load_details(path: Path) -> Dict[str, Any]:
    if not path.is_file():
        return {}
    return json.loads(path.read_text(encoding="utf-8"))


# --------------------------------------------------------------------------- binalar
def _area(poly: List[List[float]]) -> float:
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(poly, poly[1:] + poly[:1]))) / 2


def _set_height(b: Dict[str, Any], h: float) -> None:
    b["height"] = round(h, 1)
    b["roof_z"] = round(b["max_ground_z"] + b["height"], 2)
    b["flat_roof_z"] = b["height"]


def _snap_floors(h: float, area: float) -> float:
    """Konutlarda ölçülen yüksekliği tam kata yuvarlar (kat ~3 m + su basmanı)."""
    if area > 800.0:
        return h
    return max(1, round((h - 1.0) / 3.0)) * 3.0 + 1.0


def refine_buildings(buildings: List[Dict[str, Any]], details: Dict[str, Any]) -> None:
    """Rastgele yükseklikleri uydu gölgesi tahminiyle değiştirir, çatı ve kullanım bilgisi ekler."""
    info = details.get("buildings", {})
    if not info:
        return
    known: List[Tuple[float, float, float, float]] = []
    for b in buildings:
        d = info.get(b["osm_id"], {})
        if d.get("src") == "shadow" and not b.get("model"):
            known.append((b["cx"], b["cy"], _area(b["polygon"]), min(45.0, max(3.6, d["h"]))))

    def around(b: Dict[str, Any], area: float) -> float:
        for radius, ratio in ((70, 1.8), (130, 2.5), (260, 4.0)):
            hs = [h for x, y, a, h in known
                  if abs(x - b["cx"]) < radius and abs(y - b["cy"]) < radius and 1 / ratio < a / area < ratio]
            if len(hs) >= 4:
                return median(hs)
        return 9.0

    for b in buildings:
        if b.get("model"):
            continue
        d = info.get(b["osm_id"], {})
        area = _area(b["polygon"])
        src = b.pop("tagged", False) and "osm"
        if src:
            pass
        elif b["osm_id"] in HEIGHT_OVERRIDES:
            _set_height(b, HEIGHT_OVERRIDES[b["osm_id"]])
            src = "image"
        elif d.get("src") == "shadow":
            _set_height(b, _snap_floors(min(45.0, max(3.6, d["h"])), area))
            src = "shadow"
        else:
            h = max(around(b, area), min(45.0, d.get("h", 0.0)))
            if area < 40.0 and "h" not in d:
                h = 3.6  # kulübe / trafo / eklenti
            _set_height(b, _snap_floors(h, area))
            src = "neighbours"
        if b["type"] in ("university", "dormitory") and src != "osm" and b["height"] < 10.0:
            _set_height(b, 10.0)
        if b["type"] == "mosque" and b["height"] < 13.0:
            _set_height(b, 13.0)
        b["height_src"] = src
        if "roof" in d:
            b["roof"] = d["roof"]
            b["roof_rgb"] = d["rgb"]
        if any(s in b["name"] for s in SHOP_NAMES):
            b["use"] = "mall"


def minaret_obstacles(buildings: List[Dict[str, Any]], next_id: int) -> List[Dict[str, Any]]:
    """Her caminin bir köşesine minare ekler (yeri temsilidir); drone'lar için engel sayılır."""
    out = []
    for b in buildings:
        if b["type"] != "mosque" and b.get("use") != "mosque":
            continue
        poly = b["polygon"]
        n = len(poly)
        k = max(range(n), key=lambda i: poly[i][0] + poly[i][1])  # kuzeydoğu köşe
        dx, dy = b["cx"] - poly[k][0], b["cy"] - poly[k][1]
        L = math.hypot(dx, dy) or 1.0
        x, y = poly[k][0] + dx / L * 2.2, poly[k][1] + dy / L * 2.2
        r = 1.2
        ring = [[round(x + r * math.cos(a * math.pi / 4), 2), round(y + r * math.sin(a * math.pi / 4), 2)] for a in range(8)]
        m = {key: b[key] for key in ("ground_z", "min_ground_z", "max_ground_z", "base_z", "flat_base_z")}
        m.update({
            "id": next_id + len(out), "osm_id": b["osm_id"] + "_minaret", "type": "minaret", "name": "",
            "cx": round(x, 1), "cy": round(y, 1), "polygon": ring, "model": "minaret",
            "bbox": [round(x - r, 1), round(y - r, 1), round(x + r, 1), round(y + r, 1)],
        })
        _set_height(m, max(28.0, b["height"] + 12.0))
        out.append(m)
    return out


# --------------------------------------------------------------------------- sokaklar
class _Edges:
    """Bina kenarları için ızgara dizini."""

    CELL = 12.0

    def __init__(self, buildings: List[Dict[str, Any]]):
        self.grid: Dict[Tuple[int, int], List[Tuple[Pt, Pt]]] = defaultdict(list)
        for b in buildings:
            p = b["polygon"]
            for u, v in zip(p, p[1:] + p[:1]):
                for i in range(int(min(u[0], v[0]) // self.CELL), int(max(u[0], v[0]) // self.CELL) + 1):
                    for j in range(int(min(u[1], v[1]) // self.CELL), int(max(u[1], v[1]) // self.CELL) + 1):
                        self.grid[(i, j)].append((u, v))

    def near(self, x: float, y: float) -> Iterable[Tuple[Pt, Pt]]:
        ci, cj = int(x // self.CELL), int(y // self.CELL)
        for i in range(ci - 1, ci + 2):
            for j in range(cj - 1, cj + 2):
                yield from self.grid.get((i, j), ())

    def side_gaps(self, x: float, y: float, tx: float, ty: float, half: float, reach: float) -> Tuple[float, float]:
        """İstasyonun solunda ve sağında (yol boyunca ±half m içinde) ilk bina kenarına uzaklık."""
        left = right = reach
        for u, v in self.near(x, y):
            su, lu = (u[0] - x) * tx + (u[1] - y) * ty, -(u[0] - x) * ty + (u[1] - y) * tx
            sv, lv = (v[0] - x) * tx + (v[1] - y) * ty, -(v[0] - x) * ty + (v[1] - y) * tx
            if max(su, sv) < -half or min(su, sv) > half:
                continue
            if abs(sv - su) > 1e-9:  # kenarı [-half, half] aralığına kırp
                t0, t1 = sorted(((-half - su) / (sv - su), (half - su) / (sv - su)))
                t0, t1 = max(0.0, t0), min(1.0, t1)
                lu, lv = lu + (lv - lu) * t0, lu + (lv - lu) * t1
            if lu * lv <= 0:
                left = right = 0.0
            elif lu > 0:
                left = min(left, lu, lv)
            else:
                right = min(right, -lu, -lv)
        return left, right


def _stations(pts: List[List[float]]) -> List[Tuple[float, float, float, float]]:
    """Çizgiyi ~4 m aralıklı (x, y, teğet) istasyonlarına böler; köşelerde teğet ortalanır."""
    raw: List[List[float]] = []
    for a, b in zip(pts, pts[1:]):
        L = math.dist(a, b)
        if L < 0.05:
            continue
        n = max(1, math.ceil(L / STATION_STEP_M))
        raw += [[a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n] for i in range(n)]
    raw.append(list(pts[-1]))
    out = []
    for i, p in enumerate(raw):
        q0, q1 = raw[max(0, i - 1)], raw[min(len(raw) - 1, i + 1)]
        L = math.dist(q0, q1) or 1.0
        out.append((p[0], p[1], (q1[0] - q0[0]) / L, (q1[1] - q0[1]) / L))
    return out


def _smooth(v: List[float]) -> List[float]:
    """Genişliği yumuşatır ama hiçbir istasyonda ölçülen boşluğu aşmaz."""
    n = len(v)
    return [min(v[i], (v[max(0, i - 1)] + v[i] + v[min(n - 1, i + 1)]) / 3) for i in range(n)]


def build_profiles(roads: List[Dict[str, Any]], buildings: List[Dict[str, Any]]) -> None:
    """Her yola istasyon başına [x, y, tx, ty, solAsfalt, sağAsfalt, solKaldırım, sağKaldırım] ekler."""
    edges = _Edges(buildings)
    st_of = [_stations(r["points"]) for r in roads]

    # Bölünmüş caddelerde (aynı ad, tek yön) orta refüje kaldırım çizilmez
    twin: Dict[Tuple[int, int], List[Tuple[float, float, int, str]]] = defaultdict(list)
    for i, r in enumerate(roads):
        if r.get("oneway") and r["type"] in MAJOR_TYPES:
            for s in st_of[i]:
                twin[(int(s[0] // 15), int(s[1] // 15))].append((s[0], s[1], i, r["name"]))

    def has_twin(x: float, y: float, i: int, name: str) -> bool:
        cx, cy = int(x // 15), int(y // 15)
        return any(
            k != i and nm == name and math.hypot(px - x, py - y) < 11.0
            for a in range(cx - 1, cx + 2) for b in range(cy - 1, cy + 2)
            for px, py, k, nm in twin.get((a, b), ())
        )

    for i, r in enumerate(roads):
        if r.get("bridge"):
            half, walk = r["width"] / 2, 0.0
            r["profile"] = [[round(v, 2) for v in s] + [half, half, 0, 0] for s in st_of[i]]
            continue
        target = ASPHALT_WIDTHS[r["type"]] / 2
        is_walk = r["type"] in WALK_TYPES
        walk = SIDEWALK_WIDTHS.get(r["type"], 0.0)
        cols: List[List[float]] = [[], []]
        gaps: List[List[float]] = [[], []]
        for x, y, tx, ty in st_of[i]:
            for side, gap in enumerate(edges.side_gaps(x, y, tx, ty, 2.4, 11.5)):
                room = gap - 0.15 - (min(walk, 0.9) if walk else 0.0)
                floor = 0.5 if is_walk else 1.4
                cols[side].append(min(target, max(room, min(floor, max(0.4, gap - 0.1)))))
                gaps[side].append(gap)
        half = [_smooth(c) for c in cols]
        prof = []
        for k, (x, y, tx, ty) in enumerate(st_of[i]):
            row = [round(x, 2), round(y, 2), round(tx, 3), round(ty, 3), round(half[0][k], 2), round(half[1][k], 2)]
            for side, sgn in ((0, 1), (1, -1)):
                w = min(walk, gaps[side][k] - 0.05 - half[side][k]) if walk else 0.0
                if w > 0 and r.get("oneway") and r["type"] in MAJOR_TYPES:
                    ox, oy = x - ty * sgn * 13.0, y + tx * sgn * 13.0
                    if has_twin(ox, oy, i, r["name"]):
                        w = min(w, 0.35)
                row.append(round(w, 2) if w >= 0.3 else 0)
            prof.append(row)
        r["profile"] = prof
        r["width"] = round(median(p[4] + p[5] for p in prof), 1)


def facade_fronts(buildings: List[Dict[str, Any]], roads: List[Dict[str, Any]]) -> None:
    """Balkonların yerleşeceği, sokağa en yakın cepheyi (kenar numarası) seçer."""
    grid: Dict[Tuple[int, int], List[Pt]] = defaultdict(list)
    for r in roads:
        if r["type"] not in WALK_TYPES:
            for s in r["profile"]:
                grid[(int(s[0] // 25), int(s[1] // 25))].append((s[0], s[1]))
    for b in buildings:
        if b.get("model"):
            continue
        p = b["polygon"]
        best = (30.0, -1)
        for k, (u, v) in enumerate(zip(p, p[1:] + p[:1])):
            if math.dist(u, v) < 4.5:
                continue
            mx, my = (u[0] + v[0]) / 2, (u[1] + v[1]) / 2
            ci, cj = int(mx // 25), int(my // 25)
            for i in range(ci - 1, ci + 2):
                for j in range(cj - 1, cj + 2):
                    for q in grid.get((i, j), ()):
                        d = math.hypot(q[0] - mx, q[1] - my)
                        if d < best[0]:
                            best = (d, k)
        if best[1] >= 0:
            b["front"] = best[1]


def street_labels(roads: List[Dict[str, Any]], bounds: Tuple[float, float, float, float]) -> List[Dict[str, Any]]:
    """Sokak adlarının yazılacağı noktalar: her ad için en az bir, uzun caddelerde ~130 m'de bir."""
    by_name: Dict[str, List[Tuple[float, List[List[float]], Dict[str, Any]]]] = defaultdict(list)
    for r in roads:
        if not r["name"]:
            continue
        prof = [s for s in r["profile"] if bounds[0] < s[0] < bounds[1] and bounds[2] < s[1] < bounds[3]]
        if len(prof) >= 2:
            by_name[r["name"]].append((len(prof) * STATION_STEP_M, prof, r))
    out: List[Dict[str, Any]] = []
    for name in sorted(by_name):
        placed: List[Pt] = []
        for length, prof, r in sorted(by_name[name], key=lambda t: -t[0]):
            count = max(1, round(length / 130.0))
            for c in range(count):
                k = min(len(prof) - 1, int(len(prof) * (c + 0.5) / count))
                s = prof[k]
                if any(math.dist(s[:2], q) < 85.0 for q in placed):
                    continue
                placed.append((s[0], s[1]))
                ang = math.atan2(s[3], s[2])
                if ang > math.pi / 2 or ang <= -math.pi / 2:
                    ang += math.pi if ang <= 0 else -math.pi
                out.append({
                    "name": name, "x": s[0], "y": s[1], "angle": round(ang, 3), "type": r["type"],
                    "room": round(min(length, 60.0) * 0.8, 1), "half": min(s[4], s[5]),
                })
    return out


def _near_polygon(x: float, y: float, edges: _Edges, dist: float) -> bool:
    for u, v in edges.near(x, y):
        dx, dy = v[0] - u[0], v[1] - u[1]
        t = max(0.0, min(1.0, ((x - u[0]) * dx + (y - u[1]) * dy) / (dx * dx + dy * dy or 1.0)))
        if math.hypot(x - u[0] - t * dx, y - u[1] - t * dy) < dist:
            return True
    return False


class _Pavement:
    """Bir noktanın asfaltta olup olmadığını hızlı sorgular."""

    def __init__(self, roads: List[Dict[str, Any]], walks: bool = False):
        self.grid: Dict[Tuple[int, int], List[List[float]]] = defaultdict(list)
        for r in roads:
            if r.get("bridge") or (r["type"] in WALK_TYPES and not walks):
                continue
            for s in r["profile"]:
                self.grid[(int(s[0] // 10), int(s[1] // 10))].append(s)

    def covers(self, x: float, y: float, margin: float) -> bool:
        ci, cj = int(x // 10), int(y // 10)
        for i in range(ci - 1, ci + 2):
            for j in range(cj - 1, cj + 2):
                for s in self.grid.get((i, j), ()):
                    dx, dy = x - s[0], y - s[1]
                    if abs(dx * s[2] + dy * s[3]) < 2.6:
                        lat = -dx * s[3] + dy * s[2]
                        if -s[5] - margin < lat < s[4] + margin:
                            return True
        return False


def street_signs(roads: List[Dict[str, Any]], buildings: List[Dict[str, Any]],
                 bounds: Tuple[float, float, float, float]) -> List[Dict[str, Any]]:
    """İki farklı isimli sokağın kesiştiği köşelere sokak tabelası direği yerleştirir."""
    at: Dict[Pt, Dict[str, Tuple[float, float]]] = defaultdict(dict)
    for r in roads:
        if not r["name"] or r["type"] in WALK_TYPES:
            continue
        pts = r["points"]
        for k, p in enumerate(pts):
            q = pts[k + 1] if k + 1 < len(pts) else pts[k - 1]
            at[(p[0], p[1])].setdefault(r["name"], (q[0] - p[0], q[1] - p[1]))
    edges, asphalt = _Edges(buildings), _Pavement(roads)
    out: List[Dict[str, Any]] = []
    for (x, y), names in sorted(at.items()):
        if len(names) < 2 or not (bounds[0] < x < bounds[1] and bounds[2] < y < bounds[3]):
            continue
        key = sorted(names)[:2]
        if any(math.hypot(s["x"] - x, s["y"] - y) < 22.0 or
               (s["key"] == key and math.hypot(s["x"] - x, s["y"] - y) < 60.0) for s in out):
            continue
        spot = None
        for rad in (4.5, 6.0, 7.5, 9.0, 11.0):
            for a in range(16):
                px, py = x + rad * math.cos(a * math.pi / 8), y + rad * math.sin(a * math.pi / 8)
                if not asphalt.covers(px, py, 0.35) and not _near_polygon(px, py, edges, 0.5):
                    spot = (px, py)
                    break
            if spot:
                break
        if spot:
            out.append({
                "x": round(spot[0], 2), "y": round(spot[1], 2), "key": key,
                "plates": [{"name": n, "angle": round(math.atan2(names[n][1], names[n][0]), 3)} for n in key],
            })
    for s in out:
        del s["key"]
    return out


# --------------------------------------------------------------------------- alanlar, ağaçlar, noktalar
def _inside(x: float, y: float, poly: List[List[float]]) -> bool:
    c = False
    j = len(poly) - 1
    for i in range(len(poly)):
        (xi, yi), (xj, yj) = poly[i][:2], poly[j][:2]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            c = not c
        j = i
    return c


def collect_areas(ways: List[Tuple[str, Dict[str, str], List[Pt]]], bounds: Tuple[float, float, float, float]) -> List[Dict[str, Any]]:
    out = []
    for wid, tags, pts in ways:
        if "building" in tags or len(pts) < 4 or pts[0] != pts[-1]:
            continue
        kind = next((AREA_KINDS[(k, tags[k])] for k in ("leisure", "landuse", "natural", "amenity")
                     if (k, tags.get(k)) in AREA_KINDS), None)
        if kind is None:
            continue
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        if max(xs) < bounds[0] or min(xs) > bounds[1] or max(ys) < bounds[2] or min(ys) > bounds[3]:
            continue
        a = {"osm_id": wid, "kind": kind, "name": tags.get("name", ""), "polygon": [[p[0], p[1]] for p in pts[:-1]]}
        if kind == "pitch":
            a["sport"] = tags.get("sport", "")
        out.append(a)
    # Büyük alanlar altta, küçükler üstte boyansın
    out.sort(key=lambda a: -_area(a["polygon"]))
    return out


def place_trees(details: Dict[str, Any], roads: List[Dict[str, Any]], buildings: List[Dict[str, Any]],
                keep_clear: List[List[List[float]]], pads: List[Pt]) -> List[List[float]]:
    """Görüntüde bulunan ağaçlardan yola, binaya ve inişe ayrılan alanlara denk gelenleri eler."""
    asphalt, edges = _Pavement(roads, walks=True), _Edges(buildings)
    out = []
    for x, y, s in details.get("trees", []):
        if any(math.hypot(x - px, y - py) < 14.0 for px, py in pads):
            continue
        if asphalt.covers(x, y, 0.6) or _near_polygon(x, y, edges, 1.8):
            continue
        if any(_inside(x, y, p) for p in keep_clear):
            continue
        out.append([x, y, s])
    return out


def collect_points(root: Any, nodes: Dict[str, Pt], roads: List[Dict[str, Any]],
                   bounds: Tuple[float, float, float, float]) -> Dict[str, Any]:
    """Yaya geçitleri ve otobüs durakları (OSM düğümleri)."""
    asphalt = [(s, r) for r in roads if r["type"] not in WALK_TYPES and not r.get("bridge") for s in r["profile"]]
    crossings, stops = [], []
    for node in root.findall("node"):
        tags = {t.attrib["k"]: t.attrib["v"] for t in node.findall("tag")}
        x, y = nodes[node.attrib["id"]]
        if not tags or not (bounds[0] < x < bounds[1] and bounds[2] < y < bounds[3]):
            continue
        kind = tags.get("highway")
        if kind not in ("crossing", "bus_stop") or not asphalt:
            continue
        s, _ = min(asphalt, key=lambda t: (t[0][0] - x) ** 2 + (t[0][1] - y) ** 2)
        d = math.hypot(s[0] - x, s[1] - y)
        if kind == "crossing" and d < 6.0:
            crossings.append({"x": s[0], "y": s[1], "tx": s[2], "ty": s[3], "left": s[4], "right": s[5]})
        elif kind == "bus_stop" and d < 25.0:
            lat = -(x - s[0]) * s[3] + (y - s[1]) * s[2]
            off = (s[4] + 1.7) if lat >= 0 else -(s[5] + 1.7)
            stops.append({"name": tags.get("name", ""), "x": round(s[0] - s[3] * off, 2), "y": round(s[1] + s[2] * off, 2),
                          "tx": s[2], "ty": s[3], "side": 1 if lat >= 0 else -1})
    return {"crossings": crossings, "bus_stops": stops}


def enrich(city: Dict[str, Any], details: Dict[str, Any], root: Any, nodes: Dict[str, Pt],
           ways: List[Tuple[str, Dict[str, str], List[Pt]]], bounds: Tuple[float, float, float, float],
           pads: List[Pt], next_id: int) -> None:
    buildings, roads = city["buildings"], city["roads"]
    mosque_ids = {wid for wid, tags, _ in ways if "building" in tags and tags.get("amenity") == "place_of_worship"}
    for b in buildings:
        if b["osm_id"] in mosque_ids:
            b["use"] = "mosque"
    refine_buildings(buildings, details)
    buildings += minaret_obstacles(buildings, next_id)
    build_profiles(roads, buildings)
    facade_fronts(buildings, roads)
    clear = [st["park"] for st in city["metro_stations"]]
    city["areas"] = [a for a in collect_areas(ways, bounds) if a["osm_id"] not in {"1294920337"}]
    clear += [a["polygon"] for a in city["areas"] if a["kind"] in ("pitch", "playground")]
    city["street_labels"] = street_labels(roads, bounds)
    city["street_signs"] = street_signs(roads, buildings, bounds)
    city["trees"] = place_trees(details, roads, buildings, clear, pads)
    city["green"] = details.get("green")
    city.update(collect_points(root, nodes, roads, bounds))
    city["details_source"] = details.get("source", "")
    city["building_count"] = len(buildings)


__all__: Optional[List[str]] = ["enrich", "load_details"]
