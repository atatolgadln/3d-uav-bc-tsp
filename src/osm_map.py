"""
OpenStreetMap (.osm) 3D Kampüs & Şehir Haritası Çözümleyici

missions/ieu_campus_3d.osm dosyasındaki gerçek bina poligonlarını ve yolları
yerel ENU (x=Doğu, y=Kuzey, z=İrtifa) metre koordinatlarına dönüştürür.
3D Web Simülatörü hem görsel render hem de gerçek zamanlı engel algılama
(LiDAR / çarpışma önleme) için bu veriyi kullanır.
"""

from __future__ import annotations

import hashlib
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from city_model import enrich, load_details
from terrain import get_terrain_elevation, load_terrain_dem

EARTH_RADIUS_M = 6_378_137.0
DEFAULT_ORIGIN_LAT = 38.388700
DEFAULT_ORIGIN_LON = 27.044900

# Uçuş alanı etrafındaki aktif harita penceresi (metre)
MAP_BOUNDS = (-240.0, 740.0, -180.0, 720.0)  # min_x, max_x, min_y, max_y

# Yer seviyesindeki iniş/kalkış/şarj pedleri (bu noktaların 14m etrafı temiz bırakılır)
GROUND_PADS: List[Tuple[float, float]] = [
    (0.0, 0.0),      # DEPOT
    (300.0, 250.0),  # CS1
    (450.0, 350.0),  # CS2
    (200.0, 300.0),  # SL1
    (480.0, 400.0),  # SL2
]

# Havadaki standart hedefler (bina bunların tam altındaysa çatı hedef irtifasından alçak tutulur)
AERIAL_TARGETS: List[Tuple[float, float, float]] = [
    (180.0, 120.0, 40.0),
    (420.0, 160.0, 75.0),
    (520.0, 450.0, 90.0),
    (250.0, 500.0, 60.0),
    (90.0, 340.0, 35.0),
]

ROAD_WIDTHS: Dict[str, float] = {
    "motorway": 12.0,
    "motorway_link": 8.0,
    "primary": 10.0,
    "primary_link": 8.0,
    "secondary": 8.5,
    "secondary_link": 7.0,
    "tertiary": 7.0,
    "tertiary_link": 6.0,
    "residential": 5.5,
    "living_street": 5.0,
    "unclassified": 5.0,
    "service": 3.8,
    "pedestrian": 4.2,
    "footway": 2.4,
    "steps": 2.4,
    "path": 2.0,
    "track": 3.2,
    "cycleway": 2.2,
}

# Yer altı metro istasyonları: istasyon kutusu yüzeyde bina değildir; yalnızca OSM'deki giriş
# kanopileri, asansörler ve üstündeki park modellenir. Geometri .osm dosyasından okunur.
METRO_STATIONS: List[Dict[str, Any]] = [
    {
        "osm_id": "1235602573",
        "name": "Çağdaş",
        "opened": "2024",
        "park": "1294920337",
        "canopies": [  # (kanopi way, giriş düğümü, giriş no)
            ("1294920341", "11853795992", "1"),
            ("1294920342", "11802510987", "2"),
        ],
        "elevators": ["1276719823", "1276719824"],
        "stairs": ["1276719821", "1270938060"],  # kanopi altındaki merdivenler (3D modelde)
    },
]
METRO_CANOPY_HEIGHT_M = 5.4
METRO_ELEVATOR_HEIGHT_M = 3.2

_CACHED_MAP: Optional[Dict[str, Any]] = None


def _gps_to_xy(lat: float, lon: float, origin_lat: float, origin_lon: float) -> Tuple[float, float]:
    y = math.radians(lat - origin_lat) * EARTH_RADIUS_M
    x = math.radians(lon - origin_lon) * EARTH_RADIUS_M * math.cos(math.radians(origin_lat))
    return round(x, 2), round(y, 2)


def _polygon_area(pts: List[Tuple[float, float]]) -> float:
    n = len(pts)
    if n < 3:
        return 0.0
    area = 0.0
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        area += x1 * y2 - x2 * y1
    return abs(area) * 0.5


def _det_rand01(seed_str: str) -> float:
    digest = hashlib.md5(seed_str.encode("utf-8")).digest()
    val = int.from_bytes(digest[:4], "big")
    return val / 0xFFFFFFFF


def _tagged_height(tags: Dict[str, str]) -> Optional[float]:
    """OSM'de yazılı yükseklik veya kat sayısı (varsa)."""
    raw_h = tags.get("height") or tags.get("building:height")
    if raw_h:
        cleaned = raw_h.strip().lower().replace("m", "").replace(",", ".").strip()
        try:
            h = float(cleaned)
            if 3.0 <= h <= 160.0:
                return round(h, 1)
        except ValueError:
            pass

    raw_levels = tags.get("building:levels")
    if raw_levels:
        try:
            lv = float(raw_levels.strip().replace(",", "."))
            if 1.0 <= lv <= 45.0:
                return round(lv * 3.6 + 1.5, 1)
        except ValueError:
            pass
    return None


def _parse_osm_height(tags: Dict[str, str], way_id: str, area: float) -> float:
    """OSM yüksekliği, yoksa geçici tahmin (city_model.refine_buildings uydu gölgesiyle değiştirir)."""
    tagged = _tagged_height(tags)
    if tagged is not None:
        return tagged

    # Gerçekçi deterministik bina yüksekliği (Balçova / İEÜ kampüsü gerçek mimarisi)
    btype = tags.get("building", "yes").lower()
    r = _det_rand01(way_id)
    if btype in ("university", "dormitory"):
        base = 16.0 + r * 12.0  # 4-7 katlı kampüs blokları (16m - 28m)
    elif btype == "apartments":
        base = 14.0 + r * 14.0  # 4-8 katlı Balçova apartmanları (14m - 28m)
    elif btype in ("school", "public", "commercial"):
        base = 12.0 + r * 10.0
    elif btype == "mosque":
        base = 16.0 + r * 6.0
    elif btype in ("roof", "greenhouse"):
        base = 4.5 + r * 2.5
    else:
        if area > 950.0:
            base = 16.0 + r * 14.0  # Büyük kampüs / AVM blokları
        elif area > 350.0:
            base = 13.0 + r * 11.0  # Orta-büyük yapılar
        elif area > 140.0:
            base = 10.0 + r * 9.0   # Standart apartmanlar
        else:
            base = 6.5 + r * 6.5    # Küçük yapılar / evler

    return round(base, 1)


def _is_underground(tags: Dict[str, str]) -> bool:
    """location=underground veya negatif layer etiketli yapılar yüzeyde yer kaplamaz."""
    if tags.get("location") == "underground":
        return True
    try:
        return float(tags.get("layer", "0")) < 0
    except ValueError:
        return False


def _build_metro_stations(
    way_pts: Dict[str, List[Tuple[float, float]]],
    nodes: Dict[str, Tuple[float, float]],
) -> List[Dict[str, Any]]:
    """Metro istasyonlarının yüzeydeki parçalarını 3D model için yerel koordinatlarla döndürür."""
    def ring(wid: str) -> List[List[float]]:
        return [[p[0], p[1]] for p in way_pts[wid][:-1]]

    stations: List[Dict[str, Any]] = []
    for st in METRO_STATIONS:
        need = [st["park"], *st["elevators"], *(c[0] for c in st["canopies"])]
        if any(w not in way_pts for w in need) or any(c[1] not in nodes for c in st["canopies"]):
            continue
        stations.append({
            "osm_id": st["osm_id"],
            "name": st["name"],
            "opened": st["opened"],
            "park": ring(st["park"]),
            "canopies": [
                {"ref": ref, "entrance": list(nodes[nid]), "polygon": ring(wid)}
                for wid, nid, ref in st["canopies"]
            ],
            "elevators": [ring(w) for w in st["elevators"]],
        })
    return stations


def _stitch_rings(way_polylines: List[List[Tuple[float, float]]]) -> List[List[Tuple[float, float]]]:
    """OSM multipolygon outer/inner way parçalarını uç uca ekleyip kapalı halkalara dönüştürür."""
    rings: List[List[Tuple[float, float]]] = []
    open_segs: List[List[Tuple[float, float]]] = []

    for pts in way_polylines:
        if len(pts) < 2:
            continue
        if pts[0] == pts[-1] and len(pts) >= 4:
            rings.append(pts[:-1])
        else:
            open_segs.append(list(pts))

    while open_segs:
        curr = open_segs.pop(0)
        changed = True
        while changed and curr[0] != curr[-1]:
            changed = False
            for idx, seg in enumerate(open_segs):
                if seg[0] == curr[-1]:
                    curr.extend(seg[1:])
                    open_segs.pop(idx)
                    changed = True
                    break
                elif seg[-1] == curr[-1]:
                    curr.extend(reversed(seg[:-1]))
                    open_segs.pop(idx)
                    changed = True
                    break
                elif seg[-1] == curr[0]:
                    curr = seg[:-1] + curr
                    open_segs.pop(idx)
                    changed = True
                    break
                elif seg[0] == curr[0]:
                    curr = list(reversed(seg[1:])) + curr
                    open_segs.pop(idx)
                    changed = True
                    break
        if len(curr) >= 4 and curr[0] == curr[-1]:
            rings.append(curr[:-1])
        elif len(curr) >= 3:
            rings.append(curr)

    return rings


def _point_near_polygon(px: float, py: float, min_x: float, min_y: float, max_x: float, max_y: float, margin: float) -> bool:
    return (min_x - margin) <= px <= (max_x + margin) and (min_y - margin) <= py <= (max_y + margin)


def load_campus_map(
    osm_path: Path,
    origin_lat: float = DEFAULT_ORIGIN_LAT,
    origin_lon: float = DEFAULT_ORIGIN_LON,
    force_reload: bool = False,
    dem_path: Optional[Path] = None,
) -> Dict[str, Any]:
    """OSM dosyasından 3D binaları, yolları ve Balçova DEM arazi eğimini okuyup önbelleğe alır."""
    global _CACHED_MAP
    if _CACHED_MAP is not None and not force_reload:
        return _CACHED_MAP

    if dem_path is None:
        dem_path = osm_path.parent / "balcova_dem.json"
    terrain = load_terrain_dem(dem_path, force_reload=force_reload)

    min_bx, max_bx, min_by, max_by = MAP_BOUNDS
    buildings: List[Dict[str, Any]] = []
    roads: List[Dict[str, Any]] = []

    if not osm_path.is_file():
        _CACHED_MAP = {
            "source": "empty",
            "building_count": 0,
            "road_count": 0,
            "buildings": [],
            "roads": [],
            "terrain": None,
        }
        return _CACHED_MAP

    tree = ET.parse(str(osm_path))
    root = tree.getroot()

    nodes: Dict[str, Tuple[float, float]] = {}
    for node in root.findall("node"):
        nid = node.attrib["id"]
        lat = float(node.attrib["lat"])
        lon = float(node.attrib["lon"])
        nodes[nid] = _gps_to_xy(lat, lon, origin_lat, origin_lon)

    way_pts_by_id: Dict[str, List[Tuple[float, float]]] = {}
    all_ways = root.findall("way")
    for way in all_ways:
        wid = way.attrib.get("id", "")
        nd_refs = [nd.attrib["ref"] for nd in way.findall("nd")]
        pts = [nodes[r] for r in nd_refs if r in nodes]
        if wid and len(pts) >= 2:
            way_pts_by_id[wid] = pts

    metro_stations = _build_metro_stations(way_pts_by_id, nodes)
    modeled = {m["osm_id"] for m in metro_stations}
    metro_parts: Dict[str, Tuple[str, float]] = {}  # way id -> (model, yükseklik)
    metro_stairs: set[str] = set()
    for st in METRO_STATIONS:
        if st["osm_id"] in modeled:
            metro_parts.update({c[0]: ("metro_canopy", METRO_CANOPY_HEIGHT_M) for c in st["canopies"]})
            metro_parts.update({w: ("metro_elevator", METRO_ELEVATOR_HEIGHT_M) for w in st["elevators"]})
            metro_stairs.update(st["stairs"])

    b_idx = 0

    def _add_building_poly(
        poly: List[Tuple[float, float]],
        tags: Dict[str, str],
        osm_id: str,
        holes: Optional[List[List[Tuple[float, float]]]] = None,
    ) -> None:
        nonlocal b_idx
        if len(poly) < 3:
            return
        xs = [p[0] for p in poly]
        ys = [p[1] for p in poly]
        pmin_x, pmax_x = min(xs), max(xs)
        pmin_y, pmax_y = min(ys), max(ys)

        # Aktif uçuş bölgesi dışında kalanları atla
        if pmax_x < min_bx or pmin_x > max_bx or pmax_y < min_by or pmin_y > max_by:
            return

        part = metro_parts.get(osm_id)
        area = _polygon_area(poly)
        if area < 12.0 and part is None:
            return

        if _is_underground(tags):
            b_idx += 1  # diğer binaların id'leri (ve cephe renkleri) kaymasın
            return

        height = part[1] if part else _parse_osm_height(tags, osm_id, area)
        cx = round(sum(xs) / len(xs), 1)
        cy = round(sum(ys) / len(ys), 1)

        if terrain is not None:
            v_zs = [get_terrain_elevation(px, py, terrain) for px, py in poly]
            min_gz = min(v_zs)
            max_gz = max(v_zs)
            ground_z = get_terrain_elevation(cx, cy, terrain)
            base_z = round(min_gz - 1.5, 2)
            roof_z = round(max_gz + height, 2)
            flat_base_z = 0.0
            flat_roof_z = round(height, 2)
        else:
            ground_z = 0.0
            min_gz = 0.0
            max_gz = 0.0
            base_z = -1.5
            roof_z = round(height, 2)
            flat_base_z = 0.0
            flat_roof_z = round(height, 2)

        b_dict: Dict[str, Any] = {
            "id": b_idx,
            "osm_id": osm_id,
            "type": tags.get("building", "yes"),
            "name": tags.get("name", ""),
            "height": height,
            "ground_z": round(ground_z, 2),
            "min_ground_z": round(min_gz, 2),
            "max_ground_z": round(max_gz, 2),
            "base_z": base_z,
            "roof_z": roof_z,
            "flat_base_z": flat_base_z,
            "flat_roof_z": flat_roof_z,
            "cx": cx,
            "cy": cy,
            "bbox": [round(pmin_x, 1), round(pmin_y, 1), round(pmax_x, 1), round(pmax_y, 1)],
            "polygon": [[p[0], p[1]] for p in poly],
        }
        if _tagged_height(tags) is not None:
            b_dict["tagged"] = True  # refine_buildings tüketir
        if part:
            b_dict["model"] = part[0]  # engel olarak kalır, görseli metro_station.js çizer
        if holes:
            b_dict["holes"] = [[[p[0], p[1]] for p in h] for h in holes if len(h) >= 3]
        buildings.append(b_dict)
        b_idx += 1

    # 1) OSM Multipolygon Relation binaları (İEÜ C Blok, E Blok, Ege Park, Agora AVM vb.)
    relation_member_way_ids: set[str] = set()
    inner_way_ids: set[str] = set()
    for rel in root.findall("relation"):
        tags = {t.attrib["k"]: t.attrib["v"] for t in rel.findall("tag")}
        if "building" not in tags:
            continue
        rel_id = rel.attrib.get("id", f"rel_{b_idx}")
        outer_segs: List[List[Tuple[float, float]]] = []
        inner_segs: List[List[Tuple[float, float]]] = []
        for m in rel.findall("member"):
            if m.attrib.get("type") != "way":
                continue
            ref = m.attrib.get("ref", "")
            if ref not in way_pts_by_id:
                continue
            role = m.attrib.get("role", "outer")
            relation_member_way_ids.add(ref)
            if role == "inner":
                inner_way_ids.add(ref)
                inner_segs.append(way_pts_by_id[ref])
            else:
                outer_segs.append(way_pts_by_id[ref])

        outer_rings = _stitch_rings(outer_segs)
        inner_rings = _stitch_rings(inner_segs)
        for r_idx, outer in enumerate(outer_rings):
            # Bu outer halkanın içindeki inner delikleri eşleştir
            matched_holes = [
                h for h in inner_rings
                if len(h) >= 3 and _point_in_polygon(h[0][0], h[0][1], [[p[0], p[1]] for p in outer])
            ]
            _add_building_poly(outer, tags, f"{rel_id}_{r_idx}", holes=matched_holes or None)

    # 2) OSM Way binaları ve yolları
    all_tagged: List[Tuple[str, Dict[str, str], List[Tuple[float, float]]]] = []
    towers: List[Tuple[List[Tuple[float, float]], Dict[str, str], str]] = []
    for way in all_ways:
        tags = {t.attrib["k"]: t.attrib["v"] for t in way.findall("tag")}
        wid = way.attrib.get("id", str(b_idx))
        pts = way_pts_by_id.get(wid)
        if not pts or len(pts) < 2:
            continue
        all_tagged.append((wid, tags, pts))

        # Binalar
        if "building" in tags and len(pts) >= 4:
            poly = pts[:-1] if pts[0] == pts[-1] else pts
            if wid in relation_member_way_ids:
                if wid in inner_way_ids:  # avlunun içindeki ayrı bina (Ramada kulesi)
                    towers.append((poly, tags, wid))
                continue
            _add_building_poly(poly, tags, wid)

        # Yollar (segment bazlı kırpma — sınır dışına çıkıp geri giren yollarda bozulma olmaz)
        elif "highway" in tags:
            hw = tags["highway"]
            width = ROAD_WIDTHS.get(hw)
            if width is None:
                continue
            if wid in metro_stairs or tags.get("tunnel") == "yes":
                continue
            meta = {
                "type": hw,
                "width": width,
                "name": tags.get("name", ""),
                "oneway": tags.get("oneway") == "yes",
                "bridge": tags.get("bridge") == "yes",
            }
            cur_seg: List[List[float]] = []
            for p in pts:
                in_box = (min_bx - 40) <= p[0] <= (max_bx + 40) and (min_by - 40) <= p[1] <= (max_by + 40)
                if in_box:
                    cur_seg.append([p[0], p[1]])
                else:
                    if len(cur_seg) >= 2:
                        roads.append({**meta, "points": cur_seg})
                    cur_seg = []
            if len(cur_seg) >= 2:
                roads.append({**meta, "points": cur_seg})

    for poly, tags, wid in towers:  # en sonda: diğer binaların id'leri değişmesin
        _add_building_poly(poly, tags, wid)

    terrain_payload = None
    if terrain is not None:
        terrain_payload = {k: v for k, v in terrain.items() if k != "amsl"}

    _CACHED_MAP = {
        "source": osm_path.name,
        "bounds": list(MAP_BOUNDS),
        "building_count": len(buildings),
        "road_count": len(roads),
        "buildings": buildings,
        "roads": roads,
        "metro_stations": metro_stations,
        "terrain": terrain_payload,
    }
    enrich(
        _CACHED_MAP,
        load_details(osm_path.parent / "balcova_details.json"),
        root,
        nodes,
        all_tagged,
        MAP_BOUNDS,
        GROUND_PADS,
        b_idx,
    )
    return _CACHED_MAP


def _point_in_polygon(px: float, py: float, poly: List[List[float]]) -> bool:
    inside = False
    n = len(poly)
    j = n - 1
    for i in range(n):
        xi, yi = poly[i][0], poly[i][1]
        xj, yj = poly[j][0], poly[j][1]
        if (yi > py) != (yj > py) and px < ((xj - xi) * (py - yi)) / (yj - yi + 1e-12) + xi:
            inside = not inside
        j = i
    return inside


def _dist_point_to_segment(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    abx, aby = bx - ax, by - ay
    len_sq = abx * abx + aby * aby
    if len_sq < 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / len_sq))
    return math.hypot(px - (ax + t * abx), py - (ay + t * aby))


def _dist_to_building(px: float, py: float, b: Dict[str, Any]) -> float:
    poly = b["polygon"]
    if _point_in_polygon(px, py, poly):
        return 0.0
    min_d = float("inf")
    n = len(poly)
    for i in range(n):
        a = poly[i]
        c = poly[(i + 1) % n]
        d = _dist_point_to_segment(px, py, a[0], a[1], c[0], c[1])
        if d < min_d:
            min_d = d
    return min_d


def is_clear_of_buildings(x: float, y: float, buildings: List[Dict[str, Any]], margin: float = 14.0) -> bool:
    """Verilen (x, y) yer noktasının tüm OSM binalarından en az `margin` metre uzak olup olmadığını kontrol eder."""
    for b in buildings:
        min_x, min_y, max_x, max_y = b["bbox"]
        if x < min_x - margin or x > max_x + margin or y < min_y - margin or y > max_y + margin:
            continue
        if _dist_to_building(x, y, b) < margin:
            return False
    return True


def find_nearest_clear_spot(
    x: float,
    y: float,
    buildings: List[Dict[str, Any]],
    min_margin: float = 16.0,
    max_radius: float = 120.0,
    avoid_points: Optional[List[Tuple[float, float]]] = None,
    avoid_dist: float = 28.0,
) -> Tuple[float, float]:
    """(x, y) noktasına en yakın, tüm binalardan en az `min_margin` m ve `avoid_points`'ten `avoid_dist` m uzaktaki açık alanı bulur."""
    def _is_valid(px: float, py: float) -> bool:
        if buildings and not is_clear_of_buildings(px, py, buildings, margin=min_margin):
            return False
        if avoid_points:
            for ax, ay in avoid_points:
                if math.hypot(px - ax, py - ay) < avoid_dist:
                    return False
        return True

    if _is_valid(x, y):
        return round(x, 2), round(y, 2)

    for r in range(4, int(max_radius) + 1, 4):
        steps = max(16, int(2 * math.pi * r / 4.0))
        for k in range(steps):
            ang = (2.0 * math.pi * k) / steps
            cx = x + r * math.cos(ang)
            cy = y + r * math.sin(ang)
            if _is_valid(cx, cy):
                return round(cx, 2), round(cy, 2)
    return round(x, 2), round(y, 2)


def max_building_height_near(x: float, y: float, buildings: List[Dict[str, Any]], margin: float = 12.0) -> float:
    """Verilen (x, y) noktasına `margin` metre içindeki en yüksek binanın yüksekliğini döndürür."""
    max_h = 0.0
    for b in buildings:
        min_x, min_y, max_x, max_y = b["bbox"]
        if x < min_x - margin or x > max_x + margin or y < min_y - margin or y > max_y + margin:
            continue
        if _dist_to_building(x, y, b) <= margin:
            if b["height"] > max_h:
                max_h = b["height"]
    return max_h


def _polygon_centroid(pts: List[Tuple[float, float]]) -> Tuple[float, float]:
    """Poligon alan-ağırlıklı ağırlık merkezi (basit ortalama yetersizse kullanılır)."""
    n = len(pts)
    if n == 0:
        return 0.0, 0.0
    area2 = 0.0
    cx = 0.0
    cy = 0.0
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        cross = x1 * y2 - x2 * y1
        area2 += cross
        cx += (x1 + x2) * cross
        cy += (y1 + y2) * cross
    if abs(area2) < 1e-6:
        return sum(p[0] for p in pts) / n, sum(p[1] for p in pts) / n
    return cx / (3.0 * area2), cy / (3.0 * area2)


def _point_to_polygon_edge_dist(px: float, py: float, poly: List[List[float]]) -> float:
    """Noktanın poligon kenarlarına en kısa mesafesi (içerideyken 0'a yakın değer değil, merkezden uzaklık)."""
    min_d = float("inf")
    n = len(poly)
    for i in range(n):
        a = poly[i]
        c = poly[(i + 1) % n]
        d = _dist_point_to_segment(px, py, a[0], a[1], c[0], c[1])
        if d < min_d:
            min_d = d
    return min_d


def find_building_under(x: float, y: float, buildings: List[Dict[str, Any]], snap_margin: float = 4.0) -> Optional[Dict[str, Any]]:
    """
    (x, y) noktasının altındaki (footprint içi) binayı döndürür. İçeride bina yoksa
    `snap_margin` metre içindeki en yakın binayı (çok yakın hedef/waypoint hizalama) döndürür.
    Aynı footprint içinde birden fazla bina varsa en yüksek çatılı olanı seçer.
    """
    best_inside: Optional[Dict[str, Any]] = None
    for b in buildings:
        min_x, min_y, max_x, max_y = b["bbox"]
        if x < min_x or x > max_x or y < min_y or y > max_y:
            continue
        if _point_in_polygon(x, y, b["polygon"]):
            if best_inside is None or _building_roof_z(b) > _building_roof_z(best_inside):
                best_inside = b
    if best_inside is not None:
        return best_inside

    if snap_margin > 0.0:
        best: Optional[Dict[str, Any]] = None
        best_d = snap_margin + 1e-6
        for b in buildings:
            min_x, min_y, max_x, max_y = b["bbox"]
            if x < min_x - snap_margin or x > max_x + snap_margin or y < min_y - snap_margin or y > max_y + snap_margin:
                continue
            d = _dist_to_building(x, y, b)
            if d <= snap_margin and d < best_d:
                best_d = d
                best = b
        return best
    return None


def _building_roof_z(b: Dict[str, Any]) -> float:
    if "roof_z" in b:
        return float(b["roof_z"])
    return float(b.get("height", 0.0))


def building_roof_z_at(x: float, y: float, buildings: List[Dict[str, Any]], margin: float = 2.5) -> float:
    """
    (x, y) noktasındaki bina varsa çatı üst yüksekliğini (roof_z), yoksa arazideki
    taban kotunu (0.0 / terrain ayarlıysa o kotu) döndürür. Waypoint temas irtifası için kullanılır.
    """
    b = find_building_under(x, y, buildings, snap_margin=0.0)
    if b is not None:
        return _building_roof_z(b)
    # margin içindeki en yakın bina (hedef tam kenardaysa)
    best: Optional[Dict[str, Any]] = None
    best_d = margin + 1e-6
    for cand in buildings:
        min_x, min_y, max_x, max_y = cand["bbox"]
        if x < min_x - margin or x > max_x + margin or y < min_y - margin or y > max_y + margin:
            continue
        d = _dist_to_building(x, y, cand)
        if d <= margin and d < best_d:
            best_d = d
            best = cand
    if best is not None:
        return _building_roof_z(best)
    return float("nan")


def ground_or_roof_z(
    x: float,
    y: float,
    buildings: List[Dict[str, Any]],
    terrain: Optional[Dict[str, Any]] = None,
    roof_snap_margin: float = 4.0,
) -> Dict[str, Any]:
    """
    Bir (x, y) noktası için zemin kotu (terrainZ) ve bina varsa çatı kotu (roof_z) döndürür.
    Dönüş: {"ground_z", "building": b|None, "roof_z", "touch_z", "on_roof"}
    """
    gz = get_terrain_elevation(x, y, terrain)
    b = find_building_under(x, y, buildings, snap_margin=roof_snap_margin)
    if b is not None:
        rz = _building_roof_z(b)
        return {
            "ground_z": gz,
            "building": b,
            "roof_z": rz,
            "touch_z": rz,
            "on_roof": True,
        }
    return {
        "ground_z": gz,
        "building": None,
        "roof_z": gz,
        "touch_z": gz,
        "on_roof": False,
    }


def segment_building_clearance(
    x1: float,
    y1: float,
    z1: float,
    x2: float,
    y2: float,
    z2: float,
    buildings: List[Dict[str, Any]],
    clearance: float = 8.0,
    step: float = 2.0,
) -> float:
    """
    3D rota segmentinin (x1,y1,z1) -> (x2,y2,z2) tüm binaların footprint+yükseklik
    hacmine girmeden geçmesi için gereken minimum üst z seviyesini döndürür.
    Döndürülen değer, segmentin tüm noktalarında z >= değer olmasını garanti eder
    (zaman zaman en yüksek bina + clearance).
    """
    required = z1
    pts_len = math.hypot(x2 - x1, y2 - y1)
    n = max(1, int(math.ceil(pts_len / step)))
    for b in buildings:
        min_x, min_y, max_x, max_y = b["bbox"]
        if (
            max(x1, x2) < min_x - 1.0
            or min(x1, x2) > max_x + 1.0
            or max(y1, y2) < min_y - 1.0
            or min(y1, y2) > max_y + 1.0
        ):
            continue
        roof = _building_roof_z(b) + clearance
        if roof <= required:
            continue
        # Segmentin bina bbox'ından geçip geçmediğini ve iç noktaları test et
        for i in range(n + 1):
            t = i / n
            px = x1 + (x2 - x1) * t
            py = y1 + (y2 - y1) * t
            if px < min_x or px > max_x or py < min_y or py > max_y:
                continue
            if _point_in_polygon(px, py, b["polygon"]):
                required = roof
                break
    return required


def plan_safe_leg_z(
    x1: float,
    y1: float,
    z1: float,
    x2: float,
    y2: float,
    z2: float,
    buildings: List[Dict[str, Any]],
    clearance: float = 10.0,
    step: float = 2.0,
) -> float:
    """
    Bir uçuş bacağı için binaların üzerinden güvenli geçiş irtifası planlar.
    Dönüş: bacak boyunca uçuşun flight Z seviyesi (bina varsa max(roof)+clearance,
    yoksa max(z1, z2)).
    """
    # Segment boyunca en yüksek bina + clearance'ı bul
    max_required = max(z1, z2)
    pts_len = math.hypot(x2 - x1, y2 - y1)
    n = max(1, int(math.ceil(pts_len / step)))
    for b in buildings:
        min_x, min_y, max_x, max_y = b["bbox"]
        if (
            max(x1, x2) < min_x - 1.0
            or min(x1, x2) > max_x + 1.0
            or max(y1, y2) < min_y - 1.0
            or min(y1, y2) > max_y + 1.0
        ):
            continue
        roof = _building_roof_z(b) + clearance
        if roof <= max_required:
            continue
        for i in range(n + 1):
            t = i / n
            px = x1 + (x2 - x1) * t
            py = y1 + (y2 - y1) * t
            if px < min_x or px > max_x or py < min_y or py > max_y:
                continue
            if _point_in_polygon(px, py, b["polygon"]):
                max_required = roof
                break
    return max_required
