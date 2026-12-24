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
    "primary": 10.0,
    "primary_link": 8.0,
    "secondary": 8.5,
    "secondary_link": 7.0,
    "tertiary": 7.0,
    "residential": 5.5,
    "unclassified": 5.0,
    "service": 3.8,
    "pedestrian": 4.2,
}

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


def _parse_osm_height(tags: Dict[str, str], way_id: str, area: float) -> float:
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

    # Gerçekçi deterministik bina yüksekliği (Balçova / İEÜ kampüsü mimarisi)
    btype = tags.get("building", "yes").lower()
    r = _det_rand01(way_id)
    if btype in ("university", "dormitory"):
        base = 24.0 + r * 20.0  # 24m - 44m kampüs blokları
    elif btype == "apartments":
        base = 26.0 + r * 24.0  # 26m - 50m apartman blokları
    elif btype in ("school", "public", "commercial"):
        base = 16.0 + r * 14.0
    elif btype == "mosque":
        base = 18.0 + r * 8.0
    elif btype in ("roof", "greenhouse"):
        base = 5.0 + r * 3.0
    else:
        if area > 850.0:
            base = 28.0 + r * 26.0  # 28m - 54m büyük blok / kuleler
        elif area > 350.0:
            base = 18.0 + r * 20.0  # 18m - 38m orta-büyük yapılar
        elif area > 140.0:
            base = 12.0 + r * 14.0  # 12m - 26m apartmanlar
        else:
            base = 8.0 + r * 9.0    # 8m - 17m küçük yapılar

    return round(base, 1)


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

    b_idx = 0
    for way in root.findall("way"):
        tags = {t.attrib["k"]: t.attrib["v"] for t in way.findall("tag")}
        nd_refs = [nd.attrib["ref"] for nd in way.findall("nd")]
        pts = [nodes[r] for r in nd_refs if r in nodes]
        if len(pts) < 2:
            continue

        # Binalar
        if "building" in tags and len(pts) >= 4:
            # Kapalı poligon son noktayı tekrar ediyorsa kırp
            if pts[0] == pts[-1]:
                poly = pts[:-1]
            else:
                poly = pts
            if len(poly) < 3:
                continue

            xs = [p[0] for p in poly]
            ys = [p[1] for p in poly]
            pmin_x, pmax_x = min(xs), max(xs)
            pmin_y, pmax_y = min(ys), max(ys)

            # Aktif uçuş bölgesi dışında kalanları atla
            if pmax_x < min_bx or pmin_x > max_bx or pmax_y < min_by or pmin_y > max_by:
                continue

            # Yer pedlerinin (DEPOT, CS1, CS2, SL1, SL2) tam üzerine binen yapıları temizle
            blocks_ground_pad = any(
                _point_near_polygon(gx, gy, pmin_x, pmin_y, pmax_x, pmax_y, 13.0)
                for gx, gy in GROUND_PADS
            )
            if blocks_ground_pad:
                continue

            area = _polygon_area(poly)
            if area < 18.0:
                continue

            way_id = way.attrib.get("id", str(b_idx))
            height = _parse_osm_height(tags, way_id, area)

            cx = round(sum(xs) / len(xs), 1)
            cy = round(sum(ys) / len(ys), 1)

            if terrain is not None:
                v_zs = [get_terrain_elevation(px, py, terrain) for px, py in poly]
                min_gz = min(v_zs)
                max_gz = max(v_zs)
                ground_z = get_terrain_elevation(cx, cy, terrain)
            else:
                min_gz = 0.0
                max_gz = 0.0
                ground_z = 0.0

            # Havadaki hedeflerin tam altındaki binalar hedefi bloke etmesin (tz yerel yer üstü AGL)
            for tx, ty, tz in AERIAL_TARGETS:
                if _point_near_polygon(tx, ty, pmin_x, pmin_y, pmax_x, pmax_y, 8.0):
                    height = min(height, max(8.0, round(tz - 9.0, 1)))

            base_z = round(min_gz - 1.5, 2)
            roof_z = round(max_gz + height, 2)

            buildings.append(
                {
                    "id": b_idx,
                    "osm_id": way_id,
                    "type": tags.get("building", "yes"),
                    "name": tags.get("name", ""),
                    "height": height,
                    "ground_z": round(ground_z, 2),
                    "base_z": base_z,
                    "roof_z": roof_z,
                    "cx": cx,
                    "cy": cy,
                    "bbox": [round(pmin_x, 1), round(pmin_y, 1), round(pmax_x, 1), round(pmax_y, 1)],
                    "polygon": [[p[0], p[1]] for p in poly],
                }
            )
            b_idx += 1

        # Yollar
        elif "highway" in tags:
            hw = tags["highway"]
            width = ROAD_WIDTHS.get(hw)
            if width is None:
                continue
            clipped = [
                [p[0], p[1]]
                for p in pts
                if (min_bx - 40) <= p[0] <= (max_bx + 40) and (min_by - 40) <= p[1] <= (max_by + 40)
            ]
            if len(clipped) >= 2:
                roads.append(
                    {
                        "type": hw,
                        "width": width,
                        "points": clipped,
                    }
                )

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
        "terrain": terrain_payload,
    }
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
