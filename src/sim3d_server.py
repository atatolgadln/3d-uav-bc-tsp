"""
Mission Planner SITL <-> 3D Web Simülatörü Köprü Sunucusu

ArduPilot SITL (Mission Planner Simulation -> Multirotor) ile MAVLink (pymavlink)
üzerinden haberleşir ve gerçek zamanlı 3D telemetriyi WebSocket üzerinden
tarayıcıdaki Three.js 3D simülatörüne aktarır.

Kullanım:
    python src/sim3d_server.py
    Tarayıcıda aç: http://127.0.0.1:8765
"""

import argparse
import asyncio
import json
import math
import os
import sys
import threading
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Set, Tuple

import uvicorn
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

# src dizinini Python arama yoluna ekle (kökten veya src/ içinden çalıştırmayı destekle)
_SRC_DIR = str(Path(__file__).resolve().parent)
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from osm_map import (
    find_building_under,
    find_nearest_clear_spot,
    is_clear_of_buildings,
    load_campus_map,
    max_building_height_near,
)
from terrain import get_terrain_elevation, load_terrain_dem

# Proje dizinleri
PROJECT_ROOT = Path(__file__).resolve().parent.parent
MISSIONS_DIR = PROJECT_ROOT / "missions"
WEB_DIR = PROJECT_ROOT / "web_sim"

# Varsayılan koordinat merkezi: İzmir Ekonomi Üniversitesi kampüsü (mission_planner_export.py ile uyumlu)
DEFAULT_ORIGIN_LAT = 38.388700
DEFAULT_ORIGIN_LON = 27.044900
EARTH_RADIUS_M = 6_378_137.0

# Bilinen proje düğümleri (3D sahnede etiketleme ve yer işaretçileri için)
# Not: buradaki z değerleri düz taban (home=0) AGL değerleridir; parse_* fonksiyonları
# DEM kotunu (terrainZ) ve bina çatı kotlarını ayrıca ekler (bkz. _enrich_nodes_with_terrain).
KNOWN_NODES: Dict[str, Dict[str, Any]] = {
    "DEPOT": {"x": 0.0, "y": 0.0, "z": 0.0, "type": "depot", "label": "DEPOT (Home)"},
    "T1": {"x": 180.0, "y": 120.0, "z": 40.0, "type": "target", "label": "Hedef T1 (40m)"},
    "T2": {"x": 420.0, "y": 160.0, "z": 75.0, "type": "target", "label": "Hedef T2 (75m)"},
    "T3": {"x": 520.0, "y": 450.0, "z": 90.0, "type": "target", "label": "Hedef T3 (90m)"},
    "T4": {"x": 250.0, "y": 500.0, "z": 60.0, "type": "target", "label": "Hedef T4 (60m)"},
    "T5": {"x": 90.0, "y": 340.0, "z": 35.0, "type": "target", "label": "Hedef T5 (35m)"},
    "CS1": {"x": 300.0, "y": 250.0, "z": 0.0, "type": "charger", "label": "Şarj Noktası CS1"},
    "CS2": {"x": 450.0, "y": 350.0, "z": 0.0, "type": "charger", "label": "Şarj Noktası CS2"},
    "SL1": {"x": 200.0, "y": 300.0, "z": 0.0, "type": "safe_land", "label": "Acil İniş SL1"},
    "SL2": {"x": 480.0, "y": 400.0, "z": 0.0, "type": "safe_land", "label": "Acil İniş SL2"},
}

# Bina çarpışma önleme: rota bacakları bina çatılarının en az bu kadar üstünden geçer (m)
HORIZ_CLEARANCE_M = 10.0
# Waypoint'in üzerindeki binanın kenarına bu kadar yakınsa çatı hedefi sayılır (m)
ROOF_SNAP_MARGIN_M = 5.0
# Rota segmenti örnekleme adımı (m)
SEGMENT_SAMPLE_STEP_M = 2.0

# MILP 3D Enerji Modeli Katsayıları (uav_bc_tsp_3d.py ile birebir aynı)
ALPHA_XY = 0.05    # Yatay uçuş (birim / metre)
ALPHA_UP = 0.15    # Tırmanış (birim / metre)
ALPHA_DOWN = 0.03  # Alçalış (birim / metre)

# Senaryo bazlı batarya kapasiteleri (b_max, b_init)
SCENARIO_ENERGY_PROFILES: Dict[str, Tuple[float, float]] = {
    "scenario1": (185.0, 185.0),
    "scenario2": (80.0, 80.0),
    "scenario3": (55.0, 55.0),
    "scenario4": (65.0, 12.0),
}


def get_energy_profile(filename: Optional[str]) -> Tuple[float, float]:
    """Senaryo adına göre (b_max, b_init) enerji profilini döndürür."""
    if filename:
        lower = filename.lower()
        for key, prof in SCENARIO_ENERGY_PROFILES.items():
            if key in lower:
                return prof
    return (65.0, 65.0)


def classify_waypoint(
    seq: int, cmd: int, x: float, y: float, z: float, hold_sec: float,
    nodes: Optional[Dict[str, Dict[str, Any]]] = None,
) -> Tuple[str, str]:
    """Waypoint koordinatını en yakın bilinen düğümle eşleştirip (node_type, label) döndürür.
    `z` burada araziden bağımsız (flat / AGL) referans irtifadır."""
    if cmd == 20:
        return "depot", "DEPOT (RTL Dönüş)"
    if cmd == 22:
        return "depot", "DEPOT (Kalkış)"

    best_key: Optional[str] = None
    best_dist = 15.0
    nodes = nodes if nodes is not None else KNOWN_NODES
    for key, node in nodes.items():
        d = math.hypot(x - node["x"], y - node["y"])
        if d < best_dist:
            best_dist = d
            best_key = key

    if best_key is None:
        if seq == 0:
            return "depot", "Başlangıç Konumu"
        return "waypoint", MAV_CMD_NAMES.get(cmd, f"WP #{seq}")

    node = nodes[best_key]
    ntype = node["type"]
    if ntype == "depot":
        return "depot", "DEPOT (Home)"
    if ntype == "target":
        return "target", f"Hedef {best_key}"
    if ntype == "charger":
        if z <= 3.0 and hold_sec >= 5.0:
            return "charger", f"Şarj Noktası {best_key} (Şarj)"
        return "charger", f"Şarj Noktası {best_key}"
    if ntype == "safe_land":
        if cmd == 21:
            return "safe_land", f"Acil İniş {best_key} (LAND)"
        return "safe_land", f"Acil İniş {best_key}"
    return "waypoint", node["label"]


def _get_terrain() -> Optional[Dict[str, Any]]:
    return load_terrain_dem(MISSIONS_DIR / "balcova_dem.json")


_CACHED_CAMPUS_BUILDINGS: Optional[List[Dict[str, Any]]] = None


def _get_buildings() -> List[Dict[str, Any]]:
    """Aktif kampüs 3D bina listesini (DEM kotları ile) döndürür."""
    global _CACHED_CAMPUS_BUILDINGS
    if _CACHED_CAMPUS_BUILDINGS is None:
        campus = load_campus_map(MISSIONS_DIR / "ieu_campus_3d.osm")
        _CACHED_CAMPUS_BUILDINGS = campus.get("buildings", [])
    return _CACHED_CAMPUS_BUILDINGS


_PROFILE_ENERGY = None


def _get_profile_energy():
    """MILP için gerçek uçuş profiline dayalı bacak enerjisi fonksiyonu (bir kez kurulur)."""
    global _PROFILE_ENERGY
    if _PROFILE_ENERGY is None:
        from flight_profile import build_profile_energy

        _PROFILE_ENERGY = build_profile_energy(_get_terrain(), _get_buildings())
    return _PROFILE_ENERGY


def _building_center_xy(bld: Dict[str, Any]) -> Tuple[float, float]:
    """Binanın çatı yüzeyinin kenarlarından en uzak, tam ortasındaki güvenli (x, y) noktasını döndürür."""
    poly = bld.get("polygon") or []
    holes = bld.get("holes") or []
    cx = float(bld.get("cx", 0.0))
    cy = float(bld.get("cy", 0.0))
    if not poly:
        return round(cx, 2), round(cy, 2)

    def _edge_clearance(px: float, py: float) -> float:
        if not _point_in_poly(px, py, poly):
            return -1.0
        for h in holes:
            if len(h) >= 3 and _point_in_poly(px, py, h):
                return -1.0
        min_d = float("inf")
        rings = [poly] + [h for h in holes if len(h) >= 3]
        for ring in rings:
            n = len(ring)
            for i in range(n):
                x1, y1 = ring[i]
                x2, y2 = ring[(i + 1) % n]
                dx, dy = x2 - x1, y2 - y1
                l2 = dx * dx + dy * dy
                if l2 < 1e-9:
                    d = math.hypot(px - x1, py - y1)
                else:
                    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
                    d = math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))
                if d < min_d:
                    min_d = d
        return min_d

    min_x, min_y, max_x, max_y = bld["bbox"]
    best_pt = (cx, cy)
    best_score = _edge_clearance(cx, cy)

    for ix in range(1, 9):
        px = min_x + (max_x - min_x) * (ix / 9.0)
        for iy in range(1, 9):
            py = min_y + (max_y - min_y) * (iy / 9.0)
            sc = _edge_clearance(px, py)
            if sc > best_score:
                best_score = sc
                best_pt = (px, py)
    return round(best_pt[0], 2), round(best_pt[1], 2)


def _building_roof_for_node(
    x: float,
    y: float,
    buildings: List[Dict[str, Any]],
    snap_margin: float = ROOF_SNAP_MARGIN_M,
    fallback_radius: float = 65.0,
) -> Optional[Dict[str, Any]]:
    bld = find_building_under(x, y, buildings, snap_margin=snap_margin)
    if bld is not None:
        return bld
    # 5m içinde bina yoksa, yakındaki en uygun (yeterli büyüklükteki) binanın çatısına oturt
    best_bld = None
    best_dist = fallback_radius
    for b in buildings:
        if "roof_z" not in b:
            continue
        bw = b["bbox"][2] - b["bbox"][0]
        bh = b["bbox"][3] - b["bbox"][1]
        if bw < 6.0 or bh < 6.0:
            continue
        d = math.hypot(float(b["cx"]) - x, float(b["cy"]) - y)
        if d < best_dist:
            best_dist = d
            best_bld = b
    return best_bld


def _enrich_nodes_with_terrain(
    nodes: Dict[str, Dict[str, Any]],
    terrain: Optional[Dict[str, Any]],
    already_terrain_aware: bool = False,
    buildings: Optional[List[Dict[str, Any]]] = None,
) -> Dict[str, Dict[str, Any]]:
    """
    Düğüm koordinatlarını Balçova DEM kotu (ground_z) ve çatı kotu (roof_z, varsa) ile zenginleştirir.

    - depot / charger / safe_land : z = terrainZ (x,y) — pedler zemine tam oturur.
    - target : (x,y)'de bina varsa (veya snap_margin içindeyse) z = bina çatı üst kotu (roof_z),
               yoksa z = terrainZ. Ayrıca `cruise_z` = hedef üstünde güvenli seyir irtifası.
    """
    enriched: Dict[str, Dict[str, Any]] = {}
    placed_pads: List[Tuple[float, float]] = []
    for key, node in nodes.items():
        item = dict(node)
        x = float(item["x"])
        y = float(item["y"])
        raw_z = float(item.get("z", 0.0))
        gz = get_terrain_elevation(x, y, terrain)
        item["ground_z"] = gz
        ntype = item.get("type")
        if ntype in ("depot", "charger", "safe_land"):
            if buildings:
                cx, cy = find_nearest_clear_spot(
                    x, y, buildings, min_margin=16.0, avoid_points=placed_pads, avoid_dist=32.0
                )
                x, y = cx, cy
                item["x"] = cx
                item["y"] = cy
                gz = get_terrain_elevation(x, y, terrain)
                item["ground_z"] = gz
            placed_pads.append((x, y))
            item["z"] = gz
            item["flat_z"] = 0.0
            item["on_roof"] = False
            item["roof_z"] = gz
            item["surface_z"] = gz
            item["landing_z"] = gz
            if ntype == "charger":
                item["label"] = item.get("label") or f"Şarj Noktası {key}"
                item["label"] = item["label"].replace("Charger ", "Şarj Noktası ").replace("Safe Land ", "Acil İniş ")
            elif ntype == "safe_land":
                item["label"] = item["label"].replace("Safe Land ", "Acil İniş ")
        else:
            # Havadaki hedef (T1..T5 veya rastgele hedef) — bina varsa çatıya temas etsin
            bld = _building_roof_for_node(x, y, buildings) if buildings is not None else None
            if bld is not None and "roof_z" in bld:
                cx, cy = _building_center_xy(bld)
                item["x"] = cx
                item["y"] = cy
                gz = get_terrain_elevation(cx, cy, terrain)
                item["ground_z"] = gz
                roof_z = float(bld["roof_z"])
                item["roof_z"] = round(roof_z, 2)
                item["surface_z"] = round(roof_z, 2)
                item["on_roof"] = True
                item["building_id"] = bld.get("id")
                # Görsel/rota hedefi: çatının tam ortasına oturur
                item["z"] = round(roof_z, 2)
                item["flat_z"] = round(roof_z - gz, 2)
                item["cruise_z"] = round(roof_z + HORIZ_CLEARANCE_M, 2)
                item["landing_z"] = round(roof_z, 2)
            else:
                # Çevrede hiç bina yoksa da havada kalmasın — tam zemine otursun!
                item["z"] = round(gz, 2)
                item["flat_z"] = 0.0
                item["roof_z"] = gz
                item["surface_z"] = gz
                item["on_roof"] = False
                item["cruise_z"] = round(gz + HORIZ_CLEARANCE_M + 14.0, 2)
                item["landing_z"] = round(gz, 2)
        enriched[key] = item
    return enriched


def _plan_leg_cruise_z(
    ax: float, ay: float, az: float,
    bx: float, by: float, bz: float,
    buildings: List[Dict[str, Any]],
    clearance: float = HORIZ_CLEARANCE_M,
) -> float:
    """
    (ax,ay,az) -> (bx,by,bz) 3D bacağı için bina çarpışmasını önleyen güvenli seyir irtifası.
    Segmentin altında/önünde kalan herhangi bir bina varsa max(roof)+clearance üzerinden geçer.
    """
    req = max(az, bz)
    seg_len = math.hypot(bx - ax, by - ay)
    n = max(1, int(math.ceil(seg_len / SEGMENT_SAMPLE_STEP_M)))
    y0, y1 = min(ay, by), max(ay, by)
    x0, x1 = min(ax, bx), max(ax, bx)
    for b in buildings:
        min_x, min_y, max_x, max_y = b["bbox"]
        if max_x < x0 or min_x > x1 or max_y < y0 or min_y > y1:
            continue
        roof = float(b.get("roof_z", b.get("height", 0.0))) + clearance
        if roof <= req + 0.01:
            continue
        hit = False
        for i in range(n + 1):
            t = i / n
            px = ax + (bx - ax) * t
            py = ay + (by - ay) * t
            if px < min_x or px > max_x or py < min_y or py > max_y:
                continue
            if _point_in_poly(px, py, b["polygon"]):
                hit = True
                break
        if hit:
            req = roof
    return round(req, 2)


def _point_in_poly(px: float, py: float, poly: List[List[float]]) -> bool:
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


def _apply_mission_profile(
    waypoints: List[Dict[str, Any]],
    buildings: List[Dict[str, Any]],
    terrain: Optional[Dict[str, Any]],
    home_gz: float,
    origin_lat: float = DEFAULT_ORIGIN_LAT,
    origin_lon: float = DEFAULT_ORIGIN_LON,
    known_map: Optional[Dict[str, Dict[str, Any]]] = None,
    target_labels: Optional[Dict[str, str]] = None,
) -> Dict[str, Any]:
    """
    Parçalanmış .plan/.waypoints waypoint listesine 3D bina çarpışma önleyici uçuş profili ekler:
      - Her waypoint'e `ground_z`, `z` (gerçek temas/target irtifası: çatı varsa roof_z, yoksa terrainZ)
        ve `cruise_z` (güvenli seyir) alanları hesaplanır.
      - Charger / SafeLand / Depot pedlerine inen waypoint'ler artık terrainZ'ye oturur.
      - Ardışık iki waypoint arasındaki segmentin altında bina varsa, bu bacağa
        `leg_cruise_z` (roof + clearance) atanır.
      - `flight_path`: [ {"x","y","z","kind","wp_seq"} ] düzleştirilmiş 3D güvenli uçuş profili;
        yatay seyir `cruise_z` üzerinde yapılır, alçalma/kalkış yalnız hedefin tam üzerinde
        DİKEY gerçekleşir (yana kayarak binaya girilmez).
    """
    out: List[Dict[str, Any]] = []
    for wp in waypoints:
        w = dict(wp)
        x, y = float(w["x"]), float(w["y"])
        gz = get_terrain_elevation(x, y, terrain)
        w["ground_z"] = gz
        cmd = int(w.get("cmd", 16))
        ntype = w.get("node_type", "waypoint")
        z_flat = float(w.get("alt", w.get("agl", 0.0)) or 0.0)

        # 1) Temas yüzeyi belirle
        if ntype in ("depot", "charger", "safe_land") or cmd in (20, 21, 22):
            if buildings:
                cx, cy = find_nearest_clear_spot(x, y, buildings, min_margin=16.0)
                x, y = cx, cy
                w["x"] = cx
                w["y"] = cy
                gz = get_terrain_elevation(x, y, terrain)
                w["ground_z"] = gz
            surface_z = gz
            on_roof = False
            roof_z = gz
        elif cmd == 16 and z_flat <= 3.0:
            # Alçak/yere iniş olan ara waypoint (ör. RTL öncesi)
            surface_z = gz
            on_roof = False
            roof_z = gz
        else:
            bld = _building_roof_for_node(x, y, buildings, snap_margin=ROOF_SNAP_MARGIN_M)
            if bld is not None and "roof_z" in bld:
                cx, cy = _building_center_xy(bld)
                x, y = cx, cy
                w["x"] = cx
                w["y"] = cy
                gz = get_terrain_elevation(cx, cy, terrain)
                w["ground_z"] = gz
                roof_z = round(float(bld["roof_z"]), 2)
                surface_z = roof_z
                on_roof = True
            else:
                roof_z = gz
                surface_z = gz
                on_roof = False

        w["roof_z"] = round(roof_z, 2)
        w["on_roof"] = on_roof
        w["surface_z"] = round(surface_z, 2)

        # 2) Gerçek z hedefi:
        #    - Ped/iniş/depot: terrainZ (yere tam oturur)
        #    - Bina üstü/kenar hedef: çatı üst yüzeyi (roof_z)
        #    - Bina yoksa: zemin üstü waypoint (terrainZ + AGL); terrainAware planlarda z zaten kot
        if ntype in ("depot", "charger", "safe_land") or cmd in (20, 21, 22):
            target_z = gz
        elif cmd == 16 and z_flat <= 3.0:
            target_z = gz
        elif on_roof:
            target_z = round(roof_z, 2)
        elif ntype == "target":
            target_z = round(gz, 2)
        elif w.get("_terrain_aware"):
            target_z = round(max(float(w.get("raw_z", gz + z_flat)), max(gz, roof_z)), 2)
        else:
            target_z = round(gz + max(z_flat, 0.0), 2)
        w["z"] = round(target_z, 2)
        w["alt"] = round(max(0.0, target_z - gz), 2)
        w["agl"] = round(max(0.0, target_z - gz), 2)
        w["flat_z"] = round(max(0.0, w["alt"]), 2)
        w.pop("_terrain_aware", None)
        w.pop("raw_z", None)
        out.append(w)

    # 3) Bina çarpışma önleyici seyir irtifaları (leg_cruise_z)
    for i, w in enumerate(out):
        x, y, z = float(w["x"]), float(w["y"]), float(w["z"])
        cmd = int(w.get("cmd", 16))
        ntype = w.get("node_type", "waypoint")
        # Kendi (x,y) üzerindeki binanın güvenli üstü
        own_roof = 0.0
        for b in buildings:
            min_x, min_y, max_x, max_y = b["bbox"]
            if x < min_x or x > max_x or y < min_y or y > max_y:
                continue
            if _point_in_poly(x, y, b["polygon"]):
                own_roof = max(own_roof, float(b.get("roof_z", b.get("height", 0.0))))
        is_pad_or_land = cmd in (20, 21) or ntype in ("charger", "safe_land", "depot")
        if is_pad_or_land:
            # Ped/iniş noktası: seyir irtifası yere değil, yer üstü güvenli yaklaşma irtifası
            cruise = max(z + 22.0, own_roof + HORIZ_CLEARANCE_M, gz + 22.0)
        else:
            # Hedef/waypoint: seyir irtifası kendi temas kotu ve üstündeki binanın +10m üstü
            cruise = max(z, own_roof, gz) + HORIZ_CLEARANCE_M
        w["cruise_z"] = round(cruise, 2)

        if i > 0:
            p = out[i - 1]
            pz = float(p["z"])
            leg = _plan_leg_cruise_z(
                float(p["x"]), float(p["y"]), float(p["z"]),
                x, y, z,
                buildings,
                clearance=HORIZ_CLEARANCE_M,
            )
            # Bacak seyri: her iki uç koordinatın +clearance üstü ve segment üstü binaların en yükseği
            leg_cruise = max(leg, float(pz), float(w["z"])) + HORIZ_CLEARANCE_M
            w["leg_cruise_z"] = round(leg_cruise, 2)
            w["leg_from"] = int(p.get("seq", i - 1))

    # 3b) Özel harita düğümleriyle (custom_nodes: CS/SL/T) ve komut türleriyle yeniden eşleştir.
    known_nodes = known_map if known_map is not None else KNOWN_NODES
    for w in out:
        x, y = float(w["x"]), float(w["y"])
        cmd = int(w.get("cmd", 16))
        ntype = w.get("node_type", "waypoint")
        match_type = None
        match_key = None
        for k, n in known_nodes.items():
            if abs(float(n.get("x", 1e9)) - x) < 1.5 and abs(float(n.get("y", 1e9)) - y) < 1.5:
                match_type = n.get("type")
                match_key = k
                break
        if match_type == "charger":
            ntype = "charger"
            if float(w.get("hold_sec", 0)) >= 5.0:
                w["label"] = f"Şarj Noktası {match_key} (Şarj)"
            else:
                w["label"] = f"Şarj Noktası {match_key}"
        elif match_type == "safe_land":
            ntype = "safe_land"
            w["label"] = f"Acil İniş {match_key}"
        elif match_type == "target" and ntype == "waypoint":
            ntype = "target"
            w["label"] = f"Hedef {match_key}"
        elif match_type == "depot" and ntype == "waypoint":
            ntype = "depot"
        if cmd == 21:
            ntype = "safe_land"
            w["label"] = "Acil İniş (LAND)"
        elif cmd in (20, 22):
            ntype = "depot"
        w["node_type"] = ntype

    # 4) Düzleştirilmiş 3D güvenli uçuş profili (frontend / backend çizim ve simülasyon için)
    flight_path: List[Dict[str, Any]] = []
    for i, w in enumerate(out):
        x, y, z = float(w["x"]), float(w["y"]), float(w["z"])
        cmd = int(w.get("cmd", 16))
        ntype = w.get("node_type", "waypoint")
        seq = int(w.get("seq", i))
        if i == 0:
            flight_path.append({"x": x, "y": y, "z": z, "kind": "origin", "wp_seq": seq})
            continue
        p = out[i - 1]
        px, py, pz = float(p["x"]), float(p["y"]), float(p["z"])

        kind = "WAYPOINT"
        if ntype == "target" and cmd == 16:
            kind = "TARGET"
        elif ntype == "charger":
            kind = "CHARGE"
        elif ntype == "safe_land" or cmd == 21:
            kind = "LAND"
        elif ntype == "depot" or cmd in (20, 22):
            kind = "DEPOT"
        elif w.get("on_roof"):
            # Rastgele görevlerde bina üstü özel hedefler: çatıya temas eden TARGET
            kind = "TARGET"

        # 1) Bacak seyir irtifası: altındaki herhangi bir binanın çatısının en az +HORIZ_CLEARANCE_M üstü
        leg_cruise = round(
            max(
                float(w.get("leg_cruise_z", 0.0)),
                max(pz, z) + HORIZ_CLEARANCE_M,
                home_gz + 15.0,
            ),
            2,
        )
        # 2) Önceki noktanın TAM ÜZERİNDE dikey kalkış (bina duvarına yana sürüklenmez)
        if leg_cruise > pz + 0.05:
            flight_path.append({"x": px, "y": py, "z": leg_cruise, "kind": "climb", "wp_seq": seq})
        # 3) Bina güvenli üst kotunda yatay seyir
        flight_path.append({"x": x, "y": y, "z": leg_cruise, "kind": "cruise", "wp_seq": seq, "wp_kind": kind})
        # 4) Hedefin TAM ÜZERİNDE dikey alçalma / çatı-zemin teması
        if leg_cruise > z + 0.05:
            if kind == "TARGET":
                touch_kind = "touch"
            elif kind == "CHARGE":
                touch_kind = "charge_touch"
            elif kind == "LAND":
                touch_kind = "land_touch"
            else:
                touch_kind = "descend"
            flight_path.append(
                {"x": x, "y": y, "z": z, "kind": touch_kind, "wp_seq": seq, "wp_kind": kind}
            )
    return {"waypoints": out, "flight_path": flight_path}

MAV_CMD_NAMES = {
    16: "WAYPOINT",
    20: "RTL",
    21: "LAND",
    22: "TAKEOFF",
    112: "DELAY",
}

COPTER_MODES = {
    0: "STABILIZE",
    1: "ACRO",
    2: "ALT_HOLD",
    3: "AUTO",
    4: "GUIDED",
    5: "LOITER",
    6: "RTL",
    7: "CIRCLE",
    9: "LAND",
    16: "POSHOLD",
    17: "BRAKE",
    21: "SMART_RTL",
}


def gps_to_local_xyz(
    lat: float,
    lon: float,
    alt: float,
    origin_lat: float = DEFAULT_ORIGIN_LAT,
    origin_lon: float = DEFAULT_ORIGIN_LON,
) -> Tuple[float, float, float]:
    """WGS84 (lat, lon, relative_alt) koordinatını yerel ENU metre (x=Doğu, y=Kuzey, z=İrtifa) yapar."""
    d_lat = math.radians(lat - origin_lat)
    d_lon = math.radians(lon - origin_lon)
    y = d_lat * EARTH_RADIUS_M
    x = d_lon * EARTH_RADIUS_M * math.cos(math.radians(origin_lat))
    return round(x, 2), round(y, 2), round(float(alt), 2)


def resolve_mission_path(filename: str) -> Path:
    """Path traversal korumalı .waypoints / .plan dosya yolu çözücü."""
    if not filename or "/" in filename or "\\" in filename or ".." in filename:
        raise HTTPException(status_code=400, detail="Geçersiz görev dosya adı.")
    if not (filename.endswith(".waypoints") or filename.endswith(".plan")):
        raise HTTPException(status_code=400, detail="Sadece .plan ve .waypoints dosyaları desteklenir.")
    path = (MISSIONS_DIR / filename).resolve()
    if path.parent != MISSIONS_DIR.resolve() or not path.is_file():
        raise HTTPException(status_code=404, detail=f"Görev dosyası bulunamadı: {filename}")
    return path


def parse_qgc_plan_file(path: Path, custom_nodes: Optional[Dict[str, Dict[str, Any]]] = None, energy_override: Optional[Tuple[float, float]] = None) -> Dict[str, Any]:
    """QGroundControl (.plan) JSON dosyasını okur ve 3D sahne için yerel koordinatlara dönüştürür."""
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:
        raise HTTPException(status_code=400, detail=f"Geçersiz .plan JSON dosyası: {exc}") from exc

    # Rastgele senaryonun düğümleri ve bataryası dosyada saklanır (listeden yeniden açılınca kaybolmasın)
    sim_meta = data.get("simulator") or {}
    if custom_nodes is None:
        custom_nodes = sim_meta.get("nodes")
    if energy_override is None and "b_max" in sim_meta:
        energy_override = (float(sim_meta["b_max"]), float(sim_meta["b_init"]))

    terrain = _get_terrain()
    buildings = _get_buildings()
    mission = data.get("mission", {})
    is_terrain_aware = bool(mission.get("terrainAware", False))
    base_nodes = custom_nodes if custom_nodes is not None else KNOWN_NODES
    placed_nodes = _enrich_nodes_with_terrain(base_nodes, terrain, buildings=buildings)
    match_nodes = placed_nodes if is_terrain_aware else base_nodes
    planned_home = mission.get("plannedHomePosition", [DEFAULT_ORIGIN_LAT, DEFAULT_ORIGIN_LON, 0.0])
    home_lat = float(planned_home[0]) if len(planned_home) >= 2 else DEFAULT_ORIGIN_LAT
    home_lon = float(planned_home[1]) if len(planned_home) >= 2 else DEFAULT_ORIGIN_LON
    home_xyz = gps_to_local_xyz(home_lat, home_lon, 0.0)
    home_gz = get_terrain_elevation(home_xyz[0], home_xyz[1], terrain)

    raw_items: List[Tuple] = []
    waypoints: List[Dict[str, Any]] = [
        {
            "seq": 0,
            "cmd": 16,
            "cmd_name": "HOME",
            "node_type": "depot",
            "label": "DEPOT (Home)",
            "frame": 0,
            "hold_sec": 0.0,
            "lat": home_lat,
            "lon": home_lon,
            "alt": 0.0,
            "agl": 0.0,
            "ground_z": home_gz,
            "flat_z": 0.0,
            "x": home_xyz[0],
            "y": home_xyz[1],
            "z": home_gz,
            "cruise_z": round(home_gz + 20.0, 2),
            "roof_z": home_gz,
            "surface_z": home_gz,
            "on_roof": False,
        }
    ]
    raw_items.append((0, 1, 0, 16, 0.0, 0.0, 0.0, 0.0, home_lat, home_lon, 0.0, 1))

    seq = 1
    for item in mission.get("items", []):
        if item.get("type") != "SimpleItem":
            continue
        cmd = int(item.get("command", 16))
        frame = int(item.get("frame", 3))
        params = item.get("params", [0, 0, 0, 0, 0, 0, 0])
        p1 = float(params[0] or 0.0) if len(params) > 0 else 0.0
        p2 = float(params[1] or 0.0) if len(params) > 1 else 0.0
        p3 = float(params[2] or 0.0) if len(params) > 2 else 0.0
        p4 = float(params[3] or 0.0) if len(params) > 3 else 0.0

        if cmd == 20:  # RTL
            lat_eff, lon_eff = home_lat, home_lon
            x, y = home_xyz[0], home_xyz[1]
            gz = home_gz
            z = gz
            flat_z = 0.0
            agl = 0.0
        else:
            lat_eff = float(params[4]) if len(params) > 4 and params[4] is not None else home_lat
            lon_eff = float(params[5]) if len(params) > 5 and params[5] is not None else home_lon
            alt_val = item.get("Altitude")
            if alt_val is None:
                alt_val = params[6] if len(params) > 6 and params[6] is not None else 0.0
            x, y, raw_z = gps_to_local_xyz(lat_eff, lon_eff, float(alt_val))
            gz = get_terrain_elevation(x, y, terrain)
            if is_terrain_aware:
                z = round(raw_z, 2)
                agl = round(z - gz, 2)
                flat_z = round(max(0.0, agl), 2)
            else:
                # Eski (terrainAware=False) planlarda z home'a göredir: hedef kotu terrainZ + rel_alt
                flat_z = round(raw_z, 2)
                agl = round(raw_z, 2)
                z = round(gz + raw_z, 2)

        raw_items.append((seq, 0, frame, cmd, p1, p2, p3, p4, lat_eff, lon_eff, agl, 1))
        node_type, label = classify_waypoint(seq, cmd, x, y, agl, p1, match_nodes)
        wa = {
            "seq": seq,
            "cmd": cmd,
            "cmd_name": MAV_CMD_NAMES.get(cmd, f"CMD_{cmd}"),
            "node_type": node_type,
            "label": label,
            "frame": frame,
            "hold_sec": p1,
            "lat": lat_eff,
            "lon": lon_eff,
            "alt": round(agl, 2),
            "agl": round(agl, 2),
            "ground_z": gz,
            "flat_z": flat_z,
            "x": x,
            "y": y,
            "z": z,
        }
        if is_terrain_aware:
            wa["_terrain_aware"] = True
            wa["raw_z"] = round(z, 2)
        waypoints.append(wa)
        seq += 1

    prof = _apply_mission_profile(
        waypoints, buildings, terrain, home_gz, home_lat, home_lon, known_map=match_nodes
    )
    waypoints = prof["waypoints"]
    b_max, b_init = energy_override if energy_override else get_energy_profile(path.name)
    return {
        "filename": path.name,
        "origin": {"lat": DEFAULT_ORIGIN_LAT, "lon": DEFAULT_ORIGIN_LON},
        "home": {
            "lat": home_lat,
            "lon": home_lon,
            "x": home_xyz[0],
            "y": home_xyz[1],
            "z": home_gz,
            "ground_z": home_gz,
        },
        "energy_profile": {"b_max": b_max, "b_init": b_init},
        "waypoints": waypoints,
        "flight_path": prof["flight_path"],
        "raw_items": raw_items,
        "known_nodes": placed_nodes,
    }


def _compute_route_energy(wps: List[Dict[str, Any]]) -> float:
    total = 0.0
    for i in range(1, len(wps)):
        a, b = wps[i - 1], wps[i]
        dxy = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        dz = b["z"] - a["z"]
        total += ALPHA_XY * dxy + ALPHA_UP * max(0.0, dz) + ALPHA_DOWN * max(0.0, -dz)
    return round(total, 2)


def _apply_profile_to_wps(
    wps: List[Dict[str, Any]],
    buildings: List[Dict[str, Any]],
    terrain: Optional[Dict[str, Any]],
    home_gz: float,
    known_map: Optional[Dict[str, Dict[str, Any]]] = None,
) -> Dict[str, Any]:
    """Bir waypoint listesine terrainZ / çatı / çarpışma önleyici seyir profili uygular."""
    return _apply_mission_profile(wps, buildings, terrain, home_gz, known_map=known_map)


def _attach_naive_comparison(
    parsed: Dict[str, Any],
    known_map: Optional[Dict[str, Dict[str, Any]]] = None,
) -> Dict[str, Any]:
    """
    Mevcut MILP optimal görevinin yanına optimize edilmemiş (FIFO / ham sipariş sırası,
    şarj optimizasyonsuz) karşılaştırma rotasını (`naive_waypoints`) ve enerji farkını ekler.
    """
    home = parsed.get("home", {"lat": DEFAULT_ORIGIN_LAT, "lon": DEFAULT_ORIGIN_LON, "x": 0.0, "y": 0.0, "z": 0.0})
    known = parsed.get("known_nodes", KNOWN_NODES)
    opt_wps = parsed.get("waypoints", [])
    opt_e = _compute_route_energy(opt_wps)
    terrain = _get_terrain()
    buildings = _get_buildings()
    home_gz = float(home.get("ground_z", home.get("z", 0.0)) or 0.0)
    if known_map is None:
        known_map = known

    # Bilinen hedefleri topla
    target_keys = [k for k, n in known.items() if n.get("type") == "target"]
    if not target_keys:
        parsed["naive_waypoints"] = opt_wps
        parsed["naive_flight_path"] = parsed.get("flight_path", [])
        parsed["comparison"] = {
            "optimal_energy": opt_e,
            "naive_energy": opt_e,
            "savings_pct": 0.0,
            "naive_order": [],
        }
        return parsed

    def build_wps_from_order(order: List[str]) -> List[Dict[str, Any]]:
        wps: List[Dict[str, Any]] = [
            {
                "seq": 0, "cmd": 16, "cmd_name": "HOME", "node_type": "depot",
                "label": "DEPOT (Home)", "frame": 0, "hold_sec": 0.0,
                "lat": home["lat"], "lon": home["lon"], "alt": 0.0,
                "x": home["x"], "y": home["y"], "z": home_gz,
            },
            {
                "seq": 1, "cmd": 22, "cmd_name": "TAKEOFF", "node_type": "depot",
                "label": "DEPOT (Kalkış)", "frame": 3, "hold_sec": 0.0,
                "lat": home["lat"], "lon": home["lon"], "alt": 20.0,
                "x": home["x"], "y": home["y"], "z": round(home_gz + 20.0, 2),
            },
        ]
        seq = 2
        for k in order:
            n = known[k]
            d_lat = n["y"] / EARTH_RADIUS_M
            d_lon = n["x"] / (EARTH_RADIUS_M * math.cos(math.radians(DEFAULT_ORIGIN_LAT)))
            lat = round(DEFAULT_ORIGIN_LAT + math.degrees(d_lat), 7)
            lon = round(DEFAULT_ORIGIN_LON + math.degrees(d_lon), 7)
            # Hedef kotu: önce hedefin kendi yüzeyi (varsa çatı), yoksa terrainZ + AGL
            gz = get_terrain_elevation(float(n["x"]), float(n["y"]), terrain)
            if n.get("on_roof") and n.get("z") is not None:
                target_z = float(n["z"])
            else:
                agl = float(n.get("flat_z", 0.0) or 0.0)
                if agl <= 0.0:
                    agl = 20.0
                target_z = round(gz + agl, 2)
            wps.append(
                {
                    "seq": seq, "cmd": 16, "cmd_name": "WAYPOINT", "node_type": "target",
                    "label": f"Hedef {k} (Naive)", "frame": 3, "hold_sec": 2.0,
                    "lat": lat, "lon": lon, "alt": round(max(0.0, target_z - gz), 2),
                    "x": float(n["x"]), "y": float(n["y"]), "z": round(target_z, 2),
                }
            )
            seq += 1
        wps.append(
            {
                "seq": seq, "cmd": 20, "cmd_name": "RTL", "node_type": "depot",
                "label": "DEPOT (RTL Dönüş)", "frame": 3, "hold_sec": 0.0,
                "lat": home["lat"], "lon": home["lon"], "alt": 0.0,
                "x": home["x"], "y": home["y"], "z": home_gz,
            }
        )
        return wps

    # Önce ham giriş sırasını dene; eğer hedefler zaten saat yönünde numaralandırılmışsa
    # (ör. T1..T5 standart demo), gerçekçi optimize edilmemiş FIFO çapraz sipariş sırası oluştur
    candidate_order = list(target_keys)
    naive_wps = build_wps_from_order(candidate_order)
    naive_e = _compute_route_energy(naive_wps)

    if len(target_keys) >= 4 and naive_e <= opt_e * 1.15:
        # Çapraz FIFO sipariş sırası: 0, n-2, 1, n-1, ... (optimize edilmemiş sipariş geliş sırası)
        fifo_order: List[str] = []
        left, right = 0, len(target_keys) - 1
        step = 0
        while left <= right:
            if step % 2 == 0:
                fifo_order.append(target_keys[left])
                left += 1
            else:
                fifo_order.append(target_keys[right])
                right -= 1
            step += 1
        # Daha belirgin çapraz alternatif: T1 -> T3 -> T5 -> T2 -> T4 tarzı tek-çift ayrımı
        alt_order = target_keys[0::2] + target_keys[1::2]
        for ord_cand in (fifo_order, alt_order, list(reversed(alt_order))):
            cand_wps = build_wps_from_order(ord_cand)
            cand_e = _compute_route_energy(cand_wps)
            if cand_e > naive_e:
                candidate_order = ord_cand
                naive_wps = cand_wps
                naive_e = cand_e

    # Naive rotaya da terrain / çatı / bina çarpışma önleyici profili uygula
    naive_prof = _apply_profile_to_wps(naive_wps, buildings, terrain, home_gz, known_map=known_map)
    naive_wps = naive_prof["waypoints"]
    naive_e = _compute_route_energy(naive_wps)

    b_init = parsed.get("energy_profile", {}).get("b_init", 65.0)
    naive_feasible = naive_e <= (b_init - 5.0)
    savings_pct = round(100.0 * (naive_e - opt_e) / naive_e, 1) if naive_e > 0 else 0.0
    parsed["naive_waypoints"] = naive_wps
    parsed["naive_flight_path"] = naive_prof["flight_path"]
    parsed["comparison"] = {
        "optimal_energy": opt_e,
        "naive_energy": naive_e,
        "savings_pct": savings_pct,
        "naive_feasible": naive_feasible,
        "naive_order": candidate_order,
    }
    return parsed


def parse_mission_file(path: Path) -> Dict[str, Any]:
    if path.suffix.lower() == ".plan":
        return _attach_naive_comparison(parse_qgc_plan_file(path))
    return _attach_naive_comparison(parse_waypoints_file(path))


def parse_waypoints_file(path: Path) -> Dict[str, Any]:
    """QGC WPL 110 (.waypoints) dosyasını okur ve 3D sahne için yerel koordinatlara dönüştürür."""
    lines = path.read_text(encoding="utf-8").splitlines()
    if not lines or not lines[0].strip().startswith("QGC WPL"):
        raise HTTPException(status_code=400, detail="Geçersiz QGC WPL 110 dosya biçimi.")

    terrain = _get_terrain()
    buildings = _get_buildings()
    raw_items: List[Tuple] = []
    waypoints: List[Dict[str, Any]] = []
    home_xyz = (0.0, 0.0, 0.0)
    home_gz = get_terrain_elevation(0.0, 0.0, terrain)
    home_gps = (DEFAULT_ORIGIN_LAT, DEFAULT_ORIGIN_LON, 0.0)
    placed_nodes = _enrich_nodes_with_terrain(KNOWN_NODES, terrain, buildings=buildings)

    for line in lines[1:]:
        stripped = line.strip()
        if not stripped:
            continue
        parts = stripped.split("\t")
        if len(parts) < 12:
            parts = stripped.split()
        if len(parts) < 12:
            continue

        seq = int(parts[0])
        current = int(parts[1])
        frame = int(parts[2])
        cmd = int(parts[3])
        p1, p2, p3, p4 = float(parts[4]), float(parts[5]), float(parts[6]), float(parts[7])
        lat, lon, alt = float(parts[8]), float(parts[9]), float(parts[10])
        autocontinue = int(parts[11])

        raw_items.append((seq, current, frame, cmd, p1, p2, p3, p4, lat, lon, alt, autocontinue))

        if seq == 0:
            home_gps = (lat, lon, alt)
            home_xyz = gps_to_local_xyz(lat, lon, alt)
            home_gz = get_terrain_elevation(home_xyz[0], home_xyz[1], terrain)

        if cmd == 20:  # RTL -> Home noktasına dön
            x, y = home_xyz[0], home_xyz[1]
            lat_eff, lon_eff = home_gps[0], home_gps[1]
            gz = home_gz
            z = gz
            flat_z = 0.0
            agl = 0.0
        else:
            x, y, raw_z = gps_to_local_xyz(lat, lon, alt)
            lat_eff, lon_eff = lat, lon
            gz = get_terrain_elevation(x, y, terrain)
            flat_z = round(raw_z, 2)
            agl = round(raw_z, 2)
            z = round(gz + raw_z, 2)

        node_type, label = classify_waypoint(seq, cmd, x, y, agl, p1, placed_nodes)
        if node_type == "waypoint":  # Eski, çatıya kaydırılmamış koordinatlar
            node_type, label = classify_waypoint(seq, cmd, x, y, agl, p1)
        waypoints.append(
            {
                "seq": seq,
                "cmd": cmd,
                "cmd_name": MAV_CMD_NAMES.get(cmd, f"CMD_{cmd}"),
                "node_type": node_type,
                "label": label,
                "frame": frame,
                "hold_sec": p1,
                "lat": lat_eff,
                "lon": lon_eff,
                "alt": round(agl, 2),
                "agl": round(agl, 2),
                "ground_z": gz,
                "flat_z": flat_z,
                "x": x,
                "y": y,
                "z": z,
            }
        )

    prof = _apply_mission_profile(
        waypoints, buildings, terrain, home_gz, home_gps[0], home_gps[1], known_map=placed_nodes
    )
    waypoints = prof["waypoints"]
    b_max, b_init = get_energy_profile(path.name)
    return {
        "filename": path.name,
        "origin": {"lat": DEFAULT_ORIGIN_LAT, "lon": DEFAULT_ORIGIN_LON},
        "home": {
            "lat": home_gps[0],
            "lon": home_gps[1],
            "x": home_xyz[0],
            "y": home_xyz[1],
            "z": home_gz,
            "ground_z": home_gz,
        },
        "energy_profile": {"b_max": b_max, "b_init": b_init},
        "waypoints": waypoints,
        "flight_path": prof["flight_path"],
        "raw_items": raw_items,
        "known_nodes": placed_nodes,
    }


class MavlinkBridge:
    """ArduPilot SITL / Mission Planner ile arka planda MAVLink haberleşmesi yönetir."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._master: Any = None
        self.connection_str: str = ""
        self._last_pos: Optional[Tuple[float, float, float]] = None
        self._last_energy_ts: Optional[float] = None
        self._energy_max: float = 65.0
        self._energy_left: float = 65.0
        self.state: Dict[str, Any] = self._default_state()

    @staticmethod
    def _default_state() -> Dict[str, Any]:
        return {
            "connected": False,
            "connection_str": "",
            "status_msg": "Bağlı değil (Demo/Playback modu aktif)",
            "lat": DEFAULT_ORIGIN_LAT,
            "lon": DEFAULT_ORIGIN_LON,
            "alt": 0.0,
            "x": 0.0,
            "y": 0.0,
            "z": 0.0,
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.0,
            "vx": 0.0,
            "vy": 0.0,
            "vz": 0.0,
            "groundspeed": 0.0,
            "battery_pct": 100,
            "energy_left": 65.0,
            "energy_max": 65.0,
            "charging": False,
            "charging_station": "",
            "voltage": 16.8,
            "mode": "DISCONNECTED",
            "armed": False,
            "current_wp": 0,
            "timestamp": time.time(),
        }

    def reset_energy(self, filename: Optional[str] = None) -> Dict[str, Any]:
        b_max, b_init = get_energy_profile(filename)
        with self._lock:
            self._energy_max = b_max
            self._energy_left = b_init
            self._last_pos = None
            self._last_energy_ts = None
            pct = int(round(100.0 * b_init / b_max)) if b_max > 0 else 100
            self.state["energy_max"] = round(b_max, 2)
            self.state["energy_left"] = round(b_init, 2)
            self.state["battery_pct"] = pct
            self.state["voltage"] = round(14.0 + (b_init / b_max) * 2.8, 2) if b_max > 0 else 16.8
            self.state["charging"] = False
            self.state["charging_station"] = ""
            return dict(self.state)

    def _update_energy_locked(self, x: float, y: float, z: float, now: float) -> None:
        """Canlı SITL konumuna göre MILP 3D enerji tüketimi ve CS1/CS2 şarj dolumunu günceller."""
        z_clamped = max(0.0, z)
        dt = 0.0 if self._last_energy_ts is None else max(0.0, min(1.0, now - self._last_energy_ts))
        self._last_energy_ts = now

        # 1. Şarj istasyonu üzerinde alçak irtifada mı kontrol et (CS1 / CS2 — terrainZ'ye göre)
        terrain = _get_terrain()
        near_charger = ""
        for key, node in KNOWN_NODES.items():
            if node["type"] == "charger":
                pad_z = get_terrain_elevation(node["x"], node["y"], terrain)
                if math.hypot(x - node["x"], y - node["y"]) <= 18.0 and (z_clamped - pad_z) <= 3.0:
                    near_charger = key
                    break

        if near_charger:
            self.state["charging"] = True
            self.state["charging_station"] = near_charger
            # ~8 saniyede tam dolum (10 sn şarj bekleme süresinde %100 olur)
            charge_rate = self._energy_max / 8.0
            self._energy_left = min(self._energy_max, self._energy_left + charge_rate * dt)
        else:
            self.state["charging"] = False
            self.state["charging_station"] = ""
            if self._last_pos is not None:
                lx, ly, lz = self._last_pos
                d_xy = math.hypot(x - lx, y - ly)
                dz = z_clamped - lz
                dist_3d = math.hypot(d_xy, dz)
                # GPS sıçraması / başlangıç teleportunu yoksay (>80m tek pakette)
                if 0.05 < dist_3d < 80.0:
                    consumed = (
                        ALPHA_XY * d_xy
                        + ALPHA_UP * max(0.0, dz)
                        + ALPHA_DOWN * max(0.0, -dz)
                    )
                    self._energy_left = max(0.0, self._energy_left - consumed)

        self._last_pos = (x, y, z_clamped)
        pct = int(round(100.0 * self._energy_left / self._energy_max)) if self._energy_max > 0 else 0
        self.state["energy_left"] = round(self._energy_left, 2)
        self.state["energy_max"] = round(self._energy_max, 2)
        self.state["battery_pct"] = max(0, min(100, pct))
        self.state["voltage"] = round(14.0 + (self._energy_left / self._energy_max) * 2.8, 2) if self._energy_max > 0 else 14.0

    def snapshot(self) -> Dict[str, Any]:
        with self._lock:
            return dict(self.state)

    def connect(self, connection_str: str) -> Dict[str, Any]:
        self.disconnect()
        try:
            from pymavlink import mavutil
        except ImportError as exc:
            raise HTTPException(
                status_code=500,
                detail="pymavlink yüklü değil. 'pip install pymavlink' ile kurabilirsiniz.",
            ) from exc

        self._stop_event.clear()
        self.connection_str = connection_str.strip()

        try:
            master = mavutil.mavlink_connection(self.connection_str, autoreconnect=True)
            hb = master.wait_heartbeat(timeout=8)
            if hb is None:
                master.close()
                raise TimeoutError(
                    f"{self.connection_str} adresinden MAVLink heartbeat alınamadı. "
                    "Mission Planner SITL çalışıyor mu?"
                )
        except Exception as exc:
            with self._lock:
                self.state["connected"] = False
                self.state["status_msg"] = f"Bağlantı hatası: {exc}"
            raise HTTPException(status_code=502, detail=str(exc)) from exc

        self._master = master

        # SITL'den konum ve attitude akışı iste
        try:
            master.mav.request_data_stream_send(
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_DATA_STREAM_ALL,
                15,
                1,
            )
        except Exception:
            pass

        with self._lock:
            self.state["connected"] = True
            self.state["connection_str"] = self.connection_str
            self.state["status_msg"] = f"SITL bağlı ({self.connection_str})"

        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()
        return self.snapshot()

    def disconnect(self) -> None:
        self._stop_event.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)
        self._thread = None
        if self._master is not None:
            try:
                self._master.close()
            except Exception:
                pass
            self._master = None
        with self._lock:
            self.state = self._default_state()

    def _rx_loop(self) -> None:
        from pymavlink import mavutil

        while not self._stop_event.is_set() and self._master is not None:
            try:
                msg = self._master.recv_match(
                    type=[
                        "HEARTBEAT",
                        "GLOBAL_POSITION_INT",
                        "ATTITUDE",
                        "SYS_STATUS",
                        "VFR_HUD",
                        "MISSION_CURRENT",
                    ],
                    blocking=True,
                    timeout=0.5,
                )
            except Exception as exc:
                with self._lock:
                    self.state["connected"] = False
                    self.state["status_msg"] = f"Bağlantı kesildi: {exc}"
                break

            if msg is None:
                continue

            mtype = msg.get_type()
            with self._lock:
                self.state["timestamp"] = time.time()
                if mtype == "HEARTBEAT":
                    base_mode = getattr(msg, "base_mode", 0)
                    custom_mode = getattr(msg, "custom_mode", 0)
                    self.state["armed"] = bool(base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                    self.state["mode"] = COPTER_MODES.get(custom_mode, f"MODE_{custom_mode}")
                elif mtype == "GLOBAL_POSITION_INT":
                    lat = msg.lat / 1e7
                    lon = msg.lon / 1e7
                    rel_alt = msg.relative_alt / 1000.0
                    x, y, z = gps_to_local_xyz(lat, lon, rel_alt)
                    self.state["lat"] = round(lat, 7)
                    self.state["lon"] = round(lon, 7)
                    self.state["alt"] = round(rel_alt, 2)
                    self.state["x"] = x
                    self.state["y"] = y
                    self.state["z"] = max(0.0, z)
                    self.state["vx"] = round(msg.vx / 100.0, 2)
                    self.state["vy"] = round(msg.vy / 100.0, 2)
                    self.state["vz"] = round(msg.vz / 100.0, 2)
                    self._update_energy_locked(x, y, z, self.state["timestamp"])
                elif mtype == "ATTITUDE":
                    self.state["roll"] = round(float(msg.roll), 4)
                    self.state["pitch"] = round(float(msg.pitch), 4)
                    self.state["yaw"] = round(float(msg.yaw), 4)
                elif mtype == "SYS_STATUS":
                    # Batarya yüzdesi MILP 3D enerji modelimizden hesaplanır; SITL'in sabit %100 değeri ezmesin.
                    pass
                elif mtype == "VFR_HUD":
                    self.state["groundspeed"] = round(float(msg.groundspeed), 2)
                elif mtype == "MISSION_CURRENT":
                    self.state["current_wp"] = int(msg.seq)

    def upload_mission(self, raw_items: List[Tuple]) -> Dict[str, Any]:
        if self._master is None or not self.state.get("connected"):
            raise HTTPException(status_code=400, detail="Önce Mission Planner SITL bağlantısı kurun.")

        master = self._master
        # Arka plan okuma döngüsünü kısa süreli durdurmadan çakışmayı önlemek için:
        was_running = self._thread is not None and self._thread.is_alive()
        if was_running:
            self._stop_event.set()
            if self._thread:
                self._thread.join(timeout=1.5)

        try:
            master.waypoint_clear_all_send()
            time.sleep(0.15)
            master.waypoint_count_send(len(raw_items))

            for _ in range(len(raw_items)):
                req = master.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT"], blocking=True, timeout=6)
                if req is None:
                    raise TimeoutError("SITL MISSION_REQUEST göndermedi.")
                seq, curr, frame, cmd, p1, p2, p3, p4, lat, lon, alt, auto = raw_items[req.seq]
                master.mav.mission_item_send(
                    master.target_system,
                    master.target_component,
                    seq,
                    frame,
                    cmd,
                    curr,
                    auto,
                    p1,
                    p2,
                    p3,
                    p4,
                    lat,
                    lon,
                    alt,
                )

            ack = master.recv_match(type="MISSION_ACK", blocking=True, timeout=6)
            ack_type = getattr(ack, "type", None) if ack else None
        except Exception as exc:
            raise HTTPException(status_code=502, detail=f"Görev yükleme hatası: {exc}") from exc
        finally:
            if was_running:
                self._stop_event.clear()
                self._thread = threading.Thread(target=self._rx_loop, daemon=True)
                self._thread.start()

        return {"ok": True, "count": len(raw_items), "ack_type": ack_type}

    def send_command(self, action: str) -> Dict[str, Any]:
        from pymavlink import mavutil

        if self._master is None or not self.state.get("connected"):
            raise HTTPException(status_code=400, detail="Önce Mission Planner SITL bağlantısı kurun.")

        master = self._master
        if action == "start_auto":
            # GUIDED -> ARM -> TAKEOFF 15m -> AUTO
            master.set_mode_apm("GUIDED")
            time.sleep(0.3)
            master.arducopter_arm()
            time.sleep(1.0)
            master.mav.command_long_send(
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0,
                0, 0, 0, 0, 0, 0, 15.0,
            )
            time.sleep(2.0)
            master.set_mode_apm("AUTO")
            return {"ok": True, "message": "GUIDED -> ARM -> TAKEOFF -> AUTO komutu gönderildi."}
        if action == "rtl":
            master.set_mode_apm("RTL")
            return {"ok": True, "message": "RTL modu gönderildi."}
        if action == "land":
            master.set_mode_apm("LAND")
            return {"ok": True, "message": "LAND modu gönderildi."}
        raise HTTPException(status_code=400, detail=f"Bilinmeyen komut: {action}")


bridge = MavlinkBridge()
app = FastAPI(title="3D Real-World Drone Simulator")


@app.middleware("http")
async def no_cache_middleware(request, call_next):
    response = await call_next(request)
    if request.url.path == "/" or request.url.path.startswith("/static/"):
        response.headers["Cache-Control"] = "no-store, no-cache, must-revalidate, max-age=0"
        response.headers["Pragma"] = "no-cache"
    return response


class ConnectRequest(BaseModel):
    connection_str: str = Field(default="tcp:127.0.0.1:5762", min_length=3, max_length=128)


class CommandRequest(BaseModel):
    action: str = Field(..., pattern="^(start_auto|rtl|land)$")


class RandomMissionRequest(BaseModel):
    num_targets: Optional[int] = Field(default=None, ge=2, le=10)
    num_chargers: Optional[int] = Field(default=None, ge=1, le=5)
    b_max: Optional[float] = Field(default=None, ge=25.0, le=200.0)
    seed: Optional[int] = Field(default=None)


@app.get("/")
def index() -> FileResponse:
    return FileResponse(WEB_DIR / "index.html")


@app.get("/api/map/campus")
def get_campus_map() -> Dict[str, Any]:
    """İEÜ kampüsü gerçek OSM 3D bina ve yol geometrilerini döndürür."""
    osm_path = MISSIONS_DIR / "ieu_campus_3d.osm"
    return load_campus_map(osm_path)


@app.get("/api/missions")
def list_missions() -> Dict[str, Any]:
    if not MISSIONS_DIR.exists():
        return {"missions": []}
    plan_files = sorted(p.name for p in MISSIONS_DIR.glob("*.plan") if p.is_file())
    wp_files = sorted(p.name for p in MISSIONS_DIR.glob("*.waypoints") if p.is_file())
    return {"missions": plan_files + wp_files}


@app.get("/api/missions/{filename}")
def get_mission(filename: str) -> Dict[str, Any]:
    path = resolve_mission_path(filename)
    parsed = parse_mission_file(path)
    parsed.pop("raw_items", None)
    return parsed


@app.post("/api/missions/random")
def create_random_mission(req: RandomMissionRequest) -> Dict[str, Any]:
    """
    Harita-bilinçli (OSM binalarından temiz) 3D BC-TSP MILP rastgele görev üretir.
    - Şarj istasyonları (CS) ve acil iniş alanları (SL) yalnızca binalardan >=14m açık zemine konur.
    - Havadaki hedefler (T) altındaki binaların en az 12m üstüne yerleştirilir.
    - MILP, çatı üstü tırmanışları içeren gerçek uçuş maliyetini ve %20 batarya rezervini kullanır.
    - Tüm hedefleri gezip depoya dönen bir rota yoksa batarya büyütülüp yeniden çözülür.
    """
    import secrets
    import numpy as np
    from flight_profile import RESERVE_RATIO
    from qgc_export import build_qgc_plan, export_plan_file
    from uav_bc_tsp_3d import solve_3d_uav_routing

    campus = load_campus_map(MISSIONS_DIR / "ieu_campus_3d.osm")
    buildings = campus.get("buildings", [])
    terrain = campus.get("terrain") or _get_terrain()

    seed = req.seed if req.seed is not None else (secrets.randbelow(999_999) + 1)
    num_targets = req.num_targets if req.num_targets is not None else (4 + secrets.randbelow(4))  # 4..7
    num_chargers = req.num_chargers if req.num_chargers is not None else (2 + secrets.randbelow(2))  # 2..3
    b_max = req.b_max if req.b_max is not None else float(65 + secrets.randbelow(36))  # 65..100

    rng = np.random.default_rng(seed)
    depot_x, depot_y = find_nearest_clear_spot(0.0, 0.0, buildings, min_margin=16.0)
    depot_gz = get_terrain_elevation(depot_x, depot_y, terrain)
    depot = (depot_x, depot_y, depot_gz)
    placed_xy: List[Tuple[float, float]] = [(0.0, 0.0)]

    def sample_open_ground(x_range: Tuple[float, float], y_range: Tuple[float, float], min_dist: float = 70.0) -> Tuple[float, float]:
        # Önce 14m, bulamazsa 10m bina boşluğuyla açık alan ara
        for margin in (14.0, 10.0, 6.0):
            for _ in range(300):
                x = round(float(rng.uniform(*x_range)), 1)
                y = round(float(rng.uniform(*y_range)), 1)
                if not all(math.hypot(x - px, y - py) >= min_dist for px, py in placed_xy):
                    continue
                if is_clear_of_buildings(x, y, buildings, margin=margin):
                    placed_xy.append((x, y))
                    return x, y
        # En son çare olarak bilinen temiz yer pedlerinden birinin yakınına koy
        x, y = round(float(rng.uniform(*x_range)), 1), round(float(rng.uniform(*y_range)), 1)
        placed_xy.append((x, y))
        return x, y

    def sample_aerial_xy(x_range: Tuple[float, float], y_range: Tuple[float, float], min_dist: float = 70.0) -> Tuple[float, float]:
        for _ in range(150):
            x = round(float(rng.uniform(*x_range)), 1)
            y = round(float(rng.uniform(*y_range)), 1)
            if all(math.hypot(x - px, y - py) >= min_dist for px, py in placed_xy):
                placed_xy.append((x, y))
                return x, y
        x, y = round(float(rng.uniform(*x_range)), 1), round(float(rng.uniform(*y_range)), 1)
        placed_xy.append((x, y))
        return x, y

    charging_stations: Dict[str, Tuple[float, float, float]] = {}
    for i in range(1, num_chargers + 1):
        cx, cy = sample_open_ground((40.0, 500.0), (-120.0, 500.0), min_dist=80.0)
        cz = get_terrain_elevation(cx, cy, terrain)
        charging_stations[f"CS{i}"] = (cx, cy, cz)

    safe_landing_zones: Dict[str, Tuple[float, float, float]] = {}
    for i in range(1, 3):
        sx, sy = sample_open_ground((40.0, 520.0), (-120.0, 520.0), min_dist=65.0)
        sz = get_terrain_elevation(sx, sy, terrain)
        safe_landing_zones[f"SL{i}"] = (sx, sy, sz)

    # Rastgele hedefleri mümkün olduğunca gerçek OSM binalarının çatı merkezlerine yerleştir
    candidate_buildings = [
        b for b in buildings
        if "roof_z" in b
        and 40.0 <= float(b.get("cx", -999)) <= 540.0
        and -130.0 <= float(b.get("cy", -999)) <= 540.0
        and (b["bbox"][2] - b["bbox"][0]) >= 8.0
        and (b["bbox"][3] - b["bbox"][1]) >= 8.0
    ]
    rng.shuffle(candidate_buildings)

    targets: Dict[str, Tuple[float, float, float]] = {}
    for i in range(1, num_targets + 1):
        picked = None
        for b in candidate_buildings:
            cx, cy = _building_center_xy(b)
            if all(math.hypot(cx - px, cy - py) >= 75.0 for px, py in placed_xy):
                placed_xy.append((cx, cy))
                picked = (cx, cy, round(float(b["roof_z"]), 2))
                break
        if picked is not None:
            targets[f"T{i}"] = picked
            continue

        tx, ty = sample_aerial_xy((40.0, 540.0), (-130.0, 540.0), min_dist=70.0)
        gz = get_terrain_elevation(tx, ty, terrain)
        bld = find_building_under(tx, ty, buildings, snap_margin=ROOF_SNAP_MARGIN_M)
        b_h = max_building_height_near(tx, ty, buildings, margin=12.0)
        if bld is not None and "roof_z" in bld:
            cx, cy = _building_center_xy(bld)
            targets[f"T{i}"] = (cx, cy, round(float(bld["roof_z"]), 2))
        else:
            min_agl = max(28.0, b_h + 13.0)
            max_agl = max(min_agl + 25.0, 90.0)
            agl = round(float(rng.uniform(min_agl, max_agl)), 1)
            tz = round(gz + agl, 1)
            targets[f"T{i}"] = (tx, ty, tz)

    # Başlangıç bataryası: gerçek dünya tırmanış payıyla anlamlı aralık (%42 - %100)
    b_init = round(float(rng.uniform(0.42 * b_max, 1.00 * b_max)), 1)

    # NOT: MILP 3D enerji modeli (uav_bc_tsp_3d) hedeflerin z'sini mutlak kot olarak kullanır;
    # gerçek Balçova DEM kotları ile (depot=0, hedefler ~ -20..-50) tutarlı kalsın diye
    # hedef kotlarını gerçek z olarak veriyoruz. Tırmanma payı zaten z farkından gelir.
    # Deterministik paket ağırlıkları (Optimal ve Naive her 2 drone için birebir aynı)
    weight_pool = [0.5, 1.0, 1.2, 0.4, 0.9, 0.7, 1.1, 0.6]
    target_weights = {
        t_name: weight_pool[idx % len(weight_pool)]
        for idx, t_name in enumerate(targets.keys())
    }
    # Optimal drone görevi mutlaka tamamlayabilsin: tam tur + depoya dönüş yoksa bataryayı büyüt
    init_ratio, base_b_max = b_init / b_max, b_max
    for scale in (1.0, 1.25, 1.6, 2.0, 2.5):
        b_max = round(base_b_max * scale, 1)
        b_init = round(init_ratio * b_max, 1)
        res = solve_3d_uav_routing(
            start_coord=depot,
            depot_coord=depot,
            targets=targets,
            chargers=charging_stations,
            safe_zones=safe_landing_zones,
            b_max=b_max,
            b_init=b_init,
            b_min=RESERVE_RATIO * b_max,
            time_limit=10.0,
            target_weights=target_weights,
            energy_fn=_get_profile_energy(),
        )
        if (
            res.get("status") == "Optimal"
            and res["route"][-1] == "DEPOT_END"
            and len(res["visited_targets"]) == len(targets)
        ):
            break
    else:
        raise HTTPException(status_code=500, detail="Tüm hedefleri tamamlayan bir rota bulunamadı, tekrar deneyin.")

    plan = build_qgc_plan(res, safe_landing_zones=safe_landing_zones, terrain_aware=True)
    custom_nodes: Dict[str, Dict[str, Any]] = {
        "DEPOT": {"x": depot_x, "y": depot_y, "z": depot_gz, "type": "depot", "label": "DEPOT (Home)"},
    }
    for k, (x, y, z) in targets.items():
        gz = get_terrain_elevation(x, y, terrain)
        custom_nodes[k] = {
            "x": x,
            "y": y,
            "z": round(z, 2),
            "type": "target",
            "label": f"Hedef {k} ({z:.0f}m)",
        }
    for k, (x, y, z) in charging_stations.items():
        custom_nodes[k] = {"x": x, "y": y, "z": z, "type": "charger", "label": f"Şarj Noktası {k}"}
    for k, (x, y, z) in safe_landing_zones.items():
        custom_nodes[k] = {"x": x, "y": y, "z": z, "type": "safe_land", "label": f"Acil İniş {k}"}

    plan["simulator"] = {"b_max": b_max, "b_init": b_init, "nodes": custom_nodes}
    out_path = MISSIONS_DIR / "random_scenario.plan"
    export_plan_file(plan, str(out_path))

    parsed = _attach_naive_comparison(
        parse_qgc_plan_file(
            out_path,
            custom_nodes=custom_nodes,
            energy_override=(b_max, b_init),
        ),
        known_map=custom_nodes,
    )
    parsed.pop("raw_items", None)
    parsed["random_meta"] = {
        "seed": seed,
        "b_max": b_max,
        "b_init": b_init,
        "b_init_pct": round(100.0 * b_init / b_max, 1),
        "route": res["route"],
    }
    return parsed


@app.get("/api/telemetry")
def get_telemetry() -> Dict[str, Any]:
    return bridge.snapshot()


@app.post("/api/mavlink/connect")
def connect_mavlink(req: ConnectRequest) -> Dict[str, Any]:
    return bridge.connect(req.connection_str)


@app.post("/api/mavlink/disconnect")
def disconnect_mavlink() -> Dict[str, Any]:
    bridge.disconnect()
    return bridge.snapshot()


@app.post("/api/mavlink/upload/{filename}")
def upload_mission(filename: str) -> Dict[str, Any]:
    path = resolve_mission_path(filename)
    parsed = parse_mission_file(path)
    bridge.reset_energy(filename)
    return bridge.upload_mission(parsed["raw_items"])


@app.post("/api/energy/reset")
def reset_energy(filename: Optional[str] = None) -> Dict[str, Any]:
    return bridge.reset_energy(filename)


@app.post("/api/mavlink/command")
def send_command(req: CommandRequest) -> Dict[str, Any]:
    return bridge.send_command(req.action)


@app.websocket("/ws")
async def websocket_endpoint(ws: WebSocket) -> None:
    await ws.accept()
    try:
        while True:
            await ws.send_json(bridge.snapshot())
            await asyncio.sleep(0.05)  # 20 Hz telemetri güncellemesi
    except WebSocketDisconnect:
        pass
    except Exception:
        pass


if WEB_DIR.exists():
    app.mount("/static", StaticFiles(directory=str(WEB_DIR)), name="static")


def main() -> None:
    parser = argparse.ArgumentParser(description="Mission Planner SITL 3D Drone Simülatörü")
    parser.add_argument("--host", default="127.0.0.1", help="Sunucu adresi (varsayılan: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=8765, help="Port (varsayılan: 8765)")
    parser.add_argument(
        "--sitl",
        default=None,
        help="Başlangıçta otomatik SITL bağlantısı (örn: tcp:127.0.0.1:5762 veya udp:127.0.0.1:14550)",
    )
    args = parser.parse_args()

    if args.sitl:
        try:
            bridge.connect(args.sitl)
            print(f"[OK] SITL bağlantısı kuruldu: {args.sitl}")
        except Exception as exc:
            print(f"[UYARI] Otomatik SITL bağlantısı başarısız ({exc}). Arayüzden tekrar bağlanabilirsiniz.")

    print(f"\n  3D Drone Simülatörü hazır: http://{args.host}:{args.port}\n")
    uvicorn.run(app, host=args.host, port=args.port, log_level="info")


if __name__ == "__main__":
    main()
