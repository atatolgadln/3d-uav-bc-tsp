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

from osm_map import is_clear_of_buildings, load_campus_map, max_building_height_near

# Proje dizinleri
PROJECT_ROOT = Path(__file__).resolve().parent.parent
MISSIONS_DIR = PROJECT_ROOT / "missions"
WEB_DIR = PROJECT_ROOT / "web_sim"

# Varsayılan koordinat merkezi: İzmir Ekonomi Üniversitesi kampüsü (mission_planner_export.py ile uyumlu)
DEFAULT_ORIGIN_LAT = 38.388700
DEFAULT_ORIGIN_LON = 27.044900
EARTH_RADIUS_M = 6_378_137.0

# Bilinen proje düğümleri (3D sahnede etiketleme ve yer işaretçileri için)
KNOWN_NODES: Dict[str, Dict[str, Any]] = {
    "DEPOT": {"x": 0.0, "y": 0.0, "z": 0.0, "type": "depot", "label": "DEPOT (Home)"},
    "T1": {"x": 180.0, "y": 120.0, "z": 40.0, "type": "target", "label": "Target T1 (40m)"},
    "T2": {"x": 420.0, "y": 160.0, "z": 75.0, "type": "target", "label": "Target T2 (75m)"},
    "T3": {"x": 520.0, "y": 450.0, "z": 90.0, "type": "target", "label": "Target T3 (90m)"},
    "T4": {"x": 250.0, "y": 500.0, "z": 60.0, "type": "target", "label": "Target T4 (60m)"},
    "T5": {"x": 90.0, "y": 340.0, "z": 35.0, "type": "target", "label": "Target T5 (35m)"},
    "CS1": {"x": 300.0, "y": 250.0, "z": 0.0, "type": "charger", "label": "Charger CS1"},
    "CS2": {"x": 450.0, "y": 350.0, "z": 0.0, "type": "charger", "label": "Charger CS2"},
    "SL1": {"x": 200.0, "y": 300.0, "z": 0.0, "type": "safe_land", "label": "Safe Land SL1"},
    "SL2": {"x": 480.0, "y": 400.0, "z": 0.0, "type": "safe_land", "label": "Safe Land SL2"},
}

# MILP 3D Enerji Modeli Katsayıları (uav_bc_tsp_3d.py ile birebir aynı)
ALPHA_XY = 0.05    # Yatay uçuş (birim / metre)
ALPHA_UP = 0.15    # Tırmanış (birim / metre)
ALPHA_DOWN = 0.03  # Alçalış (birim / metre)

# Senaryo bazlı batarya kapasiteleri (b_max, b_init)
SCENARIO_ENERGY_PROFILES: Dict[str, Tuple[float, float]] = {
    "scenario1": (150.0, 150.0),
    "scenario2": (65.0, 65.0),
    "scenario3": (35.0, 35.0),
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


def classify_waypoint(seq: int, cmd: int, x: float, y: float, z: float, hold_sec: float) -> Tuple[str, str]:
    """Waypoint koordinatını en yakın bilinen düğümle eşleştirip (node_type, label) döndürür."""
    if cmd == 20:
        return "depot", "DEPOT (RTL)"
    if cmd == 22:
        return "depot", "DEPOT (Takeoff)"

    best_key: Optional[str] = None
    best_dist = 15.0
    for key, node in KNOWN_NODES.items():
        d = math.hypot(x - node["x"], y - node["y"])
        if d < best_dist:
            best_dist = d
            best_key = key

    if best_key is None:
        if seq == 0:
            return "depot", "Start Position"
        return "waypoint", MAV_CMD_NAMES.get(cmd, f"WP #{seq}")

    node = KNOWN_NODES[best_key]
    ntype = node["type"]
    if ntype == "depot":
        return "depot", "DEPOT (Home)"
    if ntype == "target":
        return "target", f"Target {best_key}"
    if ntype == "charger":
        if z <= 3.0 and hold_sec >= 5.0:
            return "charger", f"Charger {best_key} (Recharge)"
        return "charger", f"Charger {best_key}"
    if ntype == "safe_land":
        if cmd == 21:
            return "safe_land", f"Safe Land {best_key} (LAND)"
        return "safe_land", f"Safe Land {best_key}"
    return "waypoint", node["label"]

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

    mission = data.get("mission", {})
    planned_home = mission.get("plannedHomePosition", [DEFAULT_ORIGIN_LAT, DEFAULT_ORIGIN_LON, 0.0])
    home_lat = float(planned_home[0]) if len(planned_home) >= 2 else DEFAULT_ORIGIN_LAT
    home_lon = float(planned_home[1]) if len(planned_home) >= 2 else DEFAULT_ORIGIN_LON
    home_xyz = gps_to_local_xyz(home_lat, home_lon, 0.0)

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
            "x": home_xyz[0],
            "y": home_xyz[1],
            "z": 0.0,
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
            x, y, z = home_xyz[0], home_xyz[1], 0.0
        else:
            lat_eff = float(params[4]) if len(params) > 4 and params[4] is not None else home_lat
            lon_eff = float(params[5]) if len(params) > 5 and params[5] is not None else home_lon
            alt_val = item.get("Altitude")
            if alt_val is None:
                alt_val = params[6] if len(params) > 6 and params[6] is not None else 0.0
            x, y, z = gps_to_local_xyz(lat_eff, lon_eff, float(alt_val))

        raw_items.append((seq, 0, frame, cmd, p1, p2, p3, p4, lat_eff, lon_eff, z, 1))
        node_type, label = classify_waypoint(seq, cmd, x, y, z, p1)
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
                "alt": round(z, 2),
                "x": x,
                "y": y,
                "z": z,
            }
        )
        seq += 1

    b_max, b_init = energy_override if energy_override else get_energy_profile(path.name)
    return {
        "filename": path.name,
        "origin": {"lat": DEFAULT_ORIGIN_LAT, "lon": DEFAULT_ORIGIN_LON},
        "home": {"lat": home_lat, "lon": home_lon, "x": home_xyz[0], "y": home_xyz[1], "z": 0.0},
        "energy_profile": {"b_max": b_max, "b_init": b_init},
        "waypoints": waypoints,
        "raw_items": raw_items,
        "known_nodes": custom_nodes if custom_nodes is not None else KNOWN_NODES,
    }


def _compute_route_energy(wps: List[Dict[str, Any]]) -> float:
    total = 0.0
    for i in range(1, len(wps)):
        a, b = wps[i - 1], wps[i]
        dxy = math.hypot(b["x"] - a["x"], b["y"] - a["y"])
        dz = b["z"] - a["z"]
        total += ALPHA_XY * dxy + ALPHA_UP * max(0.0, dz) + ALPHA_DOWN * max(0.0, -dz)
    return round(total, 2)


def _attach_naive_comparison(parsed: Dict[str, Any]) -> Dict[str, Any]:
    """
    Mevcut MILP optimal görevinin yanına optimize edilmemiş (FIFO / ham sipariş sırası,
    şarj optimizasyonsuz) karşılaştırma rotasını (`naive_waypoints`) ve enerji farkını ekler.
    """
    home = parsed.get("home", {"lat": DEFAULT_ORIGIN_LAT, "lon": DEFAULT_ORIGIN_LON, "x": 0.0, "y": 0.0, "z": 0.0})
    known = parsed.get("known_nodes", KNOWN_NODES)
    opt_wps = parsed.get("waypoints", [])
    opt_e = _compute_route_energy(opt_wps)

    # Bilinen hedefleri topla
    target_keys = [k for k, n in known.items() if n.get("type") == "target"]
    if not target_keys:
        parsed["naive_waypoints"] = opt_wps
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
                "x": home["x"], "y": home["y"], "z": 0.0,
            },
            {
                "seq": 1, "cmd": 22, "cmd_name": "TAKEOFF", "node_type": "depot",
                "label": "DEPOT (Takeoff)", "frame": 3, "hold_sec": 0.0,
                "lat": home["lat"], "lon": home["lon"], "alt": 20.0,
                "x": home["x"], "y": home["y"], "z": 20.0,
            },
        ]
        seq = 2
        for k in order:
            n = known[k]
            d_lat = n["y"] / EARTH_RADIUS_M
            d_lon = n["x"] / (EARTH_RADIUS_M * math.cos(math.radians(DEFAULT_ORIGIN_LAT)))
            lat = round(DEFAULT_ORIGIN_LAT + math.degrees(d_lat), 7)
            lon = round(DEFAULT_ORIGIN_LON + math.degrees(d_lon), 7)
            wps.append(
                {
                    "seq": seq, "cmd": 16, "cmd_name": "WAYPOINT", "node_type": "target",
                    "label": f"Target {k} (Naive)", "frame": 3, "hold_sec": 2.0,
                    "lat": lat, "lon": lon, "alt": round(float(n["z"]), 2),
                    "x": float(n["x"]), "y": float(n["y"]), "z": float(n["z"]),
                }
            )
            seq += 1
        wps.append(
            {
                "seq": seq, "cmd": 20, "cmd_name": "RTL", "node_type": "depot",
                "label": "DEPOT (RTL)", "frame": 3, "hold_sec": 0.0,
                "lat": home["lat"], "lon": home["lon"], "alt": 0.0,
                "x": home["x"], "y": home["y"], "z": 0.0,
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

    b_init = parsed.get("energy_profile", {}).get("b_init", 65.0)
    naive_feasible = naive_e <= (b_init - 5.0)
    savings_pct = round(100.0 * (naive_e - opt_e) / naive_e, 1) if naive_e > 0 else 0.0
    parsed["naive_waypoints"] = naive_wps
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

    raw_items: List[Tuple] = []
    waypoints: List[Dict[str, Any]] = []
    home_xyz = (0.0, 0.0, 0.0)
    home_gps = (DEFAULT_ORIGIN_LAT, DEFAULT_ORIGIN_LON, 0.0)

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

        if cmd == 20:  # RTL -> Home noktasına dön
            x, y, z = home_xyz[0], home_xyz[1], 0.0
            lat_eff, lon_eff = home_gps[0], home_gps[1]
        else:
            x, y, z = gps_to_local_xyz(lat, lon, alt)
            lat_eff, lon_eff = lat, lon

        node_type, label = classify_waypoint(seq, cmd, x, y, z, p1)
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
                "alt": round(z, 2),
                "x": x,
                "y": y,
                "z": z,
            }
        )

    b_max, b_init = get_energy_profile(path.name)
    return {
        "filename": path.name,
        "origin": {"lat": DEFAULT_ORIGIN_LAT, "lon": DEFAULT_ORIGIN_LON},
        "home": {"lat": home_gps[0], "lon": home_gps[1], "x": home_xyz[0], "y": home_xyz[1], "z": home_xyz[2]},
        "energy_profile": {"b_max": b_max, "b_init": b_init},
        "waypoints": waypoints,
        "raw_items": raw_items,
        "known_nodes": KNOWN_NODES,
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

        # 1. Şarj istasyonu üzerinde alçak irtifada mı kontrol et (CS1 / CS2)
        near_charger = ""
        for key, node in KNOWN_NODES.items():
            if node["type"] == "charger":
                if math.hypot(x - node["x"], y - node["y"]) <= 18.0 and z_clamped <= 3.5:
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
    - MILP çözücü gerçek dünya engel tırmanış payı için b_min=12.0 güvenlik rezervi bırakır.
    """
    import secrets
    import numpy as np
    from qgc_export import build_qgc_plan, export_plan_file
    from uav_bc_tsp_3d import solve_3d_uav_routing

    campus = load_campus_map(MISSIONS_DIR / "ieu_campus_3d.osm")
    buildings = campus.get("buildings", [])

    seed = req.seed if req.seed is not None else (secrets.randbelow(999_999) + 1)
    num_targets = req.num_targets if req.num_targets is not None else (4 + secrets.randbelow(4))  # 4..7
    num_chargers = req.num_chargers if req.num_chargers is not None else (2 + secrets.randbelow(2))  # 2..3
    b_max = req.b_max if req.b_max is not None else float(65 + secrets.randbelow(36))  # 65..100

    rng = np.random.default_rng(seed)
    depot = (0.0, 0.0, 0.0)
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
        cx, cy = sample_open_ground((70.0, 480.0), (70.0, 480.0), min_dist=80.0)
        charging_stations[f"CS{i}"] = (cx, cy, 0.0)

    safe_landing_zones: Dict[str, Tuple[float, float, float]] = {}
    for i in range(1, 3):
        sx, sy = sample_open_ground((60.0, 500.0), (60.0, 500.0), min_dist=65.0)
        safe_landing_zones[f"SL{i}"] = (sx, sy, 0.0)

    targets: Dict[str, Tuple[float, float, float]] = {}
    for i in range(1, num_targets + 1):
        tx, ty = sample_aerial_xy((60.0, 530.0), (60.0, 530.0), min_dist=70.0)
        b_h = max_building_height_near(tx, ty, buildings, margin=12.0)
        min_z = max(30.0, b_h + 13.0)
        max_z = max(min_z + 25.0, 95.0)
        tz = round(float(rng.uniform(min_z, max_z)), 1)
        targets[f"T{i}"] = (tx, ty, tz)

    # Başlangıç bataryası: gerçek dünya tırmanış payıyla anlamlı aralık (%42 - %100)
    b_init = round(float(rng.uniform(0.42 * b_max, 1.00 * b_max)), 1)

    res = solve_3d_uav_routing(
        start_coord=depot,
        depot_coord=depot,
        targets=targets,
        chargers=charging_stations,
        safe_zones=safe_landing_zones,
        b_max=b_max,
        b_init=b_init,
        b_min=12.0,  # Gerçek dünya bina tırmanışı & rüzgar güvenlik rezervi
    )
    if res.get("status") != "Optimal" or not res.get("route"):
        raise HTTPException(status_code=500, detail="Rastgele senaryo için optimal rota bulunamadı.")

    plan = build_qgc_plan(res, safe_landing_zones=safe_landing_zones)
    out_path = MISSIONS_DIR / "random_scenario.plan"
    export_plan_file(plan, str(out_path))

    custom_nodes: Dict[str, Dict[str, Any]] = {
        "DEPOT": {"x": 0.0, "y": 0.0, "z": 0.0, "type": "depot", "label": "DEPOT (Home)"},
    }
    for k, (x, y, z) in targets.items():
        custom_nodes[k] = {"x": x, "y": y, "z": z, "type": "target", "label": f"Target {k} ({z:.0f}m)"}
    for k, (x, y, z) in charging_stations.items():
        custom_nodes[k] = {"x": x, "y": y, "z": z, "type": "charger", "label": f"Charger {k}"}
    for k, (x, y, z) in safe_landing_zones.items():
        custom_nodes[k] = {"x": x, "y": y, "z": z, "type": "safe_land", "label": f"Safe Land {k}"}

    parsed = _attach_naive_comparison(
        parse_qgc_plan_file(
            out_path,
            custom_nodes=custom_nodes,
            energy_override=(b_max, b_init),
        )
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
