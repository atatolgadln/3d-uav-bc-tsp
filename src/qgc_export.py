"""
QGroundControl (v5.x 3D View) Entegrasyonu & .plan Üretici

3D BC-TSP MILP çözümünü (x, y, z metre cinsinden) QGroundControl'ün
native JSON görev formatına (.plan) çevirir.

Özellikler:
- 4 senaryonun tamamı için missions/*.plan üretir.
- Güvenli iniş alanlarını (SL1, SL2) QGC Rally Points olarak ekler.
- İsteğe bağlı `--with-fence` ile operasyon alanı Geofence sınırı ekler.
- İsteğe bağlı `--download-osm` ile QGC 3D View için İEÜ kampüsü `.osm`
  bina haritasını OpenStreetMap'ten indirir.
- İsteğe bağlı `--sitl` ile çalışan ArduPilot SITL veya Python simülatörüne
  MAVLink (pymavlink) üzerinden görevi yükler.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import urllib.request
from typing import Dict, List, Optional, Tuple

import numpy as np

from uav_bc_tsp_3d import solve_3d_uav_routing

# Varsayılan kalkış (Home) noktası: İzmir Ekonomi Üniversitesi kampüsü civarı
DEFAULT_ORIGIN_LAT = 38.388700
DEFAULT_ORIGIN_LON = 27.044900
DEFAULT_HOME_AMSL = 55.0  # İzmir / Balçova ortalama rakım (metre)

# MAVLink Komut ID'leri
MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22

# MAVLink Frame Tipleri
MAV_FRAME_MISSION = 2
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3

# QGroundControl sabitleri
QGC_FIRMWARE_ARDUPILOT = 3  # MAV_AUTOPILOT_ARDUPILOTMEGA
QGC_VEHICLE_QUADROTOR = 2   # MAV_TYPE_QUADROTOR


def local_xyz_to_gps(
    x: float,
    y: float,
    z: float,
    origin_lat: float = DEFAULT_ORIGIN_LAT,
    origin_lon: float = DEFAULT_ORIGIN_LON,
    allow_negative_alt: bool = False,
) -> Tuple[float, float, float]:
    """Yerel 3D metre koordinatlarını (x=Doğu, y=Kuzey, z=İrtifa) WGS84 (lat, lon, rel_alt) yapar."""
    earth_radius = 6_378_137.0
    d_lat = y / earth_radius
    d_lon = x / (earth_radius * math.cos(math.radians(origin_lat)))

    lat = origin_lat + math.degrees(d_lat)
    lon = origin_lon + math.degrees(d_lon)
    alt = float(z) if allow_negative_alt else max(0.0, float(z))
    return round(lat, 7), round(lon, 7), round(alt, 2)


def _simple_item(
    do_jump_id: int,
    command: int,
    frame: int,
    params: List[Optional[float]],
    altitude: Optional[float] = None,
    altitude_mode: int = 1,
    auto_continue: bool = True,
) -> Dict:
    """QGroundControl .plan SimpleItem nesnesi oluşturur."""
    item: Dict = {
        "autoContinue": auto_continue,
        "command": command,
        "doJumpId": do_jump_id,
        "frame": frame,
        "params": params,
        "type": "SimpleItem",
    }
    if altitude is not None:
        item["AMSLAltAboveTerrain"] = None
        item["Altitude"] = round(float(altitude), 2)
        item["AltitudeMode"] = altitude_mode  # 1 = Relative to Home (QGC Plan format)
    return item


def build_qgc_plan(
    result: Dict,
    safe_landing_zones: Optional[Dict[str, Tuple[float, float, float]]] = None,
    origin_lat: float = DEFAULT_ORIGIN_LAT,
    origin_lon: float = DEFAULT_ORIGIN_LON,
    home_amsl: float = DEFAULT_HOME_AMSL,
    takeoff_alt: float = 20.0,
    charge_wait_sec: float = 10.0,
    with_fence: bool = False,
    terrain_aware: bool = False,
) -> Dict:
    """3D BC-TSP MILP çözümünden QGroundControl v5 uyumlu .plan JSON sözlüğü üretir."""
    if result.get("status") != "Optimal" or not result.get("route"):
        raise ValueError("Geçerli bir optimal rota bulunamadı.")

    route: List[str] = result["route"]
    coords: Dict[str, Tuple[float, float, float]] = result["coords"]
    used_chargers = set(result.get("used_chargers", []))

    home_x, home_y, home_z = coords[route[0]]
    h_lat, h_lon, h_alt = local_xyz_to_gps(
        home_x, home_y, home_z, origin_lat, origin_lon, allow_negative_alt=terrain_aware
    )

    items: List[Dict] = []
    jump_id = 1

    # Kalkış yer seviyesindeyse TAKEOFF ekle
    if home_z < 5.0 or terrain_aware:
        tk_alt = round(home_z + takeoff_alt, 2) if terrain_aware else takeoff_alt
        items.append(
            _simple_item(
                do_jump_id=jump_id,
                command=MAV_CMD_NAV_TAKEOFF,
                frame=MAV_FRAME_GLOBAL_RELATIVE_ALT,
                params=[0, 0, 0, None, h_lat, h_lon, tk_alt],
                altitude=tk_alt,
            )
        )
        jump_id += 1
    else:
        # Havada başlayan acil durum senaryosu (Senaryo 4) için başlangıç noktası
        items.append(
            _simple_item(
                do_jump_id=jump_id,
                command=MAV_CMD_NAV_WAYPOINT,
                frame=MAV_FRAME_GLOBAL_RELATIVE_ALT,
                params=[0, 0, 0, None, h_lat, h_lon, max(h_alt, 10.0)],
                altitude=max(h_alt, 10.0),
            )
        )
        jump_id += 1

    for node in route[1:]:
        nx, ny, nz = coords[node]
        lat, lon, alt = local_xyz_to_gps(
            nx, ny, nz, origin_lat, origin_lon, allow_negative_alt=terrain_aware
        )

        if node == "DEPOT_END":
            items.append(
                _simple_item(
                    do_jump_id=jump_id,
                    command=MAV_CMD_NAV_RETURN_TO_LAUNCH,
                    frame=MAV_FRAME_MISSION,
                    params=[0, 0, 0, 0, 0, 0, 0],
                    altitude=None,
                )
            )
            jump_id += 1

        elif node in used_chargers:
            # Şarj istasyonu: Üstüne gel -> Pedin yüzeyine in ve şarj ol -> Tekrar yüksel
            base_z = nz if terrain_aware else 0.0
            approach_alt = round(base_z + max(takeoff_alt, 20.0), 2)
            charge_alt = round(base_z, 2) if terrain_aware else 0.0
            items.append(
                _simple_item(
                    do_jump_id=jump_id,
                    command=MAV_CMD_NAV_WAYPOINT,
                    frame=MAV_FRAME_GLOBAL_RELATIVE_ALT,
                    params=[0, 0, 0, None, lat, lon, approach_alt],
                    altitude=approach_alt,
                )
            )
            jump_id += 1
            items.append(
                _simple_item(
                    do_jump_id=jump_id,
                    command=MAV_CMD_NAV_WAYPOINT,
                    frame=MAV_FRAME_GLOBAL_RELATIVE_ALT,
                    params=[charge_wait_sec, 0, 0, None, lat, lon, charge_alt],
                    altitude=charge_alt,
                )
            )
            jump_id += 1
            items.append(
                _simple_item(
                    do_jump_id=jump_id,
                    command=MAV_CMD_NAV_WAYPOINT,
                    frame=MAV_FRAME_GLOBAL_RELATIVE_ALT,
                    params=[0, 0, 0, None, lat, lon, approach_alt],
                    altitude=approach_alt,
                )
            )
            jump_id += 1

        elif node.startswith("SL"):
            # Güvenli acil iniş: Üstüne gel -> LAND
            base_z = nz if terrain_aware else 0.0
            sl_approach = round(base_z + 15.0, 2)
            sl_land = round(base_z, 2)
            items.append(
                _simple_item(
                    do_jump_id=jump_id,
                    command=MAV_CMD_NAV_WAYPOINT,
                    frame=MAV_FRAME_GLOBAL_RELATIVE_ALT,
                    params=[0, 0, 0, None, lat, lon, sl_approach],
                    altitude=sl_approach,
                )
            )
            jump_id += 1
            items.append(
                _simple_item(
                    do_jump_id=jump_id,
                    command=MAV_CMD_NAV_LAND,
                    frame=MAV_FRAME_GLOBAL_RELATIVE_ALT,
                    params=[0, 0, 0, None, lat, lon, sl_land],
                    altitude=sl_land,
                )
            )
            jump_id += 1

        else:
            # 3D hedef noktası (T1..T5): 2 sn hover
            target_alt = round(alt, 2) if terrain_aware else max(alt, 10.0)
            items.append(
                _simple_item(
                    do_jump_id=jump_id,
                    command=MAV_CMD_NAV_WAYPOINT,
                    frame=MAV_FRAME_GLOBAL_RELATIVE_ALT,
                    params=[2, 0, 0, None, lat, lon, target_alt],
                    altitude=target_alt,
                )
            )
            jump_id += 1

    # Güvenli iniş alanlarını QGC Rally Points olarak ekle
    rally_points: List[List[float]] = []
    if safe_landing_zones:
        for _, xyz in safe_landing_zones.items():
            s_lat, s_lon, _ = local_xyz_to_gps(xyz[0], xyz[1], xyz[2], origin_lat, origin_lon)
            rally_points.append([s_lat, s_lon, 15.0])

    # İsteğe bağlı operasyon alanı geofence çokgeni
    fence_polygons: List[Dict] = []
    if with_fence:
        corners = [(-80.0, -80.0), (620.0, -80.0), (620.0, 580.0), (-80.0, 580.0)]
        poly = []
        for cx, cy in corners:
            clat, clon, _ = local_xyz_to_gps(cx, cy, 0.0, origin_lat, origin_lon)
            poly.append([clat, clon])
        fence_polygons.append({"inclusion": True, "polygon": poly, "version": 1})

    return {
        "fileType": "Plan",
        "geoFence": {
            "circles": [],
            "polygons": fence_polygons,
            "version": 2,
        },
        "groundStation": "QGroundControl",
        "mission": {
            "cruiseSpeed": 12,
            "firmwareType": QGC_FIRMWARE_ARDUPILOT,
            "globalPlanAltitudeMode": 1,
            "hoverSpeed": 5,
            "items": items,
            "plannedHomePosition": [h_lat, h_lon, round(home_amsl + h_alt, 2)],
            "terrainAware": terrain_aware,
            "vehicleType": QGC_VEHICLE_QUADROTOR,
            "version": 2,
        },
        "rallyPoints": {
            "points": rally_points,
            "version": 2,
        },
        "version": 1,
    }


def export_plan_file(plan: Dict, filepath: str) -> None:
    """QGroundControl .plan JSON dosyasını diske yazar."""
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    with open(filepath, "w", encoding="utf-8") as f:
        json.dump(plan, f, indent=4, ensure_ascii=False)


def download_osm_for_3d_view(
    filepath: str,
    origin_lat: float = DEFAULT_ORIGIN_LAT,
    origin_lon: float = DEFAULT_ORIGIN_LON,
    radius_deg: float = 0.008,
) -> bool:
    """
    QGroundControl v5 3D View (Viewer3D) için OpenStreetMap .osm bina haritası indirir.
    """
    min_lon = origin_lon - radius_deg
    min_lat = origin_lat - radius_deg
    max_lon = origin_lon + radius_deg
    max_lat = origin_lat + radius_deg
    url = f"https://api.openstreetmap.org/api/0.6/map?bbox={min_lon:.6f},{min_lat:.6f},{max_lon:.6f},{max_lat:.6f}"
    print(f"OSM 3D harita indiriliyor: {url}")
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    req = urllib.request.Request(url, headers={"User-Agent": "opti_project-qgc-3d/1.0"})
    try:
        with urllib.request.urlopen(req, timeout=30) as resp:
            data = resp.read()
        with open(filepath, "wb") as f:
            f.write(data)
        print(f"[OK] OSM dosyası kaydedildi -> {filepath} ({len(data) / 1024:.1f} KB)")
        return True
    except Exception as exc:
        print(f"[UYARI] OSM otomatik indirilemedi: {exc}")
        print("OpenStreetMap.org -> Export üzerinden manuel .osm indirip QGC 3D View'a verebilirsin.")
        return False


def get_default_scenarios() -> Tuple[Dict, Dict, Dict, Dict, Dict]:
    """Projede tanımlı 4 standart 3D BC-TSP senaryosunu çözer ve döndürür."""
    depot = (0.0, 0.0, 0.0)
    targets_5 = {
        "T1": (180.0, 120.0, 40.0),
        "T2": (420.0, 160.0, 75.0),
        "T3": (520.0, 450.0, 90.0),
        "T4": (250.0, 500.0, 60.0),
        "T5": (90.0, 340.0, 35.0),
    }
    charging_stations = {
        "CS1": (300.0, 250.0, 0.0),
        "CS2": (450.0, 350.0, 0.0),
    }
    safe_landing_zones = {
        "SL1": (200.0, 300.0, 0.0),
        "SL2": (480.0, 400.0, 0.0),
    }

    scenarios = {
        1: (
            "scenario1_full_tour",
            solve_3d_uav_routing(
                depot, depot, targets_5, charging_stations, safe_landing_zones, b_max=150.0, b_min=5.0
            ),
        ),
        2: (
            "scenario2_with_charging",
            solve_3d_uav_routing(
                depot, depot, targets_5, charging_stations, safe_landing_zones, b_max=65.0, b_min=5.0
            ),
        ),
        3: (
            "scenario3_partial_rtl",
            solve_3d_uav_routing(
                depot, depot, targets_5, charging_stations, safe_landing_zones, b_max=35.0, b_min=5.0
            ),
        ),
        4: (
            "scenario4_emergency_land",
            solve_3d_uav_routing(
                (490.0, 420.0, 80.0),
                depot,
                {"T1": targets_5["T1"], "T4": targets_5["T4"]},
                {"CS1": charging_stations["CS1"]},
                safe_landing_zones,
                b_max=65.0,
                b_init=12.0,
                b_min=2.0,
            ),
        ),
    }
    return scenarios, depot, targets_5, charging_stations, safe_landing_zones


def generate_random_scenario(
    num_targets: int = 5,
    num_chargers: int = 2,
    num_safe_zones: int = 2,
    b_max: float = 80.0,
    b_min: float = 5.0,
    seed: Optional[int] = None,
) -> Dict:
    """
    NumPy ile rastgele başlangıç bataryası (b_init), 3D hedefler (T1..Tn),
    şarj istasyonları (CS1..CSm) ve güvenli iniş alanları (SL1..SLk) üretir
    ve 3D BC-TSP MILP çözücüsünden geçirir.
    """
    if seed is None:
        seed = int(np.random.SeedSequence().entropy % 1_000_000)
    rng = np.random.default_rng(seed)

    depot = (0.0, 0.0, 0.0)
    placed_xy: List[Tuple[float, float]] = [(0.0, 0.0)]

    def sample_xy(x_range: Tuple[float, float], y_range: Tuple[float, float], min_dist: float = 65.0) -> Tuple[float, float]:
        for _ in range(100):
            x = round(float(rng.uniform(*x_range)), 1)
            y = round(float(rng.uniform(*y_range)), 1)
            if all(math.hypot(x - px, y - py) >= min_dist for px, py in placed_xy):
                placed_xy.append((x, y))
                return x, y
        x = round(float(rng.uniform(*x_range)), 1)
        y = round(float(rng.uniform(*y_range)), 1)
        placed_xy.append((x, y))
        return x, y

    targets: Dict[str, Tuple[float, float, float]] = {}
    for i in range(1, num_targets + 1):
        tx, ty = sample_xy((60.0, 540.0), (60.0, 540.0), min_dist=70.0)
        tz = round(float(rng.uniform(25.0, 95.0)), 1)
        targets[f"T{i}"] = (tx, ty, tz)

    charging_stations: Dict[str, Tuple[float, float, float]] = {}
    for i in range(1, num_chargers + 1):
        cx, cy = sample_xy((100.0, 480.0), (100.0, 480.0), min_dist=75.0)
        charging_stations[f"CS{i}"] = (cx, cy, 0.0)

    safe_landing_zones: Dict[str, Tuple[float, float, float]] = {}
    for i in range(1, num_safe_zones + 1):
        sx, sy = sample_xy((80.0, 500.0), (80.0, 500.0), min_dist=60.0)
        safe_landing_zones[f"SL{i}"] = (sx, sy, 0.0)

    # Başlangıç bataryası: b_max'ın %30'u ile %100'ü arasında rastgele
    b_init = round(float(rng.uniform(0.30 * b_max, 1.00 * b_max)), 1)

    res = solve_3d_uav_routing(
        start_coord=depot,
        depot_coord=depot,
        targets=targets,
        chargers=charging_stations,
        safe_zones=safe_landing_zones,
        b_max=b_max,
        b_init=b_init,
        b_min=b_min,
    )

    return {
        "seed": seed,
        "b_max": b_max,
        "b_init": b_init,
        "b_init_pct": round(100.0 * b_init / b_max, 1),
        "depot": depot,
        "targets": targets,
        "charging_stations": charging_stations,
        "safe_landing_zones": safe_landing_zones,
        "result": res,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="3D UAV BC-TSP -> QGroundControl (.plan) üretici")
    parser.add_argument("--lat", type=float, default=DEFAULT_ORIGIN_LAT, help="Depo enlemi (varsayılan: İEÜ İzmir)")
    parser.add_argument("--lon", type=float, default=DEFAULT_ORIGIN_LON, help="Depo boylamı (varsayılan: İEÜ İzmir)")
    parser.add_argument("--out", type=str, default="missions", help="Çıktı klasörü")
    parser.add_argument("--with-fence", action="store_true", help="Operasyon alanı geofence sınırı ekle")
    parser.add_argument("--download-osm", action="store_true", help="QGC 3D View için İEÜ .osm bina haritasını indir")
    parser.add_argument("--random", action="store_true", help="Rastgele batarya, waypoint ve şarj istasyonu senaryosu üret")
    parser.add_argument("--targets", type=int, default=5, help="Rastgele hedef (waypoint) sayısı")
    parser.add_argument("--chargers", type=int, default=2, help="Rastgele şarj istasyonu sayısı")
    parser.add_argument("--b-max", type=float, default=80.0, help="Maksimum batarya kapasitesi")
    parser.add_argument("--seed", type=int, default=None, help="Tekrarlanabilirlik için rastgele seed")
    args = parser.parse_args()

    if args.random:
        rnd = generate_random_scenario(
            num_targets=args.targets,
            num_chargers=args.chargers,
            b_max=args.b_max,
            seed=args.seed,
        )
        res = rnd["result"]
        plan = build_qgc_plan(
            res,
            safe_landing_zones=rnd["safe_landing_zones"],
            origin_lat=args.lat,
            origin_lon=args.lon,
            with_fence=args.with_fence,
        )
        out_path = os.path.join(args.out, "random_scenario.plan")
        export_plan_file(plan, out_path)
        print(f"[OK] Rastgele Senaryo (seed={rnd['seed']}) -> {out_path}")
        print(f"     Baslangic Batarya : {rnd['b_init']} / {rnd['b_max']} (%{rnd['b_init_pct']})")
        print(f"     Hedefler          : {rnd['targets']}")
        print(f"     Sarj Istasyonlari : {rnd['charging_stations']}")
        print(f"     Optimal Rota      : {' -> '.join(res['route'])}")
    else:
        scenarios, _, _, _, safe_landing_zones = get_default_scenarios()

        for num, (name, res) in scenarios.items():
            plan = build_qgc_plan(
                res,
                safe_landing_zones=safe_landing_zones,
                origin_lat=args.lat,
                origin_lon=args.lon,
                with_fence=args.with_fence,
            )
            out_path = os.path.join(args.out, f"{name}.plan")
            export_plan_file(plan, out_path)
            n_items = len(plan["mission"]["items"])
            print(f"[OK] Senaryo {num} -> {out_path} ({n_items} QGC komutu) | Rota: {' -> '.join(res['route'])}")

    if args.download_osm:
        osm_path = os.path.join(args.out, "ieu_campus_3d.osm")
        download_osm_for_3d_view(osm_path, origin_lat=args.lat, origin_lon=args.lon)


if __name__ == "__main__":
    main()
