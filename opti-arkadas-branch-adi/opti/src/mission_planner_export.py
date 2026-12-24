"""
Mission Planner (ArduPilot SITL) Entegrasyonu & .waypoints Üretici

3D BC-TSP MILP çözümünü (x, y, z metre cinsinden) gerçek GPS koordinatlarına
(lat, lon, alt) çevirir ve Mission Planner'ın doğrudan okuyabildiği
QGC WPL 110 (.waypoints) görev dosyalarını üretir.

İsteğe bağlı olarak `--sitl` parametresi ile çalışan bir ArduPilot SITL /
Mission Planner simülasyonuna MAVLink (pymavlink) üzerinden bağlanıp görevi
otomatik yükleyebilir.
"""

import argparse
import math
import os
from typing import Dict, List, Tuple

from uav_bc_tsp_3d import solve_3d_uav_routing

# Varsayılan kalkış (Home) noktası: İzmir Ekonomi Üniversitesi kampüsü civarı
DEFAULT_ORIGIN_LAT = 38.388700
DEFAULT_ORIGIN_LON = 27.044900

# MAVLink Komut ID'leri (ArduCopter / Mission Planner)
MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_CONDITION_DELAY = 112

# MAVLink Frame Tipleri
MAV_FRAME_GLOBAL = 0
MAV_FRAME_GLOBAL_RELATIVE_ALT = 3


def local_xyz_to_gps(
    x: float,
    y: float,
    z: float,
    origin_lat: float = DEFAULT_ORIGIN_LAT,
    origin_lon: float = DEFAULT_ORIGIN_LON,
) -> Tuple[float, float, float]:
    """
    Yerel 3D metre koordinatlarını (x=Doğu, y=Kuzey, z=İrtifa)
    WGS84 (lat, lon, relative_alt) GPS koordinatlarına dönüştürür.
    """
    earth_radius = 6_378_137.0
    d_lat = y / earth_radius
    d_lon = x / (earth_radius * math.cos(math.radians(origin_lat)))

    lat = origin_lat + math.degrees(d_lat)
    lon = origin_lon + math.degrees(d_lon)
    alt = max(0.0, float(z))
    return round(lat, 7), round(lon, 7), round(alt, 2)


def build_mavlink_mission(
    result: Dict,
    origin_lat: float = DEFAULT_ORIGIN_LAT,
    origin_lon: float = DEFAULT_ORIGIN_LON,
    takeoff_alt: float = 20.0,
    charge_wait_sec: float = 10.0,
) -> List[Tuple]:
    """
    MILP sonucundan QGC WPL 110 satır listesi üretir.
    Her satır: (seq, current, frame, cmd, p1, p2, p3, p4, lat, lon, alt, autocontinue)
    """
    if result.get("status") != "Optimal" or not result.get("route"):
        raise ValueError("Geçerli bir optimal rota bulunamadı.")

    route: List[str] = result["route"]
    coords: Dict[str, Tuple[float, float, float]] = result["coords"]
    used_chargers = set(result.get("used_chargers", []))

    items: List[Tuple] = []
    seq = 0

    # 0. Satır: HOME (Kalkış noktası)
    home_x, home_y, home_z = coords[route[0]]
    h_lat, h_lon, h_alt = local_xyz_to_gps(home_x, home_y, home_z, origin_lat, origin_lon)
    items.append((seq, 1, MAV_FRAME_GLOBAL, MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, h_lat, h_lon, h_alt, 1))
    seq += 1

    # 1. Satır: TAKEOFF (Eğer başlangıç yer seviyesindeyse)
    if home_z < 5.0:
        items.append((seq, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, h_lat, h_lon, takeoff_alt, 1))
        seq += 1

    # Rota boyunca her düğüm için uygun MAVLink komutunu ekle
    for node in route[1:]:
        nx, ny, nz = coords[node]
        lat, lon, alt = local_xyz_to_gps(nx, ny, nz, origin_lat, origin_lon)

        if node == "DEPOT_END":
            # Kalkış noktasına dönüş (RTL)
            items.append((seq, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0, 0, 0, 0, 0, 1))
            seq += 1

        elif node in used_chargers:
            # Ara şarj istasyonu (ArduCopter SITL'de motorları disarm etmeden):
            # Üstüne gel -> Şarj pedine alçal (1 m) ve şarj süresi kadar bekle -> Tekrar yüksel
            approach_alt = max(takeoff_alt, 20.0)
            items.append((seq, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, lat, lon, approach_alt, 1))
            seq += 1
            items.append((seq, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_CMD_NAV_WAYPOINT, charge_wait_sec, 0, 0, 0, lat, lon, 1.0, 1))
            seq += 1
            items.append((seq, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, lat, lon, approach_alt, 1))
            seq += 1

        elif node.startswith("SL"):
            # Güvenli iniş alanı: Üstüne gel -> Acil güvenli iniş yap
            items.append((seq, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_CMD_NAV_WAYPOINT, 0, 0, 0, 0, lat, lon, 15.0, 1))
            seq += 1
            items.append((seq, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_CMD_NAV_LAND, 0, 0, 0, 0, lat, lon, 0.0, 1))
            seq += 1

        else:
            # Normal 3D hedef düğümü (T1..T5): 2 saniye bekleme (hover/teslimat) ile waypoint
            items.append((seq, 0, MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_CMD_NAV_WAYPOINT, 2, 0, 0, 0, lat, lon, max(alt, 10.0), 1))
            seq += 1

    return items


def export_waypoints_file(items: List[Tuple], filepath: str) -> None:
    """QGC WPL 110 formatında Mission Planner .waypoints dosyası yazar."""
    os.makedirs(os.path.dirname(filepath), exist_ok=True)
    with open(filepath, "w", encoding="utf-8") as f:
        f.write("QGC WPL 110\n")
        for row in items:
            seq, curr, frame, cmd, p1, p2, p3, p4, lat, lon, alt, auto = row
            f.write(
                f"{seq}\t{curr}\t{frame}\t{cmd}\t"
                f"{p1:.6f}\t{p2:.6f}\t{p3:.6f}\t{p4:.6f}\t"
                f"{lat:.7f}\t{lon:.7f}\t{alt:.2f}\t{auto}\n"
            )


def export_kml_overlay(
    depot: Tuple[float, float, float],
    targets: Dict[str, Tuple[float, float, float]],
    charging_stations: Dict[str, Tuple[float, float, float]],
    safe_landing_zones: Dict[str, Tuple[float, float, float]],
    filepath: str,
    origin_lat: float = DEFAULT_ORIGIN_LAT,
    origin_lon: float = DEFAULT_ORIGIN_LON,
) -> None:
    """
    Mission Planner haritasında checkpoint isimlerini (Hedef, Şarj Noktası, Depo, Acil İniş)
    göstermek için KML Overlay dosyası üretir.
    Mission Planner'da kullanım: Harita sağ tık -> Map Tool -> KML Overlay.
    """
    os.makedirs(os.path.dirname(filepath), exist_ok=True)

    placemarks: List[str] = []

    def add_point(name: str, desc: str, style_id: str, xyz: Tuple[float, float, float]) -> None:
        lat, lon, alt = local_xyz_to_gps(xyz[0], xyz[1], xyz[2], origin_lat, origin_lon)
        placemarks.append(
            f"""    <Placemark>
      <name>{name}</name>
      <description>{desc}</description>
      <styleUrl>#{style_id}</styleUrl>
      <Point>
        <altitudeMode>relativeToGround</altitudeMode>
        <coordinates>{lon:.7f},{lat:.7f},{alt:.1f}</coordinates>
      </Point>
    </Placemark>"""
        )

    add_point("DEPOT (Kalkış/Dönüş)", "Ana depo ve kalkış noktası (0m)", "style_depot", depot)
    for tid, xyz in targets.items():
        add_point(f"Hedef {tid} ({int(xyz[2])}m)", f"3D Teslimat/Görev Hedefi {tid} — İrtifa {xyz[2]:.0f}m", "style_target", xyz)
    for cid, xyz in charging_stations.items():
        add_point(f"Şarj Noktası {cid}", f"Ara Şarj İstasyonu {cid} (Batarya %100 yenileme)", "style_charger", xyz)
    for sid, xyz in safe_landing_zones.items():
        add_point(f"Acil İniş {sid}", f"Güvenli Acil İniş Alanı {sid}", "style_safe", xyz)

    kml_content = f"""<?xml version="1.0" encoding="UTF-8"?>
<kml xmlns="http://www.opengis.net/kml/2.2">
  <Document>
    <name>3D UAV Checkpoint Etiketleri</name>
    <Style id="style_depot">
      <IconStyle><color>ffff8800</color><scale>1.2</scale></IconStyle>
      <LabelStyle><color>ffffcc66</color><scale>1.1</scale></LabelStyle>
    </Style>
    <Style id="style_target">
      <IconStyle><color>ffffcc00</color><scale>1.1</scale></IconStyle>
      <LabelStyle><color>ffffffff</color><scale>1.0</scale></LabelStyle>
    </Style>
    <Style id="style_charger">
      <IconStyle><color>ff00dd44</color><scale>1.2</scale></IconStyle>
      <LabelStyle><color>ff66ff88</color><scale>1.1</scale></LabelStyle>
    </Style>
    <Style id="style_safe">
      <IconStyle><color>ff0066ff</color><scale>1.1</scale></IconStyle>
      <LabelStyle><color>ff66aaff</color><scale>1.0</scale></LabelStyle>
    </Style>
{chr(10).join(placemarks)}
  </Document>
</kml>
"""
    with open(filepath, "w", encoding="utf-8") as f:
        f.write(kml_content)


def upload_to_sitl(items: List[Tuple], connection_str: str = "tcp:127.0.0.1:5762") -> None:
    """
    Opsiyonel: Mission Planner SITL'e MAVLink (pymavlink) ile bağlanıp görevi yükler.
    Kullanmak için: pip install pymavlink
    """
    try:
        from pymavlink import mavutil
    except ImportError:
        print("[HATA] Canlı SITL yüklemesi için 'pip install pymavlink' kurmalısın.")
        return

    print(f"SITL bağlantısı kuruluyor: {connection_str} ...")
    master = mavutil.mavlink_connection(connection_str)
    master.wait_heartbeat(timeout=15)
    print(f"Bağlandı! System={master.target_system}, Component={master.target_component}")

    # Mevcut görevi temizle ve yeni görev sayısını bildir
    master.waypoint_clear_all_send()
    master.waypoint_count_send(len(items))

    for i in range(len(items)):
        msg = master.recv_match(type=["MISSION_REQUEST", "MISSION_REQUEST_INT"], blocking=True, timeout=10)
        if msg is None:
            raise TimeoutError("SITL MISSION_REQUEST göndermedi.")
        seq, curr, frame, cmd, p1, p2, p3, p4, lat, lon, alt, auto = items[msg.seq]
        master.mav.mission_item_send(
            master.target_system,
            master.target_component,
            seq,
            frame,
            cmd,
            curr,
            auto,
            p1, p2, p3, p4,
            lat, lon, alt,
        )

    ack = master.recv_match(type="MISSION_ACK", blocking=True, timeout=10)
    print(f"Görev SITL'e yüklendi! ACK: {ack}")


def main() -> None:
    parser = argparse.ArgumentParser(description="3D UAV BC-TSP -> Mission Planner (.waypoints) dönüştürücü")
    parser.add_argument("--lat", type=float, default=DEFAULT_ORIGIN_LAT, help="Depo enlemi (varsayılan: İEÜ İzmir)")
    parser.add_argument("--lon", type=float, default=DEFAULT_ORIGIN_LON, help="Depo boylamı (varsayılan: İEÜ İzmir)")
    parser.add_argument("--out", type=str, default="missions", help="Çıktı klasörü")
    parser.add_argument("--sitl", type=str, default=None, help="Örn: tcp:127.0.0.1:5762 veya udp:127.0.0.1:14550")
    parser.add_argument("--scenario", type=int, default=2, choices=[1, 2, 3, 4], help="--sitl ile yüklenecek senaryo (1-4)")
    args = parser.parse_args()

    depot = (0.0, 0.0, 0.0)
    targets_5 = {
        "T1": (180.0, 120.0, 40.0),
        "T2": (420.0, 160.0, 75.0),
        "T3": (520.0, 450.0, 90.0),
        "T4": (250.0, 500.0, 60.0),
        "T5": (90.0,  340.0, 35.0),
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
        1: ("scenario1_full_tour.waypoints", solve_3d_uav_routing(
            depot, depot, targets_5, charging_stations, safe_landing_zones, b_max=150.0, b_min=5.0
        )),
        2: ("scenario2_with_charging.waypoints", solve_3d_uav_routing(
            depot, depot, targets_5, charging_stations, safe_landing_zones, b_max=65.0, b_min=5.0
        )),
        3: ("scenario3_partial_rtl.waypoints", solve_3d_uav_routing(
            depot, depot, targets_5, charging_stations, safe_landing_zones, b_max=35.0, b_min=5.0
        )),
        4: ("scenario4_emergency_land.waypoints", solve_3d_uav_routing(
            (490.0, 420.0, 80.0), depot,
            {"T1": targets_5["T1"], "T4": targets_5["T4"]},
            {"CS1": charging_stations["CS1"]},
            safe_landing_zones, b_max=65.0, b_init=12.0, b_min=2.0
        )),
    }

    exported_items = {}
    for num, (filename, res) in scenarios.items():
        items = build_mavlink_mission(res, origin_lat=args.lat, origin_lon=args.lon)
        out_path = os.path.join(args.out, filename)
        export_waypoints_file(items, out_path)
        exported_items[num] = items
        print(f"[OK] Senaryo {num} -> {out_path} ({len(items)} MAVLink komutu) | Rota: {' -> '.join(res['route'])}")

    kml_path = os.path.join(args.out, "ieu_markers.kml")
    export_kml_overlay(
        depot,
        targets_5,
        charging_stations,
        safe_landing_zones,
        kml_path,
        origin_lat=args.lat,
        origin_lon=args.lon,
    )
    print(f"[OK] Mission Planner KML Overlay -> {kml_path}")

    if args.sitl:
        print(f"\nSenaryo {args.scenario} SITL'e yükleniyor...")
        upload_to_sitl(exported_items[args.scenario], args.sitl)


if __name__ == "__main__":
    main()
