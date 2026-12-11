"""
QGroundControl Canlı 3D Uçuş Simülatörü (Python + NumPy + MAVLink 2.0)

Ekstra ArduPilot SITL veya Mission Planner kurulumu gerektirmeden,
doğrudan Python + NumPy ile 3D BC-TSP rotalarını gerçekçi 3D kinematik ve
asimetrik batarya tüketimiyle simüle eder ve MAVLink 2.0 (UDP 14550) üzerinden
QGroundControl (Fly View + 3D View) ekranına canlı olarak aktarır.

Özellikler:
- QGroundControl açıldığında UDP 14550'den otomatik bağlanır.
- 3D rota (waypoint'ler) QGC'ye MAVLink Mission protokolüyle otomatik senkronize olur.
- Asimetrik 3D enerji tüketimi (tırmanış > yatay > alçalış) canlı batarya (%) olarak görünür.
- Şarj istasyonunda (CS1/CS2) alçalıp beklerken batarya %100'e dolar ve QGC'ye bilgi mesajı düşer.
- NumPy ile yumuşak 3D hız, yönelim (roll/pitch/yaw) ve irtifa kontrolü yapar.

Kullanım:
    python src/qgc_live_sim.py --scenario 2 --speed 2.0
"""

from __future__ import annotations

import argparse
import math
import os
import socket
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import numpy as np

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402


class WindowsSafeMavUDP(mavutil.mavudp):
    """
    pymavlink'in Windows'ta udpout acarken hedef portu (14550) bind etmeye
    calisip QGroundControl ile WinError 10048 cakismasina yol acan hatasini
    giderir: kaynak soketi ephemeral porta ('0.0.0.0', 0) baglar.
    """

    def __init__(self, host: str, port: int, source_system: int = 1, source_component: int = 1) -> None:
        self.port = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_server = False
        self.broadcast = False
        self.destination_addr = (host, int(port))
        self.port.bind(("0.0.0.0", 0))
        mavutil.set_close_on_exec(self.port.fileno())
        self.port.setblocking(False)
        self.last_address = None
        self.timeout = 0
        self.clients = set()
        self.clients_last_alive = {}
        self.resolved_destination_addr = None
        mavutil.mavfile.__init__(
            self,
            self.port.fileno(),
            f"{host}:{port}",
            source_system=source_system,
            source_component=source_component,
            input=False,
        )


def open_mavlink_link(target_addr: str, source_system: int = 1, source_component: int = 1):
    """Windows'ta udpout port cakismasini onleyerek MAVLink baglantisi acar."""
    if target_addr.startswith("udpout:"):
        host_port = target_addr[len("udpout:"):]
        host, port_str = host_port.rsplit(":", 1)
        return WindowsSafeMavUDP(host, int(port_str), source_system=source_system, source_component=source_component)
    return mavutil.mavlink_connection(
        target_addr,
        source_system=source_system,
        source_component=source_component,
    )

from qgc_export import (  # noqa: E402
    DEFAULT_HOME_AMSL,
    DEFAULT_ORIGIN_LAT,
    DEFAULT_ORIGIN_LON,
    MAV_CMD_NAV_LAND,
    MAV_CMD_NAV_RETURN_TO_LAUNCH,
    MAV_CMD_NAV_TAKEOFF,
    MAV_CMD_NAV_WAYPOINT,
    MAV_FRAME_GLOBAL_RELATIVE_ALT,
    build_qgc_plan,
    export_plan_file,
    generate_random_scenario,
    get_default_scenarios,
    local_xyz_to_gps,
)
from uav_bc_tsp_3d import compute_3d_energy  # noqa: E402

# ArduCopter custom_mode değerleri
COPTER_MODE_GUIDED = 4
COPTER_MODE_AUTO = 3
COPTER_MODE_RTL = 6
COPTER_MODE_LAND = 9


@dataclass
class SimWaypoint:
    seq: int
    label: str
    xyz: np.ndarray  # [x_east, y_north, z_rel_alt]
    lat: float
    lon: float
    alt: float
    command: int
    hold_sec: float = 0.0
    is_charger: bool = False
    is_landing: bool = False


def build_sim_waypoints(
    result: Dict,
    origin_lat: float = DEFAULT_ORIGIN_LAT,
    origin_lon: float = DEFAULT_ORIGIN_LON,
    takeoff_alt: float = 20.0,
    charge_wait_sec: float = 6.0,
) -> List[SimWaypoint]:
    """MILP rota sonucunu 3D simülasyon + MAVLink waypoint listesine dönüştürür."""
    route: List[str] = result["route"]
    coords: Dict[str, Tuple[float, float, float]] = result["coords"]
    used_chargers = set(result.get("used_chargers", []))

    wps: List[SimWaypoint] = []
    seq = 0

    def add_wp(
        label: str,
        xyz_tuple: Tuple[float, float, float],
        cmd: int,
        hold_sec: float = 0.0,
        is_charger: bool = False,
        is_landing: bool = False,
    ) -> None:
        nonlocal seq
        lat, lon, alt = local_xyz_to_gps(xyz_tuple[0], xyz_tuple[1], xyz_tuple[2], origin_lat, origin_lon)
        wps.append(
            SimWaypoint(
                seq=seq,
                label=label,
                xyz=np.array([xyz_tuple[0], xyz_tuple[1], max(0.0, xyz_tuple[2])], dtype=float),
                lat=lat,
                lon=lon,
                alt=alt,
                command=cmd,
                hold_sec=hold_sec,
                is_charger=is_charger,
                is_landing=is_landing,
            )
        )
        seq += 1

    home = coords[route[0]]
    # Seq 0: HOME (ArduPilot Mission protokolünde seq 0 her zaman HOME'dur)
    add_wp("HOME", home, MAV_CMD_NAV_WAYPOINT)

    if home[2] < 5.0:
        add_wp("TAKEOFF", (home[0], home[1], takeoff_alt), MAV_CMD_NAV_TAKEOFF, hold_sec=1.0)
    else:
        add_wp("START_AIR", home, MAV_CMD_NAV_WAYPOINT, hold_sec=0.5)

    for node in route[1:]:
        nx, ny, nz = coords[node]

        if node == "DEPOT_END":
            add_wp("RTL_APPROACH", (nx, ny, takeoff_alt), MAV_CMD_NAV_WAYPOINT)
            add_wp("DEPOT_LAND", (nx, ny, 0.0), MAV_CMD_NAV_RETURN_TO_LAUNCH, is_landing=True)

        elif node in used_chargers:
            approach_alt = max(takeoff_alt, 20.0)
            add_wp(f"{node}_APPROACH", (nx, ny, approach_alt), MAV_CMD_NAV_WAYPOINT)
            add_wp(f"{node}_CHARGE", (nx, ny, 1.0), MAV_CMD_NAV_WAYPOINT, hold_sec=charge_wait_sec, is_charger=True)
            add_wp(f"{node}_CLIMB", (nx, ny, approach_alt), MAV_CMD_NAV_WAYPOINT)

        elif node.startswith("SL"):
            add_wp(f"{node}_APPROACH", (nx, ny, 15.0), MAV_CMD_NAV_WAYPOINT)
            add_wp(f"{node}_LAND", (nx, ny, 0.0), MAV_CMD_NAV_LAND, is_landing=True)

        else:
            add_wp(node, (nx, ny, max(nz, 10.0)), MAV_CMD_NAV_WAYPOINT, hold_sec=2.0)

    return wps


class QGC3DSimulator:
    """QGroundControl ile MAVLink 2.0 konuşan hafif 3D quadrotor simülatörü."""

    def __init__(
        self,
        waypoints: List[SimWaypoint],
        b_max: float,
        b_init: float,
        origin_lat: float = DEFAULT_ORIGIN_LAT,
        origin_lon: float = DEFAULT_ORIGIN_LON,
        home_amsl: float = DEFAULT_HOME_AMSL,
        cruise_speed: float = 14.0,
        climb_speed: float = 5.0,
        speed_mult: float = 2.0,
        target_addr: str = "udpout:127.0.0.1:14550",
        loop: bool = False,
    ) -> None:
        self.wps = waypoints
        self.b_max = float(b_max)
        self.b_init = float(b_init)
        self.origin_lat = origin_lat
        self.origin_lon = origin_lon
        self.home_amsl = home_amsl
        self.cruise_speed = cruise_speed
        self.climb_speed = climb_speed
        self.speed_mult = max(0.25, float(speed_mult))
        self.loop = loop

        self.mav = open_mavlink_link(
            target_addr,
            source_system=1,
            source_component=1,
        )

        self.start_time = time.monotonic()
        self.qgc_connected = False
        self._params = [
            ("SYSID_THISMAV", 1.0),
            ("SYSID_MYGCS", 255.0),
            ("BATT_MONITOR", 4.0),
            ("BATT_CAPACITY", self.b_max * 50.0),
            ("WPNAV_SPEED", self.cruise_speed * 100.0),
            ("RTL_ALT", 2000.0),
            ("FRAME_CLASS", 1.0),
            ("FRAME_TYPE", 1.0),
            ("FENCE_ENABLE", 0.0),
        ]
        self._reset_state()

    def _reset_state(self) -> None:
        self.pos = self.wps[0].xyz.copy()
        self.vel = np.zeros(3, dtype=float)
        self.yaw = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.battery = float(self.b_init)
        self.wp_idx = 1 if len(self.wps) > 1 else 0
        self.hold_remaining = 0.0
        self.armed = True
        self.mode = COPTER_MODE_AUTO
        self.mission_done = False

    def _boot_ms(self) -> int:
        return int((time.monotonic() - self.start_time) * 1000)

    def _send_status_text(self, text: str, severity: int = mavutil.mavlink.MAV_SEVERITY_INFO) -> None:
        clean = text[:49]
        print(f"[QGC] {clean}")
        self.mav.mav.statustext_send(severity, clean.encode("utf-8"))

    def _send_autopilot_version(self) -> None:
        caps = (
            mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MISSION_FLOAT
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_PARAM_FLOAT
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MISSION_INT
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_COMMAND_INT
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_SET_POSITION_TARGET_GLOBAL_INT
            | mavutil.mavlink.MAV_PROTOCOL_CAPABILITY_MAVLINK2
        )
        self.mav.mav.autopilot_version_send(
            caps,
            0x04050000,  # ArduCopter 4.5.0
            0,
            0,
            0,
            bytes(8),
            bytes(8),
            bytes(8),
            0,
            0,
            123456789,
            bytes(18),
        )

    def _send_home_position(self) -> None:
        home = self.wps[0]
        self.mav.mav.home_position_send(
            int(home.lat * 1e7),
            int(home.lon * 1e7),
            int(self.home_amsl * 1000),
            0.0,
            0.0,
            0.0,
            [1.0, 0.0, 0.0, 0.0],
            0.0,
            0.0,
            0.0,
        )

    def _send_mission_item(self, seq: int, target_sys: int, target_comp: int, use_int: bool) -> None:
        if seq < 0 or seq >= len(self.wps):
            return
        wp = self.wps[seq]
        current = 1 if seq == self.wp_idx else 0
        if use_int:
            self.mav.mav.mission_item_int_send(
                target_sys,
                target_comp,
                wp.seq,
                MAV_FRAME_GLOBAL_RELATIVE_ALT,
                wp.command,
                current,
                1,
                wp.hold_sec,
                0.0,
                0.0,
                0.0,
                int(wp.lat * 1e7),
                int(wp.lon * 1e7),
                float(wp.alt),
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION,
            )
        else:
            self.mav.mav.mission_item_send(
                target_sys,
                target_comp,
                wp.seq,
                MAV_FRAME_GLOBAL_RELATIVE_ALT,
                wp.command,
                current,
                1,
                wp.hold_sec,
                0.0,
                0.0,
                0.0,
                float(wp.lat),
                float(wp.lon),
                float(wp.alt),
            )

    def _handle_incoming_mavlink(self) -> None:
        """QGroundControl'den gelen handshake, mission, parametre ve komut isteklerine anında yanıt verir."""
        while True:
            msg = self.mav.recv_match(blocking=False)
            if msg is None:
                break
            mtype = msg.get_type()
            if mtype == "BAD_DATA":
                continue

            if not self.qgc_connected:
                self.qgc_connected = True
                print(f"[BAGLANDI] QGroundControl ile baglanti kuruldu! (ilk mesaj: {mtype})")
                self._send_autopilot_version()
                self._send_home_position()

            src_sys = msg.get_srcSystem()
            src_comp = msg.get_srcComponent()

            if mtype == "PARAM_REQUEST_LIST":
                for idx, (name, val) in enumerate(self._params):
                    self.mav.mav.param_value_send(
                        name.encode("utf-8"),
                        float(val),
                        mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                        len(self._params),
                        idx,
                    )
            elif mtype == "PARAM_REQUEST_READ":
                idx = getattr(msg, "param_index", -1)
                if 0 <= idx < len(self._params):
                    name, val = self._params[idx]
                    self.mav.mav.param_value_send(
                        name.encode("utf-8"),
                        float(val),
                        mavutil.mavlink.MAV_PARAM_TYPE_REAL32,
                        len(self._params),
                        idx,
                    )
            elif mtype == "MISSION_REQUEST_LIST":
                m_type = getattr(msg, "mission_type", mavutil.mavlink.MAV_MISSION_TYPE_MISSION)
                if m_type == mavutil.mavlink.MAV_MISSION_TYPE_MISSION:
                    self.mav.mav.mission_count_send(src_sys, src_comp, len(self.wps), m_type)
                else:
                    # FENCE (1) ve RALLY (2) icin 0 donerek QGC Vehicle Sync'in takilmasini onle
                    self.mav.mav.mission_count_send(src_sys, src_comp, 0, m_type)
            elif mtype == "MISSION_REQUEST_INT":
                self._send_mission_item(msg.seq, src_sys, src_comp, use_int=True)
            elif mtype == "MISSION_REQUEST":
                self._send_mission_item(msg.seq, src_sys, src_comp, use_int=False)
            elif mtype == "PING":
                self.mav.mav.ping_send(msg.time_usec, msg.seq, src_sys, src_comp)
            elif mtype == "COMMAND_LONG":
                if msg.command == mavutil.mavlink.MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES:
                    self.mav.mav.command_ack_send(msg.command, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                    self._send_autopilot_version()
                elif msg.command == mavutil.mavlink.MAV_CMD_REQUEST_MESSAGE:
                    req_id = int(msg.param1)
                    if req_id == mavutil.mavlink.MAVLINK_MSG_ID_AUTOPILOT_VERSION:
                        self.mav.mav.command_ack_send(msg.command, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                        self._send_autopilot_version()
                    elif req_id == mavutil.mavlink.MAVLINK_MSG_ID_HOME_POSITION:
                        self.mav.mav.command_ack_send(msg.command, mavutil.mavlink.MAV_RESULT_ACCEPTED)
                        self._send_home_position()
                    else:
                        # Desteklenmeyen metadata/kamera isteklerine UNSUPPORTED don ki QGC beklemesin
                        self.mav.mav.command_ack_send(msg.command, mavutil.mavlink.MAV_RESULT_UNSUPPORTED)
                else:
                    self.mav.mav.command_ack_send(msg.command, mavutil.mavlink.MAV_RESULT_ACCEPTED)

    def _step_physics(self, dt: float) -> None:
        """NumPy ile 3D kinematik hareket ve asimetrik batarya tüketimi adımı."""
        if self.mission_done:
            self.vel[:] = 0.0
            self.pitch *= 0.85
            self.roll *= 0.85
            self.armed = False
            if self.loop:
                time.sleep(2.0)
                self._send_status_text("Rota tamamlandi, basa sariliyor...")
                self._reset_state()
            return

        sim_dt = dt * self.speed_mult
        target_wp = self.wps[self.wp_idx]

        # Bekleme / Şarj olma aşaması
        if self.hold_remaining > 0.0:
            self.hold_remaining = max(0.0, self.hold_remaining - sim_dt)
            self.vel[:] = 0.0
            self.pitch *= 0.85
            self.roll *= 0.85

            if target_wp.is_charger and target_wp.hold_sec > 0.0:
                # Şarj istasyonunda bataryayı yumuşakça B_max'a doldur
                charge_rate = (self.b_max - self.battery) / max(self.hold_remaining + sim_dt, 0.2)
                self.battery = min(self.b_max, self.battery + charge_rate * sim_dt)

            if self.hold_remaining <= 0.0:
                if target_wp.is_charger:
                    self.battery = self.b_max
                    self._send_status_text(f"Sarj tamamlandi ({target_wp.label}): %100")
                self._advance_waypoint()
            return

        # Hedefe doğru 3D vektör
        diff = target_wp.xyz - self.pos
        dist_xy = float(np.hypot(diff[0], diff[1]))
        dist_z = float(diff[2])
        dist_3d = float(np.linalg.norm(diff))

        if dist_3d < 1.2:
            self.pos = target_wp.xyz.copy()
            self.vel[:] = 0.0
            if target_wp.hold_sec > 0.0:
                self.hold_remaining = target_wp.hold_sec
                if target_wp.is_charger:
                    self._send_status_text(f"Sarj oluyor: {target_wp.label}")
                elif not target_wp.label.startswith("TAKEOFF"):
                    self._send_status_text(f"Hedef {target_wp.label} ({int(target_wp.alt)}m) teslimat")
            else:
                self._advance_waypoint()
            return

        # Yatay ve dikey hız bileşenleri
        vx = (diff[0] / dist_xy) * min(self.cruise_speed, dist_xy / max(sim_dt, 1e-3)) if dist_xy > 0.2 else 0.0
        vy = (diff[1] / dist_xy) * min(self.cruise_speed, dist_xy / max(sim_dt, 1e-3)) if dist_xy > 0.2 else 0.0
        vz = math.copysign(min(self.climb_speed, abs(dist_z) / max(sim_dt, 1e-3)), dist_z) if abs(dist_z) > 0.1 else 0.0

        prev_pos = self.pos.copy()
        self.vel = np.array([vx, vy, vz], dtype=float)
        self.pos = self.pos + self.vel * sim_dt
        self.pos[2] = max(0.0, self.pos[2])

        # Asimetrik 3D enerji tüketimi (uav_bc_tsp_3d modeliyle birebir aynı)
        energy_used = compute_3d_energy(tuple(prev_pos), tuple(self.pos))
        self.battery = max(0.0, self.battery - energy_used)

        # Yönelim (yaw, pitch, roll)
        if dist_xy > 0.5:
            # MAVLink yaw: Kuzey = 0 rad, Doğu = +pi/2 rad
            desired_yaw = math.atan2(vx, vy)
            self.yaw = desired_yaw
            speed_xy = math.hypot(vx, vy)
            self.pitch = -0.18 * (speed_xy / self.cruise_speed)
            self.roll = 0.0
        else:
            self.pitch *= 0.85
            self.roll *= 0.85

        # Uçuş modu göstergesi
        if target_wp.command == MAV_CMD_NAV_RETURN_TO_LAUNCH:
            self.mode = COPTER_MODE_RTL
        elif target_wp.command == MAV_CMD_NAV_LAND:
            self.mode = COPTER_MODE_LAND
        else:
            self.mode = COPTER_MODE_AUTO

    def _advance_waypoint(self) -> None:
        if self.wp_idx + 1 < len(self.wps):
            self.wp_idx += 1
        else:
            self.mission_done = True
            self._send_status_text("Gorev basariyla tamamlandi! Inis yapildi.")

    def _send_telemetry(self) -> None:
        lat, lon, rel_alt = local_xyz_to_gps(
            float(self.pos[0]), float(self.pos[1]), float(self.pos[2]), self.origin_lat, self.origin_lon
        )
        amsl = self.home_amsl + rel_alt
        boot_ms = self._boot_ms()

        # MAVLink NED hız: vx=North(y), vy=East(x), vz=Down(-z)
        v_north = float(self.vel[1])
        v_east = float(self.vel[0])
        v_down = float(-self.vel[2])
        ground_speed = math.hypot(v_east, v_north)
        hdg_deg = (math.degrees(self.yaw) + 360.0) % 360.0

        self.mav.mav.global_position_int_send(
            boot_ms,
            int(lat * 1e7),
            int(lon * 1e7),
            int(amsl * 1000),
            int(rel_alt * 1000),
            int(v_north * 100),
            int(v_east * 100),
            int(v_down * 100),
            int(hdg_deg * 100),
        )

        self.mav.mav.attitude_send(
            boot_ms,
            float(self.roll),
            float(self.pitch),
            float(self.yaw),
            0.0,
            0.0,
            0.0,
        )

        self.mav.mav.vfr_hud_send(
            float(ground_speed),
            float(ground_speed),
            int(round(hdg_deg)) % 360,
            55 if self.armed else 0,
            float(rel_alt),
            float(self.vel[2]),
        )

        self.mav.mav.gps_raw_int_send(
            boot_ms * 1000,
            3,  # 3D Fix
            int(lat * 1e7),
            int(lon * 1e7),
            int(amsl * 1000),
            80,
            100,
            int(ground_speed * 100),
            int(hdg_deg * 100),
            12,
        )

        batt_pct = max(0, min(100, int(round(100.0 * self.battery / max(self.b_max, 1e-3)))))
        batt_mv = int(14200 + (batt_pct / 100.0) * 2600)  # 4S LiPo 14.2V - 16.8V
        cell_mv = batt_mv // 4
        voltages = [cell_mv, cell_mv, cell_mv, cell_mv] + [65535] * 6
        is_charging = self.hold_remaining > 0.0 and self.wps[self.wp_idx].is_charger
        current_ca = -1500 if is_charging else (1200 if self.armed else 50)
        consumed_mah = max(0, int(round((self.b_max - self.battery) * 50.0)))

        if is_charging:
            charge_state = getattr(mavutil.mavlink, "MAV_BATTERY_CHARGE_STATE_CHARGING", 1)
        elif batt_pct <= 15:
            charge_state = mavutil.mavlink.MAV_BATTERY_CHARGE_STATE_CRITICAL
        elif batt_pct <= 30:
            charge_state = mavutil.mavlink.MAV_BATTERY_CHARGE_STATE_LOW
        else:
            charge_state = mavutil.mavlink.MAV_BATTERY_CHARGE_STATE_OK

        sensor_mask = 0x1FFFFFFF
        self.mav.mav.sys_status_send(
            sensor_mask, sensor_mask, sensor_mask, 150, batt_mv, max(0, current_ca), batt_pct, 0, 0, 0, 0, 0, 0
        )
        self.mav.mav.battery_status_send(
            0,  # battery id
            mavutil.mavlink.MAV_BATTERY_FUNCTION_ALL,
            mavutil.mavlink.MAV_BATTERY_TYPE_LIPO,
            2800,  # 28.0 C
            voltages,
            current_ca,
            consumed_mah,
            consumed_mah * 2,
            batt_pct,
            int(self.battery * 10),  # kalan tahmini sure (sn)
            charge_state,
        )
        self.mav.mav.mission_current_send(self.wp_idx)
        landed = (
            mavutil.mavlink.MAV_LANDED_STATE_IN_AIR
            if (self.armed and rel_alt > 0.5)
            else mavutil.mavlink.MAV_LANDED_STATE_ON_GROUND
        )
        self.mav.mav.extended_sys_state_send(
            mavutil.mavlink.MAV_VTOL_STATE_UNDEFINED,
            landed,
        )

    def _send_heartbeat(self) -> None:
        base_mode = (
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            | mavutil.mavlink.MAV_MODE_FLAG_GUIDED_ENABLED
            | mavutil.mavlink.MAV_MODE_FLAG_AUTO_ENABLED
        )
        if self.armed:
            base_mode |= mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED

        self.mav.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_QUADROTOR,
            mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode,
            self.mode,
            mavutil.mavlink.MAV_STATE_ACTIVE if self.armed else mavutil.mavlink.MAV_STATE_STANDBY,
        )

    def run(self, max_seconds: Optional[float] = None) -> None:
        print("=" * 64)
        print(" QGroundControl Canli 3D Drone Simulatoru (MAVLink 2.0 / UDP 14550)")
        print(f" Waypoint sayisi : {len(self.wps)} | Hiz carpani: {self.speed_mult}x")
        print(f" Batarya         : {self.b_init:.1f} / {self.b_max:.1f}")
        print(" QGroundControl'u acman yeterli — otomatik baglanacaktir.")
        print(" Durdurmak icin Ctrl+C.")
        print("=" * 64)

        dt = 0.05  # 20 Hz
        last_hb = 0.0
        last_home = 0.0
        t_start = time.monotonic()

        self._send_heartbeat()
        self._send_home_position()
        self._send_status_text("3D BC-TSP Canli Simulator basladi!")

        try:
            while True:
                now = time.monotonic()
                if max_seconds is not None and (now - t_start) >= max_seconds:
                    break

                self._handle_incoming_mavlink()
                self._step_physics(dt)
                self._send_telemetry()

                if now - last_hb >= 1.0:
                    self._send_heartbeat()
                    last_hb = now
                if now - last_home >= 5.0:
                    self._send_home_position()
                    last_home = now

                time.sleep(dt)
        except KeyboardInterrupt:
            print("\nSimulasyon durduruldu.")


def main() -> None:
    parser = argparse.ArgumentParser(description="QGroundControl Canlı 3D Drone Simülatörü")
    parser.add_argument("--scenario", type=int, default=2, choices=[1, 2, 3, 4], help="Sabit senaryo (1-4)")
    parser.add_argument("--random", action="store_true", help="Rastgele baslangic bataryasi, waypoint ve sarj istasyonu uret")
    parser.add_argument("--targets", type=int, default=5, help="--random icin hedef (waypoint) sayisi")
    parser.add_argument("--chargers", type=int, default=2, help="--random icin sarj istasyonu sayisi")
    parser.add_argument("--b-max", type=float, default=80.0, help="--random icin maksimum batarya kapasitesi")
    parser.add_argument("--seed", type=int, default=None, help="--random icin tekrarlanabilir seed")
    parser.add_argument("--speed", type=float, default=2.0, help="Simülasyon hız çarpanı (varsayılan: 2.0)")
    parser.add_argument("--addr", type=str, default="udpout:127.0.0.1:14550", help="MAVLink hedef adresi")
    parser.add_argument("--loop", action="store_true", help="Görev bitince baştan tekrarla")
    parser.add_argument("--max-seconds", type=float, default=None, help="Test için otomatik durma süresi (sn)")
    args = parser.parse_args()

    if args.random:
        rnd = generate_random_scenario(
            num_targets=args.targets,
            num_chargers=args.chargers,
            b_max=args.b_max,
            seed=args.seed,
        )
        res = rnd["result"]
        b_max = rnd["b_max"]
        b_init = rnd["b_init"]

        # QGC Plan View'da da acilabilmesi icin random_scenario.plan olarak kaydet
        plan = build_qgc_plan(res, safe_landing_zones=rnd["safe_landing_zones"])
        export_plan_file(plan, os.path.join("missions", "random_scenario.plan"))

        print(f"RASTGELE SENARYO (seed={rnd['seed']})")
        print(f"  Baslangic Batarya : {b_init} / {b_max} (%{rnd['b_init_pct']})")
        print(f"  Hedefler          : {rnd['targets']}")
        print(f"  Sarj Istasyonlari : {rnd['charging_stations']}")
        print(f"  Guvenli Inisler   : {rnd['safe_landing_zones']}")
        print(f"  Optimal Rota      : {' -> '.join(res['route'])}")
        print("  Plan kaydedildi   : missions/random_scenario.plan")
    else:
        scenarios, _, _, _, _ = get_default_scenarios()
        name, res = scenarios[args.scenario]
        b_max_map = {1: 150.0, 2: 65.0, 3: 35.0, 4: 65.0}
        b_init_map = {1: 150.0, 2: 65.0, 3: 35.0, 4: 12.0}
        b_max = b_max_map[args.scenario]
        b_init = b_init_map[args.scenario]
        print(f"Senaryo {args.scenario} ({name}) hazir | Rota: {' -> '.join(res['route'])}")

    wps = build_sim_waypoints(res)
    sim = QGC3DSimulator(
        waypoints=wps,
        b_max=b_max,
        b_init=b_init,
        speed_mult=args.speed,
        target_addr=args.addr,
        loop=args.loop,
    )
    sim.run(max_seconds=args.max_seconds)


if __name__ == "__main__":
    main()
