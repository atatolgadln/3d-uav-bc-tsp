"""
3D simülatörün hazır senaryolarını (1-3) gerçek uçuş maliyetiyle yeniden çözer ve
missions/ altına .plan + .waypoints olarak yazar.

    python src/generate_sim_scenarios.py

Batarya değerleri sim3d_server.SCENARIO_ENERGY_PROFILES tablosundan okunur.
Senaryo 4 (kritik bataryayla acil durum testi) bilerek değiştirilmez.
"""

from typing import Any, Dict, List

import sim3d_server as srv
from flight_profile import RESERVE_RATIO
from qgc_export import build_qgc_plan, export_plan_file
from terrain import get_terrain_elevation
from uav_bc_tsp_3d import DEFAULT_TARGET_WEIGHTS, solve_3d_uav_routing

SCENARIOS = {
    "scenario1": "scenario1_full_tour",
    "scenario2": "scenario2_with_charging",
    "scenario3": "scenario3_partial_rtl",
}


def plan_to_waypoints(plan: Dict[str, Any]) -> str:
    """QGC .plan -> QGC WPL 110. İrtifalar simülatörün beklediği gibi yerden (AGL) yazılır."""
    terrain = srv._get_terrain()
    lat, lon, _ = plan["mission"]["plannedHomePosition"]
    rows: List[tuple] = [(0, 1, 0, 16, 0.0, lat, lon, 0.0)]
    for seq, it in enumerate(plan["mission"]["items"], 1):
        p, cmd = it["params"], it["command"]
        if cmd == 20:
            rows.append((seq, 0, 3, cmd, 0.0, 0.0, 0.0, 0.0))
            continue
        x, y, z = srv.gps_to_local_xyz(p[4], p[5], p[6])
        agl = max(0.0, z - get_terrain_elevation(x, y, terrain))
        rows.append((seq, 0, 3, cmd, float(p[0] or 0), p[4], p[5], agl))
    lines = ["QGC WPL 110"] + [
        f"{s}\t{c}\t{f}\t{cmd}\t{hold:.6f}\t0.000000\t0.000000\t0.000000\t{la:.7f}\t{lo:.7f}\t{alt:.2f}\t1"
        for s, c, f, cmd, hold, la, lo, alt in rows
    ]
    return "\n".join(lines) + "\n"


def main() -> None:
    nodes = srv._enrich_nodes_with_terrain(srv.KNOWN_NODES, srv._get_terrain(), buildings=srv._get_buildings())
    by_type: Dict[str, Dict[str, tuple]] = {}
    for key, n in nodes.items():
        by_type.setdefault(n["type"], {})[key] = (n["x"], n["y"], n["z"])
    depot = by_type["depot"]["DEPOT"]

    for key, name in SCENARIOS.items():
        b_max, b_init = srv.SCENARIO_ENERGY_PROFILES[key]
        res = solve_3d_uav_routing(
            depot, depot, by_type["target"], by_type["charger"], by_type["safe_land"],
            b_max=b_max, b_init=b_init, b_min=RESERVE_RATIO * b_max,
            target_weights=DEFAULT_TARGET_WEIGHTS, energy_fn=srv._get_profile_energy(),
        )
        if res["status"] != "Optimal" or res["route"][-1] != "DEPOT_END" or not res["visited_targets"]:
            raise SystemExit(f"{name}: depoya dönen bir rota yok, bataryayı artırın.")
        plan = build_qgc_plan(res, safe_landing_zones=by_type["safe_land"], terrain_aware=True)
        export_plan_file(plan, str(srv.MISSIONS_DIR / f"{name}.plan"))
        (srv.MISSIONS_DIR / f"{name}.waypoints").write_text(plan_to_waypoints(plan), encoding="utf-8")
        print(f"[OK] {name}: B={b_max} {len(res['visited_targets'])}/5 enerji={res['total_energy']} {' -> '.join(res['route'])}")


if __name__ == "__main__":
    main()
