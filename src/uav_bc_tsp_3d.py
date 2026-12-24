"""
MATH 305 - Optimization I
3D Battery-Constrained UAV Routing Problem (3D BC-TSP with Recharging & Fallback)

Solver: PuLP (CBC)
Features:
- 3D coordinates (x, y, z) with asymmetric 3D energy consumption (climb > horizontal > descent)
- Intermediate charging stations (recharges battery to B_max)
- Hierarchical safety fallback:
    1) Visit all n=5 targets (recharging if needed) and return to Depot
    2) If unable to reach next target/charger, return safely to Depot
    3) If unable to return to Depot, land at the nearest Safe Landing Zone
"""

import math
from typing import Callable, Dict, List, Tuple, Optional
import pulp


# =============================================================================
# 1. 3D Enerji Modeli
# =============================================================================
def compute_3d_energy(
    p1: Tuple[float, float, float],
    p2: Tuple[float, float, float],
    alpha_xy: float = 0.05,    # Yatay uçuş enerji katsayısı (birim / metre)
    alpha_up: float = 0.15,    # Tırmanış enerji katsayısı (birim / metre)
    alpha_down: float = 0.03,  # Alçalış enerji katsayısı (birim / metre)
) -> float:
    """İki 3D nokta arasındaki asimetrik enerji tüketimini hesaplar."""
    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    dz = p2[2] - p1[2]

    d_xy = math.hypot(dx, dy)
    climb = max(0.0, dz)
    descent = max(0.0, -dz)

    return round(alpha_xy * d_xy + alpha_up * climb + alpha_down * descent, 4)


# Varsayılan hedef paket ağırlıkları (kg) ve yük enerji katsayısı (birim enerji / kg)
DEFAULT_TARGET_WEIGHTS: Dict[str, float] = {
    "T1": 0.5,
    "T2": 1.0,
    "T3": 1.2,
    "T4": 0.4,
    "T5": 0.9,
}
DEFAULT_PAYLOAD_FACTOR: float = 0.10  # Her 1 kg yük için baz enerjide +%10 artış


# =============================================================================
# 2. 3D BC-TSP MILP Modeli (PuLP)
# =============================================================================
def solve_3d_uav_routing(
    start_coord: Tuple[float, float, float],
    depot_coord: Tuple[float, float, float],
    targets: Dict[str, Tuple[float, float, float]],
    chargers: Dict[str, Tuple[float, float, float]],
    safe_zones: Dict[str, Tuple[float, float, float]],
    b_max: float = 100.0,
    b_init: Optional[float] = None,
    b_min: float = 5.0,
    charger_copies: int = 2,
    p_emerg: float = 100_000.0,
    p_miss: float = 10_000.0,
    p_charge: float = 5.0,
    time_limit: Optional[float] = None,
    target_weights: Optional[Dict[str, float]] = None,
    payload_factor: float = DEFAULT_PAYLOAD_FACTOR,
    energy_fn: Optional[Callable[[Tuple, Tuple], float]] = None,
) -> Dict:
    """
    3D Batarya Kısıtlı İHA Rota Optimizasyonu (MILP).

    Parametreler:
        start_coord    : İHA'nın başlangıç 3D koordinatı (normalde depo ile aynı)
        depot_coord    : Kalkış/dönüş deposu 3D koordinatı
        targets        : Hedef düğümler sözlüğü {isim: (x, y, z)}
        chargers       : Şarj istasyonları sözlüğü {isim: (x, y, z)}
        safe_zones     : Güvenli iniş alanları sözlüğü {isim: (x, y, z)}
        b_max          : Maksimum batarya kapasitesi (ör. 100.0)
        b_init         : Başlangıç bataryası (None ise b_max alınır)
        b_min          : Minimum güvenlik batarya rezervi (ör. 5.0)
        charger_copies : Her şarj istasyonunun en fazla kaç kez kullanılabileceği
        energy_fn      : Bacak enerjisi e_ij(p, q); None ise düz çizgi modeli (compute_3d_energy)
    """
    if b_init is None:
        b_init = b_max

    # Düğüm kümelerini oluştur
    START = "START"
    DEPOT_END = "DEPOT_END"

    T = list(targets.keys())
    E = list(safe_zones.keys())

    # Şarj istasyonlarını çoklu ziyarete izin verecek şekilde kopyala (CS1_1, CS1_2, ...)
    R: List[str] = []
    R_parent: Dict[str, str] = {}
    coords: Dict[str, Tuple[float, float, float]] = {
        START: start_coord,
        DEPOT_END: depot_coord,
    }
    coords.update(targets)
    coords.update(safe_zones)

    for cname, cpos in chargers.items():
        for k in range(1, charger_copies + 1):
            r_id = f"{cname}_{k}"
            R.append(r_id)
            R_parent[r_id] = cname
            coords[r_id] = cpos

    V_int = T + R                # Ara düğümler (hedefler + şarj istasyonları)
    V_end = [DEPOT_END] + E      # Bitiş düğümleri (depo dönüşü + güvenli inişler)
    V_all = [START] + V_int + V_end

    # Geçerli yayları (arcs) oluştur
    arcs: List[Tuple[str, str]] = []
    # START -> her yere (ara düğümler ve bitiş düğümleri)
    for j in V_int + V_end:
        arcs.append((START, j))
    # Hedeflerden -> diğer hedeflere, şarj istasyonlarına ve bitiş düğümlerine
    for i in T:
        for j in V_int + V_end:
            if i != j:
                arcs.append((i, j))
    # Şarj istasyonlarından -> hedeflere, farklı fiziksel şarj istasyonlarına ve bitişlere
    for r in R:
        for j in T + V_end:
            arcs.append((r, j))
        for r2 in R:
            if R_parent[r] != R_parent[r2]:
                arcs.append((r, r2))

    # 3D Enerji matrisi (boş drone baz enerjisi)
    leg_energy = energy_fn or compute_3d_energy
    e: Dict[Tuple[str, str], float] = {
        (i, j): leg_energy(coords[i], coords[j]) for (i, j) in arcs
    }

    # Paket ağırlıkları (kg)
    q: Dict[str, float] = {
        i: max(0.0, float(target_weights.get(i, 0.0))) if target_weights else 0.0
        for i in T
    }
    w_max = sum(q.values())
    has_payload = w_max > 1e-9 and payload_factor > 1e-9

    # -------------------------------------------------------------------------
    # MILP Modeli
    # -------------------------------------------------------------------------
    prob = pulp.LpProblem("UAV_3D_BC_TSP", pulp.LpMinimize)

    # Karar Değişkenleri
    x = pulp.LpVariable.dicts("x", arcs, cat="Binary")
    v = pulp.LpVariable.dicts("v", T, cat="Binary")
    w = pulp.LpVariable.dicts("w", R, cat="Binary")

    # f[i, j]: (i, j) yayında taşınan toplam kargo ağırlığı (kg) - lineer akış değişkeni
    f = (
        pulp.LpVariable.dicts("f", arcs, lowBound=0.0, upBound=w_max, cat="Continuous")
        if has_payload
        else None
    )

    # b[i]: i düğümüne VARILDIĞINDA kalan batarya
    b = {
        i: pulp.LpVariable(
            f"b_{i}",
            lowBound=(b_init if i == START else b_min),
            upBound=(b_init if i == START else b_max),
            cat="Continuous",
        )
        for i in V_all
    }

    # u[i]: MTZ ziyaret sırası değişkeni (alt-tur eleme için)
    n_int = len(V_int)
    u = pulp.LpVariable.dicts("u", V_int, lowBound=1, upBound=n_int, cat="Continuous")

    # -------------------------------------------------------------------------
    # Amaç Fonksiyonu (Hiyerarşik Güvenlik + Yüke Bağlı Enerji Minimizasyonu)
    # -------------------------------------------------------------------------
    if has_payload:
        total_energy = pulp.lpSum(
            e[i, j] * x[i, j] + payload_factor * e[i, j] * f[i, j]
            for (i, j) in arcs
        )
    else:
        total_energy = pulp.lpSum(e[i, j] * x[i, j] for (i, j) in arcs)
    charge_penalty = p_charge * pulp.lpSum(w[r] for r in R)
    missed_targets = p_miss * pulp.lpSum(1 - v[i] for i in T)
    emerg_landing = p_emerg * pulp.lpSum(
        x[i, s] for s in E for (i, j) in arcs if j == s
    )

    prob += total_energy + charge_penalty + missed_targets + emerg_landing, "Total_Objective"

    # -------------------------------------------------------------------------
    # Kısıtlar (Constraints)
    # -------------------------------------------------------------------------
    # (C1) Başlangıç noktasından tam 1 çıkış
    prob += (
        pulp.lpSum(x[START, j] for j in V_int + V_end if (START, j) in x) == 1,
        "C1_Start_Once",
    )

    # (C2) Görev ya Depoda (DEPOT_END) ya da bir Güvenli İniş Alanında (E) biter
    prob += (
        pulp.lpSum(x[i, j] for (i, j) in arcs if j in V_end) == 1,
        "C2_End_Once",
    )

    # (C3) Hedef düğümleri akış dengesi (ziyaret edilirse 1 giriş & 1 çıkış)
    for i in T:
        prob += (
            pulp.lpSum(x[j, i] for (j, k) in arcs if k == i) == v[i],
            f"C3_In_{i}",
        )
        prob += (
            pulp.lpSum(x[i, j] for (k, j) in arcs if k == i) == v[i],
            f"C3_Out_{i}",
        )

    # (C4) Şarj istasyonu akış dengesi (en fazla 1 kez kullanılır)
    for r in R:
        prob += (
            pulp.lpSum(x[j, r] for (j, k) in arcs if k == r) == w[r],
            f"C4_In_{r}",
        )
        prob += (
            pulp.lpSum(x[r, j] for (k, j) in arcs if k == r) == w[r],
            f"C4_Out_{r}",
        )

    # (C5) Başlangıç ve Hedeflerden çıkışta tam batarya takibi (b_j = b_i - E_ij)
    for (i, j) in arcs:
        if i == START or i in T:
            if has_payload:
                leg_e = e[i, j] + payload_factor * e[i, j] * f[i, j]
                M_ij = b_max + e[i, j] * (1.0 + payload_factor * w_max)
            else:
                leg_e = e[i, j]
                M_ij = b_max + e[i, j]
            prob += (
                b[j] <= b[i] - leg_e + M_ij * (1 - x[i, j]),
                f"C5a_Batt_UB_{i}_{j}",
            )
            prob += (
                b[j] >= b[i] - leg_e - M_ij * (1 - x[i, j]),
                f"C5b_Batt_LB_{i}_{j}",
            )

    # (C6) Şarj istasyonundan çıkışta batarya tam dolur (b_j = B_max - E_rj)
    for (r, j) in arcs:
        if r in R:
            if has_payload:
                leg_e = e[r, j] + payload_factor * e[r, j] * f[r, j]
                M_rj = b_max + e[r, j] * (1.0 + payload_factor * w_max)
            else:
                leg_e = e[r, j]
                M_rj = b_max + e[r, j]
            prob += (
                b[j] <= b_max - leg_e + M_rj * (1 - x[r, j]),
                f"C6a_Recharge_UB_{r}_{j}",
            )
            prob += (
                b[j] >= b_max - leg_e - M_rj * (1 - x[r, j]),
                f"C6b_Recharge_LB_{r}_{j}",
            )

    # (C7) MTZ Alt-Tur Eleme (Subtour Elimination)
    for (i, j) in arcs:
        if i in V_int and j in V_int:
            prob += (
                u[j] >= u[i] + 1 - n_int * (1 - x[i, j]),
                f"C7_MTZ_{i}_{j}",
            )

    # (C8-C12) Kargo Ağırlığı Akış Kısıtları (Payload Flow Conservation)
    if has_payload:
        # (C8) Kullanılmayan yayda yük akışı 0
        for (i, j) in arcs:
            prob += (
                f[i, j] <= w_max * x[i, j],
                f"C8_PayloadCap_{i}_{j}",
            )
        # (C9) Kalkışta yalnızca ziyaret edilecek hedeflerin toplam yükü taşınır
        prob += (
            pulp.lpSum(f[START, j] for j in V_int + V_end if (START, j) in f)
            == pulp.lpSum(q[i] * v[i] for i in T),
            "C9_PayloadStart",
        )
        # (C10) Her hedef teslimatında yük q_i kadar hafifler
        for i in T:
            prob += (
                pulp.lpSum(f[j, i] for (j, k) in arcs if k == i)
                - pulp.lpSum(f[i, j] for (k, j) in arcs if k == i)
                == q[i] * v[i],
                f"C10_PayloadDrop_{i}",
            )
        # (C11) Şarj istasyonunda yük değişmez
        for r in R:
            prob += (
                pulp.lpSum(f[j, r] for (j, k) in arcs if k == r)
                - pulp.lpSum(f[r, j] for (k, j) in arcs if k == r)
                == 0.0,
                f"C11_PayloadCharger_{r}",
            )
        # (C12) Bitiş düğümünde (depo veya acil iniş) kalan yük 0
        prob += (
            pulp.lpSum(f[i, j] for (i, j) in arcs if j in V_end) == 0.0,
            "C12_PayloadEnd",
        )

    # -------------------------------------------------------------------------
    # Çözüm (CBC Solver)
    # -------------------------------------------------------------------------
    solver = pulp.PULP_CBC_CMD(msg=False, timeLimit=time_limit)
    status = prob.solve(solver)
    status_str = pulp.LpStatus[status]

    if status_str != "Optimal":
        return {"status": status_str, "route": [], "message": "Uygun rota bulunamadı."}

    # Rotayı çıkar
    next_node = {}
    for (i, j) in arcs:
        if pulp.value(x[i, j]) is not None and pulp.value(x[i, j]) > 0.5:
            next_node[i] = j

    route = [START]
    curr = START
    while curr in next_node:
        curr = next_node[curr]
        route.append(curr)

    visited_targets = [i for i in T if pulp.value(v[i]) > 0.5]
    used_chargers = [r for r in R if pulp.value(w[r]) > 0.5]
    end_node = route[-1]

    if end_node == DEPOT_END and len(visited_targets) == len(T):
        outcome = "GÖREV TAMAMLANDI (Depoya Dönüldü)"
    elif end_node == DEPOT_END:
        outcome = f"KISMİ GÖREV ({len(visited_targets)}/{len(T)} hedef) -> KALKIŞ NOKTASINA DÖNÜLDÜ"
    else:
        outcome = f"ACİL DURUM -> GÜVENLİ İNİŞ ALANINA İNİLDİ ({end_node})"

    steps = []
    total_e = 0.0
    for idx in range(len(route) - 1):
        a, c = route[idx], route[idx + 1]
        carried_kg = round(pulp.value(f[a, c]), 3) if has_payload else 0.0
        leg_e = round(e[a, c] * (1.0 + payload_factor * carried_kg), 4) if has_payload else e[a, c]
        total_e += leg_e
        steps.append({
            "from": a,
            "to": c,
            "base_energy": e[a, c],
            "payload_kg": carried_kg,
            "delivered_kg": round(q[c], 3) if c in T else 0.0,
            "energy": round(leg_e, 2),
            "arrival_battery": round(pulp.value(b[c]), 2),
            "recharged": c in R,
        })

    return {
        "status": status_str,
        "outcome": outcome,
        "route": route,
        "steps": steps,
        "total_energy": round(total_e, 2),
        "initial_payload_kg": round(sum(q[i] for i in visited_targets), 3) if has_payload else 0.0,
        "payload_factor": payload_factor if has_payload else 0.0,
        "target_weights": q,
        "visited_targets": visited_targets,
        "total_targets": len(T),
        "used_chargers": used_chargers,
        "coords": coords,
    }


def print_result(title: str, res: Dict) -> None:
    print("=" * 72)
    print(f"SENARYO: {title}")
    print("=" * 72)
    print(f"Durum        : {res['status']}")
    if res["status"] != "Optimal":
        print(res.get("message", ""))
        return
    print(f"Sonuç        : {res['outcome']}")
    print(f"Rota         : {' -> '.join(res['route'])}")
    print(f"Toplam Enerji: {res['total_energy']} birim")
    print(f"Hedefler     : {len(res['visited_targets'])}/{res['total_targets']} ({res['visited_targets']})")
    print(f"Şarj Kullanım: {res['used_chargers'] if res['used_chargers'] else 'Yok'}")
    if res.get("initial_payload_kg", 0.0) > 0:
        print(f"Başlangıç Yük: {res['initial_payload_kg']:.2f} kg (beta={res['payload_factor']:.2f}/kg)")
    print("\nAdım Adım Uçuş:")
    for s in res["steps"]:
        extra = " [ŞARJ -> 100%]" if s["recharged"] else ""
        if s.get("delivered_kg", 0.0) > 0:
            extra += f" [TESLİM: -{s['delivered_kg']:.2f}kg]"
        payload_str = f"Yük: {s.get('payload_kg', 0.0):4.2f}kg | " if res.get("initial_payload_kg", 0.0) > 0 else ""
        print(
            f"  {s['from']:10s} -> {s['to']:10s} | "
            f"{payload_str}"
            f"Tüketim: {s['energy']:6.2f} | "
            f"Varış Bataryası: {s['arrival_battery']:6.2f}{extra}"
        )
    print()


# =============================================================================
# 3. Örnek Çalıştırma (n = 5 Hedef, 4 Farklı Senaryo)
# =============================================================================
if __name__ == "__main__":
    depot = (0.0, 0.0, 0.0)

    # n = 5 adet 3D hedef düğüm (x, y, z metre cinsinden)
    targets_5 = {
        "T1": (180.0, 120.0, 40.0),
        "T2": (420.0, 160.0, 75.0),
        "T3": (520.0, 450.0, 90.0),
        "T4": (250.0, 500.0, 60.0),
        "T5": (90.0,  340.0, 35.0),
    }

    # Ara şarj istasyonları (z = 0 yer seviyesinde)
    charging_stations = {
        "CS1": (300.0, 250.0, 0.0),
        "CS2": (450.0, 350.0, 0.0),
    }

    # Güvenli iniş alanları (z = 0 yer seviyesinde)
    safe_landing_zones = {
        "SL1": (200.0, 300.0, 0.0),
        "SL2": (480.0, 400.0, 0.0),
    }

    # Senaryo 1: Geniş batarya (ara şarja gerek yok)
    res1 = solve_3d_uav_routing(
        start_coord=depot,
        depot_coord=depot,
        targets=targets_5,
        chargers=charging_stations,
        safe_zones=safe_landing_zones,
        b_max=150.0,
        b_min=5.0,
        target_weights=DEFAULT_TARGET_WEIGHTS,
    )
    print_result("1) Yeterli Batarya (B_max = 150) - Şarjsız Tam Tur (Yüklü)", res1)

    # Senaryo 2: Orta batarya (ara şarj istasyonu kullanarak tüm hedefleri tamamlar)
    res2 = solve_3d_uav_routing(
        start_coord=depot,
        depot_coord=depot,
        targets=targets_5,
        chargers=charging_stations,
        safe_zones=safe_landing_zones,
        b_max=65.0,
        b_min=5.0,
        target_weights=DEFAULT_TARGET_WEIGHTS,
    )
    print_result("2) Sınırlı Batarya (B_max = 65) - Ara Şarj ile Tam Tur (Yüklü)", res2)

    # Senaryo 3: Çok düşük batarya (bazı hedeflere gidemiyor -> kalkışa döner)
    res3 = solve_3d_uav_routing(
        start_coord=depot,
        depot_coord=depot,
        targets=targets_5,
        chargers=charging_stations,
        safe_zones=safe_landing_zones,
        b_max=35.0,
        b_min=5.0,
        target_weights=DEFAULT_TARGET_WEIGHTS,
    )
    print_result("3) Çok Düşük Batarya (B_max = 35) - Kısmi Görev + Depoya Dönüş (Yüklü)", res3)

    # Senaryo 4: Uçuş ortası kritik batarya (ne hedefe, ne şarja, ne depoya yetişebilir -> Güvenli İniş)
    res4 = solve_3d_uav_routing(
        start_coord=(490.0, 420.0, 80.0),  # T3 civarında havada kritik batarya
        depot_coord=depot,
        targets={"T1": targets_5["T1"], "T4": targets_5["T4"]},  # Kalan hedefler
        chargers={"CS1": charging_stations["CS1"]},              # Uzak şarj istasyonu
        safe_zones=safe_landing_zones,
        b_max=65.0,
        b_init=12.0,  # Depoya ve şarja yetmiyor ama SL2'ye yetiyor
        b_min=2.0,
        target_weights=DEFAULT_TARGET_WEIGHTS,
    )
    print_result("4) Uçuş Ortası Kritik Batarya (B_init = 12) - Güvenli İniş (Yüklü)", res4)
