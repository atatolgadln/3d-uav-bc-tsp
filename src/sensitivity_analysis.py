"""
MATH 305 - Optimization I
Sensitivity & Scalability Analysis for 3D Battery-Constrained UAV Routing (BC-TSP)

1) Battery Threshold Analysis (B_max sweep: 25 -> 150)
   - Evaluates visited targets, charging stops, total 3D energy, feasibility regimes,
     and solver runtime across increasing battery capacity thresholds.
   - Outputs: outputs/sensitivity_battery.csv, outputs/sensitivity_battery.png

2) Node Density / Scalability & Optimal vs. Unoptimized Comparison (n = 4, 6, 8, 10, 12)
   - Measures PuLP/CBC exact branch-and-bound solve time vs. target count n.
   - Compares Exact MILP Optimal energy against Unoptimized (Naive sequential)
     and Greedy Nearest-Neighbor baselines.
   - Outputs: outputs/sensitivity_scalability.csv, outputs/sensitivity_scalability.png

Kullanım:
    python src/sensitivity_analysis.py
"""

from __future__ import annotations

import csv
import math
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

SRC_DIR = Path(__file__).resolve().parent
PROJECT_ROOT = SRC_DIR.parent
OUTPUTS_DIR = PROJECT_ROOT / "outputs"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from uav_bc_tsp_3d import compute_3d_energy, solve_3d_uav_routing


def compute_naive_sequential_energy(
    depot: Tuple[float, float, float],
    targets: Dict[str, Tuple[float, float, float]],
) -> float:
    """Optimize edilmemiş (ham giriş sırasıyla T1 -> T2 -> ... -> Tn -> Depot) 3D enerji."""
    order = list(targets.keys())
    if not order:
        return 0.0
    total = compute_3d_energy(depot, targets[order[0]])
    for i in range(len(order) - 1):
        total += compute_3d_energy(targets[order[i]], targets[order[i + 1]])
    total += compute_3d_energy(targets[order[-1]], depot)
    return round(total, 2)


def compute_nearest_neighbor_energy(
    depot: Tuple[float, float, float],
    targets: Dict[str, Tuple[float, float, float]],
) -> float:
    """Açgözlü (Nearest-Neighbor) sezgisel 3D rota enerjisi (şarjsız temel karşılaştırma)."""
    unvisited = set(targets.keys())
    curr = depot
    total = 0.0
    while unvisited:
        nxt = min(unvisited, key=lambda k: compute_3d_energy(curr, targets[k]))
        total += compute_3d_energy(curr, targets[nxt])
        curr = targets[nxt]
        unvisited.remove(nxt)
    total += compute_3d_energy(curr, depot)
    return round(total, 2)


def run_battery_sensitivity() -> List[Dict]:
    """B_max değerini 25 -> 150 aralığında tarayarak duyarlılık analizi yapar."""
    depot = (0.0, 0.0, 0.0)
    targets_5 = {
        "T1": (180.0, 120.0, 40.0),
        "T2": (420.0, 160.0, 75.0),
        "T3": (520.0, 450.0, 90.0),
        "T4": (250.0, 500.0, 60.0),
        "T5": (90.0, 340.0, 35.0),
    }
    chargers = {
        "CS1": (300.0, 250.0, 0.0),
        "CS2": (450.0, 350.0, 0.0),
    }
    safe_zones = {
        "SL1": (200.0, 300.0, 0.0),
        "SL2": (480.0, 400.0, 0.0),
    }

    b_values = [25, 30, 35, 40, 45, 50, 55, 60, 65, 70, 80, 90, 100, 110, 125, 140, 150]
    rows: List[Dict] = []

    print("\n" + "=" * 78)
    print("1. BATARYA EŞİĞİ DUYARLILIK ANALİZİ (B_max: 25 -> 150)")
    print("=" * 78)
    print(f"{'B_max':>6} | {'Hedef':>5} | {'Şarj':>4} | {'Enerji':>8} | {'Süre(ms)':>8} | {'Rejim'}")
    print("-" * 78)

    for b_max in b_values:
        t0 = time.perf_counter()
        res = solve_3d_uav_routing(
            start_coord=depot,
            depot_coord=depot,
            targets=targets_5,
            chargers=chargers,
            safe_zones=safe_zones,
            b_max=float(b_max),
            b_min=5.0,
        )
        elapsed_ms = round((time.perf_counter() - t0) * 1000.0, 1)

        visited = len(res.get("visited_targets", []))
        ch_count = len(res.get("used_chargers", []))
        energy = float(res.get("total_energy", 0.0))
        route_str = " -> ".join(res.get("route", []))

        if visited == 5 and ch_count == 0:
            regime = "Direct Full Tour"
        elif visited == 5 and ch_count > 0:
            regime = f"Charged Full Tour ({ch_count} CS)"
        elif visited > 0:
            regime = f"Partial Tour + RTL ({visited}/5)"
        else:
            regime = "Zero-Target RTL"

        print(f"{b_max:6d} | {visited:>2}/5  | {ch_count:4d} | {energy:8.2f} | {elapsed_ms:8.1f} | {regime}")
        rows.append(
            {
                "b_max": b_max,
                "status": res["status"],
                "visited_targets": visited,
                "total_targets": 5,
                "charging_stops": ch_count,
                "total_energy": energy,
                "solve_time_ms": elapsed_ms,
                "regime": regime,
                "route": route_str,
            }
        )

    OUTPUTS_DIR.mkdir(parents=True, exist_ok=True)
    csv_path = OUTPUTS_DIR / "sensitivity_battery.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    # Grafik: outputs/sensitivity_battery.png
    bs = [r["b_max"] for r in rows]
    vis = [r["visited_targets"] for r in rows]
    chs = [r["charging_stops"] for r in rows]
    engs = [r["total_energy"] for r in rows]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.2), dpi=180)
    fig.patch.set_facecolor("#ffffff")

    # Panel A: Visited targets & charging stops
    ax1.plot(bs, vis, "o-", color="#2563eb", linewidth=2.4, markersize=6, label="Visited Targets (out of 5)")
    ax1.set_xlabel("Maximum Battery Capacity $B_{max}$ (energy units)", fontsize=10.5, fontweight="bold")
    ax1.set_ylabel("Visited Targets", fontsize=10.5, fontweight="bold", color="#2563eb")
    ax1.set_ylim(-0.3, 5.7)
    ax1.set_yticks(range(0, 6))
    ax1.grid(True, linestyle="--", alpha=0.35)

    ax1_r = ax1.twinx()
    ax1_r.bar(bs, chs, width=3.2, color="#16a34a", alpha=0.32, edgecolor="#15803d", label="Charging Stops Used")
    ax1_r.set_ylabel("Charging Stops Used", fontsize=10.5, fontweight="bold", color="#15803d")
    ax1_r.set_ylim(0, max(chs) + 1.2)
    ax1_r.set_yticks(range(0, max(chs) + 2))

    # Threshold annotations
    first_full = next((r["b_max"] for r in rows if r["visited_targets"] == 5), None)
    first_direct = next((r["b_max"] for r in rows if r["visited_targets"] == 5 and r["charging_stops"] == 0), None)
    if first_full:
        ax1.axvline(first_full, color="#f59e0b", linestyle=":", linewidth=1.8)
        ax1.text(first_full + 1.5, 0.6, f"Full Tour\n(B≥{first_full})", color="#b45309", fontsize=8.5, fontweight="bold")
    if first_direct:
        ax1.axvline(first_direct, color="#10b981", linestyle=":", linewidth=1.8)
        ax1.text(first_direct + 1.5, 0.6, f"No-Charge\n(B≥{first_direct})", color="#047857", fontsize=8.5, fontweight="bold")

    ax1.set_title("A) Mission Feasibility & Recharging Thresholds", fontsize=11.5, fontweight="bold", pad=10)
    lines1, labels1 = ax1.get_legend_handles_labels()
    lines2, labels2 = ax1_r.get_legend_handles_labels()
    ax1.legend(lines1 + lines2, labels1 + labels2, loc="center right", fontsize=8.8)

    # Panel B: Total 3D energy vs B_max
    colors = ["#ef4444" if v < 5 else ("#f59e0b" if c > 0 else "#10b981") for v, c in zip(vis, chs)]
    ax2.plot(bs, engs, "-", color="#64748b", linewidth=1.6, alpha=0.7)
    ax2.scatter(bs, engs, c=colors, s=68, zorder=5, edgecolors="#1e293b", linewidths=0.7)
    ax2.set_xlabel("Maximum Battery Capacity $B_{max}$ (energy units)", fontsize=10.5, fontweight="bold")
    ax2.set_ylabel("Total 3D Energy Consumed (units)", fontsize=10.5, fontweight="bold")
    ax2.set_title("B) Total 3D Energy Expenditure vs. $B_{max}$", fontsize=11.5, fontweight="bold", pad=10)
    ax2.grid(True, linestyle="--", alpha=0.35)

    from matplotlib.lines import Line2D
    legend_els = [
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#ef4444", markeredgecolor="#1e293b", markersize=8, label="Partial Tour (<5 targets)"),
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#f59e0b", markeredgecolor="#1e293b", markersize=8, label="Full Tour w/ Recharging"),
        Line2D([0], [0], marker="o", color="w", markerfacecolor="#10b981", markeredgecolor="#1e293b", markersize=8, label="Direct Full Tour (No Charge)"),
    ]
    ax2.legend(handles=legend_els, loc="lower right", fontsize=8.8)

    fig.suptitle("3D UAV BC-TSP Sensitivity Analysis — Battery Capacity Thresholds", fontsize=13, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig_path = OUTPUTS_DIR / "sensitivity_battery.png"
    fig.savefig(fig_path, dpi=180)
    plt.close(fig)
    print(f"[OK] Kaydedildi: {csv_path} & {fig_path}")
    return rows


def run_scalability_analysis() -> List[Dict]:
    """Hedef sayısını n = 4, 6, 8, 10, 12 artırarak ölçeklenebilirlik ve Optimal vs Naive karşılaştırması yapar."""
    depot = (0.0, 0.0, 0.0)
    chargers = {
        "CS1": (280.0, 240.0, 0.0),
        "CS2": (440.0, 360.0, 0.0),
    }
    safe_zones = {
        "SL1": (200.0, 300.0, 0.0),
        "SL2": (480.0, 400.0, 0.0),
    }

    n_values = [4, 6, 8, 10, 12]
    seeds = [42, 108, 256]
    rows: List[Dict] = []

    print("\n" + "=" * 86)
    print("2. DÜĞÜM YOĞUNLUĞU / ÖLÇEKLENEBİLİRLİK & OPTİMAL vs. NAIVE KARŞILAŞTIRMASI")
    print("=" * 86)
    print(f"{'n':>3} | {'Ort.Süre(s)':>11} | {'MILP Opt':>9} | {'Nearest-N':>9} | {'Naive Sıra':>10} | {'Tasarruf(Naive)':>15}")
    print("-" * 86)

    for n in n_values:
        times_s: List[float] = []
        opt_es: List[float] = []
        nn_es: List[float] = []
        naive_es: List[float] = []
        all_optimal = True

        for seed in seeds:
            rng = np.random.default_rng(seed + n * 1000)
            targets = {
                f"T{i}": (
                    round(float(rng.uniform(40.0, 560.0)), 1),
                    round(float(rng.uniform(40.0, 560.0)), 1),
                    round(float(rng.uniform(25.0, 95.0)), 1),
                )
                for i in range(1, n + 1)
            }
            # Ölçeklenebilirlik karşılaştırması için yeterli batarya (saf TSP/BC-TSP enerji kıyası)
            b_cap = max(180.0, 28.0 * n)
            t0 = time.perf_counter()
            res = solve_3d_uav_routing(
                start_coord=depot,
                depot_coord=depot,
                targets=targets,
                chargers=chargers,
                safe_zones=safe_zones,
                b_max=b_cap,
                b_min=5.0,
                charger_copies=1,
                time_limit=25.0,
            )
            dt_s = time.perf_counter() - t0
            times_s.append(dt_s)
            if res["status"] != "Optimal":
                all_optimal = False
            opt_e = float(res.get("total_energy", 0.0))
            nn_e = compute_nearest_neighbor_energy(depot, targets)
            naive_e = compute_naive_sequential_energy(depot, targets)
            opt_es.append(opt_e)
            nn_es.append(nn_e)
            naive_es.append(naive_e)

        avg_t = round(float(np.mean(times_s)), 4)
        avg_opt = round(float(np.mean(opt_es)), 2)
        avg_nn = round(float(np.mean(nn_es)), 2)
        avg_naive = round(float(np.mean(naive_es)), 2)
        sav_naive = round(100.0 * (avg_naive - avg_opt) / avg_naive, 1) if avg_naive > 0 else 0.0
        sav_nn = round(100.0 * (avg_nn - avg_opt) / avg_nn, 1) if avg_nn > 0 else 0.0

        print(f"{n:3d} | {avg_t:11.4f} | {avg_opt:9.2f} | {avg_nn:9.2f} | {avg_naive:10.2f} | -{sav_naive:5.1f}% (NN: -{sav_nn:.1f}%)")
        rows.append(
            {
                "n_targets": n,
                "trials": len(seeds),
                "all_optimal": all_optimal,
                "avg_solve_time_sec": avg_t,
                "avg_milp_optimal_energy": avg_opt,
                "avg_nearest_neighbor_energy": avg_nn,
                "avg_naive_unoptimized_energy": avg_naive,
                "savings_vs_naive_pct": sav_naive,
                "savings_vs_nn_pct": sav_nn,
            }
        )

    csv_path = OUTPUTS_DIR / "sensitivity_scalability.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)

    # Grafik: outputs/sensitivity_scalability.png
    ns = [r["n_targets"] for r in rows]
    ts = [r["avg_solve_time_sec"] for r in rows]
    e_opt = [r["avg_milp_optimal_energy"] for r in rows]
    e_nn = [r["avg_nearest_neighbor_energy"] for r in rows]
    e_naive = [r["avg_naive_unoptimized_energy"] for r in rows]

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.2), dpi=180)
    fig.patch.set_facecolor("#ffffff")

    # Panel A: Solve time (log scale)
    ax1.plot(ns, ts, "s-", color="#7c3aed", linewidth=2.4, markersize=7)
    ax1.set_yscale("log")
    ax1.set_xticks(ns)
    ax1.set_xlabel("Number of Target Nodes ($n$)", fontsize=10.5, fontweight="bold")
    ax1.set_ylabel("CBC Branch-and-Bound Solve Time (s, log scale)", fontsize=10.5, fontweight="bold")
    ax1.set_title("A) Solver Scalability vs. Node Density", fontsize=11.5, fontweight="bold", pad=10)
    ax1.grid(True, which="both", linestyle="--", alpha=0.35)
    for x_v, y_v in zip(ns, ts):
        ax1.annotate(f"{y_v:.2f}s", (x_v, y_v), textcoords="offset points", xytext=(0, 8), ha="center", fontsize=8.5, fontweight="bold", color="#5b21b6")

    # Panel B: Optimal vs Nearest-Neighbor vs Naive Energy
    x_idx = np.arange(len(ns))
    w = 0.26
    ax2.bar(x_idx - w, e_naive, width=w, color="#ef4444", alpha=0.85, label="Unoptimized (Naive Sequential)")
    ax2.bar(x_idx, e_nn, width=w, color="#f59e0b", alpha=0.88, label="Greedy (Nearest Neighbor)")
    ax2.bar(x_idx + w, e_opt, width=w, color="#10b981", alpha=0.92, label="MILP Optimal (PuLP/CBC)")
    ax2.set_xticks(x_idx)
    ax2.set_xticklabels([f"n={v}" for v in ns])
    ax2.set_xlabel("Number of Target Nodes ($n$)", fontsize=10.5, fontweight="bold")
    ax2.set_ylabel("Average Total 3D Energy (units)", fontsize=10.5, fontweight="bold")
    ax2.set_title("B) Energy Efficiency: MILP Optimal vs. Non-Optimal", fontsize=11.5, fontweight="bold", pad=10)
    ax2.grid(True, axis="y", linestyle="--", alpha=0.35)
    ax2.legend(loc="upper left", fontsize=8.8)

    for i, r in enumerate(rows):
        ax2.text(
            x_idx[i] + w,
            e_opt[i] + 4,
            f"-{r['savings_vs_naive_pct']:.0f}%",
            ha="center",
            va="bottom",
            fontsize=8.2,
            fontweight="bold",
            color="#047857",
        )

    fig.suptitle("3D UAV BC-TSP Scalability & Optimization Gain Analysis (3-Seed Mean)", fontsize=13, fontweight="bold", y=0.98)
    fig.tight_layout(rect=[0, 0, 1, 0.94])
    fig_path = OUTPUTS_DIR / "sensitivity_scalability.png"
    fig.savefig(fig_path, dpi=180)
    plt.close(fig)
    print(f"[OK] Kaydedildi: {csv_path} & {fig_path}")
    return rows


if __name__ == "__main__":
    run_battery_sensitivity()
    run_scalability_analysis()
