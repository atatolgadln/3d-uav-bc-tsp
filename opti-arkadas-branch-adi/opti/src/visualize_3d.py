"""
3D BC-TSP İHA Rota ve Batarya Profili Görselleştirici (Matplotlib)

Her senaryo için yan yana iki grafik üretir:
  Sol : 3D Uçuş Rotası (Depo, Hedefler, Şarj İstasyonları, Güvenli İniş Alanları,
        irtifa izdüşüm çizgileri ve yönlü uçuş okları)
  Sağ : Adım Adım Batarya Seviyesi Profili (tüketim, ara şarj dolumları ve B_min eşiği)

Kullanım:
  python src/visualize_3d.py            # PNG'leri outputs/ klasörüne kaydeder
  python src/visualize_3d.py --show     # Kaydeder ve interaktif 3D pencereleri açar
"""

import argparse
import os
from typing import Dict, Tuple

import matplotlib
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

from uav_bc_tsp_3d import solve_3d_uav_routing


def plot_scenario(
    title: str,
    res: Dict,
    depot: Tuple[float, float, float],
    targets: Dict[str, Tuple[float, float, float]],
    chargers: Dict[str, Tuple[float, float, float]],
    safe_zones: Dict[str, Tuple[float, float, float]],
    b_max: float,
    b_init: float,
    b_min: float,
    save_path: str,
) -> plt.Figure:
    fig = plt.figure(figsize=(15, 6.2), dpi=150)
    fig.suptitle(f"{title}\n{res['outcome']}  |  Toplam Enerji: {res['total_energy']} birim",
                 fontsize=12.5, fontweight="bold", y=0.98)

    # =========================================================================
    # SOL PANEL: 3D Uçuş Rotası
    # =========================================================================
    ax = fig.add_subplot(1, 2, 1, projection="3d")
    coords = res["coords"]
    route = res["route"]
    visited_set = set(res["visited_targets"])

    # Depo
    ax.scatter(*depot, c="#1f77b4", marker="s", s=130, depthshade=False, label="Depo (Kalkış/Dönüş)", zorder=10)
    ax.text(depot[0], depot[1], depot[2] + 5, " DEPO", color="#1f77b4", fontweight="bold", fontsize=9)

    # Hedefler (ziyaret edilen vs. edilmeyen)
    visited_plotted = False
    missed_plotted = False
    for name, (x, y, z) in targets.items():
        if name in visited_set:
            lbl = "Hedef (Ziyaret Edildi)" if not visited_plotted else None
            visited_plotted = True
            color = "#2ca02c"
            marker = "o"
        else:
            lbl = "Hedef (Ulaşılamadı)" if not missed_plotted else None
            missed_plotted = True
            color = "#7f7f7f"
            marker = "x"

        ax.scatter(x, y, z, c=color, marker=marker, s=90, depthshade=False, label=lbl, zorder=8)
        # 3D irtifayı net göstermek için yere dikey izdüşüm çizgisi
        ax.plot([x, x], [y, y], [0, z], linestyle=":", color=color, alpha=0.45, linewidth=1.0)
        ax.text(x, y, z + 4, f" {name} ({int(z)}m)", color=color, fontsize=8.5, fontweight="bold")

    # Şarj İstasyonları
    for idx, (name, (x, y, z)) in enumerate(chargers.items()):
        lbl = "Şarj İstasyonu" if idx == 0 else None
        ax.scatter(x, y, z, c="#ff7f0e", marker="^", s=130, depthshade=False, label=lbl, zorder=9)
        ax.text(x, y, z + 5, f" {name}", color="#d95f02", fontsize=8.5, fontweight="bold")

    # Güvenli İniş Alanları
    for idx, (name, (x, y, z)) in enumerate(safe_zones.items()):
        lbl = "Güvenli İniş Alanı" if idx == 0 else None
        ax.scatter(x, y, z, c="#d62728", marker="D", s=100, depthshade=False, label=lbl, zorder=9)
        ax.text(x, y, z + 5, f" {name}", color="#d62728", fontsize=8.5, fontweight="bold")

    # Eğer başlangıç noktası depodan farklıysa (uçuş ortası acil durum)
    start_pos = coords["START"]
    if start_pos != depot:
        ax.scatter(*start_pos, c="#9467bd", marker="*", s=180, depthshade=False, label="Acil Başlangıç Konumu", zorder=11)
        ax.plot([start_pos[0], start_pos[0]], [start_pos[1], start_pos[1]], [0, start_pos[2]],
                linestyle=":", color="#9467bd", alpha=0.5)
        ax.text(start_pos[0], start_pos[1], start_pos[2] + 5, " START", color="#9467bd", fontweight="bold", fontsize=9)

    # Rota çizgileri ve adım numaraları
    for step_idx in range(len(route) - 1):
        n1, n2 = route[step_idx], route[step_idx + 1]
        p1, p2 = coords[n1], coords[n2]

        # Şarja gidiş turuncu kesikli, acil iniş kırmızı kalın, normal uçuş koyu mavi
        if n2.startswith("SL"):
            line_color, ls, lw = "#d62728", "-", 2.6
        elif n2.startswith("CS"):
            line_color, ls, lw = "#ff7f0e", "--", 2.0
        elif n2 == "DEPOT_END":
            line_color, ls, lw = "#1f77b4", "-.", 2.0
        else:
            line_color, ls, lw = "#0b3d91", "-", 2.2

        ax.plot([p1[0], p2[0]], [p1[1], p2[1]], [p1[2], p2[2]],
                color=line_color, linestyle=ls, linewidth=lw, alpha=0.9)

        # Yön oku (segment ortasında)
        mx = (p1[0] + p2[0]) / 2
        my = (p1[1] + p2[1]) / 2
        mz = (p1[2] + p2[2]) / 2
        dx, dy, dz = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
        ax.quiver(mx, my, mz, dx, dy, dz, length=0.12, normalize=False,
                  color=line_color, arrow_length_ratio=0.5, linewidth=1.4)
        ax.text(mx, my, mz + 3, f"{step_idx + 1}", color=line_color, fontsize=8, fontweight="bold")

    ax.set_xlabel("X - Doğu (m)")
    ax.set_ylabel("Y - Kuzey (m)")
    ax.set_zlabel("Z - İrtifa (m)")
    ax.set_zlim(0, 115)
    ax.view_init(elev=25, azim=-55)
    ax.legend(loc="upper left", fontsize=8, framealpha=0.9)
    ax.set_title("3D Optimal Uçuş Yörüngesi", fontsize=11, pad=8)

    # =========================================================================
    # SAĞ PANEL: Batarya Seviyesi Profili
    # =========================================================================
    ax2 = fig.add_subplot(1, 2, 2)

    x_vals = [0]
    y_vals = [b_init]
    labels = ["START"]

    x_cursor = 0
    for s in res["steps"]:
        x_cursor += 1
        x_vals.append(x_cursor)
        y_vals.append(s["arrival_battery"])
        # Kopya son eklerini (_1, _2) görselde sadeleştir
        short_name = s["to"].split("_")[0] if s["to"].startswith("CS") else s["to"]
        if short_name == "DEPOT":
            short_name = "DEPO"
        labels.append(short_name)

        if s["recharged"]:
            # Aynı x noktasında dikey dolum sıçraması (B_max'a çıkış)
            x_vals.append(x_cursor)
            y_vals.append(b_max)

    ax2.plot(x_vals, y_vals, marker="o", linewidth=2.2, color="#0b3d91", label="Kalan Batarya")
    ax2.fill_between(x_vals, b_min, y_vals, color="#0b3d91", alpha=0.08)

    # Eşik çizgileri
    ax2.axhline(b_max, color="#2ca02c", linestyle="--", linewidth=1.2, alpha=0.8, label=f"Maks. Batarya (B_max = {b_max})")
    ax2.axhline(b_min, color="#d62728", linestyle="--", linewidth=1.4, alpha=0.9, label=f"Güvenlik Rezervi (B_min = {b_min})")

    # Şarj noktalarını vurgula
    x_pos = 0
    for s in res["steps"]:
        x_pos += 1
        if s["recharged"]:
            ax2.annotate(
                "ŞARJ",
                xy=(x_pos, b_max),
                xytext=(x_pos, b_max - (b_max * 0.14)),
                ha="center",
                fontsize=8,
                fontweight="bold",
                color="#d95f02",
                arrowprops=dict(arrowstyle="->", color="#ff7f0e", lw=1.3),
            )

    ax2.set_xticks(range(len(labels)))
    ax2.set_xticklabels(labels, rotation=28, ha="right", fontsize=8.5)
    ax2.set_ylim(0, b_max * 1.12)
    ax2.set_ylabel("Batarya Seviyesi (birim)")
    ax2.set_xlabel("Rota Düğümleri (Sırayla)")
    ax2.grid(True, linestyle=":", alpha=0.5)
    ax2.legend(loc="lower left", fontsize=8.5, framealpha=0.9)
    ax2.set_title("Adım Adım Batarya Tüketim ve Şarj Profili", fontsize=11, pad=8)

    plt.tight_layout(rect=[0, 0, 1, 0.92])
    os.makedirs(os.path.dirname(save_path), exist_ok=True)
    fig.savefig(save_path, dpi=180)
    return fig


def main() -> None:
    parser = argparse.ArgumentParser(description="3D UAV BC-TSP Görselleştirme")
    parser.add_argument("--show", action="store_true", help="Grafikleri interaktif pencerede aç")
    parser.add_argument("--out", type=str, default="outputs", help="PNG çıktı klasörü")
    args = parser.parse_args()

    if not args.show:
        matplotlib.use("Agg")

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

    configs = [
        (
            "Senaryo 1: Yeterli Batarya (B_max = 150) — Şarjsız Tam Tur",
            solve_3d_uav_routing(depot, depot, targets_5, charging_stations, safe_landing_zones, b_max=150.0, b_min=5.0),
            targets_5, charging_stations, 150.0, 150.0, 5.0,
            os.path.join(args.out, "scenario1_full_tour.png"),
        ),
        (
            "Senaryo 2: Sınırlı Batarya (B_max = 65) — Ara Şarj ile Tam Tur",
            solve_3d_uav_routing(depot, depot, targets_5, charging_stations, safe_landing_zones, b_max=65.0, b_min=5.0),
            targets_5, charging_stations, 65.0, 65.0, 5.0,
            os.path.join(args.out, "scenario2_with_charging.png"),
        ),
        (
            "Senaryo 3: Çok Düşük Batarya (B_max = 35) — Kısmi Görev + Depoya Dönüş",
            solve_3d_uav_routing(depot, depot, targets_5, charging_stations, safe_landing_zones, b_max=35.0, b_min=5.0),
            targets_5, charging_stations, 35.0, 35.0, 5.0,
            os.path.join(args.out, "scenario3_partial_rtl.png"),
        ),
        (
            "Senaryo 4: Uçuş Ortası Kritik Batarya (B_init = 12) — Acil Güvenli İniş",
            solve_3d_uav_routing(
                (490.0, 420.0, 80.0), depot,
                {"T1": targets_5["T1"], "T4": targets_5["T4"]},
                {"CS1": charging_stations["CS1"]},
                safe_landing_zones, b_max=65.0, b_init=12.0, b_min=2.0
            ),
            {"T1": targets_5["T1"], "T4": targets_5["T4"]},
            {"CS1": charging_stations["CS1"]},
            65.0, 12.0, 2.0,
            os.path.join(args.out, "scenario4_emergency_land.png"),
        ),
    ]

    for title, res, t_dict, c_dict, b_max, b_init, b_min, path in configs:
        plot_scenario(title, res, depot, t_dict, c_dict, safe_landing_zones, b_max, b_init, b_min, path)
        print(f"[OK] Grafik kaydedildi -> {path}")

    if args.show:
        plt.show()


if __name__ == "__main__":
    main()
