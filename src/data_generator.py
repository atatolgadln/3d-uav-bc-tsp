"""
data_generator.py
TÜBİTAK 2209-A: Batarya Kısıtlı İnsansız Hava Araçları (İHA) Rota Optimizasyonu
İş Paketi 1 (İP1): Simüle Edilmiş Coğrafi Veri Setlerinin Üretimi

Bu modül:
- Başlangıç deposu (düğüm 0) ve N hedef düğümün 2B koordinatlarını üretir.
- Düğümler arası Öklid mesafe matrisini (d_ij) hesaplar.
- Birim mesafe enerji katsayısı (r) ile ayrıt enerji tüketim matrisini (e_ij) türetir.
- Veri setini JSON formatında kaydeder ve yükler.
"""

import json
import math
import os
from dataclasses import asdict, dataclass
from typing import Dict, List, Optional, Tuple
import numpy as np


@dataclass
class ProblemInstance:
    """BC-TSP problem örneği veri yapısı."""
    name: str
    n_targets: int                   # Hedef düğüm sayısı (N)
    total_nodes: int                 # Depo dahil toplam düğüm sayısı (N + 1)
    depot_coord: Tuple[float, float] # Depo koordinatı (x0, y0)
    node_coords: List[Tuple[float, float]] # Tüm düğüm koordinatları [depot, target_1, ..., target_N]
    distance_matrix: List[List[float]]     # d_ij (km veya m)
    energy_matrix: List[List[float]]       # e_ij (Wh veya J)
    energy_rate: float               # r: birim mesafe enerji harcama katsayısı
    b_max: float                     # B_max: Maksimum batarya enerji kapasitesi
    metadata: Dict                   # Ek bilgiler (seed, dağılım türü, alan boyutu vb.)

    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, data: dict) -> "ProblemInstance":
        # Tuple dönüşümleri
        data["depot_coord"] = tuple(data["depot_coord"])
        data["node_coords"] = [tuple(c) for c in data["node_coords"]]
        return cls(**data)


def compute_euclidean_distance_matrix(coords: List[Tuple[float, float]]) -> List[List[float]]:
    """Verilen koordinat listesi için simetrik Öklid mesafe matrisini hesaplar."""
    n = len(coords)
    matrix = [[0.0] * n for _ in range(n)]
    for i in range(n):
        xi, yi = coords[i]
        for j in range(n):
            if i != j:
                xj, yj = coords[j]
                matrix[i][j] = round(math.hypot(xi - xj, yi - yj), 4)
    return matrix


def compute_energy_matrix(distance_matrix: List[List[float]], energy_rate: float) -> List[List[float]]:
    """Mesafe matrisi ve birim enerji katsayısı üzerinden enerji tüketim matrisini türetir: e_ij = r * d_ij"""
    n = len(distance_matrix)
    matrix = [[0.0] * n for _ in range(n)]
    for i in range(n):
        for j in range(n):
            if i != j:
                matrix[i][j] = round(distance_matrix[i][j] * energy_rate, 4)
    return matrix


def estimate_minimum_tsp_energy(coords: List[Tuple[float, float]], energy_rate: float) -> float:
    """
    En yakın komşu sezgiseli (Nearest Neighbor Heuristic) ile temel bir TSP tur maliyeti tahmini yapar.
    Bu değer, B_max kapasitesinin uygulanabilir (feasible) bir aralıkta ayarlanması için alt referans sağlar.
    """
    n = len(coords)
    unvisited = set(range(1, n))
    current = 0
    total_dist = 0.0

    while unvisited:
        next_node = min(
            unvisited,
            key=lambda j: math.hypot(coords[current][0] - coords[j][0], coords[current][1] - coords[j][1])
        )
        total_dist += math.hypot(coords[current][0] - coords[next_node][0], coords[current][1] - coords[next_node][1])
        unvisited.remove(next_node)
        current = next_node

    # Depoya dönüş
    total_dist += math.hypot(coords[current][0] - coords[0][0], coords[current][1] - coords[0][1])
    return round(total_dist * energy_rate, 4)


def generate_instance(
    n_targets: int,
    area_size: Tuple[float, float] = (50.0, 50.0),
    distribution: str = "uniform",
    energy_rate: float = 1.0,
    battery_factor: float = 1.25,
    seed: Optional[int] = 42,
    instance_name: Optional[str] = None
) -> ProblemInstance:
    """
    TÜBİTAK 2209-A İP1 kapsamında simüle edilmiş 2B coğrafi test veri seti üretir.

    Parametreler:
        n_targets: Hedef düğüm sayısı (N)
        area_size: Operasyon alanı boyutları (genişlik, yükseklik) - örn: (50 km, 50 km)
        distribution: 'uniform' (düzgün rastgele) veya 'clustered' (kümelenmiş)
        energy_rate: r (birim mesafe başına tüketilen enerji)
        battery_factor: B_max = battery_factor * E_min_est (1.0 = çok sıkı, 1.5 = esnek)
        seed: Tekrarlanabilirlik için rastgelelik tohumu
        instance_name: Örnek adı
    """
    if seed is not None:
        np.random.seed(seed)

    w, h = area_size
    depot = (round(w / 2.0, 2), round(h / 2.0, 2))  # Depo alanın merkezinde konumlanır

    targets = []
    if distribution == "uniform":
        for _ in range(n_targets):
            x = round(float(np.random.uniform(0, w)), 2)
            y = round(float(np.random.uniform(0, h)), 2)
            targets.append((x, y))
    elif distribution == "clustered":
        n_clusters = max(2, n_targets // 4)
        cluster_centers = [
            (np.random.uniform(0.2 * w, 0.8 * w), np.random.uniform(0.2 * h, 0.8 * h))
            for _ in range(n_clusters)
        ]
        for i in range(n_targets):
            center = cluster_centers[i % n_clusters]
            x = float(np.clip(np.random.normal(center[0], w * 0.08), 0, w))
            y = float(np.clip(np.random.normal(center[1], h * 0.08), 0, h))
            targets.append((round(x, 2), round(y, 2)))
    else:
        raise ValueError(f"Bilinmeyen dağılım türü: {distribution}")

    all_coords = [depot] + targets
    dist_matrix = compute_euclidean_distance_matrix(all_coords)
    eng_matrix = compute_energy_matrix(dist_matrix, energy_rate)

    # B_max hesaplama: Minimum enerji tahmini üzerinden ölçekleme
    e_min_est = estimate_minimum_tsp_energy(all_coords, energy_rate)
    b_max = round(e_min_est * battery_factor, 2)

    name = instance_name or f"BCTSP_N{n_targets}_{distribution}_s{seed}"

    return ProblemInstance(
        name=name,
        n_targets=n_targets,
        total_nodes=n_targets + 1,
        depot_coord=depot,
        node_coords=all_coords,
        distance_matrix=dist_matrix,
        energy_matrix=eng_matrix,
        energy_rate=energy_rate,
        b_max=b_max,
        metadata={
            "seed": seed,
            "area_size": area_size,
            "distribution": distribution,
            "battery_factor": battery_factor,
            "estimated_min_energy": e_min_est,
        }
    )


def save_instance(instance: ProblemInstance, filepath: str) -> None:
    """Örnek veri setini JSON dosyasına kaydeder."""
    os.makedirs(os.path.dirname(os.path.abspath(filepath)), exist_ok=True)
    with open(filepath, "w", encoding="utf-8") as f:
        json.dump(instance.to_dict(), f, indent=2, ensure_ascii=False)


def load_instance(filepath: str) -> ProblemInstance:
    """JSON dosyasından problem örneğini yükler."""
    with open(filepath, "r", encoding="utf-8") as f:
        data = json.load(f)
    return ProblemInstance.from_dict(data)


if __name__ == "__main__":
    # Test üretimi: N=5 ve N=10 için örnek oluşturma
    print("--- Simüle Edilmiş Coğrafi Veri Seti Üretim Testi ---")
    inst5 = generate_instance(n_targets=5, seed=42)
    print(f"Örnek: {inst5.name}")
    print(f"Toplam Düğüm (Depo Dahil): {inst5.total_nodes}")
    print(f"Depo Konumu: {inst5.depot_coord}")
    print(f"Tahmini Min Enerji: {inst5.metadata['estimated_min_energy']} Wh")
    print(f"Belirlenen B_max: {inst5.b_max} Wh")
    print(f"Mesafe Matrisi Boyutu: {len(inst5.distance_matrix)}x{len(inst5.distance_matrix[0])}")
