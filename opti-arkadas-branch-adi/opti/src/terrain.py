"""
Balçova / İEÜ Gerçek Arazi Yükseklik (DEM) Yükleyici ve Bilineer İnterpolasyon Modülü

Kaynak: Copernicus EU-DEM 25m (missions/balcova_dem.json)
Koordinatlar: Yerel ENU metre (x=Doğu, y=Kuzey, z=DEPOT (0,0) noktasına göre arazi kotu).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, Optional, Tuple

_CACHED_TERRAIN: Optional[Dict[str, Any]] = None


def _bilinear_sample(
    values: list[float],
    nx: int,
    ny: int,
    min_x: float,
    min_y: float,
    step_m: float,
    x: float,
    y: float,
) -> float:
    fx = (x - min_x) / step_m
    fy = (y - min_y) / step_m

    fx = max(0.0, min(float(nx - 1), fx))
    fy = max(0.0, min(float(ny - 1), fy))

    i0 = int(math.floor(fx))
    j0 = int(math.floor(fy))
    i1 = min(i0 + 1, nx - 1)
    j1 = min(j0 + 1, ny - 1)

    tx = fx - i0
    ty = fy - j0

    z00 = values[j0 * nx + i0]
    z10 = values[j0 * nx + i1]
    z01 = values[j1 * nx + i0]
    z11 = values[j1 * nx + i1]

    z0 = z00 + (z10 - z00) * tx
    z1 = z01 + (z11 - z01) * tx
    return z0 + (z1 - z0) * ty


def load_terrain_dem(dem_path: Path, force_reload: bool = False) -> Optional[Dict[str, Any]]:
    """Balçova EU-DEM 25m arazi gridini okur, (0,0) kotunu sıfıra normalize eder ve önbelleğe alır."""
    global _CACHED_TERRAIN
    if _CACHED_TERRAIN is not None and not force_reload:
        return _CACHED_TERRAIN

    if not dem_path.is_file():
        return None

    data = json.loads(dem_path.read_text(encoding="utf-8"))
    nx = int(data["nx"])
    ny = int(data["ny"])
    min_x = float(data["min_x"])
    min_y = float(data["min_y"])
    step_m = float(data["step_m"])
    raw_rel = [float(v) for v in data["rel_z"]]

    # Bilineer enterpolasyonda DEPOT (0, 0) tam z=0.0 olsun diye sıfır ofseti düzelt
    zero_offset = _bilinear_sample(raw_rel, nx, ny, min_x, min_y, step_m, 0.0, 0.0)
    norm_rel = [round(v - zero_offset, 2) + 0.0 for v in raw_rel]

    data["rel_z"] = norm_rel
    data["origin_amsl"] = round(float(data.get("origin_amsl", 72.1)) + zero_offset, 2)
    data["min_rel_z"] = round(min(norm_rel), 2)
    data["max_rel_z"] = round(max(norm_rel), 2)

    _CACHED_TERRAIN = data
    return _CACHED_TERRAIN


def get_terrain_elevation(x: float, y: float, terrain: Optional[Dict[str, Any]] = None) -> float:
    """Verilen yerel (x, y) koordinatındaki arazi yüksekliğini (DEPOT=0m'ye göre) döndürür."""
    if terrain is None:
        terrain = _CACHED_TERRAIN
    if not terrain:
        return 0.0

    return round(
        _bilinear_sample(
            terrain["rel_z"],
            int(terrain["nx"]),
            int(terrain["ny"]),
            float(terrain["min_x"]),
            float(terrain["min_y"]),
            float(terrain["step_m"]),
            float(x),
            float(y),
        ),
        2,
    ) + 0.0


def get_terrain_slope_pct(x: float, y: float, terrain: Optional[Dict[str, Any]] = None) -> float:
    """Verilen (x, y) noktasındaki arazi eğim yüzdesini (%) hesaplar."""
    if terrain is None:
        terrain = _CACHED_TERRAIN
    if not terrain:
        return 0.0
    d = 5.0
    dz_dx = (get_terrain_elevation(x + d, y, terrain) - get_terrain_elevation(x - d, y, terrain)) / (2.0 * d)
    dz_dy = (get_terrain_elevation(x, y + d, terrain) - get_terrain_elevation(x, y - d, terrain)) / (2.0 * d)
    return round(math.hypot(dz_dx, dz_dy) * 100.0, 1)
