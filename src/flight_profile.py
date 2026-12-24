"""
Gerçek uçuş profiline dayalı bacak enerjisi (MILP için e_ij).

Düz çizgi enerjisi, drone'un her bacakta çatıların üstüne tırmanıp tekrar inmesini
saymaz; bu yüzden MILP'in "uygun" bulduğu rota simülatörde bataryayı bitirebiliyordu.
Buradaki model web_sim/flight_engine.js ile aynı güvenlik paylarını kullanır:
kalkış -> çatı/arazi üstünde seyir -> hedefin üstünde dikey alçalma.
"""

import math
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np

from terrain import get_terrain_elevation
from uav_bc_tsp_3d import compute_3d_energy

Point = Tuple[float, float, float]

# flight_engine.js ile aynı değerler (m)
HORIZ_MARGIN = 6.5
ROOF_MARGIN = 7.5
CRUISE_AGL = 20.0
APPROACH_AGL = 22.0
APPROACH_ABOVE_SURFACE = 14.0

GRID_STEP = 4.0
WIND_MARGIN = 1.05       # Rüzgar / manevra payı
RESERVE_RATIO = 0.20     # Her varışta kalması gereken batarya oranı (failsafe eşiği %12)


def build_profile_energy(
    terrain: Optional[Dict[str, Any]],
    buildings: List[Dict[str, Any]],
    bounds: Tuple[float, float, float, float] = (-160.0, -260.0, 700.0, 700.0),
) -> Callable[[Point, Point], float]:
    """(p, q) -> boş drone'un p'den q'ya uçuş enerjisi fonksiyonunu döndürür."""
    x0, y0, x1, y1 = bounds
    nx = int((x1 - x0) / GRID_STEP) + 1
    ny = int((y1 - y0) / GRID_STEP) + 1

    # Her hücrede uçulabilecek en düşük güvenli seyir kotu
    floor = np.array([
        [get_terrain_elevation(x0 + i * GRID_STEP, y0 + j * GRID_STEP, terrain) + CRUISE_AGL for j in range(ny)]
        for i in range(nx)
    ])
    for b in buildings:
        bx0, by0, bx1, by1 = b["bbox"]
        i0 = max(0, math.ceil((bx0 - HORIZ_MARGIN - x0) / GRID_STEP))
        i1 = min(nx - 1, math.floor((bx1 + HORIZ_MARGIN - x0) / GRID_STEP))
        j0 = max(0, math.ceil((by0 - HORIZ_MARGIN - y0) / GRID_STEP))
        j1 = min(ny - 1, math.floor((by1 + HORIZ_MARGIN - y0) / GRID_STEP))
        if i0 <= i1 and j0 <= j1:
            cell = floor[i0:i1 + 1, j0:j1 + 1]
            np.maximum(cell, float(b.get("roof_z", b.get("height", 0.0))) + ROOF_MARGIN, out=cell)

    def floor_at(x: float, y: float) -> float:
        i = min(nx - 1, max(0, round((x - x0) / GRID_STEP)))
        j = min(ny - 1, max(0, round((y - y0) / GRID_STEP)))
        return float(floor[i, j])

    def energy(p: Point, q: Point) -> float:
        dist = math.hypot(q[0] - p[0], q[1] - p[1])
        if dist < 0.5:
            return compute_3d_energy(p, q)
        approach = max(
            q[2] + APPROACH_ABOVE_SURFACE,
            get_terrain_elevation(q[0], q[1], terrain) + APPROACH_AGL,
        )
        n = max(2, math.ceil(dist / GRID_STEP))
        total, prev = 0.0, p
        for k in range(n + 1):
            t = k / n
            x, y = p[0] + (q[0] - p[0]) * t, p[1] + (q[1] - p[1]) * t
            cur = (x, y, max(approach, floor_at(x, y)))
            total += compute_3d_energy(prev, cur)
            prev = cur
        total += compute_3d_energy(prev, q)
        return round(WIND_MARGIN * total, 4)

    return energy
