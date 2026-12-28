"""Telefon sürümünün verisini üretir: harita, hazır görevler ve MILP ile önceden çözülmüş rastgele senaryolar.

requirements.txt kurulu olmalı. Rastgele senaryo üretimi missions/random_scenario.plan dosyasını
kullandığı için dosya iş bitince eski haline getirilir. Hedef/şarj sayısı ve batarya
seed'den bağımsız rastgele seçildiği için her çalıştırma farklı bir senaryo havuzu üretir.
"""

import json
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent.parent
sys.path.insert(0, str(ROOT / "src"))
import sim3d_server as sim  # noqa: E402

OUT = ROOT / "mobile_sim" / "data"
SEEDS = range(1, 33)


def dump(name, obj):
    text = json.dumps(obj, ensure_ascii=False, separators=(",", ":"))
    (OUT / name).write_text(text, encoding="utf-8")


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    dump("campus.json", sim.get_campus_map())
    missions = sim.list_missions()["missions"]
    dump("missions.json", missions)
    for name in missions:
        dump("m_" + name.replace(".", "_") + ".json", sim.get_mission(name))

    plan = ROOT / "missions" / "random_scenario.plan"
    original = plan.read_bytes() if plan.exists() else None
    try:
        for seed in SEEDS:
            res = sim.create_random_mission(sim.RandomMissionRequest(seed=seed))
            dump(f"r_{seed}.json", res)
            print(f"seed {seed}: tasarruf %{res['comparison']['savings_pct']}", flush=True)
    finally:
        if original is not None:
            plan.write_bytes(original)


if __name__ == "__main__":
    main()
