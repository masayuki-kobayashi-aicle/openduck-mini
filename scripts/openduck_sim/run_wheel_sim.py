"""台車シミュレーションの一括実行。結果を JSON と Markdown の表に書く（実機は動かさない）。

使い方（リポジトリ直下から）:
    .venv/bin/python scripts/openduck_sim/run_wheel_sim.py [--out docs/wheel-sim] [--jobs 8] [--quick]
"""

from __future__ import annotations

import argparse
import itertools
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, replace
from pathlib import Path

if __package__ in (None, ""):  # スクリプトとして直接実行されたとき
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    __package__ = "openduck_sim"

from .desk import clearances, desk_limits, max_wheel_step  # noqa: E402
from .model import ASSUMPTIONS, CarriageParams, load_duck  # noqa: E402
from .scenarios import (
    cross_sill,
    full_drive,
    lift_threshold,
    spin_in_place,
)  # noqa: E402
from .servo import CANDIDATES  # noqa: E402

G = 9.81
SPRING = 2000.0  # N/m（仮定）。2 個のキャスターを、静荷重 約 5N ずつで支える（伸び 2.5mm、可動 20mm）
L = 0.12  # 車輪軸からキャスターまでの前後距離（仮定。胴体・デッキの長さ 0.30m に収まる）

# 配置の名前 → (キャスターの x, バネ, 重心の位置 c を振る値)
LAYOUTS = {
    "S2(前後2個・バネ)": ((-L, L), SPRING, (-0.04, 0.0, 0.04)),
    "R1(後ろ1個)": ((-L,), None, (-0.06, -0.04, -0.02, 0.0)),
    "F1(前1個)": ((L,), None, (0.0, 0.02, 0.04, 0.06)),
    "R2(前後2個・剛結合)": ((-L, L), None, (0.0,)),
}
WHEEL_RADII = (0.030, 0.035, 0.040)
CASTER_RADII = (0.008, 0.0125, 0.020)
SILL_HEIGHTS = (0.005, 0.010, 0.020)
SILL_SPEEDS = (0.06, 0.10, 0.13)
SILL_MUS = (0.6, 0.8, 1.2)  # 車輪と床の摩擦係数（仮定。ゴム・TPU のタイヤで未測定）
SILL_LAYOUTS = (
    ("S2(前後2個・バネ)", 0.0),
    ("R2(前後2個・剛結合)", 0.0),
    ("R1(後ろ1個)", -0.04),
    ("F1(前1個)", 0.04),
)


def make_params(
    layout: str, c: float, r: float, rc: float = 0.0125, mu: float = 0.8
) -> CarriageParams:
    xs, spring, _ = LAYOUTS[layout]
    return CarriageParams(
        wheel_r=r,
        caster_r=rc,
        caster_xs=xs,
        caster_spring=spring,
        com_offset=c,
        mu_wheel=mu,
    )


def _tip_job(args):
    layout, c, r = args
    duck = load_duck()
    p = make_params(layout, c, r)
    dl = desk_limits(p, duck)
    out = {"layout": layout, "c": c, "r": r, **dl}
    for which in ("tip", "lift"):
        for direction in ("accel", "brake"):
            a = lift_threshold(p, duck, direction, which)
            out[f"sim_{which}_{direction}_g"] = None if a is None else a / G
    out.update({f"clr_{k}": v for k, v in clearances(p, duck).items()})
    return out


def _drive_job(args):
    layout, c, r, si = args
    duck, sv = load_duck(), CANDIDATES[si]
    p = make_params(layout, c, r)
    d, s = full_drive(p, duck, sv), spin_in_place(p, duck, sv)
    return {
        "layout": layout,
        "c": c,
        "r": r,
        "servo": sv.name,
        "drive": asdict(d),
        "spin": asdict(s),
    }


def _sill_job(args):
    layout, c, r, rc, si, h, mu = args
    duck, sv = load_duck(), CANDIDATES[si]
    p = make_params(layout, c, r, rc, mu)
    top = sv.top_speed(r) * 0.95
    res = {}
    for direction in (1, -1):
        runs = [
            cross_sill(p, duck, sv, h, direction, speed=min(v, top))
            for v in SILL_SPEEDS
        ]
        res["fwd" if direction > 0 else "back"] = {
            "passed": sum(x.passed for x in runs),
            "of": len(runs),
            "peak_torque": max(x.peak_torque for x in runs),
        }
    return {
        "layout": layout,
        "c": c,
        "r": r,
        "rc": rc,
        "servo": sv.name,
        "h": h,
        "mu": mu,
        "desk_max_h": max_wheel_step(r, mu),
        **res,
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="docs/wheel-sim")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--quick", action="store_true", help="確認用に、振る範囲を狭める")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    duck = load_duck()
    radii = WHEEL_RADII[1:2] if a.quick else WHEEL_RADII

    tip_args = [
        (n, c, r) for n, (_, _, cs) in LAYOUTS.items() for c in cs for r in radii
    ]
    drive_args = [
        ("S2(前後2個・バネ)", 0.0, r, si)
        for r in radii
        for si in range(len(CANDIDATES))
    ]
    sill_args = [
        (n, c, r, rc, si, h, mu)
        for mu in (SILL_MUS[1:2] if a.quick else SILL_MUS)
        for (n, c) in SILL_LAYOUTS
        for r in radii
        for rc in (CASTER_RADII[1:2] if a.quick else CASTER_RADII)
        for si in range(len(CANDIDATES))
        for h in SILL_HEIGHTS
    ]
    with ProcessPoolExecutor(a.jobs) as ex:
        tips = list(ex.map(_tip_job, tip_args))
        print(f"tip done {time.time() - t0:.0f}s", flush=True)
        drives = list(ex.map(_drive_job, drive_args))
        print(f"drive done {time.time() - t0:.0f}s", flush=True)
        sills = list(ex.map(_sill_job, sill_args, chunksize=2))
        print(f"sill done {time.time() - t0:.0f}s", flush=True)
    data = {
        "duck": {
            "mass_kg": duck.mass,
            "com_from_base_m": duck.com,
            "legs_kg": duck.group_mass["legs"],
            "pose": duck.pose,
        },
        "assumptions": ASSUMPTIONS,
        "servos": [
            {
                "name": s.name,
                "stall_kgcm": s.stall_kgcm,
                "stall_nm": s.stall_nm,
                "gear": s.gear,
                "noload_rpm_assumed": s.noload_rpm,
                "stall_current_a_assumed": s.stall_current_a,
                "armature_assumed": s.armature,
            }
            for s in CANDIDATES
        ],
        "tip": tips,
        "drive": drives,
        "sill": sills,
        "elapsed_s": time.time() - t0,
    }
    from .model import CarriageParams, load_duck
    from .servo import CANDIDATES
    from .sim_conditions import conditions, run_meta, to_json

    data["conditions"] = to_json(
        conditions(CarriageParams(), load_duck(), CANDIDATES[1]), run_meta()
    )
    data["conditions"][
        "note"
    ] = "掃引した車輪径・キャスター配置・サーボは各結果の行にある。ここは、掃引しない既定の条件"
    (out / "results.json").write_text(
        json.dumps(data, indent=1, ensure_ascii=False, default=float) + "\n"
    )
    print("wrote", out / "results.json")


if __name__ == "__main__":
    main()
