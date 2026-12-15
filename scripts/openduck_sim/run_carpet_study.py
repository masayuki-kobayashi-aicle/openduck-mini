"""カーペット（5〜10mm の縁・段差）を、前後キャスター 2 個の配置で越える設計を探す。電源オフの静的安定も出す。

使い方:
    .venv/bin/python scripts/openduck_sim/run_carpet_study.py [--out docs/wheel-sim] [--jobs 8] [--quick]
実機は動かさない（MuJoCo の中だけ）。数値の出典と仮定は docs/wheel-sim.md を参照。
結果: carpet-search.json（探索）、carpet-final.json（候補の比較）。表は report_carpet.py。
"""

from __future__ import annotations

import argparse
import itertools
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    __package__ = "openduck_sim"

from .desk import clearances, desk_limits, static_stability  # noqa: E402
from .model import CarriageParams, load_duck  # noqa: E402
from .scenarios import cross_sill, lift_threshold, slope_threshold  # noqa: E402
from .servo import CANDIDATES  # noqa: E402

G = 9.81
SERVO = CANDIDATES[
    1
]  # 16kg·cm 1:191。トルクは足りるので、段差の可否はサーボによらない（PR #42 で確認）
SPEEDS = (0.06, 0.10, 0.13)  # 接近速度 [m/s]
F0 = 5.0  # キャスター 1 個の静荷重 [N]（仮定。体重 23〜24N の約 2 割ずつ）
WIDE = 0.28  # 車輪を脚の外側に出したトレッド [m]（脚の外形は |y|≤123mm。車輪の内側は 132mm）
NARROW = 0.11


def spring_kw(r, rc, L, k, extra, track=WIDE, mu=0.8, f0=F0) -> dict:
    """バネ式キャスター 2 個（車輪軸の前後 L）。静荷重 f0 → 伸び f0/k、可動 = f0/k + extra。"""
    q0 = f0 / k
    return dict(
        wheel_r=r,
        caster_r=rc,
        caster_xs=(-L, L),
        com_offset=0.0,
        track=track,
        mu_wheel=mu,
        caster_spring=k,
        caster_preload=q0,
        caster_travel=q0 + extra,
    )


def _sill_job(args):
    kw, h, sill_kw = args
    duck = load_duck()
    p = CarriageParams(**kw)
    top = SERVO.top_speed(p.wheel_r) * 0.95
    ok = [
        cross_sill(p, duck, SERVO, h, 1, speed=min(v, top), **sill_kw).passed
        for v in SPEEDS
    ]
    return {"kw": kw, "h": h, "sill_kw": sill_kw, "ok": ok}


def _static_job(args):
    name, kw = args
    duck = load_duck()
    p = CarriageParams(**kw)
    out = {"name": name, "kw": kw, **static_stability(p, duck)}
    dl = desk_limits(p, duck)
    out["desk_accel_g"], out["desk_brake_g"] = dl["a_accel_tip_g"], dl["a_brake_tip_g"]
    for d in ("accel", "brake"):
        a = lift_threshold(p, duck, d, "tip")
        out[f"sim_tip_{d}_g"] = None if a is None else a / G
    for d in ("nose_down", "nose_up", "side"):
        out[f"sim_slope_{d}_deg"] = slope_threshold(p, duck, d)
    c = clearances(p, duck)
    out["wheel_leg_gap_mm"] = (
        None if c["wheel_to_leg_y_gap_m"] is None else c["wheel_to_leg_y_gap_m"] * 1000
    )
    out["leg_lowest_mm"] = c["leg_lowest_above_floor_m"] * 1000
    return out


def candidates() -> dict:
    """比較する配置。F1 と S2(PR #42) は、前の PR の推奨・基準。A〜E が、今回の探索の候補。"""
    return {
        "F1 (PR#42 推奨: 前に1個, c=+40mm, 径80)": dict(
            wheel_r=0.04, caster_r=0.0125, caster_xs=(0.12,), com_offset=0.04
        ),
        "S2-k2000 (PR#42: 径80, rc12.5, L120, 狭)": spring_kw(
            0.04, 0.0125, 0.12, 2000, 0.0175, track=NARROW
        ),
        "A: 径80, rc20, L80, k1000, 広": spring_kw(0.04, 0.02, 0.08, 1000, 0.025),
        "A': A のトレッド狭": spring_kw(0.04, 0.02, 0.08, 1000, 0.025, track=NARROW),
        "B: 径80, rc30, L80, k1000, 広": spring_kw(0.04, 0.03, 0.08, 1000, 0.025),
        "C: 径100, rc30, L120, k1000, 広": spring_kw(0.05, 0.03, 0.12, 1000, 0.025),
        "D: 径100, rc30, L160, k1000, 広": spring_kw(0.05, 0.03, 0.16, 1000, 0.025),
        "E: 径100, rc30, L120, k300, 広": spring_kw(0.05, 0.03, 0.12, 300, 0.025),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="docs/wheel-sim")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--phase", default="search,final")
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.time()
    phases = a.phase.split(",")
    with ProcessPoolExecutor(a.jobs) as ex:
        if "search" in phases:
            rs, rcs, Ls, ks, extras = (
                (0.04, 0.05),
                (0.0125, 0.03),
                (0.12,),
                (1000,),
                (0.02,),
            )
            if not a.quick:
                rs, rcs, Ls, ks, extras = (
                    (0.04, 0.045, 0.05),
                    (0.0125, 0.02, 0.03),
                    (0.08, 0.12, 0.16),
                    (300, 1000, 3000),
                    (0.015, 0.025),
                )
            grid = [
                spring_kw(r, rc, L, k, e)
                for r, rc, L, k, e in itertools.product(rs, rcs, Ls, ks, extras)
            ]
            res = list(
                ex.map(
                    _sill_job,
                    [(kw, h, {}) for kw in grid for h in (0.005, 0.010)],
                    chunksize=2,
                )
            )
            from .sim_conditions import write_sidecar

            write_sidecar(
                out / "carpet-search.json",
                CarriageParams(**spring_kw(0.05, 0.03, 0.16, 1000, 0.025)),
                load_duck(),
                SERVO,
                {
                    "接近速度 [m/s]": list(SPEEDS),
                    "キャスターの予荷重 [N]（この調査）": F0,
                },
                "この調査は、キャスター 1 個の静荷重 5N（F0）で行った。掃引した配置は各行にある",
            )
            (out / "carpet-search.json").write_text(
                json.dumps(res, indent=1, ensure_ascii=False) + "\n"
            )
            print(f"search done {time.time() - t0:.0f}s", flush=True)
        if "final" in phases:
            cands = candidates()
            stat = list(ex.map(_static_job, list(cands.items())))
            jobs = []
            for name, kw in cands.items():
                for h in (0.005, 0.010, 0.015, 0.020):
                    jobs.append((name, "hard", h, kw, {}))
                for mu in (0.6, 1.2):
                    jobs.append((name, f"mu{mu}", 0.010, {**kw, "mu_wheel": mu}, {}))
                for ramp in (
                    0.010,
                    0.020,
                ):  # 縁の傾斜: 高さ 10mm に対し、水平 10mm（45°）・20mm（27°）
                    jobs.append(
                        (name, f"ramp{int(ramp * 1000)}", 0.010, kw, {"ramp": ramp})
                    )
                jobs.append((name, "soft", 0.010, kw, {"soft": True}))
            runs = list(
                ex.map(
                    _sill_job, [(kw, h, skw) for _, _, h, kw, skw in jobs], chunksize=2
                )
            )
            final = {
                "static": stat,
                "sill": [
                    {"name": n, "case": c, **r} for (n, c, *_), r in zip(jobs, runs)
                ],
            }
            (out / "carpet-final.json").write_text(
                json.dumps(final, indent=1, ensure_ascii=False) + "\n"
            )
            print(f"final done {time.time() - t0:.0f}s", flush=True)


if __name__ == "__main__":
    main()
