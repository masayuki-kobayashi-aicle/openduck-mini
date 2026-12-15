"""配置 D のバネの予荷重を振り、「0.3 g で浮かない（B1・B2）」と「10mm を越える（C2）」が両立する範囲があるかを調べる。

使い方: cd scripts && ../.venv/bin/python -m openduck_sim.run_preload_sweep [--out ../docs/wheel-sim] [--jobs 8]
基準は acceptance.CRITERIA のまま（結果に合わせて変えない）。結果: preload-sweep.json、preload-sweep.md（条件つき）。
実機は動かさない。
"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

from . import poweroff as po
from .acceptance import CRITERIA, default_env, evaluate
from .model import G
from .scenarios import lift_threshold
from .sim_conditions import conditions, run_meta, to_json, to_markdown

PRELOADS = (5.0, 5.5, 6.0, 6.5, 7.0, 7.5, 8.0, 9.0, 10.0)


def _one(f0: float) -> dict:
    env = default_env(preload_n=f0)
    rs = {r.id: r for r in evaluate(env, groups=["B12", "C"])}
    with po.use(env.p, env.duck):
        lim = [
            lift_threshold(env.p, env.duck, d, "lift") / G for d in ("accel", "brake")
        ]
    return {
        "preload_n": f0,
        "lift_limit_g": {"accel": lim[0], "brake": lim[1]},
        "ok": {
            k: r.ok
            for k, r in rs.items()
            if k in ("B1", "B2", "C1-前進", "C1-後退", "C2")
        },
        "rate": {
            k: r.data.get("rate")
            for k, r in rs.items()
            if k in ("C1-前進", "C1-後退", "C2")
        },
    }


def table(rows: list[dict]) -> str:
    out = [
        "| 予荷重 [N/個] | 浮く加速度 加速/減速 [g] | B1 | B2 | C1 前進 | C1 後退 | C2（10mm）成功率 | C2 |",
        "|---|---|---|---|---|---|---|---|",
    ]
    mark = lambda ok: "OK" if ok else "**NG**"
    for r in rows:
        ok, rate = r["ok"], r["rate"]
        out.append(
            f"| {r['preload_n']:g} | {r['lift_limit_g']['accel']:.2f} / {r['lift_limit_g']['brake']:.2f} "
            f"| {mark(ok['B1'])} | {mark(ok['B2'])} | {mark(ok['C1-前進'])}（{rate['C1-前進'] * 100:.0f}%） "
            f"| {mark(ok['C1-後退'])}（{rate['C1-後退'] * 100:.0f}%） | {rate['C2'] * 100:.0f}% | {mark(ok['C2'])} |"
        )
    both = [
        r["preload_n"]
        for r in rows
        if r["ok"]["B1"] and r["ok"]["B2"] and r["ok"]["C2"]
    ]
    out.append("")
    out.append(
        "B1・B2・C2 がすべて OK の予荷重: "
        + (
            "、".join(f"{x:g} N" for x in both)
            if both
            else "**なし**（この刻みでは、浮かないことと 10mm を越えることは両立しない）"
        )
    )
    return "\n".join(out)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="../docs/wheel-sim")
    ap.add_argument("--jobs", type=int, default=8)
    a = ap.parse_args()
    with ProcessPoolExecutor(a.jobs) as ex:
        rows = list(ex.map(_one, PRELOADS))
    env = default_env()
    c = CRITERIA
    conds = conditions(
        replace(env.p),
        env.duck,
        env.servo,
        sweeps={
            "予荷重 [N/個]": list(PRELOADS),
            "段差への接近速度": list(c.c_speeds),
            "車輪の摩擦係数 μ": list(c.c_mus),
        },
    )
    meta = run_meta()
    md = table(rows)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "preload-sweep.json").write_text(
        json.dumps(
            {"conditions": to_json(conds, meta), "rows": rows},
            indent=1,
            ensure_ascii=False,
        )
        + "\n"
    )
    (out / "preload-sweep.md").write_text(
        "#### 予荷重の掃引（他の条件は下の表。予荷重の行だけが振った値）\n\n"
        + md
        + "\n\n#### シミュレーション条件\n\n"
        + to_markdown(conds, meta)
    )
    print(md)


if __name__ == "__main__":
    main()
