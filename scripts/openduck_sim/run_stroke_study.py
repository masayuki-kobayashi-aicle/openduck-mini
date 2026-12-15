"""キャスターのストローク 10mm・15mm の検討（BOM: バネ TRUSCO TSS-55200、k 1.000 N/mm、自由長 36mm。発注前の確認）。

組み付けたバネ（予荷重のスペーサー）の型（CarriageParams.caster_static_load）: 静止時、可動板は下端にいて、キャスターの荷重 = 予荷重。
上へストローク分だけ動き、上端に当たると硬いストッパ（底付き）。ダンパなし: 減衰はブッシュの摩擦（クーロン）だけ。
基準は変えない（acceptance.CRITERIA）。結果: stroke-study.json（条件つき）、stroke-study.md。

使い方: cd scripts && ../.venv/bin/python -m openduck_sim.run_stroke_study [--out ../docs/wheel-sim] [--jobs 8]
実機は動かさない。
"""

from __future__ import annotations

import argparse
import json
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

from . import poweroff as po
from .acceptance import CRITERIA, G, _grid, _rate, default_env, evaluate
from .scenarios import probe
from .sim_conditions import conditions, run_meta, to_json, to_markdown

K_STD = 1000.0  # TSS-55200（k 1.000 N/mm。製品ページ）
K_SOFT = 530.0  # TSS-55180（k 0.530 N/mm）
ALLOW_STD = 21.97  # TSS-55200 の許容荷重 [N]（オーナーの指示の値。製品ページは 22.0N）
ALLOW_SOFT = 11.4  # TSS-55180 の許容荷重 [N]（製品ページ）


def caster_kw(stroke_mm, load_n, friction_n, k=K_STD, damping=0.0, prot_mm=0.5) -> dict:
    """予荷重つきの型のキャスターの設定（CarriageParams に重ねる）。"""
    return dict(
        caster_spring=k,
        caster_static_load=float(load_n),
        caster_travel=stroke_mm / 1000,
        caster_friction=float(friction_n),
        caster_damping=float(damping),
        caster_preload=0.0,
        caster_protrusion=prot_mm / 1000,
    )


def configs() -> list[dict]:
    out = []
    for st in (10, 15, 35):
        for F in (5, 10):
            for fr in (0.5, 1.0, 2.0):
                out.append(
                    dict(
                        name=f"k1000 s{st} P{F} μf{fr}",
                        k=K_STD,
                        stroke=st,
                        load=F,
                        fric=fr,
                        damp=0.0,
                    )
                )
    for F in (5, 10):
        out.append(
            dict(
                name=f"k1000 s35 P{F} ダンパ30（旧）",
                k=K_STD,
                stroke=35,
                load=F,
                fric=0.0,
                damp=30.0,
            )
        )
    for fr in (0.5, 1.0, 2.0):
        out.append(
            dict(
                name=f"k530 s10 P5 μf{fr}",
                k=K_SOFT,
                stroke=10,
                load=5,
                fric=fr,
                damp=0.0,
            )
        )
    return out


def search_configs() -> list[dict]:
    """B1'・B2'（0.2 g）を直す探索: 下向きの余裕 d（下端での突き出し）を増やす。静荷重 5N = P' + k × d。上向きは 10mm 残す（全ストローク = 10 + d）。"""
    out = []
    for k, ds in ((K_STD, (0.5, 1, 2, 3, 4, 5)), (K_SOFT, (3, 5, 8))):
        for d in ds:
            out.append(
                dict(
                    name=f"k{k:g} 静荷重5N 下の余裕{d:g}mm 上10mm（P'={5 - k * d / 1000:.1f}N）",
                    k=k,
                    stroke=10 + d,
                    load=5,
                    fric=1.0,
                    damp=0.0,
                    prot=float(d),
                )
            )
    # 旧モデル相当（P'=0、d=5mm）の確認
    return out


def design_max_load(cfg: dict) -> float:
    """上端（底付き）でのバネの荷重 [N] = P' + k × 全ストローク。P' = 静荷重 − k × 突き出し。"""
    k, prot = cfg["k"], cfg.get("prot", 0.5) / 1000
    return (cfg["load"] - k * prot) + k * cfg["stroke"] / 1000


def run_config(cfg: dict, quick: bool = False) -> dict:
    ck = caster_kw(
        cfg["stroke"],
        cfg["load"],
        cfg["fric"],
        cfg["k"],
        cfg["damp"],
        cfg.get("prot", 0.5),
    )
    ck.update(cfg.get("p", {}))  # 車輪径・キャスター径など（探索用）
    env = default_env(caster=ck, preload_n=cfg["load"], **cfg.get("env", {}))
    c = CRITERIA
    res = {r.id: r for r in evaluate(env, groups=["C"])}
    # 10mm 前進・後退の、全格子（速度 3 × μ 3）の成功率と、底付き・縮みの最大
    grids = {}
    with po.use(env.p, env.duck):
        for h in (c.c1_h, c.c2_h):
            for d in (1, -1):
                g = _grid(env, h, d, c.c_speeds, c.c_mus)
                grids[f"{h * 1000:.0f}{'f' if d > 0 else 'b'}"] = {
                    "rate_all": _rate(g),
                    "qmax_mm": max(r.caster_q_max for r in g.values()) * 1000,
                    "bottomed": sum(r.caster_bottomed for r in g.values()),
                    "n": len(g),
                }
    lifts = {}
    for g_ in (0.2, 0.3):
        for dr in ("accel", "brake"):
            lifted, tipped = probe(env.p, env.duck, g_ * G, dr)
            lifts[f"{dr}{g_}"] = bool(lifted)
    from .scenarios import lift_threshold

    with po.use(env.p, env.duck):
        lim = {
            d: (lift_threshold(env.p, env.duck, d, "lift") or 0.0) / G
            for d in ("accel", "brake")
        }
    q10 = grids["10f"]["qmax_mm"]
    spring_max = (cfg["load"] - cfg["k"] * env.p.caster_protrusion) + cfg[
        "k"
    ] * q10 / 1000
    allow = ALLOW_SOFT if cfg["k"] == K_SOFT else ALLOW_STD
    design_max = design_max_load(cfg)
    return {
        **cfg,
        "verdict": {k: (res[k].ok) for k in res},
        "values": {k: res[k].value for k in res},
        "grids": grids,
        "lift": lifts,
        "lift_limit_g": lim,
        "spring_max_N_10mm": spring_max,
        "spring_design_max_N": design_max,
        "allow_N": allow,
    }


def mark(ok) -> str:
    return {True: "OK", False: "**NG**", None: "参考"}[ok]


def table(rows: list[dict]) -> str:
    L = [
        "| 構成 | C1 5mm | C2 10mm 前進 | 10mm 前進（全 9 通り） | 10mm 後退（全 9 通り） | C3 | C4 | C5 | 底付き（10mm 前進） | 縮み最大 [mm] | B1' | B2' | 浮き始め 加速/減速 [g] | 設計上のバネ最大 [N]／許容 |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in rows:
        v, g = r["verdict"], r["grids"]
        c4 = all(v[k] for k in v if k.startswith("C4"))
        c1 = v["C1-前進"] and v["C1-後退"]
        L.append(
            f"| {r['name']} | {mark(c1)} | {mark(v['C2'])} | {g['10f']['rate_all'] * 100:.0f}% | {g['10b']['rate_all'] * 100:.0f}% "
            f"| {mark(v['C3'])} | {mark(c4)} | {mark(v['C5'])} | {g['10f']['bottomed']}/{g['10f']['n']} | {g['10f']['qmax_mm']:.1f} "
            f"| {'浮く' if r['lift']['accel0.2'] else 'OK'} | {'浮く' if r['lift']['brake0.2'] else 'OK'} "
            f"| {r['lift_limit_g']['accel']:.2f} / {r['lift_limit_g']['brake']:.2f} "
            f"| {r['spring_design_max_N']:.1f}／{r['allow_N']:g}{'（**超過**）' if r['spring_design_max_N'] > r['allow_N'] else ''} |"
        )
    return "\n".join(L)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="../docs/wheel-sim")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument(
        "--rewrite", action="store_true", help="既存の結果から、条件と表を書き直す"
    )
    ap.add_argument(
        "--search", action="store_true", help="下向きの余裕の探索（B1'・B2' を直す）"
    )
    a = ap.parse_args()
    if a.search:
        with ProcessPoolExecutor(a.jobs) as ex:
            rows = list(ex.map(run_config, search_configs()))
        md = table(rows)
        (Path(a.out) / "stroke-study-search.json").write_text(
            json.dumps(rows, indent=1, ensure_ascii=False, default=float) + "\n"
        )
        (Path(a.out) / "stroke-study-search.md").write_text(
            "#### 下向きの余裕の探索（静荷重 5N）\n\n" + md + "\n"
        )
        print(md)
        return
    out = Path(a.out)
    if a.rewrite:  # 結果の行はそのままに、条件と表だけ書き直す
        rows = json.loads((out / "stroke-study.json").read_text())["rows"]
        for r in rows:
            r["spring_design_max_N"] = design_max_load(r)
        sp = out / "stroke-study-search.json"
        srows = json.loads(sp.read_text())
        for r in srows:
            r["spring_design_max_N"] = design_max_load(r)
        sp.write_text(
            json.dumps(srows, indent=1, ensure_ascii=False, default=float) + "\n"
        )
        (out / "stroke-study-search.md").write_text(
            "#### 下向きの余裕の探索（静荷重 5N）\n\n" + table(srows) + "\n"
        )
    else:
        with ProcessPoolExecutor(a.jobs) as ex:
            rows = list(ex.map(run_config, configs()))
    env = default_env(caster=caster_kw(10, 5, 1.0), preload_n=5)
    c = CRITERIA
    conds = conditions(
        env.p,
        env.duck,
        env.servo,
        sweeps={
            "ストローク [mm]": [10, 15, 35],
            "予荷重（静荷重）[N]": [5, 10],
            "ブッシュの摩擦（クーロン）[N]": [0.5, 1, 2],
            "バネ": "TSS-55200 k1000 N/m（主）、TSS-55180 k530 N/m（軟らかい側。ストローク 10mm、予荷重 5N）",
            "接近速度 [m/s]": list(c.c_speeds),
            "μ": list(c.c_mus),
        },
    )
    meta = run_meta()
    md = table(rows)
    (out / "stroke-study.json").write_text(
        json.dumps(
            {"conditions": to_json(conds, meta), "rows": rows},
            indent=1,
            ensure_ascii=False,
            default=float,
        )
        + "\n"
    )
    (out / "stroke-study.md").write_text(
        "#### ストロークの検討\n\n"
        + md
        + "\n\n#### シミュレーション条件\n\n"
        + to_markdown(conds, meta)
    )
    print(md)


if __name__ == "__main__":
    main()
