"""配置 D の受け入れケースを全部走らせ、値・基準・OK/NG を Markdown の表と JSON に書き出す。

使い方:
    cd scripts && ../.venv/bin/python -m openduck_sim.run_acceptance [--out ../docs/wheel-sim] [--jobs 8] [--quick] [--no-sensitivity]
結果: acceptance.json（全ケース・基準値・感度）、acceptance-tables.md（表）。基準値は acceptance.Criteria の 1 か所。
実機は動かさない。
"""

from __future__ import annotations

import argparse
import json
from dataclasses import asdict
from pathlib import Path

from .sim_conditions import conditions, run_meta, to_json, to_markdown
from .acceptance import (
    CRITERIA,
    DETAIL,
    CaseResult,
    d1_distance_sensitivity,
    default_env,
    evaluate,
    sensitivity,
)

SECTIONS = {
    "A": "A 電源オフの静止",
    "B": "B 通常走行",
    "C": "C 段差・カーペット",
    "D": "D トルクオフ",
    "E": "E モデルの妥当性",
}


def overall(results: list[CaseResult]) -> dict:
    """全体の合否（オーナーの規則）: A・B・D がすべて OK なら採用。C は C1・C2 が OK なら「10mm まで」が目標。"""

    def grp(g, pre=None):
        rs = [r for r in results if r.id.startswith(g) and r.ok is not None]
        return rs, all(r.ok for r in rs)

    out = {}
    base = [
        r for r in results if not r.id.endswith("'")
    ]  # B1'・B2' は追加ケース（運用上限 0.2 g）
    results_all, results = results, base
    for g in "ABD":
        rs, ok = grp(g)
        out[g] = {"ok": ok, "ng": [r.id for r in rs if not r.ok]}
    c12 = [r for r in results if r.id.startswith(("C1", "C2")) and r.ok is not None]
    out["C"] = {
        "ok": all(r.ok for r in c12),
        "ng": [r.id for r in results if r.id.startswith("C") and r.ok is False],
    }
    out["E"] = {
        "ok": all(r.ok for r in results if r.id.startswith("E1") and r.ok is not None),
        "ng": [r.id for r in results if r.id.startswith("E1") and r.ok is False],
    }
    out["adopt"] = out["A"]["ok"] and out["B"]["ok"] and out["D"]["ok"]
    # 暫定決定（予荷重 5N・運用 0.2 g 以下）: B1・B2（0.3 g）の NG を許容し、B1'・B2'（0.2 g）で見る
    bop = [
        r
        for r in results_all
        if r.id in ("B1'", "B2'", "B3", "B4") and r.ok is not None
    ]
    out["B_op"] = {"ok": all(r.ok for r in bop), "ng": [r.id for r in bop if not r.ok]}
    out["adopt_op"] = out["A"]["ok"] and out["B_op"]["ok"] and out["D"]["ok"]
    return out


def tables(
    results: list[CaseResult],
    sens: dict | None,
    summary: dict,
    d1: list[dict] | None = None,
) -> str:
    out = []
    for g, title in SECTIONS.items():
        rs = [r for r in results if r.id.startswith(g)]
        if not rs:
            continue
        out.append(
            f"#### {title}\n\n| ID | ケース | 結果 | 基準 | 判定 |\n|---|---|---|---|---|"
        )
        for r in rs:
            note = f"<br>{r.note}" if r.note else ""
            mark = {"OK": "OK", "NG": "**NG**", "参考": "参考"}[r.verdict()]
            out.append(
                f"| {r.id} | {r.name} | {r.value}{note} | {r.criterion} | {mark} |"
            )
        out.append("")
    if sens is not None:
        out.append("#### E2 仮定値の感度（A〜D の OK/NG が変わるか）\n")
        flips = sens["flips"]
        if flips:
            out.append("| 変わるケース | 変える摂動 |\n|---|---|")
            for cid, ps in sorted(flips.items()):
                out.append(f"| {cid} | {'、'.join(ps)} |")
        else:
            out.append("OK/NG が変わるケースはなかった。")
        out.append(
            f"\n振った条件（{len(sens['variants'])} 通り）: "
            + "、".join(sens["variants"])
        )
        out.append("")
    if d1:
        out.append(
            "#### D1 止まるまでの距離の感度（記録のみ。仮定の転がり抵抗とロータ慣性を振る）\n"
        )
        out.append(
            f"| 転がり抵抗の係数 | ロータ慣性 | 0.3 m/s から [m] | {d1[0]['vmax']:.2f} m/s から [m] |\n|---|---|---|---|"
        )
        for r in d1:
            out.append(
                f"| {r['c_rr']} | {r['rotor']} | {r['dist_0p3']:.2f} | {r['dist_vmax']:.2f} |"
            )
        out.append("")
    out.append("#### 全体の合否\n")
    for g, label in (
        ("A", "A 電源オフの静止"),
        ("B", "B 通常走行"),
        ("D", "D トルクオフ"),
    ):
        s = summary[g]
        out.append(
            f"- {label}: {'OK' if s['ok'] else '**NG**（' + '、'.join(s['ng']) + '）'}"
        )
    out.append(
        f"- C 段差（C1・C2）: {'OK（「10mm まで」を設計目標にする）' if summary['C']['ok'] else '**NG**（目標を下げる）'}。NG の項目: {'、'.join(summary['C']['ng']) or 'なし'}"
    )
    out.append(
        f"- E1 机上との一致: {'OK' if summary['E']['ok'] else '**NG**（' + '、'.join(summary['E']['ng']) + '）'}"
    )
    out.append(
        f"- B 通常走行（暫定: B1・B2 を許容し、運用 0.2 g 以下の B1'・B2' で見る）: {'OK' if summary['B_op']['ok'] else '**NG**（' + '、'.join(summary['B_op']['ng']) + '）'}"
    )
    out.append(
        f"- **A・B・D の判定: {'すべて OK → 配置 D を採用して BOM へ' if summary['adopt'] else 'NG あり → 配置 D は、そのままでは採用できない'}**"
    )
    return "\n".join(out)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="../docs/wheel-sim")
    ap.add_argument("--jobs", type=int, default=8)
    ap.add_argument(
        "--quick", action="store_true", help="軽量なスモーク版（感度は走らせない）"
    )
    ap.add_argument("--no-sensitivity", action="store_true")
    ap.add_argument(
        "--preload",
        type=float,
        default=None,
        help="予荷重 [N]（既定: 現行の D_PRELOAD_N）",
    )
    ap.add_argument(
        "--shape", default="box", choices=("box", "hull"), help="機体の衝突形状"
    )
    ap.add_argument(
        "--stroke", type=float, help="予荷重つきの型: ストローク [mm]（全可動量）"
    )
    ap.add_argument("--friction", type=float, default=1.0, help="ブッシュの摩擦 [N]")
    ap.add_argument(
        "--prot", type=float, default=0.5, help="下端での突き出し（下向きの余裕）[mm]"
    )
    ap.add_argument("--k", type=float, default=1000.0, help="バネ定数 [N/m]")
    ap.add_argument(
        "--suffix",
        default="",
        help="出力ファイル名の後ろ（例: -preload5N。旧条件の結果用）",
    )
    a = ap.parse_args()
    caster = None
    if a.stroke:
        from .run_stroke_study import caster_kw

        caster = caster_kw(a.stroke, a.preload or 5.0, a.friction, a.k, 0.0, a.prot)
    env = default_env(quick=a.quick, preload_n=a.preload, shape=a.shape, caster=caster)
    c = CRITERIA
    conds = conditions(
        env.p,
        env.duck,
        env.servo,
        sweeps={
            "段差への接近速度": list(c.c_speeds),
            "車輪の摩擦係数 μ": list(c.c_mus),
            "段差の高さ（C1・C2・C4）": [c.c1_h, c.c2_h, *c.c4_heights],
            "坂の傾き": list(c.a2_slopes),
            "感度（E2）の摂動幅": {
                "機体質量": c.e2_mass,
                "重心 [m]": c.e2_com_m,
                "バネ": c.e2_spring,
                "回転数": c.e2_rpm,
                "台車質量": c.e2_cart_mass,
            },
        },
    )
    meta = run_meta()
    results = evaluate(env)
    sens = None if (a.quick or a.no_sensitivity) else sensitivity(env, results, a.jobs)
    d1 = None if a.quick else d1_distance_sensitivity(env)
    summary = overall(results)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / f"acceptance{a.suffix}.json").write_text(
        json.dumps(
            {
                "conditions": to_json(conds, meta),
                "criteria": asdict(CRITERIA),
                "basis": DETAIL,
                "quick": a.quick,
                "results": [dict(asdict(r), verdict=r.verdict()) for r in results],
                "summary": summary,
                "sensitivity": sens,
                "d1_distance": d1,
            },
            indent=1,
            ensure_ascii=False,
            default=str,
        )
        + "\n"
    )
    md = tables(results, sens, summary, d1)
    cmd = to_markdown(conds, meta)
    (out / f"acceptance-tables{a.suffix}.md").write_text(
        "#### シミュレーション条件（この結果を出したときの条件）\n\n"
        + cmd
        + "\n"
        + md
        + "\n"
    )
    print(md)


if __name__ == "__main__":
    main()
