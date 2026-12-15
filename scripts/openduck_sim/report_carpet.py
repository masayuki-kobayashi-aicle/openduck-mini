"""carpet-final.json から、docs/wheel-sim.md に貼る表（Markdown）を出す。

使い方: .venv/bin/python scripts/openduck_sim/report_carpet.py docs/wheel-sim/carpet-final.json
"""

from __future__ import annotations

import json
import sys

SPEEDS = (0.06, 0.10, 0.13)


def _short(name: str) -> str:
    return name.split(":")[0].split(" (")[0]


def _f(x, n=0) -> str:
    return "—" if x is None else f"{x:.{n}f}"


def passes(ok: list[bool]) -> str:
    """接近速度 0.06 / 0.10 / 0.13 m/s での成否を ○× で。"""
    return "".join("○" if o else "×" for o in ok)


def table_static(static: list[dict]) -> str:
    rows = [
        "| 配置 | 重心→多角形の縁の最小余裕 [mm] | 前へ傾く坂 [°] | 後ろへ傾く坂 [°] | 横向きの坂 [°] | 重心高さ [mm] | 車輪と脚の隙間 [mm] |",
        "|---|---|---|---|---|---|---|",
    ]
    for s in static:
        rows.append(
            f"| {s['name']} | {_f(s['margin_min_mm'])} | {_f(s['sim_slope_nose_down_deg'], 1)}（机上 {_f(s['slope_nose_down_deg'], 1)}）"
            f" | {_f(s['sim_slope_nose_up_deg'], 1)}（机上 {_f(s['slope_nose_up_deg'], 1)}）"
            f" | {_f(s['sim_slope_side_deg'], 1)}（机上 {_f(s['slope_sideways_deg'], 1)}） | {_f(s['com_height_mm'])} | {_f(s['wheel_leg_gap_mm'], 1)} |"
        )
    return "\n".join(rows)


def table_sill(sill: list[dict]) -> str:
    names = list(dict.fromkeys(r["name"] for r in sill))
    rows = [
        "| 配置 | 5mm | 10mm | 15mm | 20mm | 10mm・μ0.6 | 10mm・μ1.2 | 10mm・傾斜 45° | 10mm・傾斜 27° | 10mm・柔らかい |",
        "|---|---|---|---|---|---|---|---|---|---|",
    ]
    for n in names:
        by = {
            (r["case"], round(r["h"] * 1000)): r["ok"] for r in sill if r["name"] == n
        }
        cells = [by[("hard", h)] for h in (5, 10, 15, 20)] + [
            by[(c, 10)] for c in ("mu0.6", "mu1.2", "ramp10", "ramp20", "soft")
        ]
        rows.append(f"| {n} | " + " | ".join(passes(c) for c in cells) + " |")
    return "\n".join(rows)


def table_accel(static: list[dict]) -> str:
    rows = [
        "| 配置 | 加速で前が浮く [g] | 急停止で後ろが浮く [g] | 机上（加速／停止）[g] |",
        "|---|---|---|---|",
    ]
    for s in static:
        rows.append(
            f"| {s['name']} | {_f(s['sim_tip_accel_g'], 2)} | {_f(s['sim_tip_brake_g'], 2)} | {_f(s['desk_accel_g'], 2)} ／ {_f(s['desk_brake_g'], 2)} |"
        )
    return "\n".join(rows)


def main() -> None:
    d = json.load(open(sys.argv[1]))
    print("### (a) 電源オフの静的安定\n\n" + table_static(d["static"]))
    print(
        "\n### (b) 段差の乗り越え（○× は接近速度 0.06 / 0.10 / 0.13 m/s の順）\n\n"
        + table_sill(d["sill"])
    )
    print("\n### (c) 加速・停止の限界\n\n" + table_accel(d["static"]))


if __name__ == "__main__":
    main()
