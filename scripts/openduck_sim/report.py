"""run_wheel_sim.py が書いた JSON から、Markdown の表を作る。

使い方: .venv/bin/python scripts/openduck_sim/report.py docs/wheel-sim/results.json > docs/wheel-sim/tables.md
"""

from __future__ import annotations

import json
import sys
from collections import defaultdict
from pathlib import Path


def _g(v) -> str:
    return "—" if v is None else f"{v:.2f}"


def mark(passed: int, of: int) -> str:
    return "○" if passed == of else ("×" if passed == 0 else f"△({passed}/{of})")


def tip_table(d: dict) -> str:
    rows = [
        "| 配置 | 重心 c [mm] | 車輪 r [mm] | 重心高さ h [mm] | 机上 加速 | 机上 減速 | 机上 内接円 r/h | sim 倒れ 加速 | sim 倒れ 減速 | sim 最初の浮き 加速 | sim 最初の浮き 減速 |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for t in d["tip"]:
        rows.append(
            f"| {t['layout']} | {t['c'] * 1000:+.0f} | {t['r'] * 1000:.0f} | {t['com_height_m'] * 1000:.0f} | "
            f"{_g(t['a_accel_tip_g'])} | {_g(t['a_brake_tip_g'])} | {_g(t['a_incircle_g'])} | "
            f"{_g(t['sim_tip_accel_g'])} | {_g(t['sim_tip_brake_g'])} | {_g(t['sim_lift_accel_g'])} | {_g(t['sim_lift_brake_g'])} |"
        )
    return "\n".join(rows)


def drive_table(d: dict) -> str:
    rows = [
        "| サーボ | 車輪 r [mm] | 最高速 [m/s] | 起動 0.15s の加速 [m/s²] | 全開で止める減速 [m/s²] | 巡航の車輪トルク [N·m] | ピーク電流（仮定 I_stall 比例）[A] | 最大ピッチ [°] | 牽引限界 | その場旋回の最高 [rad/s] | 旋回のピークトルク [N·m] |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for x in d["drive"]:
        a, s = x["drive"], x["spin"]
        rows.append(
            f"| {x['servo']} | {x['r'] * 1000:.0f} | {a['top_speed']:.2f} | {a['accel_0_15']:.2f} | {a['brake_decel']:.1f} | "
            f"{a['cruise_torque']:.3f} | {a['peak_current']:.1f} | {a['max_pitch_deg']:.1f} | {'あり' if a['traction_limited'] else 'なし'} | "
            f"{s['yaw_rate_max']:.1f}（指令 {s['yaw_rate_cmd']:.1f}） | {s['peak_torque']:.2f} |"
        )
    return "\n".join(rows)


def sill_table(d: dict) -> str:
    """配置 × 車輪 r × キャスター rc × サーボ × μ の行、敷居の高さの列。各セルは 前進/後退 の成功（3 つの接近速度のうち）。"""
    by = defaultdict(dict)
    for s in d["sill"]:
        if (
            s["mu"] == 0.8 and abs(s["rc"] - 0.0125) < 1e-9
        ):  # 基準ケースだけ（全件は JSON）
            by[(s["mu"], s["layout"], s["r"], s["rc"], s["servo"])][s["h"]] = s
    hs = sorted({s["h"] for s in d["sill"]})
    rows = [
        "| μ | 配置 | 車輪 r [mm] | キャスター rc [mm] | サーボ | "
        + " | ".join(f"{h * 1000:.0f}mm 前進/後退" for h in hs)
        + " |",
        "|---|---|---|---|---|" + "---|" * len(hs),
    ]
    for (mu, layout, r, rc, sv), cells in sorted(by.items()):
        rows.append(
            f"| {mu} | {layout} | {r * 1000:.0f} | {rc * 1000:.1f} | {sv} | "
            + " | ".join(
                f"{mark(cells[h]['fwd']['passed'], cells[h]['fwd']['of'])} / {mark(cells[h]['back']['passed'], cells[h]['back']['of'])}"
                for h in hs
            )
            + " |"
        )
    return "\n".join(rows)


def _lead_class(layout: str, direction: str) -> str:
    """進む向きの先頭が、車輪か、キャスターか。S2（前後にキャスター）は、常にキャスターが先頭。"""
    if layout.startswith("S2"):
        return "S2"
    if layout.startswith("R2"):
        return "R2"
    caster_rear = layout.startswith("R1")
    if direction == "fwd":
        return "wheel" if caster_rear else "caster"
    return "caster" if caster_rear else "wheel"


def sill_summary(d: dict) -> str:
    """μ × 車輪 r × キャスター rc × 敷居の高さ ごとの成功率（全サーボ）。先頭が車輪／キャスター／S2 で分ける。"""
    by = defaultdict(lambda: [0, 0])
    for s in d["sill"]:
        for k in ("fwd", "back"):
            key = (s["mu"], s["r"], s["rc"], _lead_class(s["layout"], k))
            for h in (s["h"],):
                by[key + (h,)][0] += s[k]["passed"]
                by[key + (h,)][1] += s[k]["of"]
    hs = sorted({s["h"] for s in d["sill"]})
    rows = [
        "| μ | 車輪 r [mm] | キャスター rc [mm] | 先頭 | "
        + " | ".join(f"{h * 1000:.0f}mm" for h in hs)
        + " |",
        "|---|---|---|---|" + "---|" * len(hs),
    ]
    names = {
        "wheel": "車輪が先頭（1 個キャスターで、キャスターが後ろ向きの側）",
        "caster": "キャスターが先頭（1 個）",
        "S2": "S2（前後にバネ式キャスター）",
        "R2": "R2（前後に剛結合キャスター）",
    }
    for mu, r, rc, cls in sorted({k[:4] for k in by}):
        cells = []
        for h in hs:
            v = by.get((mu, r, rc, cls, h))
            cells.append("—" if not v else f"{100 * v[0] / v[1]:.0f}%")
        rows.append(
            f"| {mu} | {r * 1000:.0f} | {rc * 1000:.1f} | {names[cls]} | "
            + " | ".join(cells)
            + " |"
        )
    return "\n".join(rows)


def analytic_table(d: dict) -> str:
    rows = [
        "| 車輪 r [mm] | "
        + " | ".join(f"μ={mu}" for mu in sorted({s["mu"] for s in d["sill"]}))
        + " |",
        "|---|" + "---|" * len({s["mu"] for s in d["sill"]}),
    ]
    for r in sorted({s["r"] for s in d["sill"]}):
        cells = []
        for mu in sorted({s["mu"] for s in d["sill"]}):
            cells.append(
                f"{[s['desk_max_h'] for s in d['sill'] if s['r'] == r and s['mu'] == mu][0] * 1000:.1f} mm"
            )
        rows.append(f"| {r * 1000:.0f} | " + " | ".join(cells) + " |")
    return "\n".join(rows)


def clearance_table(d: dict) -> str:
    seen, rows = set(), [
        "| 配置 | 車輪 r [mm] | 重心 c [mm] | 脚の最下点の床からの高さ [mm] | 脚の先（後端）の軸からの位置 [mm] | 車輪と脚の外形箱の y の隙間 [mm] | デッキ端と脚の y の隙間 [mm] | 後ろの支えを軸に機首を上げて脚が床に着く角度 [°] |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for t in d["tip"]:
        key = (t["layout"], t["c"], t["r"])
        if key in seen:
            continue
        seen.add(key)
        rows.append(
            f"| {t['layout']} | {t['r'] * 1000:.0f} | {t['c'] * 1000:+.0f} | {t['clr_leg_lowest_above_floor_m'] * 1000:.0f} | {t['clr_leg_rear_tip_x_from_axle_m'] * 1000:.0f} | "
            f"{t['clr_wheel_to_leg_y_gap_m'] * 1000:.1f} | {t['clr_deck_edge_to_leg_y_gap_m'] * 1000:.1f} | "
            + (
                f"{t['clr_tilt_to_leg_touch_deg']:.0f}"
                if t["clr_tilt_to_leg_touch_deg"] is not None
                else "60 超"
            )
            + " |"
        )
    return "\n".join(rows)


def main(path: str) -> None:
    d = json.loads(Path(path).read_text())
    print("<!-- run_wheel_sim.py と report.py が生成した表。手で直さない。 -->\n")
    print("## A. 加減速で倒れる限界（a/g。大きいほど安定）\n")
    print(
        "机上 = `a/g = d/h`（向きごとの辺までの距離。内接円は Issue #22 の r/h）。sim = 理想モータ（牽引・トルクに制限なし）で加減速を与え、二分法で求めた値。"
        "「倒れ」は荷重の中心が接地点の端に着いたとき、「最初の浮き」は、どれかの支えの荷重が体重の 1% を下回ったとき。\n"
    )
    print(tip_table(d), "\n")
    print("## B. サーボ別の、直進の全開加速・停止・その場旋回（配置 S2、c=0）\n")
    print(drive_table(d), "\n")
    print("## C. 敷居（幅 60mm）の乗り越え\n")
    print(
        "各セルは「前進 / 後退」。接近速度 3 通り（0.06・0.10・0.13 m/s、サーボの最高速の 95% で頭打ち）のうち、成功した数。○=3/3、×=0/3。\n"
    )
    print(
        "### C-0. 机上: 摩擦だけで、駆動輪が段差の角を登れる最大の高さ `h ≤ r(1 − 1/√(1+μ²))`（他の部品が押す分は含まない）\n"
    )
    print(analytic_table(d), "\n")
    print(
        "### C-1. μ × 車輪 r × キャスター rc × 敷居の高さ（全サーボの成功率。接近速度 3 通り × 配置ごとの両方向）\n"
    )
    print(sill_summary(d), "\n")
    print("### C-2. 内訳（基準ケース: μ=0.8、キャスター rc=12.5mm。全件は JSON）\n")
    print(sill_table(d), "\n")
    print("## D. 脚の隙間（外形箱。実形状より大きめ）\n")
    print(clearance_table(d), "\n")


if __name__ == "__main__":
    main(sys.argv[1])
