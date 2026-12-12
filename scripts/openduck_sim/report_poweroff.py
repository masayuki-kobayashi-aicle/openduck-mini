"""poweroff.json から、docs/wheel-sim.md に貼る表（Markdown）を出す。

使い方: .venv/bin/python scripts/openduck_sim/report_poweroff.py docs/wheel-sim/poweroff.json
"""

from __future__ import annotations

import json
import sys

TITLES = {
    "1": "(1) 巡航中に車輪のトルクが切れる",
    "2": "(2) 加速中・減速中に切れる",
    "3": "(3) 逆駆動の抵抗で急に止まる（抵抗の大きさは仮定）",
    "4": "(4) 旋回中に切れる",
    "5": "(5) 10mm の敷居の途中で切れる",
    "6": "(6) 脚のトルクが切れて、脚が垂れる",
    "7": "(7) 坂で切れる",
}
SUPPORT = {
    "wheel_l": "左車輪",
    "wheel_r": "右車輪",
    "caster0": "後キャスター",
    "caster1": "前キャスター",
}


def _lift(o: dict) -> str:
    return "なし" if not o["lifted"] else "・".join(SUPPORT[k] for k in o["lifted"])


def _row(o: dict) -> str:
    g = o["group"]
    if o["stopped"]:
        moved = f"{o['stop_dist_m']:.2f} m・{o['stop_time_s']:.1f} s"
    elif abs(o["moved_m"]) < 0.02 and o["v_peak"] < 0.05:
        moved = f"動かない（{o['moved_m'] * 1000:+.0f} mm）"
    else:
        moved = f"止まらない。{o['t_after_s']:.0f} s 後 {o['v_end']:.1f} m/s・{o['stop_dist_m']:.1f} m"
    if g == "7" and not o["stopped"] and o["moved_m"] < -0.02:
        moved += "（後ろ向きに転がり下る）"
    elif g == "7" and o["stopped"] and o["rolled_back"]:
        moved += f"、その後 {abs(o['back_m']):.1f} m 転がり戻る"
    if g == "5":
        moved = f"後ろへ {abs(o['back_m']) * 1000:.0f} mm 戻って床に降りる（車輪の高さ {o['wheel_z_end_mm']:+.1f} mm）"
    static = g in ("6", "7") and o["v_cut"] < 0.05
    accel = "—" if static else f"{o['a_peak_g']:.2f}"
    rise = f"{o['z_rise_mm']:.1f}" if o["z_rise_mm"] is not None else "—"
    return (
        f"| {o['label']} | {'**倒れる**' if o['tipped'] else '倒れない'} | {o['pitch_min']:+.1f} … {o['pitch_max']:+.1f} | {o['roll_max']:.1f} "
        f"| {o['v_cut']:.2f} | {moved} | {accel} | {_lift(o)} | {rise} |"
    )


def tables(rows: list[dict]) -> str:
    out = []
    head = (
        "| 場面 | 判定 | ピッチ [°]（前傾が −） | ロール [°] | 切った時の速さ [m/s] | 止まるまで | 最大減速 [g] | 浮いた支持（荷重ほぼ 0） | 機体の上下動 [mm] |\n"
        "|---|---|---|---|---|---|---|---|---|"
    )
    for g, title in TITLES.items():
        rs = [r for r in rows if r["group"] == g]
        out.append(f"#### {title}\n\n{head}\n" + "\n".join(_row(r) for r in rs))
    return "\n\n".join(out)


if __name__ == "__main__":
    print(tables(json.load(open(sys.argv[1]))))
