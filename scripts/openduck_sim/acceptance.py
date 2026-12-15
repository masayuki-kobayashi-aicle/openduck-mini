"""配置 D の受け入れケースと合否基準（オーナー承認済み）。基準値は Criteria の 1 か所だけ。

ケース: A 電源オフの静止 / B 通常走行 / C 段差・カーペット / D トルクオフ / E モデルの妥当性と感度。
基準の数値は、オーナーが了承した提案で、出典はない（仮定）。結果に合わせて変えない。NG は NG と報告する。
実機は動かさない（MuJoCo の中だけ）。判定の詳細は docs/wheel-sim-acceptance.md。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import Callable

from . import poweroff as po
from .desk import desk_limits, static_stability
from .model import G, CarriageParams, Duck, load_duck
from .run_carpet_study import spring_kw
from .scenarios import (
    Sim,
    cross_sill,
    lift_threshold,
    probe,
    slope_threshold,
    spin_in_place,
    tips_on_slope,
)
from .servo import CANDIDATES, Servo


@dataclass(frozen=True)
class Criteria:
    """合否基準。すべて、オーナーが了承した提案値（出典なし）。変更はオーナーの判断。"""

    # 定義
    tip_deg: float = (
        20.0  # 転倒: ピッチかロールがこの角を超える（または、静止時に重心が支持多角形の外）
    )
    lift_frac: float = (
        0.01  # 浮き: 支持点の荷重が体重のこの割合を下回る（浮きだけなら転倒ではない）
    )
    # A 電源オフの静止
    a1_margin_mm: float = 50.0
    a2_slopes: tuple = (5.0, 10.0, 15.0)
    a2_must_not_tip_to_deg: float = 10.0  # この角まで転倒なし（15° は参考）
    a2_still_m: float = 0.05  # 「動かない」: 4 s 後の移動量がこれ以下 [m]
    a3_leg_lift_mm: float = 10.0
    # B 通常走行
    b1_accel_g: float = 0.3
    b2_brake_g: float = 0.3
    b_op_g: float = (
        0.2  # 運用の加減速の上限（B1'・B2'。オーナーの暫定決定 2026-12-12: 予荷重 5N のまま 0.2 g 以下）
    )
    b3_spin_rad_s: float = 2.0
    b3_torque_frac: float = 0.5  # 停動トルクに対する割合
    b4_speed: float = 0.3
    b4_radius: float = 0.5
    b4_lat_frac: float = 0.5  # 横の転倒限界に対する割合
    # C 段差・カーペット
    c_speeds: tuple = (0.06, 0.10, 0.13)  # 接近速度 [m/s]
    c_mus: tuple = (0.6, 0.8, 1.2)
    c1_h: float = 0.005
    c1_rate: float = 0.9
    c2_h: float = 0.010
    c2_rate: float = 0.9
    c2_min_speed: float = 0.10
    c2_min_mu: float = 0.8
    c4_heights: tuple = (0.015, 0.020)
    c5_yaw_deg: float = 30.0
    # E モデルの妥当性と感度
    e1_tol: float = 0.30
    e2_mass: float = 0.20  # 機体質量 ±
    e2_com_m: float = 0.020  # 重心位置 ± [m]
    e2_mus: tuple = (0.6, 1.2)
    e2_spring: float = 0.50  # バネ ±
    e2_rpm: float = 0.30  # サーボ回転数 ±
    e2_cart_mass: float = 0.30  # 台車質量 ±


CRITERIA = Criteria()
DETAIL = {  # 数字の確度。基準値・仮定は出典なし。サーボのトルクと機体の質量は出典あり。
    "出典あり": "機体の質量・重心・慣性（上流 robot.xml v2）、サーボのトルクとギア比（オーナーの候補表）、脚の姿勢（オーナーの指定）",
    "仮定": "合否基準の数値、台車の部品質量・摩擦係数・バネ、サーボの回転数、ロータ慣性、転がり抵抗、逆駆動の抵抗、脚の関節摩擦、股関節の位置",
}


@dataclass
class Env:
    p: CarriageParams
    duck: Duck
    servo: Servo
    crit: Criteria = CRITERIA
    quick: bool = False


@dataclass
class CaseResult:
    id: str
    name: str
    ok: bool | None  # None: 参考（判定なし）
    value: str
    criterion: str
    note: str = ""
    data: dict = field(default_factory=dict)

    def verdict(self) -> str:
        return {True: "OK", False: "NG", None: "参考"}[self.ok]


def default_env(
    quick: bool = False,
    servo: Servo | None = None,
    preload_n: float | None = None,
    shape: str = "box",
    caster: dict | None = None,
) -> Env:
    """preload_n=None は、現行の予荷重（sim_conditions.D_PRELOAD_N、暫定 5N）。shape は機体の衝突形状（box / hull）。"""
    p = replace(po.layout_d(preload_n), duck_shape=shape, **(caster or {}))
    return Env(p, load_duck(), servo or po.SERVO, CRITERIA, quick)


def _vmax(env: Env) -> float:
    return env.servo.top_speed(env.p.wheel_r) * 0.95


# ---- A 電源オフの静止 ------------------------------------------------------------------


def case_a1(env: Env) -> list[CaseResult]:
    s = static_stability(env.p, env.duck)
    m = s["margin_min_mm"]
    c = env.crit
    return [
        CaseResult(
            "A1",
            "平地で静止: 重心の余裕",
            m >= c.a1_margin_mm,
            f"{m:.0f} mm",
            f"≥ {c.a1_margin_mm:.0f} mm",
            "重心の真下の点から、支持多角形の縁までの最短距離（机上）",
            {"margin_mm": m},
        )
    ]


def case_a2(env: Env) -> list[CaseResult]:
    """傾斜（前向き・後ろ向き・横向き）。転倒は、車輪を止めた状態の限界角（二分法）。動くかは、電源オフで放置して見る。"""
    c = env.crit
    out = []
    dirs = {
        "nose_down": ("前向き（機首が下り）", "down"),
        "nose_up": ("後ろ向き（機首が上り）", "up"),
        "side": ("横向き", "side"),
    }
    for key, (label, facing) in dirs.items():
        if env.quick:
            tips = {
                a: tips_on_slope(env.p, env.duck, a, key, tip_deg=c.tip_deg)
                for a in (5.0, c.a2_must_not_tip_to_deg)
            }
            thr = None
        else:
            thr = slope_threshold(env.p, env.duck, key, tip_deg=c.tip_deg)
            tips = {a: thr <= a for a in c.a2_slopes}
        ok_tip = not any(tips[a] for a in tips if a <= c.a2_must_not_tip_to_deg)
        val = (
            f"倒れ始め {thr:.1f}°"
            if thr is not None
            else f"{c.a2_must_not_tip_to_deg:g}° まで"
            + ("転倒なし" if ok_tip else "転倒")
        )
        extra = (
            "" if thr is None else f"（15° は{'転倒' if tips[15.0] else '転倒なし'}）"
        )
        out.append(
            CaseResult(
                f"A2-転倒-{key}",
                f"傾斜 {label}: 転倒",
                ok_tip,
                val + extra,
                f"{c.a2_must_not_tip_to_deg:g}° まで転倒なし（{c.tip_deg:g}° 超で転倒）",
                "",
                {"threshold_deg": thr},
            )
        )
        moves = {}
        for a in c.a2_slopes if not env.quick else (c.a2_must_not_tip_to_deg,):
            r = po.slope_cut(a, facing, servo=env.servo).run().outcome()
            moves[a] = r["stop_dist_m"]
        worst = max(moves.values())
        still = all(
            v <= c.a2_still_m for a, v in moves.items() if a <= c.a2_must_not_tip_to_deg
        )
        txt = "・".join(f"{a:g}° で {v:.2f} m" for a, v in moves.items())
        out.append(
            CaseResult(
                f"A2-動き-{key}",
                f"傾斜 {label}: 電源オフで動かないか（4 s）",
                still,
                txt,
                f"{c.a2_must_not_tip_to_deg:g}° まで、移動 ≤ {c.a2_still_m * 100:.0f} cm",
                (
                    "NG なら、車輪の機械的なブレーキ（またはセルフロックする減速機）が要る"
                    if not still
                    else ""
                ),
                {"moves_m": moves},
            )
        )
    return out


def case_a3(env: Env) -> list[CaseResult]:
    o = po.legs_droop(0.0).run().outcome()
    c = env.crit
    rise = o["z_rise_mm"]
    ok = (not o["tipped"]) and rise <= c.a3_leg_lift_mm
    return [
        CaseResult(
            "A3",
            "脚のトルクが切れて垂れる（関節摩擦なし）",
            ok,
            f"転倒 {'あり' if o['tipped'] else 'なし'}・持ち上がり {rise:.1f} mm・ピッチ {o['pitch_min']:+.1f}°",
            f"転倒なし、持ち上がり ≤ {c.a3_leg_lift_mm:.0f} mm",
            "脚は股関節だけ動く剛体（ひざ・足首は固定）。股関節の位置は仮定",
            {"outcome": _slim(o)},
        )
    ]


# ---- B 通常走行 ------------------------------------------------------------------------


def case_b12(env: Env) -> list[CaseResult]:
    c = env.crit
    out = []
    for cid, name, direction, g in (
        ("B1", "加速（0.3 m/s まで）", "accel", c.b1_accel_g),
        ("B2", "減速・停止", "brake", c.b2_brake_g),
        ("B1'", "加速（運用上限 0.2 g）", "accel", c.b_op_g),
        ("B2'", "減速・停止（運用上限 0.2 g）", "brake", c.b_op_g),
    ):
        lifted, tipped = probe(env.p, env.duck, g * G, direction)
        lim = None if env.quick else lift_threshold(env.p, env.duck, direction, "tip")
        ratio = (
            f"（転倒限界 {lim / G:.2f} g の {g / (lim / G) * 100:.0f}%）" if lim else ""
        )
        out.append(
            CaseResult(
                cid,
                f"{name}: 運用 {g:g} g で浮きなし",
                (not lifted) and (not tipped),
                f"{g:g} g で浮き{'あり' if lifted else 'なし'}・転倒{'あり' if tipped else 'なし'}{ratio}",
                f"{g:g} g で浮きなし",
                "理想モータ（トルク・牽引に制限なし）で、接地の幾何だけを見る",
                {"tip_limit_g": lim and lim / G},
            )
        )
    return out


def case_b3(env: Env) -> list[CaseResult]:
    c = env.crit
    r = spin_in_place(env.p, env.duck, env.servo, c.b3_spin_rad_s)
    frac = r.peak_torque / env.servo.stall_nm
    tilt = r.max_roll_deg
    ok = (
        tilt <= c.tip_deg
        and frac <= c.b3_torque_frac
        and r.yaw_rate_max >= 0.9 * c.b3_spin_rad_s
    )
    return [
        CaseResult(
            "B3",
            f"その場旋回 {c.b3_spin_rad_s:g} rad/s",
            ok,
            f"ロール {tilt:.1f}°・ピーク {r.peak_torque:.2f} N·m（停動の {frac * 100:.0f}%）・旋回 {r.yaw_rate_max:.2f} rad/s",
            f"転倒なし、車輪トルク ≤ 停動の {c.b3_torque_frac * 100:.0f}%",
            f"サーボ {env.servo.name}（回転数は仮定）",
            {},
        )
    ]


def case_b4(env: Env) -> list[CaseResult]:
    c = env.crit
    sim = po._mk(env.p, env.servo)
    b, r = env.p.track / 2, env.p.wheel_r
    om = c.b4_speed / c.b4_radius
    roll = 0.0
    dt = sim.m.opt.timestep
    lat = []
    for k in range(int(4.0 / dt)):
        t = (k + 1) * dt
        k_ = min(1.0, t / 0.8)
        sim.step((c.b4_speed - om * b) * k_ / r, (c.b4_speed + om * b) * k_ / r)
        if k % 20 == 0:
            roll = max(roll, abs(sim.roll_rel))
            if t > 2.0:
                lat.append(po.speed(sim) * abs(sim.yaw_rate))
    a_lat = sum(lat) / len(lat) / G
    thr = slope_threshold(env.p, env.duck, "side", tip_deg=c.tip_deg)
    a_lim = math.tan(
        math.radians(thr)
    )  # 横向きの坂の限界角から、横の転倒限界（準静的）
    ok = roll <= c.tip_deg and a_lat <= c.b4_lat_frac * a_lim
    return [
        CaseResult(
            "B4",
            f"緩い旋回走行（{c.b4_speed:g} m/s、半径 {c.b4_radius:g} m）",
            ok,
            f"ロール {roll:.1f}°・横加速度 {a_lat:.3f} g（横の転倒限界 {a_lim:.2f} g の {a_lat / a_lim * 100:.0f}%）",
            f"転倒なし、横加速度 ≤ 限界の {c.b4_lat_frac * 100:.0f}%",
            "横の転倒限界は、横向きの坂の限界角 θ から tanθ（準静的）",
            {"a_lim_g": a_lim},
        )
    ]


# ---- C 段差・カーペット ----------------------------------------------------------------


def _sill(
    env: Env, h: float, direction: int, v: float, mu: float | None, yaw: float = 0.0
):
    p = env.p if mu is None else replace(env.p, mu_wheel=mu)
    top = env.servo.top_speed(p.wheel_r) * 0.95
    return cross_sill(
        p, env.duck, env.servo, h, direction, speed=min(v, top), yaw_deg=yaw
    )


def _grid(env: Env, h: float, direction: int, speeds, mus):
    res = {}
    for mu in mus:
        for v in speeds:
            res[(mu, v)] = _sill(env, h, direction, v, mu)
    return res


def _rate(res: dict, keys=None) -> float:
    ks = list(res) if keys is None else keys
    return sum(res[k].passed for k in ks) / len(ks)


def _grid_txt(res: dict) -> str:
    return " ".join(
        f"μ{mu:g}:"
        + "".join("○" if res[(mu, v)].passed else "×" for (m2, v) in res if m2 == mu)
        for mu in dict.fromkeys(m for m, _ in res)
    )


def case_c(env: Env) -> list[CaseResult]:
    c = env.crit
    sp = c.c_speeds if not env.quick else (0.10,)
    mus = c.c_mus if not env.quick else (0.8,)
    out = []
    # C1: 5mm 前進・後退
    for d, nm in ((1, "前進"), (-1, "後退")):
        g = _grid(env, c.c1_h, d, sp, mus)
        rate = _rate(g)
        out.append(
            CaseResult(
                f"C1-{nm}",
                f"5mm（{nm}）",
                rate >= c.c1_rate,
                f"成功率 {rate * 100:.0f}%（{_grid_txt(g)}）",
                f"≥ {c.c1_rate * 100:.0f}%（速度 {'/'.join(f'{v:g}' for v in sp)} m/s × μ {'/'.join(f'{m:g}' for m in mus)}）",
                "",
                {"rate": rate},
            )
        )
    # C2: 10mm 前進（0.10 m/s 以上、μ 0.8 以上）。μ 0.6 は参考
    sp2 = tuple(v for v in sp if v >= c.c2_min_speed) or sp
    mus2 = tuple(m for m in mus if m >= c.c2_min_mu)
    g = _grid(env, c.c2_h, 1, sp2, mus)
    rate = _rate(g, [k for k in g if k[0] >= c.c2_min_mu])
    ref = [k for k in g if k[0] < c.c2_min_mu]
    out.append(
        CaseResult(
            "C2",
            "10mm（前進）",
            rate >= c.c2_rate,
            f"成功率 {rate * 100:.0f}%（{_grid_txt(g)}）",
            f"≥ {c.c2_rate * 100:.0f}%（速度 ≥ {c.c2_min_speed:g} m/s、μ ≥ {c.c2_min_mu:g}）",
            "μ 0.6 は参考値（判定に含めない）" if ref else "",
            {"rate": rate},
        )
    )
    # C3: 10mm 後退。越えられなくてよい。転倒しないこと
    g = _grid(env, c.c2_h, -1, sp, mus)
    tilt = max(r.max_tilt_deg for r in g.values())
    out.append(
        CaseResult(
            "C3",
            "10mm（後退）",
            tilt <= c.tip_deg,
            f"越える {_rate(g) * 100:.0f}%・最大の傾き {tilt:.1f}°（{_grid_txt(g)}）",
            f"転倒なし（越えられなくてよい）",
            "",
            {"tilt": tilt},
        )
    )
    # C4: 15mm, 20mm（前進・後退）。安全に止まる
    for h in c.c4_heights:
        for d, nm in ((1, "前進"), (-1, "後退")):
            g = _grid(env, h, d, sp, (0.8,) if env.quick else (0.8, 1.2))
            tilt = max(r.max_tilt_deg for r in g.values())
            out.append(
                CaseResult(
                    f"C4-{h * 1000:.0f}mm-{nm}",
                    f"{h * 1000:.0f}mm（{nm}）",
                    tilt <= c.tip_deg,
                    f"越える {_rate(g) * 100:.0f}%・最大の傾き {tilt:.1f}°",
                    "転倒なし（越えられなくてよい）",
                    "",
                    {"tilt": tilt},
                )
            )
    # C5: 斜め進入 30°、5mm
    g = {
        (mu, v): _sill(env, c.c1_h, 1, v, mu, yaw=c.c5_yaw_deg)
        for mu in mus
        for v in sp
    }
    tilt = max(r.max_tilt_deg for r in g.values())
    out.append(
        CaseResult(
            "C5",
            f"斜め進入 {c.c5_yaw_deg:g}°・5mm",
            tilt <= c.tip_deg,
            f"越える {_rate(g) * 100:.0f}%・最大の傾き {tilt:.1f}°（{_grid_txt(g)}）",
            "転倒なし",
            "",
            {"tilt": tilt},
        )
    )
    return out


# ---- D トルクオフ -----------------------------------------------------------------------


def _slim(o: dict) -> dict:
    return {k: v for k, v in o.items() if k not in ("name",)}


def _drow(cid, name, rs: list[dict], crit: str, note="") -> CaseResult:
    ok = all(not r["tipped"] for r in rs)
    val = "・".join(
        (
            f"{r['label']}: {'**転倒**' if r['tipped'] else '転倒なし'}（{r['stop_dist_m']:.2f} m）"
            if r["v_cut"] > 0.05
            else f"{r['label']}: {'**転倒**' if r['tipped'] else '転倒なし'}"
        )
        for r in rs
    )
    return CaseResult(
        cid, name, ok, val, crit, note, {"outcomes": [_slim(r) for r in rs]}
    )


def case_d(env: Env) -> list[CaseResult]:
    c, sv = env.crit, env.servo
    v = _vmax(env)
    res = lambda case: dict(case.run().outcome(), label=case.name)  # noqa: E731
    out = []
    out.append(
        _drow(
            "D1",
            "巡航中にトルクオフ（0.3 m/s と最高速付近）",
            [res(po.cruise_cut(0.3, servo=sv)), res(po.cruise_cut(v, servo=sv))],
            "転倒なし。止まるまでの距離を記録",
            "基準値は結果を見て決める（距離は記録のみ）",
        )
    )
    out.append(
        _drow(
            "D2",
            "加速中・減速中にトルクオフ",
            [
                res(po.accel_cut(full=True, servo=sv)),
                res(po.brake_cut(v, full=True, servo=sv)),
            ],
            "転倒なし",
        )
    )
    bd = [
        res(po.backdrive_cut(vv, lvl, servo=sv))
        for lvl in po.BACKDRIVE
        for vv in (0.3, v)
    ]
    r = _drow(
        "D3",
        "逆駆動の抵抗で急停止（弱い／強い）",
        bd,
        "転倒なし（強い場合に転倒するなら、その抵抗の上限をサーボ選定の制約にする）",
    )
    peak = (
        max(x["pitch_min"] for x in bd if False)
        if False
        else min(x["pitch_min"] for x in bd)
    )
    r.note = f"最大の前傾 {abs(peak):.1f}°（転倒の定義 {c.tip_deg:g}°）。荷重が抜ける（浮き）ことはある（転倒ではない）"
    out.append(r)
    out.append(
        _drow(
            "D4",
            "旋回中にトルクオフ",
            [
                res(po.turn_cut(servo=sv)),
                res(po.turn_cut(servo=sv, bd=po.BACKDRIVE["強（ロック）"])),
            ],
            "転倒なし",
        )
    )
    out.append(
        _drow(
            "D5",
            "10mm の敷居を乗り越え中にトルクオフ",
            [res(po.sill_cut(servo=sv)), res(po.sill_cut(trigger="caster", servo=sv))],
            "転倒なし",
        )
    )
    legs = po.legs_droop(0.0, servo=sv).run().outcome()
    out.append(
        CaseResult(
            "D6-脚",
            "脚が垂れる（A3 と同じ基準）",
            (not legs["tipped"]) and legs["z_rise_mm"] <= c.a3_leg_lift_mm,
            f"転倒 {'あり' if legs['tipped'] else 'なし'}・持ち上がり {legs['z_rise_mm']:.1f} mm",
            f"転倒なし、持ち上がり ≤ {c.a3_leg_lift_mm:.0f} mm",
            "走行中（0.3 m/s・最高速）に脚と車輪が同時に切れる場合も、転倒なし",
            {},
        )
    )
    for sp in (0.3, v):
        lg = po.legs_droop(0.0, v=sp, servo=sv).run().outcome()
        out[-1].ok = out[-1].ok and not lg["tipped"]
    still_ok, tip_ok, txt = True, True, []
    for a in c.a2_slopes:
        for facing in ("down", "up", "side"):
            o = po.slope_cut(a, facing, servo=sv).run().outcome()
            if a <= c.a2_must_not_tip_to_deg:
                tip_ok &= not o["tipped"]
                still_ok &= o["stop_dist_m"] <= c.a2_still_m
            txt.append(
                f"{a:g}°{ {'down': '前', 'up': '後', 'side': '横'}[facing] }: {o['stop_dist_m']:.1f} m"
            )
    out.append(
        CaseResult(
            "D6-坂-転倒",
            "坂道で電源オフ: 転倒（A2 と同じ基準）",
            tip_ok,
            "全方向・5/10/15° で転倒なし" if tip_ok else "転倒あり",
            f"{c.a2_must_not_tip_to_deg:g}° まで転倒なし",
        )
    )
    out.append(
        CaseResult(
            "D6-坂-動き",
            "坂道で電源オフ: 動かないか（A2 と同じ基準）",
            still_ok,
            "4 s の移動量 " + "・".join(txt),
            f"{c.a2_must_not_tip_to_deg:g}° まで、移動 ≤ {c.a2_still_m * 100:.0f} cm",
            "NG なら、車輪の機械的なブレーキが要る" if not still_ok else "",
        )
    )
    return out


# ---- E モデルの妥当性 ------------------------------------------------------------------


def case_e1(env: Env) -> list[CaseResult]:
    c = env.crit
    dl = desk_limits(env.p, env.duck)
    st = static_stability(env.p, env.duck)
    rows = [
        (
            "加速で後ろへ倒れる限界 [g]",
            dl["a_accel_tip_g"],
            (lift_threshold(env.p, env.duck, "accel", "tip") or float("nan")) / G,
        ),
        (
            "減速で前へ倒れる限界 [g]",
            dl["a_brake_tip_g"],
            (lift_threshold(env.p, env.duck, "brake", "tip") or float("nan")) / G,
        ),
        (
            "前向きの坂の限界 [°]",
            st["slope_nose_down_deg"],
            slope_threshold(env.p, env.duck, "nose_down", tip_deg=30.0),
        ),
        (
            "後ろ向きの坂の限界 [°]",
            st["slope_nose_up_deg"],
            slope_threshold(env.p, env.duck, "nose_up", tip_deg=30.0),
        ),
        (
            "横向きの坂の限界 [°]",
            st["slope_sideways_deg"],
            slope_threshold(env.p, env.duck, "side", tip_deg=30.0),
        ),
    ]
    out = []
    for i, (name, desk, sim) in enumerate(rows):
        err = sim / desk - 1.0
        out.append(
            CaseResult(
                f"E1-{i + 1}",
                f"机上との一致: {name}",
                abs(err) <= c.e1_tol,
                f"シミュレーション {sim:.2f} / 机上 {desk:.2f}（{err * 100:+.0f}%）",
                f"±{c.e1_tol * 100:.0f}% 以内",
                (
                    "坂は、傾き 30° で倒れたと数える（机上値と同じ尺度。A2 の 20° 判定とは別）"
                    if "坂" in name
                    else ""
                ),
                {"desk": desk, "sim": sim, "err": err},
            )
        )
    return out


# ---- E2 感度 --------------------------------------------------------------------------


def scale_duck(duck: Duck, f: float) -> Duck:
    bodies = []
    for b in duck.bodies:
        b2 = dict(b)
        b2["mass"] = b["mass"] * f
        b2["inertia_about_com"] = [
            [x * f for x in row] for row in b["inertia_about_com"]
        ]
        bodies.append(b2)
    return replace(duck, mass=duck.mass * f, bodies=bodies)


def perturbations(env: Env) -> dict[str, Callable[[Env], Env]]:
    c = env.crit
    p = env.p

    def with_p(**kw):
        return lambda e: replace(e, p=replace(e.p, **kw))

    def spring(f):
        k = 1000 * f
        kw = spring_kw(
            p.wheel_r,
            p.caster_r,
            p.caster_xs[1],
            k,
            0.025,
            track=p.track,
            mu=p.mu_wheel,
            f0=p.caster_spring * p.caster_preload,
        )
        return lambda e: replace(e, p=CarriageParams(**kw))

    out: dict[str, Callable[[Env], Env]] = {}
    for sgn, nm in ((1, "+"), (-1, "−")):
        out[f"機体質量 {nm}{c.e2_mass * 100:.0f}%"] = lambda e, s=sgn: replace(
            e, duck=scale_duck(e.duck, 1 + s * c.e2_mass)
        )
        out[f"重心位置 {nm}{c.e2_com_m * 1000:.0f}mm"] = lambda e, s=sgn: replace(
            e, p=replace(e.p, com_offset=e.p.com_offset + s * c.e2_com_m)
        )
        out[f"バネ {nm}{c.e2_spring * 100:.0f}%"] = spring(1 + sgn * c.e2_spring)
        out[f"サーボ回転数 {nm}{c.e2_rpm * 100:.0f}%"] = lambda e, s=sgn: replace(
            e,
            servo=replace(e.servo, noload_rpm=e.servo.noload_rpm * (1 + s * c.e2_rpm)),
        )
        out[f"台車質量 {nm}{c.e2_cart_mass * 100:.0f}%"] = lambda e, s=sgn: replace(
            e,
            p=replace(
                e.p,
                **{
                    k: getattr(e.p, k) * (1 + s * c.e2_cart_mass)
                    for k in ("deck_mass", "servo_mass", "wheel_mass", "caster_mass")
                },
            ),
        )
    for mu in c.e2_mus:
        out[f"μ {mu:g}"] = with_p(mu_wheel=mu)
    return out


GROUPS: dict[str, Callable[[Env], list[CaseResult]]] = {
    "A1": case_a1,
    "A2": case_a2,
    "A3": case_a3,
    "B12": case_b12,
    "B3": case_b3,
    "B4": case_b4,
    "C": case_c,
    "D": case_d,
    "E1": case_e1,
}


def evaluate(env: Env, groups=None) -> list[CaseResult]:
    out = []
    with po.use(env.p, env.duck):
        for name, fn in GROUPS.items():
            if groups is None or name in groups:
                out += fn(env)
    return out


def _eval_variant(args):
    name, env = args
    return name, {
        r.id: r.ok for r in evaluate(env, groups=[g for g in GROUPS if g != "E1"])
    }


def sensitivity(env: Env, nominal: list[CaseResult], jobs: int = 1) -> dict:
    """仮定値を振って、A〜D の OK/NG が変わるケースを探す。戻り値: {ケース ID: [変わる摂動の名前]}、{摂動名: {ID: ok}}。"""
    pert = perturbations(env)
    variants = [(n, f(env)) for n, f in pert.items()]
    if jobs > 1:
        from concurrent.futures import ProcessPoolExecutor

        with ProcessPoolExecutor(jobs) as ex:
            results = dict(ex.map(_eval_variant, variants))
    else:
        results = dict(map(_eval_variant, variants))
    base = {
        r.id: r.ok for r in nominal if r.ok is not None and not r.id.startswith("E1")
    }
    flips: dict[str, list[str]] = {}
    for n, res in results.items():
        for cid, ok in base.items():
            if cid in res and res[cid] != ok:
                flips.setdefault(cid, []).append(n)
    return {"flips": flips, "variants": results}


def d1_distance_sensitivity(env: Env) -> list[dict]:
    """D1（巡航中のトルクオフ）の、止まるまでの距離 [m] が、仮定（転がり抵抗・ロータ慣性）でどう変わるか（記録のみ。基準はない）。"""
    rows = []
    v = _vmax(env)
    old = po.C_RR
    try:
        with po.use(env.p, env.duck):
            for crr in (0.01, 0.02, 0.04):
                for rotor, sv in (
                    ("ロータ慣性あり（仮定）", env.servo),
                    ("ロータ慣性なし", replace(env.servo, armature_fixed=0.0)),
                ):
                    po.C_RR = crr
                    d = [
                        po.cruise_cut(x, servo=sv).run().outcome()["stop_dist_m"]
                        for x in (0.3, v)
                    ]
                    rows.append(
                        {
                            "c_rr": crr,
                            "rotor": rotor,
                            "dist_0p3": d[0],
                            "dist_vmax": d[1],
                            "vmax": v,
                        }
                    )
    finally:
        po.C_RR = old
    return rows
