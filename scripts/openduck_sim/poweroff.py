"""移動中の電源オフ（トルクオフ）のトラブルケース。推奨配置 D で、倒れるか・どこまで滑るかを調べる。

実機は動かさない（MuJoCo の中だけ）。動画は render_videos.py（同じ Case.control を使う）。

数字の確度:
  出典あり : 機体の質量・慣性（上流 robot.xml）、サーボのトルク（オーナーの候補表）
  仮定     : 配置 D のバネ・摩擦、サーボの回転数、ロータ慣性、車輪の転がり抵抗 C_RR、逆駆動の抵抗（弱・強）、
             脚の関節の受動摩擦、股関節ピッチ軸の位置（model.HIP_X, HIP_Z）。どれも出典なし。
使い方: cd scripts && ../.venv/bin/python -m openduck_sim.poweroff ../docs/wheel-sim/poweroff.json
電源オフの扱い: 車輪・脚のトルクをゼロにする。車輪は、転がり抵抗（と逆駆動の抵抗）のクーロン摩擦だけで減速する。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable

from .model import CarriageParams, G, load_duck
from .run_carpet_study import spring_kw
from .sim_conditions import D_PRELOAD_N
from .scenarios import Sim
from .servo import CANDIDATES, Servo

C_RR = 0.02  # 転がり抵抗係数（仮定。硬いゴムのタイヤと室内の床の一般的な桁。出典なし）
WHEEL_LOAD_SHARE = 0.6  # 車輪 2 個が支える重量の割合（仮定。キャスターに残りの 0.4）
BACKDRIVE = {
    "弱": 0.15,
    "強（ロック）": 5.0,
}  # 車輪軸の逆駆動抵抗 [N·m]（仮定。強は、車輪が滑るまで効く値）
LEG_FRICTION = {
    "自由（0）": 0.0,
    "0.2N·m": 0.2,
    "0.5N·m": 0.5,
}  # 脚の関節の受動摩擦 [N·m]（仮定）
SERVO = CANDIDATES[1]  # 16kg·cm 1:191（回転数 86rpm は仮定）
SERVO_FAST = CANDIDATES[2]
ACCEL = 1.5  # 通常の加減速 [m/s²]
TIP_DEG = 20.0  # 転倒 = 床に対する傾きがこの角を超える（または、静止時に重心が支持多角形の外。オーナー承認の定義）
V_STOP = 0.02  # 止まった = この速さ以下 [m/s]


_CTX: dict = {"p": None, "duck": None}


class use:
    """with use(p, duck): この間、既定の配置・機体を差し替える（感度の試験用）。"""

    def __init__(self, p: CarriageParams | None = None, duck=None):
        self.new = {"p": p, "duck": duck}

    def __enter__(self):
        self.old = dict(_CTX)
        _CTX.update(self.new)

    def __exit__(self, *a):
        _CTX.update(self.old)


def layout_d(preload_n: float | None = None) -> CarriageParams:
    """推奨配置 D: 車輪径 100mm、キャスター径 60mm、前後 160mm、バネ 1000N/m、トレッド 280mm。
    予荷重は sim_conditions.D_PRELOAD_N（1 か所。2026-12-12 に 5N → 10N）。preload_n で上書きできる（比較用）。
    """
    if _CTX["p"] and preload_n is None:
        return _CTX["p"]
    f0 = D_PRELOAD_N if preload_n is None else preload_n
    return CarriageParams(**spring_kw(0.05, 0.03, 0.16, 1000, 0.025, f0=f0))


def rolling_resist(p: CarriageParams, mass: float) -> float:
    """車輪 1 個の、転がり抵抗のトルク [N·m]（仮定の C_RR）。"""
    return C_RR * WHEEL_LOAD_SHARE * mass * G / 2 * p.wheel_r


@dataclass
class Case:
    """1 つの場面。control(t, sim) を毎ステップ呼ぶ。結果は outcome()。"""

    name: str
    sim: Sim
    drive: Callable[[float, Sim], None]  # 電源オン中の制御
    cut: Callable[[float, Sim], bool]  # True になった最初のステップで、電源オフ
    resist: float  # 電源オフ後の車輪軸の抵抗 [N·m]
    leg_friction: float | None = None
    t_end: float = 6.0
    t_cut: float | None = None
    v_cut: float = 0.0
    x_cut: float = 0.0
    t_stop: float | None = None
    v_peak: float = 0.0
    x_stop: float | None = None
    pitch: list = field(
        default_factory=lambda: [0.0, 0.0]
    )  # min, max（床に対する。機首上げが +）
    roll_max: float = 0.0
    min_force: dict = field(default_factory=dict)
    pitch_at_cut: float = 0.0
    x_max_back: float = 0.0
    z_chassis: list = field(default_factory=lambda: [1e9, -1e9])
    a_peak_g: float = 0.0
    _vlast: float = 0.0
    path: float = 0.0  # 電源オフ後の走行距離（道のり） [m]
    wheel_z0: float = 0.0
    _n: int = 0
    _ema: dict = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.wheel_z0 = float(self.sim.d.xpos[self.sim.m.body("wl").id][2])

    def control(self, t: float, sim: Sim) -> None:
        if self.t_cut is None and self.cut(t, sim):
            self.t_cut, self.v_cut, self.x_cut = t, speed(sim), sim.travel
            self._vlast = self.v_cut
            self.pitch_at_cut = sim.pitch_rel
            sim.power_off(self.resist, self.leg_friction)
        if sim.powered:
            self.drive(t, sim)
        else:
            sim.step(0.0, 0.0)
        self._n += 1
        if self.t_cut is not None:
            self.path += speed(sim) * sim.m.opt.timestep
        if self._n % 20:
            return
        pr = sim.pitch_rel
        self.pitch[0], self.pitch[1] = min(self.pitch[0], pr), max(self.pitch[1], pr)
        self.roll_max = max(self.roll_max, abs(sim.roll_rel))
        zc = float(sim.d.xpos[sim.chassis][2])
        self.z_chassis[0], self.z_chassis[1] = min(self.z_chassis[0], zc), max(
            self.z_chassis[1], zc
        )
        if self.t_cut is not None:
            self.x_max_back = min(self.x_max_back, sim.travel - self.x_cut)
            v = speed(sim)
            self.v_peak = max(self.v_peak, v)
            if (
                self._n % 40 == 0
            ):  # 0.02 s ごとの減速度の最大（接触の衝撃は、この窓でならす）
                self.a_peak_g = max(
                    self.a_peak_g, abs(self._vlast - v) / (40 * sim.m.opt.timestep) / G
                )
                self._vlast = v
            if self.t_stop is None and self.v_peak > 0.05 and speed(sim) < V_STOP:
                self.t_stop, self.x_stop = t - self.t_cut, self.path
            if self._n % 40 == 0:  # 電源オフ後だけ、接地の抜けを見る
                for (
                    k,
                    f,
                ) in (
                    sim.normal_forces().items()
                ):  # 0.1 s ほどの移動平均で、接触のちらつきをならす
                    e = self._ema[k] = (
                        f
                        if k not in self._ema
                        else self._ema[k] + 0.2 * (f - self._ema[k])
                    )
                    self.min_force[k] = min(self.min_force.get(k, 1e9), e)

    def run(self) -> "Case":
        dt = self.sim.m.opt.timestep
        for k in range(int(self.t_end / dt)):
            self.control((k + 1) * dt, self.sim)
        return self

    def outcome(self) -> dict:
        s = self.sim
        tilt = max(abs(self.pitch[0]), abs(self.pitch[1]), self.roll_max)
        at_rest = speed(s) < 0.05
        margin = s.support_margin_mm()
        outside = at_rest and margin < 0
        lifted = sorted(k for k, f in self.min_force.items() if f < 0.2)
        return {
            "name": self.name,
            "tipped": tilt > TIP_DEG or outside,
            "com_margin_mm": margin if at_rest else None,
            "pitch_min": self.pitch[0],
            "pitch_max": self.pitch[1],
            "roll_max": self.roll_max,
            "v_cut": self.v_cut,
            "a_peak_g": self.a_peak_g,
            "min_force_n": dict(self.min_force),
            "stopped": self.t_stop is not None,
            "stop_dist_m": self.x_stop if self.t_stop is not None else self.path,
            "stop_time_s": self.t_stop,
            "v_end": speed(s),
            "wheel_z_end_mm": (float(s.d.xpos[s.m.body("wl").id][2]) - self.wheel_z0)
            * 1000,
            "rolled_back": self.x_max_back < -0.05,
            "t_after_s": self.t_end - (self.t_cut or 0.0),
            "lifted": lifted,
            "back_m": self.x_max_back,
            "moved_m": s.travel - self.x_cut,
            "v_peak": self.v_peak,
            "z_rise_mm": (
                None if s.slope_deg else (self.z_chassis[1] - self.z_chassis[0]) * 1000
            ),
        }


def speed(sim: Sim) -> float:
    """機体の並進の速さ [m/s]（向き・坂によらない）。"""
    v = sim.d.qvel[:3]
    return float((v[0] ** 2 + v[1] ** 2 + v[2] ** 2) ** 0.5)


def _mk(p: CarriageParams, servo: Servo, **kw) -> Sim:
    sim = Sim(p, _CTX["duck"] or load_duck(), servo, **kw)
    sim.settle(0.5)
    return sim


def _resist(sim: Sim, bd: float = 0.0) -> float:
    return max(rolling_resist(sim.p, float(sim.m.body_subtreemass[sim.chassis])), bd)


def _ramp_w(sim: Sim, v: float, t: float, accel: float) -> float:
    return min(v, accel * t) / sim.p.wheel_r


def cruise_cut(
    v: float, bd: float = 0.0, servo: Servo = SERVO, visual=False, t_end=5.0
) -> Case:
    sim = _mk(layout_d(), servo, visual=visual)
    t_c = v / ACCEL + 1.0
    return Case(
        f"巡航 {v:.2f} m/s",
        sim,
        lambda t, s: s.step_straight(_ramp_w(s, v, t, ACCEL)),
        lambda t, s: t >= t_c,
        _resist(sim, bd),
        t_end=t_c + t_end,
    )


def accel_cut(
    frac: float = 0.6,
    full: bool = True,
    bd: float = 0.0,
    servo: Servo = SERVO,
    visual=False,
) -> Case:
    """加速中（全開 or 1.5m/s²）に、速さが最高速の frac 倍に達したとき電源オフ。"""
    sim = _mk(layout_d(), servo, visual=visual)
    vmax = servo.top_speed(sim.p.wheel_r) * 0.95
    w = servo.noload_rad_s * 1.2

    def drive(t, s):
        s.step_straight(w if full else _ramp_w(s, vmax, t, ACCEL))

    return Case(
        f"加速中{'(全開)' if full else '(1.5m/s²)'}",
        sim,
        drive,
        lambda t, s: s.vx >= frac * vmax,
        _resist(sim, bd),
        t_end=6.0,
    )


def brake_cut(
    v: float, full: bool = True, bd: float = 0.0, servo: Servo = SERVO, visual=False
) -> Case:
    """巡航から停止の指令を出し、減速の途中（速さが v の半分）で電源オフ。"""
    sim = _mk(layout_d(), servo, visual=visual)
    t_b = v / ACCEL + 1.0
    state = {}

    def drive(t, s):
        if t < t_b:
            s.step_straight(_ramp_w(s, v, t, ACCEL))
        else:
            state.setdefault("t", t)
            s.step_straight(
                0.0 if full else max(v - ACCEL * (t - t_b), 0.0) / s.p.wheel_r
            )

    return Case(
        f"減速中{'(全開の停止)' if full else '(1.5m/s²)'}",
        sim,
        drive,
        lambda t, s: t > t_b and s.vx <= 0.5 * v,
        _resist(sim, bd),
        t_end=6.0,
    )


def backdrive_cut(
    v: float,
    level: str,
    servo: Servo = SERVO,
    visual=False,
    mu: float | None = None,
    p: CarriageParams | None = None,
) -> Case:
    """p: 配置（既定は D）。比較用に、前に 1 個のキャスター（F1）なども渡せる。"""
    sim = _mk(p or (layout_d() if mu is None else _with_mu(mu)), servo, visual=visual)
    t_c = v / ACCEL + 1.0
    return Case(
        f"逆駆動 {level}",
        sim,
        lambda t, s: s.step_straight(_ramp_w(s, v, t, ACCEL)),
        lambda t, s: t >= t_c,
        _resist(sim, BACKDRIVE[level]),
        t_end=t_c + 3.0,
    )


def _with_mu(mu: float) -> CarriageParams:
    from dataclasses import replace

    return replace(layout_d(), mu_wheel=mu)


def lock_from_speed(
    v: float, mu: float | None = None, p: CarriageParams | None = None, visual=False
) -> Case:
    """余裕の確認用: 速さ v [m/s]（最高速を超えてもよい）で走る状態から、車輪がロックして止まる。初速は直接与える。"""
    sim = _mk(p or (layout_d() if mu is None else _with_mu(mu)), SERVO, visual=visual)
    sim.d.qvel[0] = v
    for a in sim.vadr:
        sim.d.qvel[a] = v / sim.p.wheel_r
    return Case(
        f"ロック停止 {v:.2f} m/s から",
        sim,
        lambda t, s: s.step(0.0, 0.0),
        lambda t, s: True,
        BACKDRIVE["強（ロック）"],
        t_end=3.0,
    )


def turn_cut(
    v: float = 0.35,
    omega: float = 1.5,
    bd: float = 0.0,
    servo: Servo = SERVO,
    visual=False,
) -> Case:
    sim = _mk(layout_d(), servo, visual=visual)
    b, r = sim.p.track / 2, sim.p.wheel_r

    def drive(t, s):
        k = min(1.0, t / 0.8)
        s.step((v - omega * b) * k / r, (v + omega * b) * k / r)

    return Case(
        f"旋回中 v={v} ω={omega}",
        sim,
        drive,
        lambda t, s: t >= 2.5,
        _resist(sim, bd),
        t_end=6.0,
    )


def sill_cut(
    h: float = 0.010,
    v: float = 0.13,
    trigger: str = "wheel",
    bd: float = 0.0,
    servo: Servo = SERVO,
    visual=False,
) -> Case:
    p = layout_d()
    width = 0.06
    lead = max(p.caster_xs + (p.wheel_r,))
    sill_x = lead + 0.25 + width / 2
    sim = _mk(p, servo, steps=((sill_x, width, h),), visual=visual)
    wl = sim.m.body("wl").id
    cl = sim.m.body("cb1").id

    def drive(t, s):
        s.step_straight(_ramp_w(s, v, t, ACCEL))

    z0 = {"w": float(sim.d.xpos[wl][2]), "c": float(sim.d.xpos[cl][2])}

    def cut(t, s):
        if trigger == "wheel":  # 車輪が段に乗り始めた
            return s.d.xpos[wl][2] > z0["w"] + 0.003
        return s.d.xpos[cl][2] > z0["c"] + 0.5 * h  # 前のキャスターが、段に半分乗った

    return Case(
        f"敷居 {h * 1000:.0f}mm の途中", sim, drive, cut, _resist(sim, bd), t_end=8.0
    )


def legs_droop(
    friction: float = 0.0, v: float = 0.0, servo: Servo = SERVO, visual=False
) -> Case:
    """脚のトルクが切れて、脚が垂れる（車輪も電源オフ）。v>0 なら、その速さで走行中に切れる。"""
    sim = _mk(
        layout_d(), servo, visual=visual, passive_legs={"friction": 0.0, "damping": 0.0}
    )
    t_c = (v / ACCEL + 1.0) if v > 0 else 0.5

    def drive(t, s):
        if v > 0:
            s.step_straight(_ramp_w(s, v, t, ACCEL))
        else:
            s.step(0.0, 0.0)

    return Case(
        f"脚が垂れる（関節摩擦 {friction}N·m）",
        sim,
        drive,
        lambda t, s: t >= t_c,
        _resist(sim),
        leg_friction=friction,
        t_end=t_c + 3.5,
    )


def slope_cut(
    alpha: float,
    facing: str,
    bd: float = 0.0,
    servo: Servo = SERVO,
    visual=False,
    moving: float = 0.0,
) -> Case:
    """坂（alpha°）で、facing='down'（機首が下り側）または 'up'。moving>0 なら、その速さで走行中に電源オフ。"""
    if facing == "side":
        sim = _mk(layout_d(), servo, visual=visual, slope_side_deg=alpha)
    else:
        sim = _mk(
            layout_d(),
            servo,
            visual=visual,
            slope_deg=alpha if facing == "up" else -alpha,
        )
    sign = 1.0
    v = moving

    def drive(t, s):
        s.step_straight(sign * _ramp_w(s, v, t, ACCEL) if v > 0 else 0.0)

    t_c = (v / ACCEL + 1.0) if v > 0 else 0.5
    return Case(
        f"{alpha:g}° の坂・機首{'上' if facing == 'up' else '下' if facing == 'down' else '（横向き）'}",
        sim,
        drive,
        lambda t, s: t >= t_c,
        _resist(sim, bd),
        t_end=t_c + 4.0,
    )


def study() -> list[dict]:
    """全場面の数値（docs/wheel-sim/poweroff.json）。group は、依頼の場面の番号。"""
    v_mid = SERVO.top_speed(0.05) * 0.95
    v_fast = SERVO_FAST.top_speed(0.05) * 0.95
    rows: list[tuple[str, str, Callable[[], Case]]] = [
        (
            "1",
            f"最高速付近 {v_mid:.2f} m/s（サーボ 16kg·cm 1:191）",
            lambda: cruise_cut(v_mid),
        ),
        (
            "1",
            f"最高速付近 {v_fast:.2f} m/s（サーボ 14.4kg·cm 1:147）",
            lambda: cruise_cut(v_fast, servo=SERVO_FAST),
        ),
        ("1", "0.3 m/s", lambda: cruise_cut(0.3)),
        ("2", "加速中（全開）", lambda: accel_cut(full=True)),
        ("2", "加速中（1.5 m/s²）", lambda: accel_cut(full=False)),
        (
            "2",
            f"減速中（全開の停止）{v_mid:.2f} m/s から",
            lambda: brake_cut(v_mid, full=True),
        ),
        (
            "2",
            f"減速中（1.5 m/s²）{v_mid:.2f} m/s から",
            lambda: brake_cut(v_mid, full=False),
        ),
        ("2", "減速中（全開の停止）0.3 m/s から", lambda: brake_cut(0.3, full=True)),
    ]
    for lvl in BACKDRIVE:
        for v in (v_mid, 0.3):
            rows.append(
                (
                    "3",
                    f"逆駆動 {lvl}・{v:.2f} m/s",
                    lambda lvl=lvl, v=v: backdrive_cut(v, lvl),
                )
            )
    rows += [
        (
            "3",
            f"逆駆動 強（ロック）・{v_mid:.2f} m/s・μ=1.2",
            lambda: backdrive_cut(v_mid, "強（ロック）", mu=1.2),
        ),
        (
            "3",
            f"逆駆動 強（ロック）・{v_fast:.2f} m/s・μ=1.2（サーボ 14.4kg·cm）",
            lambda: backdrive_cut(v_fast, "強（ロック）", servo=SERVO_FAST, mu=1.2),
        ),
        *(
            (
                "3",
                f"余裕の確認: ロック・{v:.1f} m/s から・μ={mu}（最高速の 2〜4 倍。実機では出ない速さ）",
                lambda v=v, mu=mu: lock_from_speed(v, mu),
            )
            for v in (1.0, 2.0)
            for mu in (0.8, 1.2)
        ),
        (
            "4",
            "旋回 v=0.35 m/s, ω=1.5 rad/s（横加速度 0.05g）",
            lambda: turn_cut(servo=SERVO_FAST),
        ),
        (
            "4",
            "旋回 v=0.45 m/s, ω=2.0 rad/s（横加速度 0.09g）",
            lambda: turn_cut(0.45, 2.0, servo=SERVO_FAST),
        ),
        (
            "4",
            "旋回 v=0.35, ω=1.5・逆駆動 強（ロック）",
            lambda: turn_cut(servo=SERVO_FAST, bd=BACKDRIVE["強（ロック）"]),
        ),
        ("5", "敷居 10mm・車輪が乗り始めた所・転がり抵抗のみ", lambda: sill_cut()),
        (
            "5",
            "敷居 10mm・前のキャスターが半分乗った所",
            lambda: sill_cut(trigger="caster"),
        ),
        (
            "5",
            "敷居 10mm・車輪が乗り始めた所・逆駆動 強（ロック）",
            lambda: sill_cut(bd=BACKDRIVE["強（ロック）"]),
        ),
    ]
    for f in LEG_FRICTION.values():
        rows.append(("6", f"静止・脚の関節摩擦 {f}N·m", lambda f=f: legs_droop(f)))
    rows += [
        ("6", "0.30 m/s で走行中・関節摩擦 0", lambda: legs_droop(0.0, v=0.3)),
        (
            "6",
            f"{v_mid:.2f} m/s で走行中・関節摩擦 0",
            lambda: legs_droop(0.0, v=v_mid),
        ),
    ]
    for a in (5, 10):
        for facing in ("down", "up"):
            rows.append(
                (
                    "7",
                    f"{a}°・機首{'下' if facing == 'down' else '上'}・停止中に切る",
                    lambda a=a, f=facing: slope_cut(a, f),
                )
            )
    rows += [
        (
            "7",
            "10°・機首下・停止中に切る・逆駆動 強（ロック）",
            lambda: slope_cut(10, "down", bd=BACKDRIVE["強（ロック）"]),
        ),
        (
            "7",
            "10°・機首下・停止中に切る・逆駆動 弱",
            lambda: slope_cut(10, "down", bd=BACKDRIVE["弱"]),
        ),
        (
            "7",
            "10°・機首下・0.3 m/s で下り中に切る",
            lambda: slope_cut(10, "down", moving=0.3),
        ),
        (
            "7",
            "10°・機首上・0.3 m/s で上り中に切る",
            lambda: slope_cut(10, "up", moving=0.3),
        ),
    ]
    out = []
    for g, label, make in rows:
        o = make().run().outcome()
        o["group"], o["label"] = g, label
        out.append(o)
    return out


if __name__ == "__main__":
    import json
    import sys

    res = study()
    path = sys.argv[1] if len(sys.argv) > 1 else "docs/wheel-sim/poweroff.json"
    with open(path, "w") as f:
        json.dump(res, f, indent=1, ensure_ascii=False)
        f.write("\n")
    from .sim_conditions import write_sidecar

    write_sidecar(
        path,
        layout_d(),
        load_duck(),
        SERVO,
        {"巡航速度 [m/s]": [0.3, "vmax"], "加減速 [m/s²]": ACCEL},
    )
    print(f"{len(res)} 場面 → {path}（条件: 同名の .conditions.json/.md）")
