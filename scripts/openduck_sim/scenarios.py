"""台車の試験: 加減速での接地の抜け、サーボ制限での加速・停止・旋回、敷居の乗り越え、トルクと電流。

実機は動かさない（MuJoCo の中だけ）。サーボは servo.py の直線近似（トルク-速度）で制限する。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, replace

import mujoco
import numpy as np

from .model import G, CarriageParams, Duck, build_mjcf
from .servo import Servo, ideal_servo


class Sim:
    def __init__(
        self,
        p: CarriageParams,
        duck: Duck,
        servo: Servo,
        steps=(),
        start_x: float = 0.0,
        visual: bool = False,
        slope_deg: float = 0.0,
        passive_legs: dict | None = None,
        slope_side_deg: float = 0.0,
    ):
        self.p, self.servo = p, servo
        self.slope_deg = slope_deg
        self.slope_side_deg = slope_side_deg
        self.yaw_target = 0.0  # step_straight が保つ向き [rad]
        self.powered = True  # False: 電源オフ（車輪・脚のトルクがゼロ）
        self.has_legs = passive_legs is not None
        self.m = mujoco.MjModel.from_xml_string(
            build_mjcf(
                p,
                duck,
                steps,
                servo_forcerange=servo.stall_nm,
                armature=servo.armature,
                start_x=start_x,
                visual=visual,
                slope_deg=slope_deg,
                passive_legs=passive_legs,
                slope_side_deg=slope_side_deg,
            )
        )
        self.d = mujoco.MjData(self.m)
        mujoco.mj_forward(self.m, self.d)
        m = self.m
        self.chassis = m.body("chassis").id
        self.qadr = [m.joint(f"j{s}").qposadr[0] for s in "lr"]
        self.vadr = [m.joint(f"j{s}").dofadr[0] for s in "lr"]
        self.supports = {
            n: m.geom(n).id
            for n in ["wheel_l", "wheel_r"]
            + [f"caster{i}" for i in range(len(p.caster_xs))]
        }
        self.floor_like = {m.geom("floor").id} | {
            g for g in range(m.ngeom) if m.geom(g).name.startswith("step")
        }
        self.weight = float(m.body_subtreemass[self.chassis]) * G
        self.f6 = np.zeros(6)
        self.hip_adr = (
            [m.joint(f"hip_{s}").dofadr[0] for s in "lr"] if self.has_legs else []
        )
        self.hip_qadr = (
            [m.joint(f"hip_{s}").qposadr[0] for s in "lr"] if self.has_legs else []
        )
        self.start_pos = np.array(self.d.xpos[self.chassis])
        self.fwd0 = np.array(self.d.xmat[self.chassis].reshape(3, 3)[:, 0])

    def power_off(
        self, wheel_resist: float = 0.0, leg_friction: float | None = None
    ) -> None:
        """電源オフ。車輪・脚のトルクをゼロにする。wheel_resist [N·m] は、車輪軸の抵抗（クーロン摩擦。転がり抵抗と、逆駆動の抵抗）。"""
        self.powered = False
        for a in self.vadr:
            self.m.dof_frictionloss[a] = wheel_resist
        for a in self.hip_adr:
            if leg_friction is not None:
                self.m.dof_frictionloss[a] = leg_friction

    def hold_legs(self) -> None:
        """電源が入っている間、脚をロック姿勢（後方水平）に保つ（PD。電源オフで切れる）。"""
        for a, q in zip(self.hip_adr, self.hip_qadr):
            self.d.qfrc_applied[a] = (
                -80.0 * self.d.qpos[q] - 2.0 * self.d.qvel[a] if self.powered else 0.0
            )

    @property
    def travel(self) -> float:
        """開始位置からの、機首方向（開始時）の移動量 [m]。"""
        return float(np.dot(self.d.xpos[self.chassis] - self.start_pos, self.fwd0))

    @property
    def roll_rel(self) -> float:
        """床に対するロール。"""
        return self.roll_deg + self.slope_side_deg

    def support_margin_mm(self) -> float:
        """重心を重力の向きに床へ落とした点から、支持多角形（車輪・キャスターの接地点の凸包）の縁までの距離 [mm]。
        内側が +、外側が −。"""
        m, d = self.m, self.d
        a, b = math.radians(self.slope_side_deg), math.radians(-self.slope_deg)
        n = np.array([math.sin(b), -math.sin(a), math.cos(a) * math.cos(b)])
        n /= np.linalg.norm(n)
        u1 = np.array([1.0, 0.0, 0.0]) - n[0] * n
        u1 /= np.linalg.norm(u1)
        u2 = np.cross(n, u1)
        pts = []
        for name, gid in self.supports.items():
            r = float(m.geom_size[gid][0])  # 球は半径、円柱は半径（size[0]）
            q = d.geom_xpos[gid] - r * n
            pts.append(q)
        com = d.subtree_com[self.chassis]
        g = np.array([0.0, 0.0, -1.0])
        s_ = np.dot(n, pts[0] - com) / np.dot(n, g)
        c = com + s_ * g

        def xy(v):
            return (float(np.dot(v - pts[0], u1)), float(np.dot(v - pts[0], u2)))

        P = sorted(set(xy(q) for q in pts))
        if len(P) < 3:
            return 0.0

        def cross(o, a_, b_):
            return (a_[0] - o[0]) * (b_[1] - o[1]) - (a_[1] - o[1]) * (b_[0] - o[0])

        lo, up = [], []
        for q in P:
            while len(lo) >= 2 and cross(lo[-2], lo[-1], q) <= 0:
                lo.pop()
            lo.append(q)
        for q in reversed(P):
            while len(up) >= 2 and cross(up[-2], up[-1], q) <= 0:
                up.pop()
            up.append(q)
        hull = lo[:-1] + up[:-1]
        cx, cy = xy(c)
        best = 1e9
        for i in range(len(hull)):
            x0, y0 = hull[i]
            x1, y1 = hull[(i + 1) % len(hull)]
            L = math.hypot(x1 - x0, y1 - y0)
            best = min(best, ((x1 - x0) * (cy - y0) - (y1 - y0) * (cx - x0)) / L)
        return best * 1000.0

    @property
    def pitch_rel(self) -> float:
        """床に対するピッチ（機首上げが +）。"""
        return self.pitch_deg - self.slope_deg

    # 1 ステップ: ω の目標を与え、サーボのトルク制限（ω に依存）を更新してから進める
    def step(self, w_ref_l: float, w_ref_r: float) -> None:
        m, d = self.m, self.d
        for i, w in enumerate((w_ref_l, w_ref_r)):
            if self.powered:
                lo, hi = self.servo.torque_limits(float(d.qvel[self.vadr[i]]))
            else:
                lo, hi, w = 0.0, 0.0, 0.0
            m.actuator_forcerange[i] = (lo, hi)
            d.ctrl[i] = w
        if self.has_legs:
            self.hold_legs()
        mujoco.mj_step(m, d)

    @property
    def yaw(self) -> float:
        R = self.d.xmat[self.chassis].reshape(3, 3)
        return math.atan2(R[1, 0], R[0, 0])

    def step_straight(self, w_ref: float, kp: float = 20.0, kd: float = 4.0) -> None:
        """直進。機首の向きを保つ（左右の速度差で補正。実機の制御でも、向きの保持は要る）。"""
        err = (self.yaw - self.yaw_target + math.pi) % (2 * math.pi) - math.pi
        c = (
            kp * err + kd * self.yaw_rate
        )  # 左へそれた（yaw>0）なら、左を速くして右へ戻す
        self.step(w_ref + c, w_ref - c)

    def normal_forces(self) -> dict[str, float]:
        out = {n: 0.0 for n in self.supports}
        by_geom = {g: n for n, g in self.supports.items()}
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in by_geom and b in self.floor_like:
                    mujoco.mj_contactForce(self.m, self.d, i, self.f6)
                    out[by_geom[a]] += float(self.f6[0])
        return out

    @property
    def x(self) -> float:
        return float(self.d.xpos[self.chassis][0])

    @property
    def vx(self) -> float:
        return float(self.d.qvel[0])

    @property
    def pitch_deg(self) -> float:  # 機首上げが +
        R = self.d.xmat[self.chassis].reshape(3, 3)
        return math.degrees(math.asin(max(-1.0, min(1.0, R[2, 0]))))

    @property
    def roll_deg(self) -> float:
        R = self.d.xmat[self.chassis].reshape(3, 3)
        return math.degrees(math.asin(max(-1.0, min(1.0, -R[2, 1]))))

    @property
    def yaw_rate(self) -> float:
        return float(self.d.qvel[5])

    def wheel_torques(self) -> tuple[float, float]:
        return float(self.d.actuator_force[0]), float(self.d.actuator_force[1])

    def settle(self, t: float = 0.5) -> None:
        for _ in range(int(t / self.m.opt.timestep)):
            self.step(0.0, 0.0)


def ideal_params(p: CarriageParams) -> CarriageParams:
    """転倒の幾何だけを見る試験用: 牽引・トルクに制限をかけない（摩擦を大きく、サーボを強く）。"""
    return replace(p, mu_wheel=3.0, mu_caster=0.0, kv=20.0)


def probe(p: CarriageParams, duck: Duck, a: float, direction: str) -> tuple[bool, bool]:
    """a [m/s²] の加速（direction='accel'）または減速（'brake'）を、理想モータで与える。

    戻り値: (どれかの支えが浮いた, 倒れた)。
      浮いた: 10 ms 平均の垂直抗力が、どれかの支えで体重の 1% を下回る（4 点支持だと、倒れる前に、内側の支えが先に浮く）
      倒れた: 荷重の中心（CoP）が、接地点の前後の端から 1 mm 以内に来る（端の支えだけで支えている＝倒れる辺に載った）
    """
    q = ideal_params(p)
    sim = Sim(q, duck, ideal_servo())
    sim.settle(0.5)
    dt = sim.m.opt.timestep
    r = q.wheel_r
    T = 0.3
    v0 = a * T if direction == "brake" else 0.0
    if direction == "brake":  # 減速の間に止まる速さから始める
        sim.d.qvel[0] = v0
        for v in sim.vadr:
            sim.d.qvel[v] = v0 / r
    xs = {
        "wheel_l": 0.0,
        "wheel_r": 0.0,
        **{f"caster{i}": x for i, x in enumerate(q.caster_xs)},
    }
    x_lo, x_hi = min(xs.values()), max(xs.values())
    win_n = int(0.01 / dt)
    window: list[dict[str, float]] = []
    lifted = tipped = False
    for k in range(int(T / dt)):
        t = (k + 1) * dt
        v_ref = (v0 + a * t) if direction == "accel" else max(v0 - a * t, 0.0)
        w = v_ref / r
        sim.step(w, w)
        if k > int(0.04 / dt):  # 立ち上がりの 40 ms は見ない（接地の揺れ）
            window.append(sim.normal_forces())
            window = window[-win_n:]
            if len(window) == win_n:
                mean = {n: float(np.mean([f[n] for f in window])) for n in xs}
                if min(mean.values()) < 0.01 * sim.weight:
                    lifted = True
                tot = sum(mean.values())
                if tot > 0:
                    cop = sum(mean[n] * xs[n] for n in xs) / tot
                    if cop < x_lo + 0.001 or cop > x_hi - 0.001:
                        tipped = True
        if tipped:
            break
    return lifted, tipped


def lift_threshold(
    p: CarriageParams,
    duck: Duck,
    direction: str,
    which: str = "tip",
    a_max: float = 15.0,
    tol: float = 0.02,
) -> float | None:
    """倒れる（which='tip'）／どれかの支えが浮き始める（'lift'）加減速度 [m/s²]（二分法）。a_max でも起きなければ None。"""
    idx = 1 if which == "tip" else 0
    if not probe(p, duck, a_max, direction)[idx]:
        return None
    lo, hi = 0.05, a_max
    if probe(p, duck, lo, direction)[idx]:
        return 0.0
    while hi - lo > tol:
        mid = 0.5 * (lo + hi)
        if probe(p, duck, mid, direction)[idx]:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


@dataclass
class DriveResult:
    top_speed: float
    accel_0_15: float  # 起動後 0.15 s の平均加速度
    t90: float | None  # 最高速の 90% に達する時間
    peak_torque: float
    peak_current: float
    cruise_torque: float  # 最高速で巡航中の、車輪 1 個のトルク（平均）
    brake_decel: float  # 最高速から全開で止めるときの平均減速度
    max_pitch_deg: float
    traction_limited: bool


def full_drive(
    p: CarriageParams, duck: Duck, servo: Servo, t_run: float = 3.0
) -> DriveResult:
    """直進の全開加速（速度指令をステップ）。トルク・速度の制限と、牽引の限界が効く。"""
    sim = Sim(p, duck, servo)
    sim.settle(0.5)
    dt = sim.m.opt.timestep
    w_cmd = (
        servo.noload_rad_s * 1.2
    )  # 無負荷回転数より高く指令 → トルク制限の直線に沿って全開
    v_hist, tq, cr = [], 0.0, []
    max_pitch = 0.0
    slip = False
    t90 = None
    for k in range(int(t_run / dt)):
        sim.step_straight(w_cmd)
        t = (k + 1) * dt
        v_hist.append(sim.vx)
        tq = max(tq, abs(sim.wheel_torques()[0]))
        if t > t_run - 0.3:
            cr.append(abs(sim.wheel_torques()[0]))
        if k % 10 == 0:
            max_pitch = max(max_pitch, abs(sim.pitch_deg))
            wv = sim.d.qvel[sim.vadr[0]] * p.wheel_r
            if t < 0.3 and wv - sim.vx > 0.05:
                slip = True
    vmax = max(v_hist)
    top = float(np.mean(v_hist[-int(0.3 / dt) :]))
    for i, v in enumerate(v_hist):
        if v >= 0.9 * top:
            t90 = (i + 1) * dt
            break
    a15 = v_hist[int(0.15 / dt) - 1] / 0.15
    # 全開で止める（最高速の 90% から 10% まで落ちる間の平均減速度。停止直前の揺れを除く）
    v_start = sim.vx
    t_b = None
    for k in range(int(2.0 / dt)):
        sim.step_straight(0.0)
        if t_b is None and sim.vx < 0.1 * v_start:
            t_b = (k + 1) * dt
            break
    decel = 0.9 * v_start / t_b if t_b else 0.0
    return DriveResult(
        top, a15, t90, tq, servo.current(tq), float(np.mean(cr)), decel, max_pitch, slip
    )


@dataclass
class SpinResult:
    yaw_rate_max: float
    peak_torque: float
    peak_current: float
    max_roll_deg: float
    yaw_rate_cmd: float


def spin_in_place(
    p: CarriageParams,
    duck: Duck,
    servo: Servo,
    yaw_cmd: float = 2.0,
    t_run: float = 2.0,
) -> SpinResult:
    """その場旋回: 左右の車輪を逆回転。指令の旋回速度は、サーボの最高速で頭打ちになる。"""
    sim = Sim(p, duck, servo)
    sim.settle(0.5)
    dt = sim.m.opt.timestep
    w_wheel = min(yaw_cmd * (p.track / 2) / p.wheel_r, servo.noload_rad_s * 0.95)
    tq, roll, yaw = 0.0, 0.0, 0.0
    for k in range(int(t_run / dt)):
        ramp = min(1.0, (k + 1) * dt / 0.3)  # 0.3 s かけて立ち上げる
        sim.step(-w_wheel * ramp, w_wheel * ramp)  # 左を逆、右を正 → 反時計回り（+yaw）
        tq = max(tq, *(abs(x) for x in sim.wheel_torques()))
        roll = max(roll, abs(sim.roll_deg))
        yaw = max(yaw, abs(sim.yaw_rate))
    return SpinResult(
        yaw, tq, servo.current(tq), roll, w_wheel * p.wheel_r / (p.track / 2)
    )


@dataclass
class StepResult:
    passed: bool
    time_s: float | None
    peak_torque: float
    peak_current: float
    stuck_at_m: float | None
    max_tilt_deg: float = (
        0.0  # 走行中の、ピッチ・ロールの最大（床に対する。基準の「転倒」判定用）
    )
    caster_q_max: float = (
        0.0  # バネ式キャスターの縮みの最大 [m]（下端 = 0。ストロークに達したら底付き）
    )
    caster_bottomed: bool = (
        False  # 上端のストッパに当たった（縮み ≥ ストローク − 0.3mm）
    )


def cross_sill(
    p: CarriageParams,
    duck: Duck,
    servo: Servo,
    height: float,
    direction: int = 1,
    speed: float = 0.1,
    width: float = 0.06,
    t_max: float | None = None,
    ramp: float = 0.0,
    soft: bool = False,
    yaw_deg: float = 0.0,
) -> StepResult:
    """敷居（幅 width、高さ height）を、速度 speed [m/s]（サーボの許す範囲）で乗り越えられるか。direction=+1 前進、-1 後退。

    t_max=None なら、走る距離と速さから決める（遅い速さで、時間切れを「越えられない」と数えないため）。"""
    lead = (
        max(p.caster_xs + (p.wheel_r,))
        if direction > 0
        else max(-x for x in p.caster_xs + (-p.wheel_r,))
    )
    rear = (
        max(-x for x in p.caster_xs + (-p.wheel_r,))
        if direction > 0
        else max(p.caster_xs + (p.wheel_r,))
    )
    gap = 0.25
    sill_x = direction * (lead + gap + width / 2)
    sim = Sim(p, duck, servo, steps=((sill_x, width, height, ramp, soft),))
    sim.settle(0.6)
    if yaw_deg:  # 斜め進入: 敷居に対して yaw_deg の向きで進む（敷居は y 方向に長い）
        h = math.radians(yaw_deg) / 2
        sim.d.qpos[3:7] = (math.cos(h), 0.0, 0.0, math.sin(h))
        sim.yaw_target = math.radians(yaw_deg)
        mujoco.mj_forward(sim.m, sim.d)
    dt = sim.m.opt.timestep
    done_x = direction * (abs(sill_x) + width / 2 + rear + 0.05)
    tq, t_pass = 0.0, None
    peak_x = 0.0
    tilt = 0.0
    w_final = direction * min(speed / p.wheel_r, servo.noload_rad_s * 0.95)
    if t_max is None:
        t_max = max(12.0, 1.5 * abs(done_x) / (abs(w_final) * p.wheel_r) + 3.0)
    cq = (
        [sim.m.joint(f"cj{i}").qposadr[0] for i in range(len(p.caster_xs))]
        if p.caster_spring is not None
        else []
    )
    qmax = 0.0
    for k in range(int(t_max / dt)):
        t = (k + 1) * dt
        w = w_final * min(1.0, t / 0.5)
        sim.step_straight(w)
        if cq and k % 4 == 0:
            qmax = max(qmax, *(float(sim.d.qpos[a]) for a in cq))
        tq = max(tq, *(abs(x) for x in sim.wheel_torques()))
        if k % 20 == 0:
            tilt = max(tilt, abs(sim.pitch_deg), abs(sim.roll_deg))
        if direction * sim.x >= direction * done_x:
            t_pass = t
            break
    return StepResult(
        t_pass is not None,
        t_pass,
        tq,
        servo.current(tq),
        None if t_pass else sim.x,
        tilt,
        qmax,
        bool(cq) and qmax >= p.caster_travel - 0.0003,
    )


def tips_on_slope(
    p: CarriageParams,
    duck: Duck,
    alpha_deg: float,
    direction: str,
    t_run: float = 2.0,
    tip_deg: float = 30.0,
) -> bool:
    """傾斜 alpha_deg の坂に置いたとき（重力の向きを傾けて表す）、車輪を保持した状態で倒れるか。

    direction: 'nose_down'（機首が坂の下）、'nose_up'、'side'（横向き）。車輪は、強いサーボで速度 0 に保持（滑り・転がりを除き、
    転倒だけを見る）。キャスターは滑る球（摩擦 0.03）なので、坂を下る向きの滑りは、転倒の判定に含めない（ピッチ・ロールの大きさで見る）。
    倒れた = 機体の傾きが 30° を超えた。
    """
    q = ideal_params(p)
    sim = Sim(q, duck, ideal_servo())
    a = math.radians(alpha_deg)
    u = {"nose_down": (1.0, 0.0), "nose_up": (-1.0, 0.0), "side": (0.0, 1.0)}[direction]
    sim.m.opt.gravity[:] = (
        G * math.sin(a) * u[0],
        G * math.sin(a) * u[1],
        -G * math.cos(a),
    )
    # 滑らないように、キャスターにも摩擦を持たせる（転倒だけを見る）
    for n in sim.supports:
        sim.m.geom_friction[sim.m.geom(n).id][0] = 3.0
    dt = sim.m.opt.timestep
    worst = 0.0
    for _ in range(int(t_run / dt)):
        sim.step(0.0, 0.0)
        worst = max(worst, abs(sim.pitch_deg), abs(sim.roll_deg))
    return worst > tip_deg


def slope_threshold(
    p: CarriageParams,
    duck: Duck,
    direction: str,
    tol: float = 0.5,
    tip_deg: float = 30.0,
) -> float:
    """倒れ始める坂の角度 [°]（二分法。傾きが 30° を超えたら倒れたとする）。1° でも倒れるなら 0。"""
    if tips_on_slope(p, duck, 1.0, direction, tip_deg=tip_deg):
        return 0.0
    lo, hi = 1.0, 70.0
    while hi - lo > tol:
        mid = 0.5 * (lo + hi)
        if tips_on_slope(p, duck, mid, direction, tip_deg=tip_deg):
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)
