"""PR #42 の結果を、MuJoCo のオフスクリーン描画で動画（GIF）にする。リポジトリには出力を置かない。

使い方:
    MUJOCO_GL=egl .venv/bin/python scripts/openduck_sim/render_videos.py --out /tmp/wheel-sim-videos [--only 1,3]

描画に EGL か OSMesa が要る（無ければ、不足パッケージを報告する。このスクリプトは apt を呼ばない）。
動画の書き出しは Pillow（GIF）。ffmpeg は使わない。機体の見た目は外形箱（上流のメッシュの外形）。
スローモーション（0.5 倍）で、各動画の左上に配置名・サーボ・加速度などを重ねる。
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Callable

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
    __package__ = "openduck_sim"

import numpy as np  # noqa: E402

from .model import CarriageParams, load_duck  # noqa: E402
from .scenarios import Sim  # noqa: E402
from .servo import CANDIDATES, Servo  # noqa: E402

FPS = 25
SLOWMO = 0.5  # 再生は実時間の 0.5 倍
W, H = 640, 400
FONTS = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
)


def speed_profile(t: float, v_max: float, accel: float, t_cruise_end: float) -> float:
    """加速度 accel で v_max まで上げ、t_cruise_end まで巡航し、同じ大きさで減速して止まる速度指令 [m/s]。"""
    t_acc = v_max / accel
    if t < 0:
        return 0.0
    if t < t_acc:
        return accel * t
    if t < t_cruise_end:
        return v_max
    return max(v_max - accel * (t - t_cruise_end), 0.0)


@dataclass
class Clip:
    title: str
    frames: list  # PIL.Image のリスト


def _font(size: int):
    from PIL import ImageFont

    for f in FONTS:
        if os.path.exists(f):
            return ImageFont.truetype(f, size)
    return ImageFont.load_default()


def overlay(img, lines: list[str]):
    from PIL import ImageDraw

    d = ImageDraw.Draw(img, "RGBA")
    f = _font(16)
    h = 8 + 23 * len(lines)
    d.rectangle((0, 0, W, h), fill=(0, 0, 0, 150))
    for i, t in enumerate(lines):
        d.text((8, 5 + 23 * i), t, font=f, fill=(255, 255, 255, 255))
    return img


def record(
    sim: Sim,
    control: Callable[[float, Sim], None],
    duration: float,
    labels: Callable[[float, Sim], list[str]],
    azimuth: float = 35.0,
    distance: float = 1.5,
    elevation: float = -20.0,
):
    """sim を duration [s] 進め、実時間の SLOWMO 倍で FPS のフレームを作る。control(t, sim) が各ステップで呼ばれる。"""
    import mujoco
    from PIL import Image

    renderer = mujoco.Renderer(sim.m, H, W)
    cam = mujoco.MjvCamera()
    cam.azimuth, cam.elevation, cam.distance = azimuth, elevation, distance
    dt = sim.m.opt.timestep
    every = max(1, int(round(1.0 / FPS * SLOWMO / dt)))
    frames, look = [], None
    for k in range(int(duration / dt)):
        t = (k + 1) * dt
        control(t, sim)
        if k % every == 0:
            pos = np.array(sim.d.xpos[sim.chassis]) + np.array([0.0, 0.0, 0.12])
            look = pos if look is None else look + 0.25 * (pos - look)
            cam.lookat[:] = look
            renderer.update_scene(sim.d, camera=cam)
            frames.append(overlay(Image.fromarray(renderer.render()), labels(t, sim)))
    renderer.close()
    return frames


def save_gif(frames, path: Path) -> None:
    frames[0].save(
        path,
        save_all=True,
        append_images=frames[1:],
        duration=int(1000 / FPS),
        loop=0,
        optimize=False,
    )


# ---- 各動画 --------------------------------------------------------------------------

LAYOUT_F1 = dict(
    caster_xs=(0.12,), com_offset=0.04
)  # 推奨: キャスター 1 個を前、重心が軸の前 40mm
R80 = 0.040
SERVO_MID = CANDIDATES[1]  # 16kg·cm 1:191（回転数は仮定）
SERVO_FAST = CANDIDATES[2]  # 14.4kg·cm 1:147（回転数は仮定）


def make_sim(servo: Servo, steps=(), visual=True, **kw) -> Sim:
    p = replace(
        CarriageParams(wheel_r=R80, caster_r=kw.pop("rc", 0.0125)),
        **{**LAYOUT_F1, **kw},
    )
    sim = Sim(p, load_duck(), servo, steps=steps, visual=visual)
    sim.settle(0.5)
    return sim


def clip_gentle() -> Clip:
    sim = make_sim(SERVO_MID)
    a, vmax = 1.5, 0.30
    r = sim.p.wheel_r

    def control(t, s):
        s.step_straight(speed_profile(t - 0.3, vmax, a, 3.3) / r)

    def labels(t, s):
        return [
            "1. 推奨配置(前キャスター1個,重心+40mm,径80mm): 加速 1.5 m/s² 制限",
            f"t={t:4.1f}s (0.5倍速)  速度 {s.vx:.2f} m/s  ピッチ {s.pitch_deg:+.1f}°",
        ]

    return Clip("01_gentle_accel", record(sim, control, 5.5, labels))


def clip_full_throttle() -> Clip:
    sim = make_sim(SERVO_FAST)
    w = SERVO_FAST.noload_rad_s * 1.2
    state = {"amax": 0.0, "pmax": 0.0}
    last = {"v": 0.0, "t": 0.0}

    def control(t, s):
        s.step_straight(w if t < 1.6 else 0.0)  # 全開で加速 → 1.6 s で全開の停止
        if t - last["t"] >= 0.02:
            state["amax"] = max(state["amax"], abs(s.vx - last["v"]) / (t - last["t"]))
            last.update(v=s.vx, t=t)
        state["pmax"] = max(state["pmax"], abs(s.pitch_deg))

    def labels(t, s):
        phase = "全開の加速" if t < 1.6 else "全開の停止"
        return [
            f"2. 同じ配置・全開 ({SERVO_FAST.name}, 回転数は仮定): {phase}",
            f"t={t:4.1f}s (0.5倍速)  速度 {s.vx:.2f} m/s  ピッチ {s.pitch_deg:+.1f}°  最大 {state['pmax']:.1f}°",
            "転倒の限界(sim): 加速 0.17g=1.7m/s² / 減速 0.41g=4.0m/s²",
        ]

    return Clip(
        "02_full_throttle",
        record(sim, control, 3.2, labels, azimuth=60.0, distance=1.4),
    )


def _sill_clip(
    title: str,
    head: str,
    servo: Servo,
    height: float,
    direction: int,
    t_run: float,
    **kw,
) -> Clip:
    p = replace(
        CarriageParams(wheel_r=R80, caster_r=kw.get("rc", 0.0125)),
        **{**LAYOUT_F1, **{k: v for k, v in kw.items() if k != "rc"}},
    )
    lead = (
        max(p.caster_xs + (p.wheel_r,))
        if direction > 0
        else max(-x for x in p.caster_xs + (-p.wheel_r,))
    )
    sill_x = direction * (lead + 0.12 + 0.03)
    sim = Sim(p, load_duck(), servo, steps=((sill_x, 0.06, height),), visual=True)
    sim.settle(0.5)
    w_final = direction * 0.13 / p.wheel_r

    def control(t, s):
        s.step_straight(w_final * min(1.0, t / 0.5))

    def labels(t, s):
        return [
            f"{head}  敷居 {height * 1000:.0f}mm  ({servo.name})",
            f"t={t:4.1f}s (0.5倍速)  位置 {s.x * 100:+.0f} cm  速度 {s.vx:+.2f} m/s",
        ]

    return Clip(
        title,
        record(
            sim,
            control,
            t_run,
            labels,
            azimuth=35.0 if direction > 0 else 145.0,
            distance=1.3,
        ),
    )


def clip_sill_caster_first() -> Clip:
    return _sill_clip(
        "03a_sill10_caster_first",
        "3a. 前進=キャスター先頭 → 越える",
        SERVO_MID,
        0.010,
        1,
        5.0,
        rc=0.020,
    )


def clip_sill_wheel_first() -> Clip:
    return _sill_clip(
        "03b_sill10_wheel_first",
        "3b. 後退=車輪先頭 → 越えられない(μ=0.8)",
        SERVO_MID,
        0.010,
        -1,
        5.0,
        rc=0.020,
    )


def clip_sill_s2() -> Clip:
    return _sill_clip(
        "04_S2_sill10",
        "4. S2(前後2個・バネ, 重心=軸上): 10mm で引っかかる",
        SERVO_MID,
        0.010,
        1,
        5.0,
        caster_xs=(-0.12, 0.12),
        com_offset=0.0,
        caster_spring=2000.0,
        rc=0.0125,
    )


def clip_spin() -> Clip:
    sim = make_sim(SERVO_MID)
    r, half = sim.p.wheel_r, sim.p.track / 2
    w = 2.0 * half / r  # 旋回 2 rad/s

    def control(t, s):
        ramp = min(1.0, t / 0.3)
        s.step(-w * ramp, w * ramp)

    def labels(t, s):
        return [
            "5. その場旋回 (指令 2 rad/s)",
            f"t={t:4.1f}s (0.5倍速)  旋回 {s.yaw_rate:+.2f} rad/s  車輪トルク {abs(s.wheel_torques()[0]):.2f} N·m",
        ]

    return Clip(
        "05_spin",
        record(sim, control, 4.0, labels, azimuth=35.0, distance=1.5, elevation=-35.0),
    )


def clip_sill20() -> Clip:
    return _sill_clip(
        "06_sill20",
        "6. 前進=キャスター先頭でも 20mm は越えられない",
        SERVO_MID,
        0.020,
        1,
        5.0,
        rc=0.0125,
    )


# ---- 電源オフ（トルクオフ）のトラブルケース（番号 10〜）。推奨配置 D。数値は poweroff.py と docs/wheel-sim.md -----------


def _po_clip(
    title: str,
    head: str,
    case,
    assume: str,
    azimuth: float = 35.0,
    distance: float = 1.6,
    elevation: float = -20.0,
    t_end: float | None = None,
) -> Clip:
    if t_end is not None:
        case.t_end = t_end

    def labels(t, s):
        if case.t_cut is None:
            state, after = "電源ON", ""
        else:
            state = f"電源OFF {t - case.t_cut:.1f}s後"
            after = f"  切断後 {case.path:.2f} m"
        return [
            head,
            assume,
            "配置D: 車輪径100・キャスター径60×2・k1000N/m・幅280mm",
            f"t={t:4.1f}s(0.5倍速) {state} 速さ{_speed(s):.2f}m/s ピッチ{s.pitch_rel:+.1f}°{after}",
        ]

    return Clip(
        title,
        record(
            case.sim, case.control, case.t_end, labels, azimuth, distance, elevation
        ),
    )


def _speed(s) -> float:
    from .poweroff import speed

    return speed(s)


def _po():
    from . import poweroff

    return poweroff


def clip_po_cruise_vmax() -> Clip:
    po = _po()
    v = po.SERVO.top_speed(0.05) * 0.95
    return _po_clip(
        "10a_cut_cruise_vmax",
        f"10a. 巡航 {v:.2f}m/s（最高速付近）で車輪のトルクが切れる",
        po.cruise_cut(v, visual=True, t_end=3.5),
        "走行抵抗だけで減速（転がり抵抗0.02・86rpm=仮定）",
    )


def clip_po_cruise_03() -> Clip:
    po = _po()
    return _po_clip(
        "10b_cut_cruise_0p3",
        "10b. 巡航 0.3 m/s で車輪のトルクが切れる",
        po.cruise_cut(0.3, visual=True, t_end=3.0),
        "走行抵抗だけで減速（転がり抵抗0.02=仮定）",
    )


def clip_po_accel() -> Clip:
    po = _po()
    return _po_clip(
        "11a_cut_while_accelerating",
        "11a. 全開で加速中にトルクが切れる",
        po.accel_cut(full=True, visual=True),
        "全開の加速。最高速の6割で切る",
        t_end=3.5,
    )


def clip_po_brake() -> Clip:
    po = _po()
    v = po.SERVO.top_speed(0.05) * 0.95
    return _po_clip(
        "11b_cut_while_braking",
        f"11b. {v:.2f}m/s から全開で停止 → 減速中にトルクが切れる",
        po.brake_cut(v, full=True, visual=True),
        "減速で速さが半分になった所で切る",
        t_end=4.5,
    )


def clip_po_backdrive(level: str, tag: str) -> Clip:
    po = _po()
    v = po.SERVO.top_speed(0.05) * 0.95
    n = po.BACKDRIVE[level]
    return _po_clip(
        f"12{tag}_backdrive_{'weak' if tag == 'a' else 'strong_lock'}",
        f"12{tag}. {v:.2f}m/s で電源オフ・逆駆動の抵抗 {level}（{n}N·m/個=仮定）",
        po.backdrive_cut(v, level, visual=True),
        "抵抗の大きさは出典なし（仮定）。焦点: 前へ倒れないか",
        azimuth=60.0,
        distance=1.5,
    )


def clip_po_turn() -> Clip:
    po = _po()
    return _po_clip(
        "13_cut_turning",
        "13. 旋回中（0.35 m/s・1.5 rad/s）にトルクが切れる",
        po.turn_cut(servo=po.SERVO_FAST, visual=True),
        "走行抵抗だけで減速（横加速度0.05g）",
        azimuth=40.0,
        distance=1.7,
        elevation=-35.0,
    )


def clip_po_sill() -> Clip:
    po = _po()
    return _po_clip(
        "14_cut_on_sill10",
        "14. 10mm の敷居に車輪が乗り始めた所でトルクが切れる",
        po.sill_cut(visual=True),
        "走行抵抗だけ（0.02=仮定）。乗ったまま止まるか・戻るか",
        azimuth=30.0,
        distance=1.2,
        t_end=4.5,
    )


def clip_po_legs() -> Clip:
    po = _po()
    return _po_clip(
        "15a_legs_droop_standing",
        "15a. 脚のトルクが切れて、脚が自重で垂れる（静止・摩擦なし）",
        po.legs_droop(0.0, visual=True),
        "脚は股関節だけ動く剛体（仮定）。車輪もトルクなし",
        azimuth=75.0,
        distance=1.3,
        t_end=3.0,
    )


def clip_po_legs_moving() -> Clip:
    po = _po()
    return _po_clip(
        "15b_legs_droop_moving",
        "15b. 0.3m/s で走行中に、脚と車輪のトルクが同時に切れる",
        po.legs_droop(0.0, v=0.3, visual=True),
        "脚が床に当たって引きずる。車輪は走行抵抗だけ",
        azimuth=75.0,
        distance=1.4,
        t_end=4.5,
    )


def clip_po_slope(alpha: float, facing: str) -> Clip:
    po = _po()
    up = facing == "up"
    return _po_clip(
        f"16{'b' if up else 'a'}_slope{alpha:g}_{'nose_up' if up else 'nose_down'}",
        f"16{'b' if up else 'a'}. {alpha:g}°の坂（機首{'上' if up else '下'}）で停止中に電源オフ",
        po.slope_cut(alpha, facing, visual=True),
        "車輪は自由（転がり抵抗のみ=仮定）。坂を転がる",
        azimuth=70.0,
        distance=1.8,
        elevation=-15.0,
        t_end=3.5,
    )


# ---- 受け入れ試験の NG ケース（番号 20〜）。配置 D --------------------------------------------------------------


def _lift_frames(
    f0: float,
    a_g: float,
    direction: str,
    head: str,
    width_labels: bool = True,
    T: float = 0.3,
    cond_lines: list[str] | None = None,
):
    """B1/B2: 加速（accel）／減速（brake）a_g [g] を理想モータで与え、浮いた支え（荷重が体重の 1% 未満、10 ms 平均）を赤くする。"""
    from collections import deque

    from .acceptance import G
    from .run_carpet_study import spring_kw
    from .scenarios import ideal_params
    from .servo import ideal_servo

    p = CarriageParams(**spring_kw(0.05, 0.03, 0.16, 1000, 0.025, f0=f0))
    q = ideal_params(p)
    sim = Sim(q, load_duck(), ideal_servo(), visual=True)
    sim.settle(0.5)
    r, a = q.wheel_r, a_g * G
    v0 = a * T if direction == "brake" else 0.0
    if direction == "brake":
        sim.d.qvel[0] = v0
        for v in sim.vadr:
            sim.d.qvel[v] = v0 / r
    pre, post = 0.5, 3.0
    names = {
        "caster0": "後キャスター",
        "caster1": "前キャスター",
        "wheel_l": "左車輪",
        "wheel_r": "右車輪",
    }
    gid = {n: sim.m.geom(n).id for n in names}
    base = {n: sim.m.geom_rgba[g].copy() for n, g in gid.items()}
    win = deque(maxlen=2)
    st = {
        "until": {n: -1.0 for n in names},
        "mean": {n: 0.0 for n in names},
        "ever": set(),
        "k": 0,
    }

    def control(t, s):
        if direction == "accel":
            v_ref = 0.0 if t < pre else min(a * (t - pre), a * T)
        else:
            v_ref = v0 if t < pre else max(v0 - a * (t - pre), 0.0)
        w = v_ref / r
        s.step(w, w)
        st["k"] += 1
        if st["k"] % 10 == 0:
            win.append(s.normal_forces())
            if len(win) == 2:
                for n in names:
                    st["mean"][n] = (win[0][n] + win[1][n]) / 2
                    if st["mean"][n] < 0.01 * s.weight and t > pre:
                        st["until"][n] = t + 0.25
                        st["ever"].add(n)
        for n, g in gid.items():
            s.m.geom_rgba[g] = (0.95, 0.1, 0.1, 1.0) if t < st["until"][n] else base[n]

    def labels(t, s):
        cmd = (
            "指令: 一定速"
            if (t < pre and direction == "brake")
            else (
                "指令: 停止中"
                if t < pre
                else f"指令: {'加速' if direction == 'accel' else '減速'} {a_g:g} g"
            )
        )
        if direction == "accel" and t > pre + T:
            cmd = "指令: 一定速"
        if direction == "brake" and t > pre + T:
            cmd = "指令: 停止中"
        lifted = [names[n] for n in names if t < st["until"][n]]
        m = st["mean"]
        return [
            head,
            f"予荷重{f0:g}N/個（仮定）・理想モータ・赤=浮き（荷重<体重の1%）",
            f"t={t:4.1f}s(0.5倍速) {cmd}  速さ {abs(s.vx):.2f} m/s",
            f"荷重[N] 後C {m['caster0']:.1f} 前C {m['caster1']:.1f} 車輪 {m['wheel_l']:.1f}  浮き: {'・'.join(lifted) if lifted else 'なし'}",
            *(cond_lines or []),
        ]

    return sim, control, labels, pre + T + post


def _lift_clip(
    title, head, f0, a_g, direction, azimuth=60.0, distance=1.5, cond_lines=None
) -> Clip:
    sim, control, labels, dur = _lift_frames(
        f0, a_g, direction, head, cond_lines=cond_lines
    )
    return Clip(title, record(sim, control, dur, labels, azimuth, distance))


def clip_lift(num: str, direction: str, a_g: float, tag: str) -> Clip:
    name = "B1 加速" if direction == "accel" else "B2 減速"
    note = {
        0.22: "（浮き始めの限界 0.223 g の直前。浮かない）",
        0.3: "（運用上限。基準 NG: 浮く）",
    }[a_g]
    return _lift_clip(
        f"{num}_{'b1_accel' if direction == 'accel' else 'b2_brake'}_{tag}",
        f"{num[:2]}. 配置D {name} {a_g:g} g {note}",
        5.0,
        a_g,
        direction,
    )


def clip_preload_compare() -> Clip:
    from PIL import Image

    out = []
    for f0 in (5.0, 10.0):
        sim, control, labels, dur = _lift_frames(
            f0,
            0.3,
            "accel",
            f"22. 加速 0.3 g・予荷重 {f0:g} N/個（{'現状の仮定' if f0 == 5 else '提案'}）",
        )
        out.append(record(sim, control, dur, labels, 60.0, 1.5))
    n = min(len(out[0]), len(out[1]))
    frames = []
    for i in range(n):
        im = Image.new("RGB", (2 * W, H))
        im.paste(out[0][i], (0, 0))
        im.paste(out[1][i], (W, 0))
        frames.append(im)
    return Clip("22_preload_5N_vs_10N_accel0p3g", frames)


def clip_slope_roll(alpha: float, facing: str) -> Clip:
    po = _po()
    up = facing == "up"
    case = po.slope_cut(alpha, facing, visual=True)
    case.t_end = 4.5

    def labels(t, s):
        if case.t_cut is None:
            state, after = "電源ON（車輪で保持）", ""
        else:
            state = f"電源OFF {t - case.t_cut:.1f}s後"
            after = f"  転がった距離 {case.path:.2f} m  速さ {_speed(s):.2f} m/s"
        return [
            f"23. {alpha:g}°の坂（機首{'上' if up else '下'}）で電源オフ → 車輪が転がる（A2/D6 の NG）",
            "車輪は自由（転がり抵抗0.02=仮定・逆駆動の抵抗なし=仮定）。基準: 10°まで動かない",
            "配置D: 車輪径100・キャスター径60×2・k1000N/m・幅280mm",
            f"t={t:4.1f}s(0.5倍速) {state}{after}",
        ]

    return Clip(
        f"23{'bdf'[(5, 10, 15).index(int(alpha))] if up else 'ace'[(5, 10, 15).index(int(alpha))]}_slope{alpha:g}_{'nose_up' if up else 'nose_down'}_roll",
        record(case.sim, case.control, case.t_end, labels, 70.0, 1.8, -15.0),
    )


# ---- 予荷重 10N（2026-12-12 の変更）の動画（番号 24〜）。条件を画面に出す -----------------------------------------


def _d_cond_lines(f0: float, ideal: bool) -> list[str]:
    from .poweroff import layout_d
    from .servo import ideal_servo
    from .sim_conditions import overlay_lines

    lines = overlay_lines(layout_d(preload_n=f0), po_servo())
    if ideal:  # B1・B2 は理想モータ（接地の幾何だけを見る）
        lines[1] = lines[1].split(" 転がり")[0] + " 理想モータ（トルク制限なし）"
    return lines


def po_servo():
    return _po().SERVO


def clip_preload10_lift(num: str, direction: str) -> Clip:
    name = "B1 加速" if direction == "accel" else "B2 減速"
    return _lift_clip(
        f"{num}_{'b1_accel' if direction == 'accel' else 'b2_brake'}_0p30g_preload10N",
        f"{num[:2]}. 配置D 予荷重10N {name} 0.3 g（浮かない＝基準 OK）",
        10.0,
        0.3,
        direction,
        cond_lines=_d_cond_lines(10.0, True),
    )


def clip_preload10_sill(h: float = 0.010, v: float = 0.13) -> Clip:
    from .poweroff import layout_d
    from .scenarios import Sim as _Sim

    p = layout_d(preload_n=10.0)
    po = _po()
    lead = max(p.caster_xs + (p.wheel_r,))
    sim = _Sim(
        p, load_duck(), po.SERVO, steps=((lead + 0.25 + 0.03, 0.06, h),), visual=True
    )
    sim.settle(0.6)
    w_final = v / p.wheel_r
    cond = _d_cond_lines(10.0, False)

    def control(t, s):
        s.step_straight(w_final * min(1.0, t / 0.5))

    def labels(t, s):
        return [
            f"24c. 配置D 予荷重10N 敷居{h * 1000:.0f}mm（前進 {v:g} m/s）→ 越えられない（C1・C2 が NG）",
            f"t={t:4.1f}s(0.5倍速)  位置 {s.x * 100:+.0f} cm  速さ {s.vx:+.2f} m/s",
            *cond,
        ]

    return Clip(
        "24c_sill10_preload10N",
        record(sim, control, 5.5, labels, azimuth=30.0, distance=1.3),
    )


NEW_CLIPS = {
    "24": [
        lambda: clip_preload10_lift("24a", "accel"),
        lambda: clip_preload10_lift("24b", "brake"),
        clip_preload10_sill,
    ],
}

# ---- 実形状（上流 STL の凸包。duck_shape="hull"）の動画（番号 30〜）。配置 D・予荷重 5N（暫定）----------------------


def _hull_p():
    from dataclasses import replace as _r

    return _r(_po().layout_d(), duck_shape="hull")


def _hull_cond(extra: str = "") -> list[str]:
    from .sim_conditions import overlay_lines

    p = _hull_p()
    lines = overlay_lines(p, _po().SERVO)
    return [*lines, "機体の形: 実形状（上流STLの凸包131個・各24頂点以下）" + extra]


def clip_hull_drive() -> Clip:
    """(a) 通常走行: 運用上限 0.2 g（1.96 m/s²）で 0.3 m/s まで加速し、同じ大きさで止まる。"""
    p, a = _hull_p(), 0.2 * 9.81
    sim = Sim(p, load_duck(), _po().SERVO, visual=True)
    sim.settle(0.5)

    def control(t, s):
        s.step_straight(speed_profile(t - 0.3, 0.30, a, 3.0) / p.wheel_r)

    cond = _hull_cond()

    def labels(t, s):
        return [
            "30a. 実形状・通常走行（加速 0.2 g で 0.3 m/s、同じ大きさで停止）",
            f"t={t:4.1f}s(0.5倍速)  速度 {s.vx:.2f} m/s  ピッチ {s.pitch_deg:+.1f}°",
            *cond,
        ]

    return Clip("30a_hull_drive_0p2g", record(sim, control, 5.0, labels, 60.0, 1.5))


def clip_hull_sill(h: float = 0.010, v: float = 0.13) -> Clip:
    """(b) 10mm の敷居（前進）。脚の先・車輪・デッキの隙間を見る。"""
    p = _hull_p()
    lead = max(p.caster_xs + (p.wheel_r,))
    sim = Sim(
        p,
        load_duck(),
        _po().SERVO,
        steps=((lead + 0.25 + 0.03, 0.06, h),),
        visual=True,
    )
    sim.settle(0.6)
    w = v / p.wheel_r

    def control(t, s):
        s.step_straight(w * min(1.0, t / 0.5))

    cond = _hull_cond()

    def labels(t, s):
        return [
            f"30b. 実形状・敷居{h * 1000:.0f}mm（前進 {v:g} m/s）→ 越える。脚は床・敷居に触れない",
            f"t={t:4.1f}s(0.5倍速)  位置 {s.x * 100:+.0f} cm  速さ {s.vx:+.2f} m/s",
            *cond,
        ]

    return Clip(
        "30b_hull_sill10", record(sim, control, 5.5, labels, azimuth=30.0, distance=1.3)
    )


def _hull_droop(title, head, v, t_end) -> Clip:
    from . import poweroff as po

    with po.use(_hull_p(), load_duck()):
        case = po.legs_droop(0.0, v=v, visual=True)
    cond = _hull_cond()

    def labels(t, s):
        state = "電源ON" if case.t_cut is None else f"電源OFF {t - case.t_cut:.1f}s後"
        return [head, f"t={t:4.1f}s(0.5倍速) {state}  速さ{_speed(s):.2f}m/s", *cond]

    case.t_end = t_end
    return Clip(
        title, record(case.sim, case.control, t_end, labels, azimuth=75.0, distance=1.4)
    )


def clip_hull_droop_standing() -> Clip:
    return _hull_droop(
        "30c_hull_legs_droop_standing",
        "30c. 実形状・脚のトルクが切れて垂れる（静止・摩擦なし）",
        0.0,
        3.0,
    )


def clip_hull_droop_moving() -> Clip:
    return _hull_droop(
        "30d_hull_legs_droop_moving",
        "30d. 実形状・0.3 m/s で走行中に脚と車輪のトルクが切れる",
        0.3,
        4.5,
    )


HULL_CLIPS = {
    "30": [
        clip_hull_drive,
        clip_hull_sill,
        clip_hull_droop_standing,
        clip_hull_droop_moving,
    ]
}

# ---- キャスターのストローク 10mm の検討の動画（番号 40〜）。予荷重つきの型・ダンパなし --------------------------------


def _stroke_clip(title, head, stroke, load, fric, prot, v, h=0.010, t_end=5.5) -> Clip:
    from dataclasses import replace as _r

    from .run_stroke_study import caster_kw
    from .sim_conditions import overlay_lines

    po = _po()
    p = _r(
        po.layout_d(preload_n=load),
        duck_shape="hull",
        **caster_kw(stroke, load, fric, 1000.0, 0.0, prot),
    )
    lead = max(p.caster_xs + (p.wheel_r,))
    sim = Sim(
        p, load_duck(), po.SERVO, steps=((lead + 0.25 + 0.03, 0.06, h),), visual=True
    )
    sim.settle(0.6)
    w = v / p.wheel_r
    adr = [sim.m.joint(f"cj{i}").qposadr[0] for i in range(2)]
    st = {"qmax": 0.0, "bottom": False}
    cond = overlay_lines(p, po.SERVO)

    def control(t, s):
        s.step_straight(w * min(1.0, t / 0.5))
        q = max(float(s.d.qpos[a]) for a in adr)
        st["qmax"] = max(st["qmax"], q)
        st["bottom"] = st["bottom"] or q >= p.caster_travel - 0.0003

    def labels(t, s):
        q = [float(s.d.qpos[a]) * 1000 for a in adr]
        return [
            head,
            f"t={t:4.1f}s 速さ{s.vx:+.2f}m/s 縮み 後{q[0]:.1f}/前{q[1]:.1f}mm（上限{stroke:g}）",
            f"縮み最大{st['qmax'] * 1000:.1f}mm 底付き:{'あり' if st['bottom'] else 'なし'} 摩擦{fric:g}N（仮定）ダンパなし",
            *cond,
        ]

    return Clip(title, record(sim, control, t_end, labels, azimuth=30.0, distance=1.3))


STROKE_CLIPS = {
    "40": [
        lambda: _stroke_clip(
            "40a_stroke10_P5_sill10",
            "40a. ストローク10mm・予荷重5N・敷居10mm（前進 0.13 m/s）→ 越える",
            10,
            5,
            1.0,
            0.5,
            0.13,
        ),
        lambda: _stroke_clip(
            "40b_stroke8_bottoming_0p3",
            "40b. 底付き: ストローク8mm（参考。BOM の範囲外）・敷居10mm・0.3 m/s",
            8,
            5,
            1.0,
            0.5,
            0.30,
            t_end=4.0,
        ),
        lambda: _stroke_clip(
            "40c_stroke15_d5_P0_sill10",
            "40c. B1'・B2' も OK の構成: 下へ5mm・上へ10mm（計15mm）・スペーサーなし・敷居10mm",
            15,
            5,
            1.0,
            5.0,
            0.13,
        ),
    ]
}

NG_CLIPS = {
    "20": [
        lambda: clip_lift("20a", "accel", 0.22, "0p22g"),
        lambda: clip_lift("20b", "accel", 0.3, "0p30g"),
    ],
    "21": [
        lambda: clip_lift("21a", "brake", 0.22, "0p22g"),
        lambda: clip_lift("21b", "brake", 0.3, "0p30g"),
    ],
    "22": [clip_preload_compare],
    "23": [
        lambda a=a, f=f: clip_slope_roll(a, f)
        for f in ("down", "up")
        for a in (5.0, 10.0, 15.0)
    ],
}


CLIPS = {
    "1": [clip_gentle],
    "2": [clip_full_throttle],
    "3": [clip_sill_caster_first, clip_sill_wheel_first],
    "4": [clip_sill_s2],
    "5": [clip_spin],
    "6": [clip_sill20],
    "10": [clip_po_cruise_vmax, clip_po_cruise_03],
    "11": [clip_po_accel, clip_po_brake],
    "12": [
        lambda: clip_po_backdrive("弱", "a"),
        lambda: clip_po_backdrive("強（ロック）", "b"),
    ],
    "13": [clip_po_turn],
    "14": [clip_po_sill],
    "15": [clip_po_legs, clip_po_legs_moving],
    "16": [lambda: clip_po_slope(10, "down"), lambda: clip_po_slope(10, "up")],
}
CLIPS.update(NG_CLIPS)
CLIPS.update(NEW_CLIPS)
CLIPS.update(HULL_CLIPS)
CLIPS.update(STROKE_CLIPS)


def _write_video_conditions(out: Path) -> None:
    """動画と同じ場所に、条件を書く。24 番台（予荷重 10N・箱）と 30 番台（実形状・予荷重 5N）の 2 組。
    画面にも、主要な値を出している。動画 01〜23 は、予荷重 5N の時点（20〜22 は画面に予荷重を表示）。"""
    from dataclasses import replace as _r

    from .poweroff import SERVO, layout_d
    from .sim_conditions import (
        D_PRELOAD_N_COMPARE,
        conditions,
        run_meta,
        to_json,
        to_markdown,
    )

    sets = {
        "24": (
            layout_d(preload_n=D_PRELOAD_N_COMPARE),
            "動画 24 番台（予荷重 10N・外形箱）",
            {"B1・B2 の加速度 [g]": 0.3, "敷居の高さ [mm]": 10, "接近速度 [m/s]": 0.13},
        ),
        "30": (
            _r(layout_d(), duck_shape="hull"),
            "動画 30 番台（予荷重 5N・実形状の凸包）",
            {
                "通常走行の加減速 [g]": 0.2,
                "敷居の高さ [mm]": 10,
                "接近速度 [m/s]": 0.13,
                "走行中の脚の切断の速さ [m/s]": 0.3,
            },
        ),
    }
    for k, (p, note, sw) in sets.items():
        conds = conditions(p, load_duck(), SERVO, sw)
        meta = {**run_meta(), "注記": note}
        (out / f"videos-conditions-{k}.json").write_text(
            json.dumps(to_json(conds, meta), indent=1, ensure_ascii=False) + "\n"
        )
        (out / f"videos-conditions-{k}.md").write_text(to_markdown(conds, meta))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, help="出力先（リポジトリの外）")
    ap.add_argument("--only", default="", help="例: 1,3 / 10,12（既定は全部）")
    ap.add_argument(
        "--overwrite",
        action="store_true",
        help="既存のファイルを上書きする（既定は、あれば飛ばす）",
    )
    a = ap.parse_args()
    out = Path(a.out).resolve()
    if out.is_relative_to(Path(__file__).resolve().parents[2]):
        sys.exit(
            "出力先がリポジトリの中です。リポジトリの外（/tmp など）を指定してください"
        )
    out.mkdir(parents=True, exist_ok=True)
    import mujoco

    try:
        mujoco.Renderer(
            mujoco.MjModel.from_xml_string(
                "<mujoco><worldbody><geom size='.1'/></worldbody></mujoco>"
            ),
            64,
            64,
        ).close()
    except Exception as e:  # noqa: BLE001
        sys.exit(
            f"オフスクリーン描画を初期化できません: {e}\nMUJOCO_GL=egl か osmesa を試し、libEGL / libOSMesa が無ければ報告してください"
        )
    _write_video_conditions(out)
    for k in a.only.split(",") if a.only else CLIPS:
        for fn in CLIPS[k]:
            clip = fn()
            path = out / f"{clip.title}.gif"
            if path.exists() and not a.overwrite:
                print("既にあるので飛ばす:", path, flush=True)
                continue
            save_gif(clip.frames, path)
            print(path, len(clip.frames), "frames", flush=True)


if __name__ == "__main__":
    main()
