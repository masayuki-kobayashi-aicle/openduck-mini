"""PR #42 の結果を、MuJoCo のオフスクリーン描画で動画（GIF）にする。リポジトリには出力を置かない。

使い方:
    MUJOCO_GL=egl .venv/bin/python scripts/openduck_sim/render_videos.py --out /tmp/wheel-sim-videos [--only 1,3]

描画に EGL か OSMesa が要る（無ければ、不足パッケージを報告する。このスクリプトは apt を呼ばない）。
動画の書き出しは Pillow（GIF）。ffmpeg は使わない。機体の見た目は外形箱（上流のメッシュの外形）。
スローモーション（0.5 倍）で、各動画の左上に配置名・サーボ・加速度などを重ねる。
"""

from __future__ import annotations

import argparse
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


CLIPS = {
    "1": [clip_gentle],
    "2": [clip_full_throttle],
    "3": [clip_sill_caster_first, clip_sill_wheel_first],
    "4": [clip_sill_s2],
    "5": [clip_spin],
    "6": [clip_sill20],
}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True, help="出力先（リポジトリの外）")
    ap.add_argument("--only", default="", help="例: 1,3")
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
    for k in a.only.split(",") if a.only else CLIPS:
        for fn in CLIPS[k]:
            clip = fn()
            path = out / f"{clip.title}.gif"
            save_gif(clip.frames, path)
            print(path, len(clip.frames), "frames", flush=True)


if __name__ == "__main__":
    main()
