#!/usr/bin/env python3
"""首・頭の4台(ID 30〜33)だけを、小さくゆっくり動かす（OpenDuckMini v2・Pi 上で実行）。

脚の10台にはトルクをかけない。5V 4A 電源でも動く軽さにしてある。
中点を取り直したあとの位置 0.0 rad を中心に、1 関節ずつ ±AMP_RAD の正弦波で往復し、
最後に 4 関節を同時に動かす。どう終わっても（Ctrl-C を含む）首・頭のトルクを切る。

使い方（Pi 上、venv-duck で）:  ~/venv-duck/bin/python head_demo.py
前提: 首・頭の周りに手や配線を置かない。機体は倒れないよう保持しておく。
"""
from __future__ import annotations

import math
import time

from mini_bdx_runtime.duck_config import DuckConfig
from mini_bdx_runtime.rustypot_position_hwi import HWI

HEAD_JOINTS = ["neck_pitch", "head_pitch", "head_yaw", "head_roll"]
AMP_RAD = 0.2  # 約 11°
FREQ_HZ = 0.5
CYCLES = 2
KP = 10  # 公式の通常 32 より低い。弱く動く
RATE_HZ = 50
RAMP_S = 1.0  # 振幅を 0 から立ち上げる秒数（急な動き出しを避ける）


def run_motion(hwi: HWI, ids: list[int], active: list[int], seconds: float) -> None:
    """active に含まれる ID だけ正弦波、他は 0 に保つ。"""
    t0 = time.time()
    while (t := time.time() - t0) < seconds:
        ramp = min(1.0, t / RAMP_S)
        wave = AMP_RAD * ramp * math.sin(2 * math.pi * FREQ_HZ * t)
        hwi.io.write_goal_position(ids, [wave if i in active else 0.0 for i in ids])
        time.sleep(1 / RATE_HZ)
    hwi.io.write_goal_position(ids, [0.0] * len(ids))
    time.sleep(0.5)


def main() -> None:
    hwi = HWI(DuckConfig(config_json_path=None, ignore_default=True))
    ids = [hwi.joints[n] for n in HEAD_JOINTS]
    start = hwi.io.read_present_position(ids)
    print("開始位置[rad]:", {n: round(float(p), 3) for n, p in zip(HEAD_JOINTS, start)})
    if any(abs(float(p)) > 0.35 for p in start):
        raise SystemExit("開始位置が 0 から 20° 以上離れています。中点校正と姿勢を確認してください")
    seconds = CYCLES / FREQ_HZ + RAMP_S
    try:
        hwi.io.set_kps(ids, [KP] * len(ids))
        hwi.io.set_kds(ids, [0] * len(ids))
        hwi.io.write_goal_position(ids, [float(p) for p in start])  # 動かさずにトルクを入れる
        hwi.io.enable_torque(ids)
        for name, sid in zip(HEAD_JOINTS, ids):
            print(f"{name} (ID {sid}) を動かします")
            run_motion(hwi, ids, [sid], seconds)
        print("4 関節を同時に動かします")
        run_motion(hwi, ids, ids, seconds)
    finally:
        hwi.io.disable_torque(ids)
        print("首・頭のトルクを切りました")


if __name__ == "__main__":
    main()
