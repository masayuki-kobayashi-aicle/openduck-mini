#!/usr/bin/env python3
"""全 14 関節のソフトオフセットを、トルク OFF のまま測る（OpenDuckMini v2・Pi 上で実行）。

公式の find_soft_offsets.py は、起動直後に turn_on() で全サーボへトルクをかけ、ゼロ姿勢へ
素早く動かしてから 1 関節ずつ手で合わせる。5V 4A 電源や吊っていない状態では危険なので、
動かさずに「基準姿勢に手で保持した状態の生の読み値」をそのままオフセットにする。

HWI は set_position で `指令 + offset` をサーボへ送り、zero_pos は全関節 0。
よってゼロ指令でサーボが向かうべき値 = 基準姿勢での生の読み値 = offset。

使い方（Pi 上、venv-duck で）:
  ~/venv-duck/bin/python measure_soft_offsets.py            # 測って表示するだけ
  ~/venv-duck/bin/python measure_soft_offsets.py --write    # 表示した値を ~/duck_config.json へ書く
サーボのトルクは最初に切る。機体は手で基準姿勢（直立・正面・足裏平行）に保持して実行する。
"""
from __future__ import annotations

import argparse
import json
import shutil
import time
from datetime import datetime
from pathlib import Path

import numpy as np
from mini_bdx_runtime.duck_config import DuckConfig
from mini_bdx_runtime.rustypot_position_hwi import HWI

CONFIG_PATH = Path.home() / "duck_config.json"
SAMPLES = 60
SAMPLE_INTERVAL_S = 0.05
# 保持が動いている/読み取りが荒い判定（rad、約 1.1°）
MAX_STD_RAD = 0.02
# 25 歯スプライン 1 歯 = 0.251 rad。これを超えると基準姿勢が違うか、ホーンが 1 歯ずれている
MAX_ABS_OFFSET_RAD = 0.25


def measure(hwi: HWI) -> tuple[dict[str, float], dict[str, float]]:
    names = list(hwi.joints.keys())
    ids = list(hwi.joints.values())
    rows = []
    for _ in range(SAMPLES):
        rows.append(np.array(hwi.io.read_present_position(ids), dtype=float))
        time.sleep(SAMPLE_INTERVAL_S)
    data = np.vstack(rows)
    mean = {n: float(v) for n, v in zip(names, data.mean(axis=0))}
    std = {n: float(v) for n, v in zip(names, data.std(axis=0))}
    return mean, std


def write_offsets(offsets: dict[str, float]) -> Path:
    backup = CONFIG_PATH.with_name(
        f"{CONFIG_PATH.name}.bak.{datetime.now():%Y%m%d_%H%M%S}"
    )
    shutil.copy2(CONFIG_PATH, backup)
    cfg = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    cfg["joints_offsets"] = {k: round(v, 4) for k, v in offsets.items()}
    CONFIG_PATH.write_text(json.dumps(cfg, indent=4) + "\n", encoding="utf-8")
    return backup


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--write", action="store_true", help="結果を duck_config.json へ書く")
    args = parser.parse_args()

    hwi = HWI(DuckConfig(config_json_path=None, ignore_default=True))
    hwi.turn_off()
    time.sleep(0.3)

    mean, std = measure(hwi)
    print(f"{'joint':<16}{'id':>4}{'offset[rad]':>14}{'[deg]':>9}{'std[deg]':>10}  判定")
    problems = []
    for name, sid in hwi.joints.items():
        off, sd = mean[name], std[name]
        flag = ""
        if sd > MAX_STD_RAD:
            flag = "動いている/荒い"
        elif abs(off) > MAX_ABS_OFFSET_RAD:
            flag = "大きすぎ(姿勢違い/ホーン1歯ずれ?)"
        if flag:
            problems.append(name)
        print(
            f"{name:<16}{sid:>4}{off:>14.4f}{np.degrees(off):>9.1f}"
            f"{np.degrees(sd):>10.2f}  {flag}"
        )

    if not args.write:
        print("\n(書き込みなし。--write で duck_config.json へ保存)")
        return 0
    if problems:
        print(f"\n書き込みを中止: 要確認の関節 {problems}")
        return 1
    backup = write_offsets(mean)
    print(f"\n書き込みました: {CONFIG_PATH}（バックアップ: {backup}）")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
