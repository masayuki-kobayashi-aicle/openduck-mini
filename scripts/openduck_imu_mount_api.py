"""IMU の取り付け角補正（~/duck_config.json の "imu_mount_correction"）を測る・保存する・消す API。

流れ: 本体を水平に置く → measure（IMU のライブ表示のストリームから加速度を平均。保存しない）→
画面で値を確認 → save（confirm: true が必須。duck_config.json をバックアップしてから書く）。
回転の計算と値の検査は walk_tool.py（Pi で方策に掛ける側）と同じ関数を使う。
ロボットは動かさない（IMU を読むだけ）。

measure は I2C を自分で開かない。別の接続で BNO055 を読むと、実機ではストリームが正常な同じ時刻に
全 0／None しか読めなかった（軸の割り当てレジスタも全 0 に見えた）。ストリームの accel は
チップの並べ替え前の生値（wiring.html の remapVec と同じ前提）なので、raw_imu.py と同じ並べ替えを
ソフトで掛けて、方策の obs と同じ座標にする。
"""

from __future__ import annotations

import base64
import importlib.util
import json
import math
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Callable

import numpy as np

_TOOL_PATH = Path(__file__).resolve().parent / "openduck_controller" / "walk_tool.py"
_spec = importlib.util.spec_from_file_location("openduck_walk_tool", _TOOL_PATH)
walk_tool = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(walk_tool)

RunPi = Callable[..., dict[str, Any]]

MEASURE_SAMPLES = 50
MEASURE_POLL_SEC = 0.02  # ストリームの最新値を見に行く間隔（ストリーム自体は約 12Hz）
MEASURE_MAX_WAIT_SEC = 15.0  # この時間で 50 サンプル集まらなければ失敗にする
MEASURE_MAX_STD = 0.2  # m/s^2。各軸の標準偏差がこれを超えたら、動いているとみなす
CONFIG_TIMEOUT_SEC = 10
SAVE_TIMEOUT_SEC = 10
ROUND = 4

# Pi で実行する。duck_config.json の imu_upside_down を読むだけ。
CONFIG_REMOTE_SCRIPT = r"""
import json, os
cfg_path = os.path.expanduser("~/duck_config.json")
cfg = json.load(open(cfg_path, encoding="utf-8")) if os.path.exists(cfg_path) else {}
print(json.dumps({"ok": True, "imu_upside_down": bool(cfg.get("imu_upside_down", False))}))
"""

# Pi で実行する。duck_config.json をバックアップしてから、キーだけを書き換える（ほかのキーは残す）。
# argv[2] は保存する値の JSON（null なら消す）を URL 安全な base64 にしたもの（ssh のシェルで崩れない）。
SAVE_REMOTE_SCRIPT = r"""
import base64, json, os, shutil, sys, time
key, value = sys.argv[1], json.loads(base64.urlsafe_b64decode(sys.argv[2]).decode("utf-8"))
cfg_path = os.path.expanduser("~/duck_config.json")
if not os.path.exists(cfg_path):
    print(json.dumps({"ok": False, "error": "~/duck_config.json がありません"}))
    raise SystemExit(0)
bak = cfg_path + ".bak." + time.strftime("%Y%m%d_%H%M%S")
shutil.copy2(cfg_path, bak)
with open(cfg_path, encoding="utf-8") as f:
    cfg = json.load(f)
if value is None:
    cfg.pop(key, None)
else:
    cfg[key] = value
tmp = cfg_path + ".tmp"
with open(tmp, "w", encoding="utf-8") as f:
    json.dump(cfg, f, indent=4)
    f.write("\n")
os.replace(tmp, cfg_path)
print(json.dumps({"ok": True, "backup_path": bak, key: cfg.get(key)}))
"""


def encode_arg(value: Any) -> str:
    """Pi に渡す値を、シェルの特殊文字を含まない文字列にする。"""
    return base64.urlsafe_b64encode(json.dumps(value).encode("utf-8")).decode("ascii")


def describe(level_acc: Any) -> dict[str, Any]:
    """水平時の加速度から、補正の大きさ（傾き・ロール・ピッチ）と回転を求める。値がおかしければ ValueError。"""
    rot = walk_tool.level_rotation(level_acc)
    v = np.asarray(level_acc, dtype=float)
    return {
        "level_acc": [round(float(x), ROUND) for x in v],
        "tilt_deg": round(math.degrees(math.acos(min(1.0, float(v[2]) / float(np.linalg.norm(v))))), 2),
        "roll_deg": round(math.degrees(math.atan2(float(v[1]), float(v[2]))), 2),
        "pitch_deg": round(math.degrees(math.atan2(-float(v[0]), math.hypot(float(v[1]), float(v[2])))), 2),
        "rotation": np.round(rot, 6).tolist(),
        "corrected_acc": [round(float(x), ROUND) for x in rot @ v],
    }


def raw_to_obs(acc: Any, upside_down: bool) -> list[float]:
    """チップの生値（並べ替え前）を、公式 raw_imu.py の axis_remap と同じ並べ替えで obs の座標にする。"""
    x, y, z = (float(v) for v in acc)
    return [-y, -x, -z] if upside_down else [-y, x, z]


def collect_stream(get_latest: Callable[[], dict[str, Any]], n: int = MEASURE_SAMPLES,
                   sleep: Callable[[float], None] = time.sleep, clock: Callable[[], float] = time.monotonic,
                   max_wait: float = MEASURE_MAX_WAIT_SEC) -> tuple[list[list[float]], str | None]:
    """ストリームの最新値を見に行き、新しいサンプル（t が変わったもの）の accel を n 個集める。

    get_latest はストリームが止まっていれば起動する（ImuStreamManager.get_latest）。
    戻り値は（集めた生値, 失敗の理由 or None）。
    """
    rows: list[list[float]] = []
    last_t, error = None, None
    deadline = clock() + max_wait
    while len(rows) < n and clock() < deadline:
        res = get_latest()
        sample = res.get("sample") if res.get("ok") else None
        if sample is None:
            error = res.get("error") or ("ライブ表示が一時停止中です" if res.get("paused") else None)
        elif sample.get("t") != last_t:
            last_t = sample.get("t")
            acc = sample.get("accel")
            if isinstance(acc, list) and len(acc) == 3 and all(isinstance(v, (int, float)) for v in acc) and any(acc):
                rows.append([float(v) for v in acc])
        sleep(MEASURE_POLL_SEC)
    if len(rows) < n:
        why = f"ストリームから加速度を集められませんでした（{len(rows)}/{n}、{max_wait:.0f} 秒）"
        return rows, why + (f": {error}" if error else "")
    return rows, None


def measure(get_latest: Callable[[], dict[str, Any]], run_pi: RunPi, **collect_kw: Any) -> tuple[dict[str, Any], int]:
    """IMU のストリームから水平時の加速度を測り、補正値の候補を返す。保存はしない。"""
    cfg = run_pi(CONFIG_REMOTE_SCRIPT, timeout=CONFIG_TIMEOUT_SEC)
    if not cfg.get("ok"):
        return cfg, 502
    upside_down = bool(cfg.get("imu_upside_down", False))
    raw, error = collect_stream(get_latest, **collect_kw)
    if error:
        return {"ok": False, "error": error}, 502
    rows = np.array([raw_to_obs(a, upside_down) for a in raw])
    res = {"level_acc": rows.mean(axis=0).tolist(), "std": rows.std(axis=0).tolist(), "samples": len(rows),
           "imu_upside_down": upside_down, "raw_mean": np.mean(raw, axis=0).round(ROUND).tolist()}
    return evaluate_measurement(res)


def evaluate_measurement(res: dict[str, Any]) -> tuple[dict[str, Any], int]:
    std = [float(x) for x in res.get("std", [])]
    if len(std) != 3 or max(std) > MEASURE_MAX_STD:
        return {"ok": False, "error": f"測定中に揺れています（標準偏差 {std}、上限 {MEASURE_MAX_STD} m/s^2）。"
                                      "本体を水平な台に置いて静止させてから測り直してください"}, 409
    try:
        info = describe(res.get("level_acc"))
    except ValueError as exc:
        return {"ok": False, "error": str(exc)}, 409
    return {"ok": True, **info, "std": [round(x, ROUND) for x in std], "samples": res.get("samples"),
            "imu_upside_down": res.get("imu_upside_down"), "raw_mean": res.get("raw_mean")}, 200


def build_entry(data: dict[str, Any], now: Callable[[], datetime] = datetime.now) -> dict[str, Any]:
    """保存する値を作る。confirm: true が無い・level_acc がおかしければ ValueError。"""
    if data.get("confirm") is not True:
        raise ValueError("保存には確認（confirm: true）が必要です")
    info = describe(data.get("level_acc"))
    return {"level_acc": info["level_acc"], "tilt_deg": info["tilt_deg"], "roll_deg": info["roll_deg"],
            "pitch_deg": info["pitch_deg"], "saved_at": now().strftime("%Y-%m-%d %H:%M:%S")}


def save(data: dict[str, Any], run_pi: RunPi) -> tuple[dict[str, Any], int]:
    try:
        entry = build_entry(data)
    except ValueError as exc:
        return {"ok": False, "error": str(exc)}, 400
    res = run_pi(SAVE_REMOTE_SCRIPT, args=[walk_tool.MOUNT_KEY, encode_arg(entry)], timeout=SAVE_TIMEOUT_SEC)
    return res, 200 if res.get("ok") else 502


def clear(data: dict[str, Any], run_pi: RunPi) -> tuple[dict[str, Any], int]:
    if data.get("confirm") is not True:
        return {"ok": False, "error": "消すには確認（confirm: true）が必要です"}, 400
    res = run_pi(SAVE_REMOTE_SCRIPT, args=[walk_tool.MOUNT_KEY, encode_arg(None)], timeout=SAVE_TIMEOUT_SEC)
    return res, 200 if res.get("ok") else 502
