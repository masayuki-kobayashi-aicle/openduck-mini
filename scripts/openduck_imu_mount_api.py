"""IMU の取り付け角補正（~/duck_config.json の "imu_mount_correction"）を測る・保存する・消す API。

流れ: 本体を水平に置く → measure（Pi で加速度を平均。保存しない）→ 画面で値を確認 →
save（confirm: true が必須。duck_config.json をバックアップしてから書く）。
回転の計算と値の検査は walk_tool.py（Pi で方策に掛ける側）と同じ関数を使う。
ロボットは動かさない（IMU を読むだけ）。歩行・吊るしテストの実行中は測らない（I2C の取り合いを避ける）。
"""

from __future__ import annotations

import base64
import importlib.util
import json
import math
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
MEASURE_INTERVAL_SEC = 0.02
MEASURE_MAX_STD = 0.2  # m/s^2。各軸の標準偏差がこれを超えたら、動いているとみなす
MEASURE_TIMEOUT_SEC = 20
SAVE_TIMEOUT_SEC = 10
ROUND = 4

# Pi で実行する。BNO055 をリセットせずに接続し（キャリブを消さない）、方策の obs と同じ座標の加速度を平均する。
# チップの軸の割り当て（axis_remap）が公式 raw_imu.py の設定どおりならそのまま、それ以外はソフトで同じ並べ替えをする。
# 「それ以外」は、初期値（P1: X,Y,Z・符号すべて正。レジスタ 0x41=0x24, 0x42=0x00）と、レジスタが
# 軸の並べ替えとして成り立たない値（実機で 0x41=0x00 → (0,0,0,0,0,0) を観測。3 軸とも X になる設定は
# チップが保持できないので、実際の割り当てではなく読み値が信用できない状態）。どちらも、ライブ表示
# （/api/imu/latest のストリームと wiring.html の remapVec）と同じ「チップは並べ替え前の生値を出す」前提で扱う。
# 並べ替えとして成り立つが上の 2 つと違う割り当てだけはエラーにする。並べ替えの前提が違っていれば、
# 補正後の z が負になるなどで level_rotation（walk_tool.py）が受け付けない。
MEASURE_REMOTE_SCRIPT = r"""
import json, os, sys, time
import adafruit_bno055
import board
import busio
from adafruit_bus_device.i2c_device import I2CDevice

n, interval = int(sys.argv[1]), float(sys.argv[2])
home = os.path.expanduser("~")


def alive(name):
    try:
        os.kill(int(open(os.path.join(home, name)).read().strip()), 0)
        return True
    except (OSError, ValueError):
        return False


busy = [p for p in ("walk_tool.pid", "hang_test.pid") if alive(p)]
if busy:
    print(json.dumps({"ok": False, "error": "実行中のため測りません: " + ", ".join(busy)}))
    raise SystemExit(0)


class AttachedBNO055(adafruit_bno055.BNO055_I2C):
    def __init__(self, i2c, address=0x28):
        self.buffer = bytearray(2)
        self.i2c_device = I2CDevice(i2c, address)  # BNO055.__init__（リセット）を呼ばない


cfg_path = os.path.join(home, "duck_config.json")
cfg = json.load(open(cfg_path, encoding="utf-8")) if os.path.exists(cfg_path) else {}
upside_down = bool(cfg.get("imu_upside_down", False))
X, Y, Z = adafruit_bno055.AXIS_REMAP_X, adafruit_bno055.AXIS_REMAP_Y, adafruit_bno055.AXIS_REMAP_Z
P, N = adafruit_bno055.AXIS_REMAP_POSITIVE, adafruit_bno055.AXIS_REMAP_NEGATIVE
runtime_map = (Y, X, Z, N, N, N) if upside_down else (Y, X, Z, N, P, P)  # 公式 raw_imu.py と同じ
default_map = (X, Y, Z, P, P, P)
sensor = AttachedBNO055(busio.I2C(board.SCL, board.SDA))
# 診断用に、読み値の元のレジスタ（PAGE_ID, OPR_MODE, AXIS_MAP_CONFIG, AXIS_MAP_SIGN）を残す（読むだけ）
registers = {"0x%02x" % r: sensor._read_register(r) for r in (0x07, 0x3D, 0x41, 0x42)}
chip_map = tuple(sensor.axis_remap)
if chip_map == runtime_map:
    to_obs, chip = (lambda a: a), "runtime"
elif chip_map == default_map or sorted(chip_map[:3]) != [X, Y, Z]:
    to_obs = (lambda a: [-a[1], -a[0], -a[2]]) if upside_down else (lambda a: [-a[1], a[0], a[2]])
    chip = "default" if chip_map == default_map else "unreadable"
else:
    print(json.dumps({"ok": False, "error": "BNO055 の軸の割り当てが想定外です: %s" % (chip_map,),
                      "registers": registers}))
    raise SystemExit(0)
rows, bad = [], 0
while len(rows) < n and bad < n:
    a = sensor.acceleration
    if a is None or None in a or not any(a):
        bad += 1
    else:
        rows.append(to_obs([float(x) for x in a]))
    time.sleep(interval)
if len(rows) < n:
    print(json.dumps({"ok": False, "error": "加速度を読めませんでした（%d/%d）" % (len(rows), n)}))
    raise SystemExit(0)
mean = [sum(r[i] for r in rows) / n for i in range(3)]
std = [(sum((r[i] - mean[i]) ** 2 for r in rows) / n) ** 0.5 for i in range(3)]
print(json.dumps({"ok": True, "level_acc": mean, "std": std, "samples": n,
                  "imu_upside_down": upside_down, "chip_remap": chip, "chip_map": list(chip_map),
                  "registers": registers}))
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


def measure(run_pi: RunPi) -> tuple[dict[str, Any], int]:
    """Pi で水平時の加速度を測り、補正値の候補を返す。保存はしない。"""
    res = run_pi(MEASURE_REMOTE_SCRIPT, args=[str(MEASURE_SAMPLES), str(MEASURE_INTERVAL_SEC)],
                 timeout=MEASURE_TIMEOUT_SEC)
    if not res.get("ok"):
        return res, 502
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
            "imu_upside_down": res.get("imu_upside_down"), "chip_remap": res.get("chip_remap"),
            "chip_map": res.get("chip_map"), "registers": res.get("registers")}, 200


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
