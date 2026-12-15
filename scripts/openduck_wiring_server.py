#!/usr/bin/env python3
"""OpenDuckMini v2 wiring.html server with safe servo wiggle & offset calibration API.

Serves static files from docs/openduck-mini/ and exposes:
  - GET  /api/servo/ping          : Read-only scan of all 14 servos (pos/volt/temp)
  - POST /api/servo/wiggle        : Safe low-torque ±delta single-servo wiggle
  - GET  /api/calib/read          : Read-only 14-joint raw positions + duck_config.json offsets
  - POST /api/calib/torque_off    : Immediately disable torque on all 14 servos
  - POST /api/calib/center_hw     : Set STS3215 hardware midpoint (2048 = 0 rad) at current pose
  - POST /api/calib/test_zero     : Safely hold 1 joint at its target offset for 1.5s then release
  - POST /api/calib/save          : Write joints_offsets to Pi ~/duck_config.json (+ backup)
  - GET  /api/hang/status         : 吊るしテスト（Pi の hang_test.py）の実行状態・ログ・直近の結果
  - POST /api/hang/start|stop     : 吊るしテストの開始（dry/live）・停止
  - POST /api/hang/pad            : 画面リモコン（スティック値・ボタン）を Pi の仮想ゲームパッドへ送る
  - GET  /api/hang/feet           : 足裏スイッチを 1 秒サンプリング（状態と変化の回数）。手動確認用
  - GET  /api/hang/batch ・ POST /api/hang/batch/start : 最終テストの一括実行（事前確認→入力応答→IMU 異常）
  - POST /api/hang/sender/start|stop : 画面リモコンの送信（UDP）の開始・停止
  - GET/POST /api/hang/record     : 吊るしテストの記録（hang-test-records/current.json）の読み書き
  - GET  /api/walk/status         : 歩行確認（Pi の walk_tool.py）の状態・関節・入力・イベント。入力元・コントローラの状態つき
  - POST /api/walk/start|stop     : 歩行確認の開始（方策を動かす）・停止（停止してもトルクは変えない）
  - POST /api/walk/input|pad      : 入力元の切替（none/screen/controller）・画面リモコンの入力
  - POST /api/walk/note ・ GET/POST /api/walk/record ・ POST /api/walk/fetch : メモ・合否の記録・Pi ログの取り込みと解析
  - POST /api/pi/poweroff         : Pi のシャットダウン（確認つき。歩行・姿勢確認の実行中は断る。トルクは変えない）
  - GET  /api/pose/status         : 姿勢確認（Pi の pose_tool.py）の状態・関節角・トルクの最終指令
  - POST /api/pose/start|stop     : 姿勢確認の開始（monitor / hold）・停止（停止してもトルクは変えない）
  - GET  /api/pose/records        : 記録した姿勢の一覧（Pi の ~/pose_records.json）
  - POST /api/pose/record|reset_range : 現在の関節角を名前を付けて記録／表の最小・最大を取り直す（どちらもトルクに触れない）
  - POST /api/pose/torque_off     : トルクを切る（唯一の経路。確認 confirm と supported の両方が必須）
  - POST /api/hang/record/new     : 現在の記録をアーカイブして新しく始める
"""

from __future__ import annotations

import os
import argparse
import functools
import json
import shlex
import subprocess
import threading
import time
from datetime import datetime
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import openduck_hang_api as hang_api
import openduck_imu_mount_api as imu_mount_api
import openduck_pose_api as pose_api
import openduck_walk_api as walk_api

VALID_SERVO_IDS: frozenset[int] = frozenset(
    [10, 11, 12, 13, 14, 20, 21, 22, 23, 24, 30, 31, 32, 33]
)
JOINT_TO_REAL_ID: dict[str, int] = {
    "left_hip_yaw": 24,
    "left_hip_roll": 23,
    "left_hip_pitch": 22,
    "left_knee": 21,
    "left_ankle": 20,
    "neck_pitch": 33,
    "head_pitch": 32,
    "head_yaw": 31,
    "head_roll": 30,
    "right_hip_yaw": 14,
    "right_hip_roll": 13,
    "right_hip_pitch": 12,
    "right_knee": 11,
    "right_ankle": 10,
}
PI_HOST = os.environ.get("OPENDUCK_PI_HOST", "duck@duck.local")  # ssh 先（user@host）
PI_KEY = os.path.expanduser(os.environ.get("OPENDUCK_SSH_KEY", "~/.ssh/id_ed25519"))  # ssh 秘密鍵
BACKUP_PATH = (
    Path(__file__).resolve().parent.parent
    / "docs"
    / "openduck-mini"
    / "duck_config.backup.json"
)
SERVO_LOCK = threading.Lock()
# 首・頭（ID 30–33）のサーボが繋がっているシリアルポート。
#   既定 /dev/ttyACM0 = 単一バス（公式 v2。基板 1 枚に 14 台。#13 の統合後）。
#   旧配線（首・頭だけ別基板の GPIO UART）の機体は OPENDUCK_NECK_PORT=/dev/serial0 を指定する。
NECK_PORT = os.environ.get("OPENDUCK_NECK_PORT", "/dev/ttyACM0")
LEG_PORT = "/dev/ttyACM0"

PING_REMOTE_SCRIPT = r"""
import json
from pypot.feetech import FeetechSTS3215IO
out = {"ok": True, "servos": {}}
for port, ids in [("__LEG_PORT__", [10,11,12,13,14,20,21,22,23,24]), ("__NECK_PORT__", [30,31,32,33])]:
    try:
        with FeetechSTS3215IO(port, baudrate=1000000) as io:
            for sid in ids:
                try:
                    p = round(float(io.get_present_position([sid])[0]), 2)
                    v = round(float(io.get_present_voltage([sid])[0]) / 10.0, 1)
                    t = int(io.get_present_temperature([sid])[0])
                    out["servos"][str(sid)] = {"ok": True, "port": port, "pos": p, "volt": v, "temp": t}
                except Exception as e:
                    out["servos"][str(sid)] = {"ok": False, "port": port, "error": str(e)}
    except Exception as e:
        for sid in ids:
            out["servos"][str(sid)] = {"ok": False, "port": port, "error": f"port error: {e}"}
print(json.dumps(out))
"""

WIGGLE_REMOTE_SCRIPT = r"""
import json, sys, time
from pypot.feetech import FeetechSTS3215IO

mid = int(sys.argv[1])
delta_deg = float(sys.argv[2])
cycles = int(sys.argv[3])
torque_lim = int(sys.argv[4])
port = "__NECK_PORT__" if mid >= 30 else "__LEG_PORT__"

with FeetechSTS3215IO(port, baudrate=1000000) as io:
    p0 = float(io.get_present_position([mid])[0])
    v0 = float(io.get_present_voltage([mid])[0]) / 10.0
    t0 = int(io.get_present_temperature([mid])[0])
    used_dir = "+"
    max_moved = 0.0
    v1 = v0
    t1 = t0
    err = 0.0
    try:
        io.set_torque_limit({mid: torque_lim})
        io.set_goal_speed({mid: 130})
        io.set_goal_position({mid: p0})
        io.enable_torque([mid])
        time.sleep(0.12)

        # Probe direction on first step so mechanical stops don't hide movement
        io.set_goal_position({mid: p0 + delta_deg})
        time.sleep(0.85)
        p_probe = float(io.get_present_position([mid])[0])
        if abs(p_probe - p0) < 2.5:
            used_dir = "-"
            io.set_goal_position({mid: p0 - delta_deg})
            time.sleep(0.85)
            p_probe = float(io.get_present_position([mid])[0])

        max_moved = p_probe - p0
        v1 = float(io.get_present_voltage([mid])[0]) / 10.0
        io.set_goal_position({mid: p0})
        time.sleep(0.85)

        sign = 1.0 if used_dir == "+" else -1.0
        for _ in range(cycles - 1):
            io.set_goal_position({mid: p0 + sign * delta_deg})
            time.sleep(0.85)
            p_cur = float(io.get_present_position([mid])[0])
            if abs(p_cur - p0) > abs(max_moved):
                max_moved = p_cur - p0
            v1 = float(io.get_present_voltage([mid])[0]) / 10.0
            io.set_goal_position({mid: p0})
            time.sleep(0.85)

        p_end = float(io.get_present_position([mid])[0])
        t1 = int(io.get_present_temperature([mid])[0])
        err = p_end - p0
    finally:
        io.disable_torque([mid])
        io.set_torque_limit({mid: 1000})
        io.set_goal_speed({mid: 0})

print(json.dumps({
    "ok": True,
    "id": mid,
    "port": port,
    "dir": used_dir,
    "moved_deg": round(max_moved, 2),
    "return_err_deg": round(err, 2),
    "volt_before": round(v0, 1),
    "volt_load": round(v1, 1),
    "temp": t1,
    "torque_limit": torque_lim,
}))
"""

CALIB_READ_REMOTE_SCRIPT = r"""
import json, math, os
from mini_bdx_runtime.duck_config import DuckConfig
from mini_bdx_runtime.rustypot_position_hwi import HWI

cfg_path = os.path.expanduser("~/duck_config.json")
cfg = DuckConfig(config_json_path=cfg_path, ignore_default=True)
hwi = HWI(cfg)
raw_positions = hwi.io.read_present_position(list(hwi.joints.values()))

joints_out = []
for (jname, sid), raw_rad in zip(hwi.joints.items(), raw_positions):
    raw_rad_f = round(float(raw_rad), 4)
    saved_off = round(float(hwi.joints_offsets.get(jname, 0.0)), 4)
    init_p = round(float(hwi.init_pos.get(jname, 0.0)), 4)
    joints_out.append({
        "name": jname,
        "id": int(sid),
        "raw_rad": raw_rad_f,
        "raw_deg": round(math.degrees(raw_rad_f), 1),
        "saved_offset": saved_off,
        "init_pos": init_p,
        "logical_rad": round(raw_rad_f - saved_off, 4),
    })

print(json.dumps({"ok": True, "joints": joints_out, "config_path": cfg_path}))
"""

CALIB_TORQUE_OFF_REMOTE_SCRIPT = r"""
import json
from mini_bdx_runtime.duck_config import DuckConfig
from mini_bdx_runtime.rustypot_position_hwi import HWI

hwi = HWI(DuckConfig(config_json_path=None, ignore_default=True))
hwi.turn_off()
print(json.dumps({"ok": True, "disabled": len(hwi.joints)}))
"""

CALIB_CENTER_HW_REMOTE_SCRIPT = r"""
import json, math, sys, time
from pypot.feetech import FeetechSTS3215IO
from mini_bdx_runtime.duck_config import DuckConfig
from mini_bdx_runtime.rustypot_position_hwi import HWI

mids = [int(x) for x in sys.argv[1:]]
results = []

# STS3215 protocol: writing 128 (0x80) to Torque_Enable (reg 40) sets current
# physical position as hardware midpoint 2048 (= 0.0 rad) and stores EEPROM Offset.
for mid in mids:
    port = "__NECK_PORT__" if mid >= 30 else "__LEG_PORT__"
    with FeetechSTS3215IO(port, baudrate=1000000) as io:
        before_deg = float(io.get_present_position([mid])[0])
        try:
            io.disable_torque([mid])
            time.sleep(0.05)
            io.set_lock({mid: 0})
            time.sleep(0.05)
            # Standard STS3215 WRITE_DATA packet: reg 40 (0x28 Torque_Enable) = 128 (0x80 midpoint)
            checksum = (~(mid + 4 + 3 + 0x28 + 0x80)) & 0xFF
            pkt = bytes([0xFF, 0xFF, mid, 0x04, 0x03, 0x28, 0x80, checksum])
            ser = getattr(io, "_serial", None)
            if ser is None:
                raise RuntimeError("FeetechSTS3215IO._serial unavailable")
            ser.reset_input_buffer()
            ser.write(pkt)
            ser.flush()
            time.sleep(0.25)
            ser.reset_input_buffer()
        finally:
            io.set_lock({mid: 1})
            time.sleep(0.05)
            io.disable_torque([mid])
        after_deg = float(io.get_present_position([mid])[0])
        results.append({
            "id": mid,
            "before_deg": round(before_deg, 1),
            "after_deg": round(after_deg, 1),
        })

# Read back in rustypot radians so UI sees exact new raw_rad
hwi = HWI(DuckConfig(config_json_path=None, ignore_default=True))
after_rad_list = hwi.io.read_present_position(mids)
for item, r in zip(results, after_rad_list):
    item["after_rad"] = round(float(r), 4)

print(json.dumps({"ok": True, "results": results}))
"""

def _with_ports(script: str) -> str:
    """Pi で実行するスクリプトの、ポートの目印を実際のポートに置き換える。"""
    return script.replace("__NECK_PORT__", NECK_PORT).replace("__LEG_PORT__", LEG_PORT)


PING_REMOTE_SCRIPT = _with_ports(PING_REMOTE_SCRIPT)
WIGGLE_REMOTE_SCRIPT = _with_ports(WIGGLE_REMOTE_SCRIPT)
CALIB_CENTER_HW_REMOTE_SCRIPT = _with_ports(CALIB_CENTER_HW_REMOTE_SCRIPT)

CALIB_TEST_ZERO_REMOTE_SCRIPT = r"""
import json, math, sys, time
from mini_bdx_runtime.duck_config import DuckConfig
from mini_bdx_runtime.rustypot_position_hwi import HWI

joint_name = sys.argv[1]
target_offset_rad = float(sys.argv[2])
hold_sec = float(sys.argv[3])

hwi = HWI(DuckConfig(config_json_path=None, ignore_default=True))
if joint_name not in hwi.joints:
    raise ValueError(f"unknown joint: {joint_name}")
sid = hwi.joints[joint_name]

p_before = float(hwi.io.read_present_position([sid])[0])
delta = target_offset_rad - p_before
if abs(delta) > 1.2:
    raise RuntimeError(
        f"移動量が大きすぎます ({math.degrees(delta):+.1f}°)。安全のため ±68° 以内になるよう手で基準姿勢に近づけてからテストしてください。"
    )

try:
    hwi.io.set_kps([sid], [6])
    hwi.io.set_kds([sid], [0])
    hwi.io.write_goal_position([sid], [target_offset_rad])
    time.sleep(hold_sec)
    p_after = float(hwi.io.read_present_position([sid])[0])
finally:
    hwi.io.disable_torque([sid])

print(json.dumps({
    "ok": True,
    "joint": joint_name,
    "id": sid,
    "before_rad": round(p_before, 4),
    "target_rad": round(target_offset_rad, 4),
    "after_rad": round(p_after, 4),
    "err_deg": round(math.degrees(p_after - target_offset_rad), 1),
}))
"""

CALIB_SAVE_REMOTE_SCRIPT = r"""
import json, os, shutil, sys
from datetime import datetime

offsets = json.loads(sys.argv[1])
cfg_path = os.path.expanduser("~/duck_config.json")
if os.path.exists(cfg_path):
    ts = datetime.now().strftime("%Y%m%d_%H%M%S")
    bak_path = f"{cfg_path}.bak.{ts}"
    shutil.copy2(cfg_path, bak_path)
    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = json.load(f)
else:
    bak_path = None
    cfg = {
        "start_paused": False,
        "imu_upside_down": False,
        "phase_frequency_factor_offset": 0.0,
        "expression_features": {
            "eyes": False,
            "projector": False,
            "antennas": False,
            "speaker": False,
            "microphone": False,
            "camera": False,
        },
        "joints_offsets": {},
    }

cfg["joints_offsets"] = {k: round(float(v), 4) for k, v in offsets.items()}
with open(cfg_path, "w", encoding="utf-8") as f:
    json.dump(cfg, f, indent=4)
    f.write("\n")

print(json.dumps({"ok": True, "config_path": cfg_path, "backup_path": bak_path, "config": cfg}))
"""

IMU_STATUS_REMOTE_SCRIPT = r"""
import json, os, pickle
from datetime import datetime

cfg_path = os.path.expanduser("~/duck_config.json")
upside_down, mount = False, None
if os.path.exists(cfg_path):
    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = json.load(f)
    upside_down = bool(cfg.get("imu_upside_down", False))
    mount = cfg.get("imu_mount_correction")

calib_path = os.path.expanduser("~/imu_calib_data.pkl")
calib_info = {"exists": False, "mtime": None, "offsets": None}
if os.path.exists(calib_path):
    mtime = datetime.fromtimestamp(os.path.getmtime(calib_path)).strftime("%Y-%m-%d %H:%M")
    offsets = None
    try:
        with open(calib_path, "rb") as f:
            raw = pickle.load(f)
        if isinstance(raw, dict):
            offsets = {k: list(v) if isinstance(v, tuple) else v for k, v in raw.items()}
    except Exception:
        pass
    calib_info = {"exists": True, "mtime": mtime, "offsets": offsets}

print(json.dumps({"ok": True, "imu_upside_down": upside_down, "imu_mount_correction": mount, "calib": calib_info}))
"""

# BNO055_I2C のコンストラクタは毎回センサーをリセットする（キャリブも消える）。
# 状態を読むだけの用途では、リセットせず接続だけするクラスを使う。
IMU_ATTACH_SRC = r"""
import adafruit_bno055
from adafruit_bus_device.i2c_device import I2CDevice


class AttachedBNO055(adafruit_bno055.BNO055_I2C):
    def __init__(self, i2c, address=0x28):
        self.buffer = bytearray(2)
        self.i2c_device = I2CDevice(i2c, address)  # BNO055.__init__（リセット）を呼ばない
"""

IMU_STREAM_REMOTE_SCRIPT = IMU_ATTACH_SRC + r"""
import json, os, pickle, time
import adafruit_bno055
import board
import busio

i2c = busio.I2C(board.SCL, board.SDA)
calib_path = os.path.expanduser("~/imu_calib_data.pkl")


def open_sensor(force_reset=False):
    # まずリセットせず接続する（ページの開き直し等でキャリブの進み具合を消さない）。
    # NDOF で正常値が読めなければ、リセットを伴う通常の初期化に切り替える。
    # BNO055 は電源瞬断などでリセットされると CONFIG モードに戻り、全0/None しか返さなくなる。
    # ライブラリはコンストラクタでしかモードを設定しないため、復帰には作り直しが必要。
    if not force_reset:
        try:
            attached = AttachedBNO055(i2c)
            g = attached.gravity
            if attached.mode == adafruit_bno055.NDOF_MODE and g is not None and None not in g and any(g):
                return attached, False
        except Exception:
            pass
    sensor = adafruit_bno055.BNO055_I2C(i2c)
    preloaded = False
    if os.path.exists(calib_path):
        try:
            with open(calib_path, "rb") as f:
                cal = pickle.load(f)
            if isinstance(cal, dict):
                for k in (
                    "offsets_accelerometer",
                    "offsets_gyroscope",
                    "offsets_magnetometer",
                    "radius_accelerometer",
                    "radius_magnetometer",
                ):
                    if k in cal and hasattr(sensor, k):
                        setattr(sensor, k, cal[k])
                preloaded = True
        except Exception:
            pass
    return sensor, preloaded


sensor, preloaded = open_sensor()
print(json.dumps({"event": "ready", "preloaded_calib": preloaded}), flush=True)
bad_streak = 0

while True:
    try:
        acc = sensor.acceleration
        grav = sensor.gravity
        gyr = sensor.gyro
        cal_st = sensor.calibration_status
        temp = sensor.temperature
        # 読み出し失敗(None)や全0を 0 に丸めると故障が見えなくなるため、エラーとして返す
        if None in (acc, grav, gyr, cal_st) or any(x is None for v in (acc, grav, gyr) for x in v):
            raise RuntimeError("BNO055 読み出し失敗(None)。配線/電源/リセットを確認")
        if all(abs(x) < 1e-9 for x in (*acc, *grav)):
            raise RuntimeError("BNO055 が全0を返しています(センサー応答異常)")
        sample = {
            "t": round(time.time(), 4),
            "accel": [round(float(x), 4) for x in acc],
            "gravity": [round(float(x), 4) for x in grav],
            "gyro": [round(float(x), 4) for x in gyr],
            "calib": [int(x) for x in cal_st],
            "temp": int(temp) if temp is not None else None,
        }
        print(json.dumps({"event": "sample", "sample": sample}), flush=True)
        bad_streak = 0
    except Exception as exc:
        print(json.dumps({"event": "error", "error": str(exc)}), flush=True)
        bad_streak += 1
        if bad_streak >= 10:
            time.sleep(1.0)
            try:
                sensor, preloaded = open_sensor(force_reset=True)
                print(json.dumps({"event": "ready", "preloaded_calib": preloaded, "reinit": True}), flush=True)
            except Exception as exc2:
                print(json.dumps({"event": "error", "error": "再初期化失敗: " + str(exc2)}), flush=True)
            bad_streak = 0
    time.sleep(0.08)
"""

IMU_SAVE_CONFIG_REMOTE_SCRIPT = r"""
import json, os, sys
val = sys.argv[1].lower() == "true"
cfg_path = os.path.expanduser("~/duck_config.json")
cfg = {}
if os.path.exists(cfg_path):
    with open(cfg_path, "r", encoding="utf-8") as f:
        cfg = json.load(f)
cfg["imu_upside_down"] = val
with open(cfg_path, "w", encoding="utf-8") as f:
    json.dump(cfg, f, indent=4)
    f.write("\n")
print(json.dumps({"ok": True, "imu_upside_down": val}))
"""

IMU_SAVE_CALIB_REMOTE_SCRIPT = IMU_ATTACH_SRC + r"""
import json, os, pickle
import board
import busio

i2c = busio.I2C(board.SCL, board.SDA)
sensor = AttachedBNO055(i2c)  # リセットしない（読む前にキャリブが消えるため）
cal_st = list(sensor.calibration_status or (0, 0, 0, 0))
data = {
    "offsets_accelerometer": sensor.offsets_accelerometer,
    "offsets_gyroscope": sensor.offsets_gyroscope,
    "offsets_magnetometer": sensor.offsets_magnetometer,
    "radius_accelerometer": sensor.radius_accelerometer,
    "radius_magnetometer": sensor.radius_magnetometer,
}
# リセット直後のセンサーは校正値が初期値（オフセット0・加速度半径1000）で、そのまま保存すると
# 良い校正を壊す。GYRO/ACCEL/MAG がすべて 3 のときだけ保存する。
if cal_st[1:] != [3, 3, 3]:
    print(json.dumps({"ok": False, "error": "校正が完了していないため保存しません（SYS/GYRO/ACCEL/MAG=%s。GYRO/ACCEL/MAG が3になるまで）" % cal_st}))
    raise SystemExit(0)
calib_path = os.path.expanduser("~/imu_calib_data.pkl")
if os.path.exists(calib_path):
    import shutil, time
    shutil.copy2(calib_path, calib_path + ".bak-" + time.strftime("%Y%m%d-%H%M%S"))
with open(calib_path, "wb") as f:
    pickle.dump(data, f)
print(json.dumps({"ok": True, "calib": cal_st, "path": calib_path}))
"""


class ImuStreamManager:
    """Maintains a single lazy SSH stream reading BNO055 telemetry from the Pi."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._proc: subprocess.Popen[str] | None = None
        self._latest: dict[str, Any] | None = None
        self._preloaded: bool = False
        self._resets: int = 0
        self._paused: bool = False
        self._error: str | None = None
        self._last_poll: float = 0.0

    def _start_locked(self) -> None:
        if self._paused:
            return
        if self._proc is not None and self._proc.poll() is None:
            return
        self._error = None
        cmd = [
            "ssh",
            "-o",
            "ConnectTimeout=5",
            "-o",
            "BatchMode=yes",
            "-i",
            PI_KEY,
            PI_HOST,
            "~/venv-duck/bin/python3",
            "-u",
            "-",
        ]
        # スクリプトは stdin で渡す（-c だと Pi 側シェルが複数行を壊す）
        self._proc = subprocess.Popen(
            cmd,
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        assert self._proc.stdin is not None
        self._proc.stdin.write(IMU_STREAM_REMOTE_SCRIPT)
        self._proc.stdin.close()
        threading.Thread(target=self._reader_loop, args=(self._proc,), daemon=True).start()

    def _reader_loop(self, proc: subprocess.Popen[str]) -> None:
        assert proc.stdout is not None
        try:
            for raw_line in proc.stdout:
                line = raw_line.strip()
                if not line:
                    continue
                try:
                    msg = json.loads(line)
                except json.JSONDecodeError:
                    continue
                with self._lock:
                    if self._proc is not proc:
                        return
                    ev = msg.get("event")
                    if ev == "ready":
                        self._preloaded = bool(msg.get("preloaded_calib", False))
                        if msg.get("reinit"):
                            self._resets += 1
                    elif ev == "sample":
                        self._latest = msg.get("sample")
                        self._error = None
                    elif ev == "error":
                        self._error = str(msg.get("error", "IMU error"))
                        self._latest = None
                if time.time() - self._last_poll > 30.0:
                    self.stop()
                    return
        finally:
            stderr_txt = ""
            if proc.stderr is not None:
                try:
                    stderr_txt = proc.stderr.read().strip()
                except Exception:
                    pass
            with self._lock:
                if self._proc is proc:
                    if stderr_txt and not self._error:
                        self._error = stderr_txt
                    self._proc = None

    def get_latest(self) -> dict[str, Any]:
        with self._lock:
            self._last_poll = time.time()
            if self._paused:
                return {"ok": True, "ready": False, "paused": True, "sample": None}
            self._start_locked()
            if self._error and self._latest is None:
                return {"ok": False, "ready": False, "error": self._error}
            return {
                "ok": True,
                "ready": self._latest is not None,
                "preloaded_calib": self._preloaded,
                "resets": self._resets,
                "sample": self._latest,
                "error": self._error,
            }

    def pause(self) -> None:
        """ストリームを止め、resume() まで再開させない（別プロセスが I2C を使う間の衝突回避）。"""
        with self._lock:
            self._paused = True
        self.stop()
        time.sleep(0.3)  # 切断された SSH 先の Python が終了して I2C を手放すのを待つ

    def resume(self) -> None:
        with self._lock:
            self._paused = False

    def stop(self) -> None:
        with self._lock:
            proc = self._proc
            self._proc = None
            self._latest = None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()


IMU_STREAM = ImuStreamManager()


def run_pi_python(
    script: str, args: list[str] | None = None, timeout: int = 20
) -> dict[str, Any]:
    """Execute a small Python snippet on the Pi over SSH and parse JSON stdout.

    ssh はリモートのシェルで引数を連結して解釈し直すため、args は shlex.quote で
    1 語ずつ守る（JSON の二重引用符・空白などが外れないようにする）。
    """
    cmd = [
        "ssh",
        "-o",
        "ConnectTimeout=5",
        "-o",
        "BatchMode=yes",
        "-i",
        PI_KEY,
        PI_HOST,
        "~/venv-duck/bin/python3",
        "-",
        *(shlex.quote(a) for a in (args or [])),
    ]
    proc = subprocess.run(
        cmd,
        input=script,
        capture_output=True,
        text=True,
        timeout=timeout,
        check=False,
    )
    if proc.returncode != 0:
        err_msg = (proc.stderr or proc.stdout or f"exit {proc.returncode}").strip()
        return {"ok": False, "error": err_msg}
    lines = [line.strip() for line in proc.stdout.splitlines() if line.strip()]
    if not lines:
        return {"ok": False, "error": "Pi から出力がありませんでした"}
    try:
        return json.loads(lines[-1])
    except json.JSONDecodeError as exc:
        return {"ok": False, "error": f"JSON parse error: {exc} / raw={lines[-1][:200]}"}


def servo_busy_reason() -> str | None:
    """姿勢確認・歩行確認が同じサーボバスを使っている間は、他のサーボ操作を断る。"""
    if pose_api.HINT["running"] and pose_api.get_status().get("running"):
        return "姿勢確認が実行中です。停止してから操作してください。"
    if walk_api.HINT["running"] and walk_api.get_status().get("running"):
        return "歩行確認が実行中です。停止してから操作してください。"
    return None


def controller_log_tail(base: str, n: int = 3) -> list[str]:
    try:
        raw = (Path(base) / walk_api.RECORD_DIR_NAME / "controller-sender.log").read_bytes()[-4000:]
    except OSError:
        return []
    text = raw.decode("utf-8", errors="replace").replace("\r", "\n")
    return [l for l in text.splitlines() if l.strip()][-n:]


class WiringRequestHandler(SimpleHTTPRequestHandler):
    """Static file handler with JSON API endpoints for servo inspection & calibration."""

    def _send_json(
        self, payload: dict[str, Any], status: int = HTTPStatus.OK
    ) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _read_json_body(self, limit: int = 16384) -> dict[str, Any] | None:
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(min(length, limit))
        if not raw:
            return {}
        try:
            parsed = json.loads(raw.decode("utf-8"))
            return parsed if isinstance(parsed, dict) else None
        except Exception:
            return None

    def _run_locked(
        self,
        script: str,
        args: list[str] | None = None,
        timeout: int = 20,
        allow_during_hang: bool = False,
    ) -> dict[str, Any] | None:
        # 吊るしテスト実行中は同じサーボバスを触らせない（緊急のトルク OFF だけ許可）
        if not allow_during_hang and hang_api.HINT["running"]:
            if hang_api.get_status(run_pi_python).get("running"):
                self._send_json(
                    {"ok": False, "error": "吊るしテスト実行中です。停止してから操作してください。"},
                    HTTPStatus.CONFLICT,
                )
                return None
        busy = servo_busy_reason()
        if busy:
            self._send_json({"ok": False, "error": busy}, HTTPStatus.CONFLICT)
            return None
        if not SERVO_LOCK.acquire(blocking=False):
            self._send_json(
                {"ok": False, "error": "別のサーボ操作を実行中です。少し待ってください。"},
                HTTPStatus.CONFLICT,
            )
            return None
        try:
            return run_pi_python(script, args=args, timeout=timeout)
        except subprocess.TimeoutExpired:
            self._send_json(
                {"ok": False, "error": "Pi SSH 実行タイムアウト"},
                HTTPStatus.GATEWAY_TIMEOUT,
            )
            return None
        finally:
            SERVO_LOCK.release()

    def do_GET(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        if path == "/api/servo/ping":
            res = self._run_locked(PING_REMOTE_SCRIPT, timeout=15)
            if res is not None:
                self._send_json(
                    res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
                )
            return
        if path == "/api/calib/read":
            res = self._run_locked(CALIB_READ_REMOTE_SCRIPT, timeout=12)
            if res is not None:
                self._send_json(
                    res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
                )
            return
        if path == "/api/walk/status":
            res = walk_api.get_status()
            res["input"] = walk_api.input_status()
            res["controller_log"] = controller_log_tail(self.directory)
            self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY)
            return
        if path == "/api/walk/record":
            self._send_json({"ok": True, "record": walk_api.load_record(self.directory)})
            return
        if path == "/api/pose/status":
            res = pose_api.get_status()
            self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY)
            return
        if path == "/api/pose/records":
            res = pose_api.get_records()
            self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY)
            return
        if path == "/api/hang/status":
            light = "light=1" in self.path.partition("?")[2]
            res = hang_api.get_status_light() if light else hang_api.get_status(run_pi_python)
            res["sender"] = hang_api.sender_status()
            self._send_json(
                res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
            )
            return
        if path == "/api/hang/record":
            self._send_json({"ok": True, "record": hang_api.load_record(self.directory)})
            return
        if path == "/api/hang/batch":
            self._send_json(hang_api.batch_status())
            return
        if path == "/api/hang/feet":
            body, status = hang_api.feet_sample(run_pi_python)
            self._send_json(body, status)
            return
        if path == "/api/imu/status":
            res = run_pi_python(IMU_STATUS_REMOTE_SCRIPT, timeout=10)
            self._send_json(
                res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
            )
            return
        if path == "/api/imu/latest":
            res = IMU_STREAM.get_latest()
            self._send_json(res, HTTPStatus.OK)
            return
        super().do_GET()

    def do_POST(self) -> None:  # noqa: N802
        path = self.path.split("?", 1)[0]
        data = self._read_json_body(
            hang_api.RECORD_MAX_BYTES if path == "/api/hang/record" else 16384
        )
        if data is None:
            self._send_json(
                {"ok": False, "error": "Invalid JSON body"}, HTTPStatus.BAD_REQUEST
            )
            return

        if path == "/api/walk/start":
            body, status = walk_api.start(
                data, self.directory, IMU_STREAM.stop,
                lambda: hang_api.HINT["running"] and hang_api.get_status(run_pi_python).get("running"))
            self._send_json(body, status)
            return

        if path == "/api/walk/stop":
            res = walk_api.stop(self.directory)
            self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY)
            return

        if path == "/api/walk/input":
            body, status = walk_api.set_input(str(data.get("source")), self.directory)
            self._send_json(body, status)
            return

        if path == "/api/walk/pad":
            body, status = walk_api.pad(data)
            self._send_json(body, status)
            return

        if path == "/api/pi/poweroff":
            body, status = walk_api.pi_poweroff(data, self.directory)
            self._send_json(body, status)
            return

        if path == "/api/walk/note":
            walk_api.log_human(self.directory, "note", step=str(data.get("step", ""))[:32], text=str(data.get("text", ""))[:2000])
            self._send_json({"ok": True})
            return

        if path == "/api/walk/record":
            try:
                self._send_json(walk_api.save_record(self.directory, data.get("record")))
            except ValueError as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
            return

        if path == "/api/walk/fetch":
            body, status = walk_api.fetch_run(str(data.get("run_id", "")), self.directory)
            self._send_json(body, status)
            return

        if path == "/api/pose/start":
            body, status = pose_api.start(data, lambda: hang_api.HINT["running"] and hang_api.get_status(run_pi_python).get("running"))
            self._send_json(body, status)
            return

        if path == "/api/pose/stop":
            res = pose_api.stop()
            self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY)
            return

        if path == "/api/pose/record":
            body, status = pose_api.record_pose(data)
            self._send_json(body, status)
            return

        if path == "/api/pose/reset_range":
            body, status = pose_api.reset_range()
            self._send_json(body, status)
            return

        if path == "/api/pose/torque_off":
            body, status = pose_api.torque_off(data)
            self._send_json(body, status)
            return

        if path == "/api/hang/start":
            busy = servo_busy_reason()
            if busy:
                self._send_json({"ok": False, "error": busy}, HTTPStatus.CONFLICT)
                return
            body, status = hang_api.start_run(data, run_pi_python, IMU_STREAM.stop)
            self._send_json(body, status)
            return

        if path == "/api/hang/pad":
            try:
                sticks, button = hang_api.parse_pad_command(data)
            except ValueError as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
                return
            hang_api.sender_start()
            if sticks is not None:
                hang_api.PAD.set_sticks(sticks["lx"], sticks["ly"], sticks["rx"])
            if button is not None:
                hang_api.PAD.press(button)
            self._send_json({"ok": True})
            return

        if path in ("/api/hang/sender/start", "/api/hang/sender/stop"):
            fn = hang_api.sender_start if path.endswith("start") else hang_api.sender_stop
            self._send_json({"ok": True, "sender": fn()})
            return

        if path == "/api/hang/batch/start":
            body, status = hang_api.start_batch(data, run_pi_python, IMU_STREAM.stop, PING_REMOTE_SCRIPT, self.directory)
            self._send_json(body, status)
            return

        if path == "/api/hang/stop":
            res = hang_api.stop_run(run_pi_python)
            self._send_json(
                res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
            )
            return

        if path == "/api/hang/record":
            try:
                self._send_json(hang_api.save_record(self.directory, data.get("record")))
            except ValueError as exc:
                self._send_json({"ok": False, "error": str(exc)}, HTTPStatus.BAD_REQUEST)
            return

        if path == "/api/hang/record/new":
            self._send_json(hang_api.archive_record(self.directory))
            return

        if path == "/api/imu/stop":
            IMU_STREAM.stop()
            self._send_json({"ok": True})
            return

        if path == "/api/imu/save-config":
            val = bool(data.get("imu_upside_down", False))
            res = run_pi_python(
                IMU_SAVE_CONFIG_REMOTE_SCRIPT,
                args=["true" if val else "false"],
                timeout=10,
            )
            self._send_json(
                res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
            )
            return

        if path in ("/api/imu/mount/measure", "/api/imu/mount/save", "/api/imu/mount/clear"):
            # measure は I2C を使うのでライブ表示を止めて測る。save/clear は duck_config.json だけを書く
            if path.endswith("measure"):
                IMU_STREAM.pause()
                try:
                    body, status = imu_mount_api.measure(run_pi_python)
                finally:
                    IMU_STREAM.resume()
            else:
                fn = imu_mount_api.save if path.endswith("save") else imu_mount_api.clear
                body, status = fn(data, run_pi_python)
            self._send_json(body, status)
            return

        if path == "/api/imu/save-calib":
            IMU_STREAM.pause()
            try:
                res = run_pi_python(IMU_SAVE_CALIB_REMOTE_SCRIPT, timeout=12)
            finally:
                IMU_STREAM.resume()
            self._send_json(
                res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
            )
            return

        if path == "/api/servo/wiggle":
            try:
                sid = int(data.get("id"))
                delta = float(data.get("delta_deg", 10.0))
                cycles = int(data.get("cycles", 2))
                torque = int(data.get("torque_limit", 450))
            except (TypeError, ValueError) as exc:
                self._send_json(
                    {"ok": False, "error": f"Invalid parameter: {exc}"},
                    HTTPStatus.BAD_REQUEST,
                )
                return

            if sid not in VALID_SERVO_IDS:
                self._send_json(
                    {"ok": False, "error": f"不正なサーボ ID: {sid}"},
                    HTTPStatus.BAD_REQUEST,
                )
                return
            delta = max(4.0, min(15.0, abs(delta)))
            cycles = max(1, min(3, cycles))
            torque = max(250, min(750, torque))

            res = self._run_locked(
                WIGGLE_REMOTE_SCRIPT,
                args=[str(sid), str(delta), str(cycles), str(torque)],
                timeout=20,
            )
            if res is not None:
                self._send_json(
                    res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
                )
            return

        if path == "/api/calib/torque_off":
            res = self._run_locked(
                CALIB_TORQUE_OFF_REMOTE_SCRIPT, timeout=10, allow_during_hang=True
            )
            if res is not None:
                self._send_json(
                    res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
                )
            return

        if path == "/api/calib/center_hw":
            raw_ids = data.get("ids")
            if isinstance(raw_ids, int):
                raw_ids = [raw_ids]
            if not isinstance(raw_ids, list) or not raw_ids:
                self._send_json(
                    {"ok": False, "error": "ids リストを指定してください"},
                    HTTPStatus.BAD_REQUEST,
                )
                return
            try:
                mids = [int(x) for x in raw_ids]
            except (TypeError, ValueError):
                self._send_json(
                    {"ok": False, "error": "ids に数値以外が含まれています"},
                    HTTPStatus.BAD_REQUEST,
                )
                return
            if any(m not in VALID_SERVO_IDS for m in mids):
                self._send_json(
                    {"ok": False, "error": f"不正なサーボ ID が含まれます: {mids}"},
                    HTTPStatus.BAD_REQUEST,
                )
                return
            res = self._run_locked(
                CALIB_CENTER_HW_REMOTE_SCRIPT,
                args=[str(m) for m in mids],
                timeout=25,
            )
            if res is not None:
                self._send_json(
                    res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
                )
            return

        if path == "/api/calib/test_zero":
            joint = str(data.get("joint", ""))
            if joint not in JOINT_TO_REAL_ID:
                self._send_json(
                    {"ok": False, "error": f"不正な関節名: {joint}"},
                    HTTPStatus.BAD_REQUEST,
                )
                return
            try:
                offset = float(data.get("offset"))
                hold_sec = max(0.5, min(3.0, float(data.get("hold_sec", 1.5))))
            except (TypeError, ValueError) as exc:
                self._send_json(
                    {"ok": False, "error": f"Invalid offset: {exc}"},
                    HTTPStatus.BAD_REQUEST,
                )
                return
            res = self._run_locked(
                CALIB_TEST_ZERO_REMOTE_SCRIPT,
                args=[joint, str(offset), str(hold_sec)],
                timeout=15,
            )
            if res is not None:
                self._send_json(
                    res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
                )
            return

        if path == "/api/calib/save":
            offsets = data.get("joints_offsets")
            if not isinstance(offsets, dict):
                self._send_json(
                    {"ok": False, "error": "joints_offsets 辞書が必要です"},
                    HTTPStatus.BAD_REQUEST,
                )
                return
            cleaned: dict[str, float] = {}
            for jname in JOINT_TO_REAL_ID:
                if jname not in offsets:
                    self._send_json(
                        {"ok": False, "error": f"関節 {jname} が不足しています"},
                        HTTPStatus.BAD_REQUEST,
                    )
                    return
                try:
                    val = round(float(offsets[jname]), 4)
                except (TypeError, ValueError):
                    self._send_json(
                        {"ok": False, "error": f"{jname} の値が不正です"},
                        HTTPStatus.BAD_REQUEST,
                    )
                    return
                if not (-3.15 <= val <= 3.15):
                    self._send_json(
                        {"ok": False, "error": f"{jname} のオフセット範囲外: {val}"},
                        HTTPStatus.BAD_REQUEST,
                    )
                    return
                cleaned[jname] = val

            res = self._run_locked(
                CALIB_SAVE_REMOTE_SCRIPT,
                args=[json.dumps(cleaned)],
                timeout=15,
            )
            if res is not None:
                if res.get("ok") and isinstance(res.get("config"), dict):
                    try:
                        BACKUP_PATH.write_text(
                            json.dumps(res["config"], indent=4, ensure_ascii=False)
                            + "\n",
                            encoding="utf-8",
                        )
                        res["local_backup"] = str(BACKUP_PATH)
                        res["saved_at"] = datetime.now().isoformat(timespec="seconds")
                    except OSError as exc:
                        res["local_backup_error"] = str(exc)
                self._send_json(
                    res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_GATEWAY
                )
            return

        self._send_json({"ok": False, "error": "Not found"}, HTTPStatus.NOT_FOUND)


def main() -> None:
    parser = argparse.ArgumentParser(
        description="OpenDuckMini wiring UI & servo calibration server"
    )
    parser.add_argument(
        "--bind",
        default=os.environ.get("OPENDUCK_BIND", "127.0.0.1"),
        help="待ち受けアドレス（既定 127.0.0.1。サーボを動かす API なので、信頼できる回線の IP だけを指定する）",
    )
    parser.add_argument("--port", type=int, default=8088)
    parser.add_argument(
        "--directory",
        default=str(Path(__file__).resolve().parent.parent / "docs" / "openduck-mini"),
    )
    args = parser.parse_args()

    handler_cls = functools.partial(WiringRequestHandler, directory=args.directory)
    server = ThreadingHTTPServer((args.bind, args.port), handler_cls)
    print(
        f"Serving {args.directory} + /api/servo/* + /api/calib/* on http://{args.bind}:{args.port}",
        flush=True,
    )
    server.serve_forever()


if __name__ == "__main__":
    main()
