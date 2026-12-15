#!/usr/bin/env python3
"""歩行確認ランナー（Pi 上で実行）。公式 RLWalk を、人が GUI で開始・停止できる形で動かし、解析用ログを残す。

hang_test.py との違い（ユーザー厳命 2026-11-30）:
  - 時間では終わらない。止めるのは人（停止ファイル / SIGINT）だけ
  - 終了・例外・シグナルのどの場合も、トルクを切らない（公式 run() の turn_off は無効化する）。
    トルクを切るのは pose_tool.py torque_off だけ
  - 目標のクリップはしない（NaN/inf のときだけ直前の目標を送る）。傾きなどは警告のログに残すだけで、自動では止めない

ログ（~/walk_runs/<run_id>/）:
  events.jsonl   : 開始・パラメータ・入力の変化・IMU 保持/復帰・警告・停止などの時系列（1 行 1 イベント）
  series_NNNN.npz: 毎周期の生データ（10 秒ごとに追記保存）。t/target/present/gyro/acc/cmd/action/dt_ms/imu_ok/hold/obs
  summary.json   : 終了時の要約（ループ時間・追従誤差・入力の最大値・警告数）
~/walk_tool_status.json は GUI 表示用（約 5Hz で更新）。

IMU の取り付け角補正（~/duck_config.json の "imu_mount_correction"。無ければ補正しない）:
  本体を水平にしたときの加速度（方策の obs と同じ座標）を level_acc に保存しておくと、
  その向きを真上（+z）に合わせる回転を obs のジャイロと加速度に掛けてから方策に渡す。
  記録する obs（gyro/acc/obs）は補正後の値。値が壊れていれば、ロボットを動かす前にエラーで止める。
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any

import numpy as np

HOME = Path.home()
RUNTIME_SCRIPTS = HOME / "Open_Duck_Mini_Runtime" / "scripts"
PID_FILE = HOME / "walk_tool.pid"
STOP_FILE = HOME / "walk_tool.stop"
STATUS_FILE = HOME / "walk_tool_status.json"
TORQUE_FILE = HOME / "pose_tool_torque.json"  # pose_tool.py と共有（トルクの最後の指令）
RUNS_DIR = HOME / "walk_runs"
DEFAULT_ONNX = HOME / "models" / "BEST_WALK_ONNX_2.onnx"

STATUS_HZ = 5.0
FLUSH_SEC = 10.0
OVER_BUDGET_MS = 25.0  # 50Hz の周期 20ms に対する超過の目安
TILT_WARN_DEG = 25.0  # 開始直後の加速度の向きからの傾き。警告のログのみ（自動では止めない）
STOP_ESCALATE_SEC = 3.0
OBS_DOF_POS = slice(13, 27)
OBS_GYRO = slice(0, 3)
OBS_ACC = slice(3, 6)
DUCK_CONFIG = HOME / "duck_config.json"
MOUNT_KEY = "imu_mount_correction"
MOUNT_MAX_TILT_DEG = 10.0  # これより大きい取り付け角は、水平でない所で測ったとみなして受け付けない
MOUNT_ACC_NORM_RANGE = (8.8, 10.8)  # 静止時の加速度の大きさ（m/s^2）。外れたら動いている・読み違い
SERIES_KEYS = ("t", "target", "present", "gyro", "acc", "cmd", "action", "dt_ms", "imu_ok", "hold", "obs")

if str(RUNTIME_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(RUNTIME_SCRIPTS))


def write_json(path: Path, payload: dict[str, Any]) -> None:
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
    os.replace(tmp, path)


def tilt_deg(acc: np.ndarray, ref: np.ndarray | None) -> float | None:
    """基準（開始直後）の加速度の向きとのなす角。基準が無い・ゼロベクトルなら None。"""
    if ref is None:
        return None
    na, nr = float(np.linalg.norm(acc)), float(np.linalg.norm(ref))
    if na < 1e-6 or nr < 1e-6:
        return None
    return float(np.degrees(np.arccos(np.clip(float(acc @ ref) / (na * nr), -1.0, 1.0))))


def level_rotation(level_acc) -> np.ndarray:
    """水平時の加速度 level_acc の向きを +z に合わせる最小回転（3x3）。値がおかしければ ValueError。"""
    v = np.asarray(level_acc, dtype=float)
    if v.shape != (3,) or not np.all(np.isfinite(v)):
        raise ValueError(f"level_acc は有限の数 3 つにしてください: {level_acc!r}")
    norm = float(np.linalg.norm(v))
    lo, hi = MOUNT_ACC_NORM_RANGE
    if not lo <= norm <= hi:
        raise ValueError(f"level_acc の大きさ {norm:.2f} m/s^2 が範囲 {lo}〜{hi} の外です（静止していない・読み違い）")
    a = v / norm
    tilt = float(np.degrees(np.arccos(np.clip(a[2], -1.0, 1.0))))
    if tilt > MOUNT_MAX_TILT_DEG:
        raise ValueError(f"level_acc の傾き {tilt:.1f}° が上限 {MOUNT_MAX_TILT_DEG}° を超えています（水平でない・向きの設定違い）")
    k = np.cross(a, [0.0, 0.0, 1.0])
    s, c = float(np.linalg.norm(k)), float(a[2])
    if s < 1e-12:
        return np.eye(3)
    kx = np.array([[0.0, -k[2], k[1]], [k[2], 0.0, -k[0]], [-k[1], k[0], 0.0]])
    return np.eye(3) + kx + kx @ kx * ((1.0 - c) / (s * s))


def load_mount_rotation(cfg: dict[str, Any]) -> np.ndarray | None:
    """duck_config の中身から取り付け角補正の回転を作る。キーが無い・null なら None（補正しない）。"""
    entry = cfg.get(MOUNT_KEY)
    if entry is None:
        return None
    if not isinstance(entry, dict) or "level_acc" not in entry:
        raise ValueError(f"{MOUNT_KEY} は {{\"level_acc\": [ax, ay, az]}} の形にしてください: {entry!r}")
    return level_rotation(entry["level_acc"])


def read_mount_rotation(path: Path = DUCK_CONFIG) -> np.ndarray | None:
    if not path.exists():
        return None
    return load_mount_rotation(json.loads(path.read_text(encoding="utf-8")))


def apply_mount(obs: np.ndarray, rot: np.ndarray | None) -> np.ndarray:
    """obs のジャイロと加速度に回転を掛けた新しい配列を返す。rot が None なら obs をそのまま返す。"""
    if rot is None:
        return obs
    out = np.array(obs, dtype=float, copy=True)
    out[OBS_GYRO] = rot @ out[OBS_GYRO]
    out[OBS_ACC] = rot @ out[OBS_ACC]
    return out


class RunLog:
    """events.jsonl と series チャンクの書き出し。ループを止めないよう、保存は別スレッドで行う。"""

    def __init__(self, run_dir: Path) -> None:
        self.dir = run_dir
        run_dir.mkdir(parents=True, exist_ok=True)
        self.t0 = time.time()
        self.lock = threading.Lock()
        self.rows: dict[str, list] = {k: [] for k in SERIES_KEYS}
        self.chunk = 0

    def event(self, kind: str, **data: Any) -> None:
        line = json.dumps({"t": round(time.time() - self.t0, 3), "wall": time.strftime("%H:%M:%S"), "kind": kind, **data},
                          ensure_ascii=False)
        print(f"[WALK] {line}", flush=True)
        with self.lock, (self.dir / "events.jsonl").open("a", encoding="utf-8") as fh:
            fh.write(line + "\n")

    def add(self, **row: Any) -> None:
        with self.lock:
            for k in SERIES_KEYS:
                self.rows[k].append(row[k])

    def flush(self) -> None:
        with self.lock:
            rows, self.rows = self.rows, {k: [] for k in SERIES_KEYS}
        if not rows["t"]:
            return
        np.savez_compressed(self.dir / f"series_{self.chunk:04d}.npz", **{k: np.array(v) for k, v in rows.items()})
        self.chunk += 1


class Monitor:
    """直近の値を保持し、GUI 用ステータスを作る。バスには触れない（ループの値を使う）。"""

    def __init__(self, joints: list[str], init: np.ndarray, log: RunLog, args) -> None:
        self.joints, self.init, self.log, self.args = joints, init, log, args
        self.send_times: list[float] = []
        self.last_obs: np.ndarray | None = None
        self.target = init.copy()
        self.cmd = np.zeros(7)
        self.last_cmd_logged = np.zeros(7)
        self.imu_ok = True
        self.hold = False
        self.ref_acc: np.ndarray | None = None
        self.max_cmd = np.zeros(7)
        self.max_err = np.zeros(len(joints))
        self.over_budget = 0
        self.tilt_warned = False
        self.state = "starting"
        self.started = time.time()

    def on_send(self, safe: np.ndarray, cmds: np.ndarray, action: np.ndarray, imu_ok: bool, hold: bool) -> None:
        now = time.time()
        dt_ms = (now - self.send_times[-1]) * 1000 if self.send_times else 0.0
        self.send_times.append(now)
        self.send_times = self.send_times[-200:]
        if dt_ms > OVER_BUDGET_MS:
            self.over_budget += 1
        self.target, self.cmd, self.imu_ok, self.hold = safe, cmds, imu_ok, hold
        self.max_cmd = np.maximum(self.max_cmd, np.abs(cmds))
        if np.abs(cmds - self.last_cmd_logged).max() > 0.05:
            self.last_cmd_logged = cmds.copy()
            self.log.event("input", cmd=np.round(cmds, 2).tolist())
        o = self.last_obs
        if o is None:
            return
        present = o[OBS_DOF_POS] + self.init
        self.max_err = np.maximum(self.max_err, np.abs(safe - present))
        if self.ref_acc is None and np.linalg.norm(o[3:6]) > 1e-6:
            self.ref_acc = o[3:6].copy()
            self.log.event("tilt_reference", acc=np.round(self.ref_acc, 3).tolist())
        tilt = tilt_deg(o[3:6], self.ref_acc)
        if tilt is not None and tilt > TILT_WARN_DEG and not self.tilt_warned:
            self.tilt_warned = True
            self.log.event("warn_tilt", deg=round(tilt, 1))  # 警告のみ。自動では止めない
        elif tilt is not None and tilt < TILT_WARN_DEG - 5:
            self.tilt_warned = False
        self.log.add(t=now - self.log.t0, target=safe, present=present, gyro=o[0:3], acc=o[3:6], cmd=cmds,
                     action=action, dt_ms=dt_ms, imu_ok=imu_ok, hold=hold, obs=o)

    def loop_stats(self) -> dict[str, float | None]:
        st = np.array(self.send_times[-100:])
        dts = np.diff(st) * 1000 if len(st) > 2 else np.array([])
        pct = lambda q: round(float(np.percentile(dts, q)), 1) if len(dts) else None  # noqa: E731
        return {"p50": pct(50), "p99": pct(99), "max": round(float(dts.max()), 1) if len(dts) else None}

    def status(self) -> dict[str, Any]:
        o = self.last_obs
        present = None if o is None else o[OBS_DOF_POS] + self.init
        joints = {}
        for i, n in enumerate(self.joints):
            meas = None if present is None else float(np.degrees(present[i]))
            tgt = float(np.degrees(self.target[i]))
            joints[n] = {"meas": None if meas is None else round(meas, 1), "target": round(tgt, 1),
                         "err": None if meas is None else round(meas - tgt, 1),
                         "max_err": round(float(np.degrees(self.max_err[i])), 1)}
        tilt = None if o is None else tilt_deg(o[3:6], self.ref_acc)
        return {"state": self.state, "pid": os.getpid(), "run_id": self.args.run_id, "updated_at": time.time(),
                "started_at": self.started, "params": {"action_scale": self.args.action_scale, "kp": self.args.kp},
                "cycles": len(self.send_times), "loop_ms": self.loop_stats(), "over_budget": self.over_budget,
                "cmd": np.round(self.cmd, 2).tolist(), "max_cmd": np.round(self.max_cmd, 2).tolist(),
                "imu_ok": self.imu_ok, "hold": self.hold,
                "tilt_deg": None if tilt is None else round(tilt, 1), "tilt_warn_deg": TILT_WARN_DEG,
                "gyro": None if o is None else np.round(o[0:3], 2).tolist(),
                "acc": None if o is None else np.round(o[3:6], 2).tolist(), "joints": joints}


def install(walk, mon: Monitor, mount: np.ndarray | None = None) -> None:
    """公式 RLWalk の関数を差し替えて、取り付け角補正・値の記録・トルク切断の無効化を行う。"""
    real_get_obs, real_infer, real_set = walk.get_obs, walk.policy.infer, walk.hwi.set_position_all
    actions = {"last": np.zeros(len(mon.joints))}
    prev = {"safe": mon.init.copy()}

    def get_obs():
        obs = real_get_obs()
        if obs is not None:
            obs = apply_mount(obs, mount)  # 方策に渡す前に回す（mount が None なら従来のまま）
            mon.last_obs = obs
        return obs

    def infer(obs):
        out = real_infer(obs)
        actions["last"] = np.asarray(out, dtype=float).copy()
        return out

    def guarded(positions):
        raw = np.array([positions[j] for j in mon.joints], dtype=float)
        if not np.all(np.isfinite(raw)):
            mon.log.event("warn_nonfinite_target")
            raw = prev["safe"].copy()  # NaN/inf は送らない。止めはしない
        prev["safe"] = raw
        mon.on_send(raw, np.array(walk.last_commands, dtype=float), actions["last"], bool(walk.imu.is_healthy()),
                    bool(walk.imu_holding))
        real_set(dict(zip(mon.joints, raw.tolist())))

    def suppressed(*_a, **_k):
        mon.log.event("torque_cut_suppressed")  # 公式 run() の終了処理が呼んでも、トルクは切らない

    walk.get_obs, walk.policy.infer, walk.hwi.set_position_all = get_obs, infer, guarded
    walk.hwi.turn_off = suppressed
    if hasattr(walk.hwi, "io") and hasattr(walk.hwi.io, "disable_torque"):
        walk.hwi.io.disable_torque = suppressed


def background(mon: Monitor, done: threading.Event) -> None:
    last_flush, last_health = time.time(), None
    while not done.is_set():
        now = time.time()
        write_json(STATUS_FILE, mon.status())
        if now - last_flush >= FLUSH_SEC:
            last_flush = now
            try:
                mon.log.flush()
            except Exception as exc:  # noqa: BLE001 - ログ保存の失敗でループは止めない
                mon.log.event("warn_flush_failed", error=str(exc))
        if last_health is not None and mon.imu_ok != last_health:
            mon.log.event("imu_resume" if mon.imu_ok else "imu_unhealthy_hold")
        last_health = mon.imu_ok
        time.sleep(1.0 / STATUS_HZ)


def watch_stop(done: threading.Event, mon: Monitor) -> None:
    """停止ファイルを見て SIGINT を送る。応じなければ再送し、最後はトルクに触れず強制終了する。"""
    while not done.is_set():
        if STOP_FILE.exists():
            mon.log.event("stop_requested", by="gui")
            os.kill(os.getpid(), signal.SIGINT)
            if done.wait(STOP_ESCALATE_SEC):
                return
            mon.log.event("stop_escalate", note="SIGINT 再送")
            os.kill(os.getpid(), signal.SIGINT)
            if done.wait(STOP_ESCALATE_SEC):
                return
            mon.log.event("stop_forced", note="強制終了（トルクは変えない）")
            mon.state = "stopped"
            write_json(STATUS_FILE, mon.status())
            PID_FILE.unlink(missing_ok=True)
            os._exit(3)
        time.sleep(0.1)


def summarize(mon: Monitor, error: str | None) -> dict[str, Any]:
    return {"run_id": mon.args.run_id, "params": {"action_scale": mon.args.action_scale, "kp": mon.args.kp},
            "cycles": len(mon.send_times), "loop_ms_last100": mon.loop_stats(), "over_budget_cycles": mon.over_budget,
            "max_cmd": np.round(mon.max_cmd, 2).tolist(),
            "max_track_err_deg": {n: round(float(np.degrees(e)), 1) for n, e in zip(mon.joints, mon.max_err)},
            "error": error, "torque": "unchanged（切っていません）"}


def parse_args(argv: list[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--run-id", default=time.strftime("%Y%m%d-%H%M%S"))
    p.add_argument("--onnx", default=str(DEFAULT_ONNX))
    p.add_argument("--action-scale", type=float, default=0.25)
    p.add_argument("--kp", type=int, default=30)
    return p.parse_args(argv)


def pid_alive(pid_file: Path = PID_FILE) -> bool:
    try:
        os.kill(int(pid_file.read_text().strip()), 0)
        return True
    except (OSError, ValueError):
        return False


def main(argv: list[str] | None = None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    os.chdir(HOME)  # polynomial_coefficients.pkl / imu_calib_data.pkl は相対パス参照
    if pid_alive():
        print("[WALK] すでに実行中です", flush=True)
        return 2
    PID_FILE.write_text(str(os.getpid()))
    STOP_FILE.unlink(missing_ok=True)
    # 非対話シェルの & で起動した子は SIGINT が無視で始まる。明示的にハンドラを入れる（停止要求を受けるため）
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    log = RunLog(RUNS_DIR / args.run_id)
    log.event("start", params={"action_scale": args.action_scale, "kp": args.kp, "onnx": args.onnx})
    done, mon, error = threading.Event(), None, None
    try:
        mount = read_mount_rotation()  # 壊れた値はここで止める（RLWalk の前＝トルクを入れる前）
        log.event("imu_mount_correction", enabled=mount is not None,
                  rotation=None if mount is None else np.round(mount, 6).tolist())
        from v2_rl_walk_mujoco import RLWalk  # noqa: E402 - sys.path と cwd の設定後に import する

        # turn_on（トルク ON）は RLWalk の中で走る。表示用に、先に「ON を指令した」と記録する
        write_json(TORQUE_FILE, {"state": "on", "by": "walk_tool", "at": time.time()})
        walk = RLWalk(args.onnx, action_scale=args.action_scale, pid=[args.kp, 0, 0], control_freq=50, commands=True)
        joints = list(walk.hwi.joints.keys())
        init = np.array([walk.hwi.init_pos[j] for j in joints])
        mon = Monitor(joints, init, log, args)
        install(walk, mon, mount)
        threading.Thread(target=background, args=(mon, done), daemon=True).start()
        threading.Thread(target=watch_stop, args=(done, mon), daemon=True).start()
        mon.state = "running"
        log.event("run_begin")
        walk.run()
    except KeyboardInterrupt:
        log.event("interrupted", note="停止要求。トルクは変えません")
    except Exception as exc:  # noqa: BLE001 - 理由を残し、トルクには触れずに終わる
        error = f"{type(exc).__name__}: {exc}"
        log.event("error", error=error)
    finally:
        done.set()
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # 後始末中の追加 SIGINT で中断されないように
        try:
            log.flush()
        except Exception as exc:  # noqa: BLE001
            print(f"[WALK] ログの最終保存に失敗: {exc}", flush=True)
        if mon is not None:
            mon.state = "error" if error else "stopped"
            write_json(STATUS_FILE, {**mon.status(), "note": "停止しました。トルクは変えていません（サーボは保持したまま）"})
            (log.dir / "summary.json").write_text(json.dumps(summarize(mon, error), ensure_ascii=False, indent=1), encoding="utf-8")
        log.event("exit", error=error, torque="unchanged")
        PID_FILE.unlink(missing_ok=True)
        STOP_FILE.unlink(missing_ok=True)
    return 1 if error else 0


if __name__ == "__main__":
    raise SystemExit(main())
