#!/usr/bin/env python3
"""吊るしテスト用ランナー（Pi 上で実行）。公式 RLWalk を安全ガード付きで動かし、結果を JSON に残す。

- --mode dry : サーボにトルクを入れず、目標も送らない（IMU・関節読み取り・ONNX・リモコンだけ検証）
- --mode live: 吊った状態で実際にサーボを駆動する
ガード: 目標の絶対範囲（初期姿勢 ±max_offset）と 1 周期あたりの変化量（max_step）を丸める、
        NaN/inf で停止、実行時間の上限、停止ファイル、どう終わってもトルク OFF。
wiring サーバー（/api/hang/*）から起動・停止される。直接実行も可。
"""

from __future__ import annotations

import argparse
import faulthandler
import json
import os
import signal
import sys
import threading
import time
from pathlib import Path

import numpy as np

HOME = Path.home()
RUNTIME_SCRIPTS = HOME / "Open_Duck_Mini_Runtime" / "scripts"
PID_FILE = HOME / "hang_test.pid"
STOP_FILE = HOME / "hang_test.stop"
RUNS_DIR = HOME / "hang_test_runs"
LAST_FILE = HOME / "hang_test_last.json"
BUDGET_MS = 20.0  # 50Hz
OVER_BUDGET_MS = 25.0  # これを超えた周期を「超過」と数える
WARMUP_SEC = 1.0  # ループ時間の統計から除く立ち上がり
STALL_SEC = 2.0  # 目標を送れていない時間がこれを超えたら停止
OBS_DOF_POS = slice(13, 27)  # obs 内の (関節角 - 初期姿勢)

if str(RUNTIME_SCRIPTS) not in sys.path:
    sys.path.insert(0, str(RUNTIME_SCRIPTS))
os.chdir(HOME)  # polynomial_coefficients.pkl / imu_calib_data.pkl は相対パス参照

from v2_rl_walk_mujoco import RLWalk  # noqa: E402


class HangWalk(RLWalk):
    """dry のときはトルクを入れない（start() の turn_on を飛ばす）。"""

    def __init__(self, *args, live: bool, **kwargs):
        self.live = live
        super().__init__(*args, **kwargs)

    def start(self):
        if self.live:
            super().start()


class Recorder:
    def __init__(self, n_joints: int):
        self.send_times: list[float] = []
        self.infer_ms: list[float] = []
        self.actions: list[np.ndarray] = []
        self.max_cmd = np.zeros(7)
        self.cmd_active_cycles = 0
        self.clipped_cycles = 0
        self.nonfinite = 0
        self.hold_sends = 0
        self.imu_unhealthy_real = 0
        self.imu_fault_injected = 0
        self.infer_in_fault = 0
        self.max_offset = np.zeros(n_joints)
        self.max_track_err = np.zeros(n_joints)
        self.gyro_range = [np.full(3, np.inf), np.full(3, -np.inf)]
        self.acc_range = [np.full(3, np.inf), np.full(3, -np.inf)]
        self.last_obs: np.ndarray | None = None
        self.stop_reason = ""
        # 毎周期の生データ（.npz に保存して後から解析する）
        self.series: dict[str, list] = {k: [] for k in ("t", "target", "present", "gyro", "acc", "cmd", "action", "obs")}
        self.imu_outliers = 0
        self.stalls: list[list[float]] = []  # [開始からの秒, 周期の長さ ms]（100ms 超）


def finite_list(a):
    """JSON に Infinity を出さない（未観測は None）。"""
    a = np.asarray(a, dtype=float)
    return np.round(a, 2).tolist() if np.all(np.isfinite(a)) else None


def jitter_metrics(rec):
    """目標のブレ。flip_frac は「前周期と逆向きに動いた」割合（1 に近いほど毎周期ギザギザ＝高周波の揺れ）。"""
    tg = np.array(rec.series["target"])
    ac = np.array(rec.series["action"])
    if len(tg) < 4:
        return None
    d = np.diff(tg, axis=0)
    flips = (np.sign(d[1:]) * np.sign(d[:-1]) < 0) & (np.abs(d[1:]) > 1e-4) & (np.abs(d[:-1]) > 1e-4)
    return {
        "target_step_deg_mean": np.round(np.degrees(np.abs(d).mean(axis=0)), 3).tolist(),
        "flip_frac": np.round(flips.mean(axis=0), 2).tolist(),
        "action_step_mean": np.round(np.abs(np.diff(ac, axis=0)).mean(axis=0), 3).tolist(),
    }


def fault_check(rec, args):
    """IMU 擬似異常の前後で目標がどう動いたか。異常の前に動いていて、異常中は完全に固定、復帰後に動きが戻れば保持が働いている。"""
    if args.imu_fault_at is None or not rec.series["t"]:
        return None
    t = np.array(rec.series["t"])
    tg = np.degrees(np.array(rec.series["target"]))
    start, end = args.imu_fault_at, args.imu_fault_at + args.imu_fault_for

    def window(lo, hi):
        m = (t >= lo) & (t < hi)
        return tg[m] if m.sum() >= 5 else None

    pre, during, post = window(start - 3, start), window(start + 0.3, end - 0.1), window(end + 1.0, end + 4.0)
    spread = lambda x: None if x is None else float(x.std(axis=0).mean())  # noqa: E731
    return {
        "pre_std_deg": spread(pre),
        "during_range_deg": None if during is None else float((during.max(axis=0) - during.min(axis=0)).max()),
        "post_std_deg": spread(post),
    }


def pct(values, q):
    return float(np.percentile(values, q)) if len(values) else None


def install_instrumentation(walk, rec, args, live, t0_box):
    joints = list(walk.hwi.joints.keys())
    init = np.array([walk.hwi.init_pos[j] for j in joints])
    prev = init.copy()  # turn_on 直後は初期姿勢にいる
    in_fault = lambda: (  # noqa: E731
        args.imu_fault_at is not None
        and args.imu_fault_at <= time.time() - t0_box[0] < args.imu_fault_at + args.imu_fault_for
    )

    real_healthy = walk.imu.is_healthy

    def healthy(*a, **k):
        if in_fault():
            rec.imu_fault_injected += 1
            return False
        ok = real_healthy(*a, **k)
        if not ok:
            rec.imu_unhealthy_real += 1
        return ok

    walk.imu.is_healthy = healthy

    real_infer = walk.policy.infer

    def infer(obs):
        s = time.perf_counter()
        out = real_infer(obs)
        rec.infer_ms.append((time.perf_counter() - s) * 1000)
        if in_fault():
            rec.infer_in_fault += 1
        a = np.asarray(out, dtype=float)
        if not np.all(np.isfinite(a)):
            rec.nonfinite += 1
        rec.actions.append(a.copy())
        return out

    walk.policy.infer = infer

    real_get_obs = walk.get_obs

    def get_obs():
        obs = real_get_obs()
        if obs is not None:
            rec.last_obs = obs
            g, ac = obs[0:3], obs[3:6]
            rec.gyro_range = [np.minimum(rec.gyro_range[0], g), np.maximum(rec.gyro_range[1], g)]
            rec.acc_range = [np.minimum(rec.acc_range[0], ac), np.maximum(rec.acc_range[1], ac)]
        return obs

    walk.get_obs = get_obs

    real_set = walk.hwi.set_position_all

    def guarded(positions):
        nonlocal prev
        raw = np.array([positions[j] for j in joints], dtype=float)
        if not np.all(np.isfinite(raw)):
            rec.nonfinite += 1
            request_stop(rec, "目標に NaN/inf")
            safe = prev.copy()
        else:
            safe = np.clip(raw, init - args.max_offset, init + args.max_offset)
            safe = np.clip(safe, prev - args.max_step, prev + args.max_step)
            if not np.allclose(safe, raw, atol=1e-9):
                rec.clipped_cycles += 1
                walk.motor_targets = safe.copy()  # 保持・次の obs が「実際に送った値」と一致するように
        prev = safe
        t_now = time.time()
        if rec.send_times and (t_now - rec.send_times[-1]) > 0.1 and len(rec.stalls) < 20:
            rec.stalls.append([round(t_now - t0_box[0], 2), round((t_now - rec.send_times[-1]) * 1000)])
        rec.send_times.append(t_now)
        if walk.imu_holding:
            rec.hold_sends += 1
        rec.max_offset = np.maximum(rec.max_offset, np.abs(safe - init))
        if rec.last_obs is not None:
            present = rec.last_obs[OBS_DOF_POS] + init
            rec.max_track_err = np.maximum(rec.max_track_err, np.abs(safe - present))
        cmds = np.array(walk.last_commands, dtype=float)
        if rec.last_obs is not None:
            o = rec.last_obs
            if np.abs(o[3:6]).max() > 40 or np.abs(o[0:3]).max() > 35:  # BNO055 の測定範囲外（センサーの誤読）
                rec.imu_outliers += 1
            for key, val in (("t", t_now - t0_box[0]), ("target", safe), ("present", o[OBS_DOF_POS] + init),
                             ("gyro", o[0:3]), ("acc", o[3:6]), ("cmd", cmds),
                             ("action", rec.actions[-1] if rec.actions else np.zeros(len(joints))), ("obs", o)):
                rec.series[key].append(np.copy(val) if isinstance(val, np.ndarray) else val)
        rec.max_cmd = np.maximum(rec.max_cmd, np.abs(cmds))
        if np.any(np.abs(cmds) > 0.02):
            rec.cmd_active_cycles += 1
        if live:
            real_set(dict(zip(joints, safe.tolist())))

    walk.hwi.set_position_all = guarded
    return joints


def request_stop(rec, reason):
    if not rec.stop_reason:
        rec.stop_reason = reason
        print(f"[HANG] STOP requested: {reason}", flush=True)
    os.kill(os.getpid(), signal.SIGINT)


def escalate(done):
    """停止要求のあと終了しない場合: SIGINT を再送し、それでも駄目なら強制終了する。
    強制終了の前に main の後始末が走れないので、ライブ時は別プロセスでトルク OFF する。"""
    for _ in range(6):
        if done.wait(0.5):
            return
        os.kill(os.getpid(), signal.SIGINT)
    print("[HANG] 停止しないため強制終了します（トルク OFF を実行）", flush=True)
    if LIVE_FLAG[0]:
        os.system(f"{sys.executable} {RUNTIME_SCRIPTS}/turn_off.py")
    PID_FILE.unlink(missing_ok=True)
    os._exit(3)


LIVE_FLAG = [False]


def watchdog(walk, rec, args, t0_box, done):
    last_log = 0.0
    while not done.is_set():
        now = time.time()
        el = now - t0_box[0]
        if STOP_FILE.exists():
            request_stop(rec, "停止ボタン")
            escalate(done)
            return
        if el >= args.duration:
            request_stop(rec, "実行時間の上限")
            escalate(done)
            return
        last_send = rec.send_times[-1] if rec.send_times else t0_box[0]
        if not walk.paused and now - last_send > STALL_SEC:
            request_stop(rec, f"ループ停滞（{STALL_SEC:.0f}秒送信なし）")
            return
        if now - last_log >= 1.0:
            last_log = now
            c = walk.last_commands
            print(
                f"[HANG] t={el:5.1f}s cycles={len(rec.send_times)} "
                f"cmd=({c[0]:+.2f},{c[1]:+.2f},{c[2]:+.2f}) hold={walk.imu_holding}",
                flush=True,
            )
        time.sleep(0.1)


def summarize(rec, args, run_id, started, ended, torque_off_ok, error):
    st = np.array(rec.send_times)
    st = st[st >= st[0] + WARMUP_SEC] if len(st) else st  # 最初の 1 秒（初回の推論・開始待ちの問い合わせ）は除く
    dts = np.diff(st) * 1000 if len(st) > 1 else np.array([])
    acts = np.array(rec.actions) if rec.actions else np.zeros((0, 14))
    joints_n = acts.shape[1] if acts.size else 14
    return {
        "run_id": run_id,
        "step": args.step,
        "mode": args.mode,
        "params": {
            "action_scale": args.action_scale,
            "kp": args.kp,
            "duration": args.duration,
            "max_step": args.max_step,
            "max_offset": args.max_offset,
            "imu_fault_at": args.imu_fault_at,
            "imu_fault_for": args.imu_fault_for,
        },
        "started": started,
        "ended": ended,
        "stop_reason": rec.stop_reason or "終了",
        "error": error,
        "torque_off_ok": torque_off_ok,
        "cycles": len(rec.send_times),
        "loop_ms": {"p50": pct(dts, 50), "p99": pct(dts, 99), "max": float(dts.max()) if len(dts) else None},
        "over_budget_cycles": int((dts > OVER_BUDGET_MS).sum()),
        "infer_ms": {"p50": pct(rec.infer_ms, 50), "p99": pct(rec.infer_ms, 99)},
        "action_abs_max": float(np.abs(acts).max()) if acts.size else None,
        "action_saturated_frac": float((np.abs(acts) >= 0.99).mean()) if acts.size else None,
        "action_mean_abs": np.round(np.abs(acts).mean(axis=0), 3).tolist() if acts.size else [0.0] * joints_n,
        "nonfinite": rec.nonfinite,
        "clipped_cycles": rec.clipped_cycles,
        "max_offset_deg": np.round(np.degrees(rec.max_offset), 1).tolist(),
        "max_track_err_deg": np.round(np.degrees(rec.max_track_err), 1).tolist(),
        "cmd_abs_max": np.round(rec.max_cmd, 3).tolist(),
        "cmd_active_cycles": rec.cmd_active_cycles,
        "jitter": jitter_metrics(rec),
        "fault_check": fault_check(rec, args),
        "stalls": rec.stalls,
        "imu": {
            "outlier_cycles": rec.imu_outliers,
            "unhealthy_real_calls": rec.imu_unhealthy_real,
            "fault_injected_calls": rec.imu_fault_injected,
            "hold_sends": rec.hold_sends,
            "infer_calls_in_fault": rec.infer_in_fault,
            "gyro_min": finite_list(rec.gyro_range[0]),
            "gyro_max": finite_list(rec.gyro_range[1]),
            "acc_min": finite_list(rec.acc_range[0]),
            "acc_max": finite_list(rec.acc_range[1]),
        },
    }


def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--mode", choices=["dry", "live"], required=True)
    p.add_argument("--step", default="")
    p.add_argument("--onnx", default=str(HOME / "models" / "BEST_WALK_ONNX_2.onnx"))
    p.add_argument("--action-scale", type=float, default=0.05)
    p.add_argument("--kp", type=int, default=30)
    p.add_argument("--duration", type=float, default=20.0)
    p.add_argument("--max-step", type=float, default=0.04, help="1 周期あたりの目標変化量の上限 [rad]")
    p.add_argument("--max-offset", type=float, default=0.6, help="初期姿勢からの目標の最大ずれ [rad]")
    p.add_argument("--imu-fault-at", type=float, default=None, help="この秒に IMU 異常を擬似注入")
    p.add_argument("--imu-fault-for", type=float, default=3.0)
    return p.parse_args()


def pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
        return True
    except OSError:
        return False


def main() -> int:
    args = parse_args()
    live = args.mode == "live"
    LIVE_FLAG[0] = live
    if PID_FILE.exists():
        try:
            if pid_alive(int(PID_FILE.read_text().strip())):
                print("[HANG] すでに実行中です", flush=True)
                return 2
        except ValueError:
            pass
    PID_FILE.write_text(str(os.getpid()))
    STOP_FILE.unlink(missing_ok=True)
    RUNS_DIR.mkdir(exist_ok=True)
    run_id = time.strftime("%Y%m%d-%H%M%S")
    started = time.strftime("%Y-%m-%d %H:%M:%S")
    # 停止後も残ってしまった場合の診断用（全スレッドのスタックを stderr = ログへ出す）
    faulthandler.dump_traceback_later(args.duration + 6, file=sys.stderr)
    # 非対話シェルが & で起動した子は SIGINT が無視（SIG_IGN）で始まり、Python は既定ハンドラを入れない。
    # 明示的に入れないと停止要求（SIGINT）を受け取れない。
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)  # SIGTERM も KeyboardInterrupt 扱いにして後始末させる

    rec = Recorder(14)
    walk = None
    torque_off_ok = None
    error = None
    done = threading.Event()
    try:
        print(f"[HANG] run_id={run_id} mode={args.mode} step={args.step} args={vars(args)}", flush=True)
        walk = HangWalk(
            args.onnx,
            action_scale=args.action_scale,
            pid=[args.kp, 0, 0],
            control_freq=50,
            commands=True,
            live=live,
        )
        t0_box = [time.time()]
        install_instrumentation(walk, rec, args, live, t0_box)
        t0_box[0] = time.time()
        threading.Thread(target=watchdog, args=(walk, rec, args, t0_box, done), daemon=True).start()
        walk.run()
    except KeyboardInterrupt:
        rec.stop_reason = rec.stop_reason or "中断"
    except Exception as e:  # noqa: BLE001 — どんな失敗でもトルク OFF と記録を行う
        error = f"{type(e).__name__}: {e}"
        print(f"[HANG] ERROR {error}", flush=True)
    finally:
        done.set()
        signal.signal(signal.SIGINT, signal.SIG_IGN)  # 後始末中の追加 SIGINT で中断されないように
        if live:
            for attempt in range(3):
                try:
                    if walk is not None:
                        walk.hwi.turn_off()
                    else:  # 初期化の途中で中断された（turn_on が走った可能性がある）
                        from mini_bdx_runtime.duck_config import DuckConfig
                        from mini_bdx_runtime.rustypot_position_hwi import HWI

                        HWI(DuckConfig()).turn_off()
                    torque_off_ok = True
                    break
                except Exception as e:  # noqa: BLE001
                    torque_off_ok = False
                    print(f"[HANG] turn_off 失敗 ({attempt + 1}/3): {e}", flush=True)
                    time.sleep(0.3)
        summary = summarize(rec, args, run_id, started, time.strftime("%Y-%m-%d %H:%M:%S"), torque_off_ok, error)
        try:
            np.savez_compressed(RUNS_DIR / f"{run_id}.npz", **{k: np.array(v) for k, v in rec.series.items()})
        except Exception as e:  # noqa: BLE001 — 生データの保存に失敗しても要約は残す
            print(f"[HANG] 生データの保存に失敗: {e}", flush=True)
        text = json.dumps(summary, ensure_ascii=False, indent=1)
        (RUNS_DIR / f"{run_id}.json").write_text(text)
        LAST_FILE.write_text(text)
        PID_FILE.unlink(missing_ok=True)
        STOP_FILE.unlink(missing_ok=True)
        print(f"[HANG] DONE reason={summary['stop_reason']} torque_off_ok={torque_off_ok}", flush=True)
    return 1 if error else 0


if __name__ == "__main__":
    sys.exit(main())
