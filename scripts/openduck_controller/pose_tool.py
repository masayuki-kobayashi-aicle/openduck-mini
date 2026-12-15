#!/usr/bin/env python3
"""姿勢確認ツール（Pi 上で実行）。wiring サーバーの /api/pose/* から起動・停止される。

モード:
  monitor    : トルクに一切触れず、関節角と最小・最大（可動範囲）を読み続ける。
               ~/pose_tool.reset ができると、最小・最大だけを現在値から取り直す（読み取りは止めない）
  hold       : 姿勢（init=公式の初期姿勢 / zero=全関節 0 の直立）へ移し、停止指示まで保持する
  sweep      : 支えた状態で、股ピッチ・膝・足首を 1 関節ずつ両側へゆっくり動かし、追従遅れが続いた点（可動範囲の端）を測る。
               結果は ~/pose_tool_sweep.json。終了・停止・例外では測り始めの姿勢を保持し、トルクは切らない
  torque_off : 全サーボのトルクを切る（唯一の切断経路。GUI の確認ダイアログを通ったときだけ呼ばれる）

絶対ルール（ユーザー厳命 2026-11-30）: monitor / hold は、終了・例外・シグナルのどの場合も
トルクを切らない。停止してもサーボは最後の目標を保持したままになる。
"""

from __future__ import annotations

import argparse
import json
import os
import signal
import sys
import time
from pathlib import Path
from typing import Any

HOME = Path.home()
PID_FILE = HOME / "pose_tool.pid"
STOP_FILE = HOME / "pose_tool.stop"
STATUS_FILE = HOME / "pose_tool_status.json"
RESET_FILE = HOME / "pose_tool.reset"  # GUI の「最小・最大をリセット」。読み取り側の記録を消すだけで、サーボには触れない
TORQUE_FILE = HOME / "pose_tool_torque.json"

POLL_SEC = 0.2
MAX_READ_ERRORS = 25  # 連続でこれだけ読めなければ error で終了（トルクは変えない）
ZERO_RAMP_SEC, ZERO_RAMP_STEPS, ZERO_HOLD_KP = 3.0, 30, 20
STOP_REQUESTED = {"flag": False}
SWEEP_FILE = HOME / "pose_tool_sweep.json"
SWEEP_KP_MIN, SWEEP_KP_MAX = 5.0, 30.0
SWEEP_TRAVEL_MIN, SWEEP_TRAVEL_MAX = 10.0, 70.0  # 測り始めの姿勢からの最大移動量（度）
SWEEP_JOINTS = ("hip_pitch", "knee", "ankle")  # ロール・ヨーは測らない（支えたロボットの横方向に力が掛かるため）
# 初回の実機で調整する値。kp は動かす関節だけ（ほかは ZERO_HOLD_KP）。stall_lag は動かす前の遅れを引いた値（度）
SWEEP_PARAMS = {"kp": 10.0, "step": 0.5, "tick": 0.1, "settle": 0.5, "max_travel": 25.0, "stall_lag": 4.0, "stall_ticks": 3,
                "min_progress": 0.3}  # min_progress: stall_ticks 回で、これ未満しか進まなければ止まったとみなす（度）


def write_json(path: Path, payload: dict[str, Any]) -> None:
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
    os.replace(tmp, path)


def set_torque_state(state: str, by: str) -> None:
    """トルクの最後の指令（on/off）を記録する。サーボから直接は読めないため、GUI の表示用。"""
    write_json(TORQUE_FILE, {"state": state, "by": by, "at": time.time()})


def go_zero(hwi, sleep=time.sleep) -> None:
    """全関節を指令 0（直立）へ、低 kp でゆっくり移してから保持用 kp に上げる。"""
    import numpy as np

    ids, names = list(hwi.joints.values()), list(hwi.joints)
    cur = hwi.get_present_positions()
    hwi.io.set_kps(ids, hwi.low_torque_kps)
    hwi.set_position_all({n: float(c) for n, c in zip(names, cur)})
    sleep(0.5)
    for i in range(1, ZERO_RAMP_STEPS + 1):
        a = i / ZERO_RAMP_STEPS
        hwi.set_position_all({n: float(c) * (1 - a) for n, c in zip(names, cur)})
        sleep(ZERO_RAMP_SEC / ZERO_RAMP_STEPS)
    sleep(1.0)
    hwi.io.set_kps(ids, np.ones(len(ids)) * ZERO_HOLD_KP)


def target_deg(hwi, pose: str | None) -> dict[str, float | None]:
    import math

    if pose == "init":
        return {n: math.degrees(v) for n, v in hwi.init_pos.items()}
    if pose == "zero":
        return {n: 0.0 for n in hwi.joints}
    return {n: None for n in hwi.joints}


def build_status(hwi, args, state: str, ranges: dict, pos_deg: dict, targets: dict, extra: dict) -> dict:
    joints = {}
    for n in hwi.joints:
        meas, tgt = pos_deg.get(n), targets.get(n)
        lo, hi = ranges.get(n, (None, None))
        joints[n] = {
            "meas": None if meas is None else round(meas, 1),
            "target": None if tgt is None else round(tgt, 1),
            "err": None if meas is None or tgt is None else round(meas - tgt, 1),
            "min": None if lo is None else round(lo, 1),
            "max": None if hi is None else round(hi, 1),
        }
    return {"mode": args.mode, "pose": args.pose, "state": state, "pid": os.getpid(),
            "updated_at": time.time(), "joints": joints, **extra}


def run(hwi, args, sleep=time.sleep, clock=time.time) -> int:
    """monitor / hold の本体。どの経路でもトルクを切らない。"""
    import math

    started, errors, last_error, resets = clock(), 0, "", 0
    RESET_FILE.unlink(missing_ok=True)  # 前回の取り残しで、起動直後にリセットされない
    ranges: dict[str, tuple[float, float]] = {}
    pos_deg: dict[str, float] = {}
    targets = target_deg(hwi, args.pose if args.mode == "hold" else None)

    def publish(state: str, note: str = "") -> None:
        extra = {"started_at": started, "errors": errors, "last_error": last_error, "note": note,
                 "range_resets": resets}
        write_json(STATUS_FILE, build_status(hwi, args, state, ranges, pos_deg, targets, extra))

    try:
        if args.mode == "hold":
            publish("starting", "トルクを入れて姿勢へ移動中")
            set_torque_state("on", "hold")
            if args.pose == "init":
                hwi.turn_on()
            else:
                go_zero(hwi, sleep)
        state = "holding" if args.mode == "hold" else "monitoring"
        consecutive = 0
        while not STOP_REQUESTED["flag"] and not STOP_FILE.exists():
            cur = hwi.get_present_positions()
            if cur is None:
                consecutive += 1
                errors += 1
                last_error = "関節角を読めません"
                if consecutive >= MAX_READ_ERRORS:
                    publish("error", "読み取りが続けて失敗したため終了（トルクは変えていません）")
                    return 1
            else:
                consecutive = 0
                pos_deg = {n: math.degrees(float(v)) for n, v in zip(hwi.joints, cur)}
                if RESET_FILE.exists():
                    RESET_FILE.unlink(missing_ok=True)
                    ranges.clear()
                    resets += 1
                for n, d in pos_deg.items():
                    lo, hi = ranges.get(n, (d, d))
                    ranges[n] = (min(lo, d), max(hi, d))
            publish(state)
            sleep(POLL_SEC)
        publish("stopped", "停止しました。トルクは変えていません（hold ならサーボは保持したまま）")
        return 0
    except Exception as exc:  # noqa: BLE001 - 理由を残して、トルクには触れずに終わる
        last_error = f"{type(exc).__name__}: {exc}"
        publish("error", "例外で終了（トルクは変えていません）")
        return 1


def sweep_order(only: list[str] | None = None) -> list[str]:
    """測る関節の順。股ピッチ→膝→足首で、各関節を左右続けて測る（左右の端をすぐ比べられる）。only を渡すとその関節だけ。"""
    order = [f"{side}_{j}" for j in SWEEP_JOINTS for side in ("left", "right")]
    return order if not only else [n for n in order if n in only]


def sweep_direction(read, send, sleep, stop, start_deg: float, direction: int, params: dict[str, float]) -> dict[str, Any]:
    """1 関節を片側へ少しずつ動かし、端（機構の端）で止まる。

    端の条件は 2 つ同時: ①目標への追従遅れ（動かす前の遅れを引いた値）が続く ②その間、実際の角度が進んでいない。
    ②が無いと、kp が弱くて重さで遅れているだけ（角度は目標に引きずられて進んでいる）のを端と誤判定する。
    """
    rest = [direction * (start_deg - read()) for _ in range(3)]
    baseline = sum(rest) / len(rest)
    target, over = start_deg, 0
    history = [read()]
    window = int(params["stall_ticks"])
    while not stop():
        target += direction * params["step"]
        send(target)
        sleep(params["tick"])
        meas = read()
        history = (history + [meas])[-(window + 1):]
        progress = direction * (meas - history[0])  # 直近 window 回で実際に進んだ量（度）
        lagging = direction * (target - meas) - baseline > params["stall_lag"]
        over = over + 1 if lagging and progress < params["min_progress"] else 0
        if over >= window:
            return {"limit_deg": round(meas, 2), "reason": "stall", "lag_deg": round(direction * (target - meas), 2),
                    "progress_deg": round(progress, 2)}
        if abs(meas - start_deg) >= params["max_travel"]:  # 実測で見る（目標が先行しても、端の手前で打ち切らない）
            return {"limit_deg": None, "reason": "max_travel", "reached_deg": round(meas, 2)}
    return {"limit_deg": None, "reason": "stopped", "reached_deg": round(read(), 2)}


def sweep_return(read, send, sleep, start_deg: float, params: dict[str, float]) -> None:
    """動かした関節を、測り始めの角度へ戻す（止まった位置から少しずつ。急に動かさない）。"""
    pos = read()
    while abs(pos - start_deg) > params["step"]:
        pos += params["step"] if start_deg > pos else -params["step"]
        send(pos)
        sleep(params["tick"])
    send(start_deg)
    sleep(params["settle"])


def run_sweep(hwi, args, sleep=time.sleep, clock=time.time) -> int:
    """可動範囲の自動測定。トルクは切らない。終了・停止・例外のどの経路でも、測り始めの姿勢へ戻して保持する。"""
    import math
    import numpy as np

    params = dict(SWEEP_PARAMS)
    if getattr(args, "kp", None) is not None:
        params["kp"] = float(args.kp)
    if getattr(args, "max_travel", None) is not None:
        params["max_travel"] = float(args.max_travel)
    names = list(hwi.joints)
    ids = list(hwi.joints.values())
    started, results = clock(), {}

    def read_all() -> dict[str, float] | None:
        cur = hwi.get_present_positions()
        return None if cur is None else {n: math.degrees(float(v)) for n, v in zip(names, cur)}

    def stop() -> bool:
        return STOP_REQUESTED["flag"] or STOP_FILE.exists()

    def publish(state: str, note: str, now: str = "") -> None:
        pos = read_all() or {}
        write_json(STATUS_FILE, build_status(hwi, args, state, {}, pos, {}, {
            "started_at": started, "note": note, "sweep_now": now, "sweep": results, "errors": 0, "last_error": ""}))
        write_json(SWEEP_FILE, {"finished": state != "sweeping", "updated_at": clock(), "params": params, "joints": results})

    start = read_all()
    if start is None:
        publish("error", "関節角を読めないため測定を始めません（トルクは変えていません）")
        return 1
    try:
        publish("starting", "現在の姿勢を保持してから測定を始めます")
        set_torque_state("on", "sweep")
        hwi.set_position_all({n: math.radians(d) for n, d in start.items()})  # いまの位置を目標にして、飛ばさずに保持
        hwi.io.set_kps(ids, np.ones(len(ids)) * ZERO_HOLD_KP)
        sleep(params["settle"])
        for name in sweep_order(getattr(args, "joints", None)):
            if stop():
                break
            joint_id = hwi.joints[name]

            def read(n=name) -> float:
                cur = read_all()
                return cur[n] if cur else start[n]

            def send(deg: float, n=name) -> None:
                hwi.set_position(n, math.radians(deg))

            hwi.set_kp(joint_id, params["kp"])
            sleep(params["settle"])
            publish("sweeping", f"{name} を測定中", name)
            results[name] = {"start_deg": round(start[name], 2)}
            for label, direction in (("plus", 1), ("minus", -1)):
                results[name][label] = sweep_direction(read, send, sleep, stop, start[name], direction, params)
                sweep_return(read, send, sleep, start[name], params)
                if stop():
                    break
            hwi.set_kp(joint_id, ZERO_HOLD_KP)
        publish("stopped" if stop() else "done", "測定を終えました。測り始めの姿勢を保持しています（トルクは変えていません）")
        return 0
    except Exception as exc:  # noqa: BLE001 - 測り始めの姿勢へ戻して保持し、理由を残す
        try:
            hwi.io.set_kps(ids, np.ones(len(ids)) * ZERO_HOLD_KP)
            hwi.set_position_all({n: math.radians(d) for n, d in start.items()})
        except Exception:  # noqa: BLE001
            pass
        write_json(STATUS_FILE, {"mode": "sweep", "state": "error", "pid": os.getpid(), "updated_at": clock(),
                                 "note": f"例外で終了（トルクは変えていません）: {type(exc).__name__}: {exc}", "joints": {}})
        return 1


def torque_off(hwi) -> dict[str, Any]:
    """唯一のトルク切断経路。"""
    hwi.turn_off()
    set_torque_state("off", "torque_off")
    return {"ok": True}


def pid_alive(pid_file: Path = PID_FILE) -> bool:
    try:
        os.kill(int(pid_file.read_text().strip()), 0)
        return True
    except (OSError, ValueError):
        return False


def parse_args(argv: list[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("mode", choices=["monitor", "hold", "sweep", "torque_off"])
    parser.add_argument("--pose", choices=["init", "zero"], default=None)
    parser.add_argument("--kp", type=float, default=None, help="sweep で動かす関節の kp（既定は SWEEP_PARAMS）")
    parser.add_argument("--max-travel", dest="max_travel", type=float, default=None,
                        help="sweep で測り始めから動かす最大の角度（度）。既定は SWEEP_PARAMS")
    parser.add_argument("--joints", default=None, help="sweep で測る関節をカンマ区切りで限る（例: left_knee）")
    args = parser.parse_args(argv)
    if args.joints is not None:
        args.joints = [n for n in args.joints.split(",") if n]
        unknown = [n for n in args.joints if n not in sweep_order()]
        if unknown or not args.joints:
            parser.error(f"--joints に測れない関節があります: {unknown or '空'}（測れるのは {sweep_order()}）")
    if args.kp is not None and not (SWEEP_KP_MIN <= args.kp <= SWEEP_KP_MAX):
        parser.error(f"--kp は {SWEEP_KP_MIN}〜{SWEEP_KP_MAX} で指定してください")
    if args.max_travel is not None and not (SWEEP_TRAVEL_MIN <= args.max_travel <= SWEEP_TRAVEL_MAX):
        parser.error(f"--max-travel は {SWEEP_TRAVEL_MIN}〜{SWEEP_TRAVEL_MAX} で指定してください")
    if args.mode == "hold" and args.pose is None:
        parser.error("hold には --pose が必要です")
    return args


def make_hwi():
    os.chdir(HOME)  # Open_Duck_Mini_Runtime 直下に居ると同名パッケージに隠れて import できない
    from mini_bdx_runtime.duck_config import DuckConfig
    from mini_bdx_runtime.rustypot_position_hwi import HWI

    return HWI(DuckConfig())


def main(argv: list[str] | None = None) -> int:
    args = parse_args(sys.argv[1:] if argv is None else argv)
    if args.mode == "torque_off":
        if pid_alive():
            print(json.dumps({"ok": False, "error": "姿勢確認が実行中です。先に停止してください"}))
            return 2
        print(json.dumps(torque_off(make_hwi())))
        return 0
    if pid_alive():
        print("already running", file=sys.stderr)
        return 2
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: STOP_REQUESTED.update(flag=True))  # 受けても止めるだけ。トルクは変えない
    PID_FILE.write_text(str(os.getpid()))
    STOP_FILE.unlink(missing_ok=True)
    try:
        return (run_sweep if args.mode == "sweep" else run)(make_hwi(), args)
    finally:
        PID_FILE.unlink(missing_ok=True)


if __name__ == "__main__":
    raise SystemExit(main())
