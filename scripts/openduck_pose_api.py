"""姿勢確認 API（openduck_wiring_server.py から呼ばれる）。

Pi 上の pose_tool.py を、人が GUI のボタンで起動・停止・監視する。
記録（record）とリセット（reset_range）は、読み取り中の status を読むか、リセット用のファイルを置くだけで、サーボにもトルクにも触れない。
絶対ルール: トルクを切るのは torque_off() だけで、人の確認（confirm と supported の両方）が要る。
停止（stop）は pose_tool.py を終わらせるだけで、トルクは変えない。
"""

from __future__ import annotations

import json
import shlex
import subprocess
import time
from pathlib import Path
from typing import Any, Callable

import openduck_hang_api as hang_api

RUNNER_SRC = Path(__file__).resolve().parent / "openduck_controller" / "pose_tool.py"
MODES = ("monitor", "hold", "sweep")
POSES = ("init", "zero")
SSH_TIMEOUT_SEC = 10

SshFn = Callable[..., subprocess.CompletedProcess]

# 実行中かどうかの手がかり。他のサーボ操作 API が同じバスを触らないための判定に使う。
HINT = {"running": False}

STATUS_CMD = (
    'p=$(cat ~/pose_tool.pid 2>/dev/null); '
    'if [ -n "$p" ] && kill -0 "$p" 2>/dev/null; then echo __RUNNING__; else echo __IDLE__; fi; '
    "echo __WALK__$(systemctl is-active openduck-walk 2>/dev/null); "
    'q=$(cat ~/walk_tool.pid 2>/dev/null); if [ -n "$q" ] && kill -0 "$q" 2>/dev/null; then echo __WALKTOOL__RUNNING; else echo __WALKTOOL__IDLE; fi; '
    "echo __TORQUE__; cat ~/pose_tool_torque.json 2>/dev/null || echo '{}'; "
    "echo __STATUS__; cat ~/pose_tool_status.json 2>/dev/null || echo '{}'; "
    "echo __SWEEP__; cat ~/pose_tool_sweep.json 2>/dev/null || echo '{}'"
)

# 停止: 停止ファイルで終わらせる。応じなければ SIGINT → SIGKILL（どれもトルクは変わらない）
STOP_CMD = (
    "touch ~/pose_tool.stop; "
    'alive() { p=$(cat ~/pose_tool.pid 2>/dev/null); [ -n "$p" ] && kill -0 "$p" 2>/dev/null; }; '
    "for i in 1 2 3 4 5 6 7 8 9 10; do alive || break; sleep 0.5; done; "
    'if alive; then kill -INT "$p"; sleep 2; fi; '
    'if alive; then kill -KILL "$p"; sleep 0.5; fi; '
    "alive && echo __ALIVE__ || echo __STOPPED__"
)


def _json_or_empty(text: str) -> dict[str, Any]:
    try:
        parsed = json.loads(text)
        return parsed if isinstance(parsed, dict) else {}
    except json.JSONDecodeError:
        return {}


def parse_status_output(stdout: str) -> dict[str, Any]:
    lines = stdout.splitlines()
    running = bool(lines) and lines[0] == "__RUNNING__"
    walk = next((l[len("__WALK__"):] for l in lines if l.startswith("__WALK__")), "")
    text = "\n".join(lines)
    torque_part = text.split("__TORQUE__", 1)[-1].split("__STATUS__", 1)[0]
    status_part = text.split("__STATUS__", 1)[-1].split("__SWEEP__", 1)[0] if "__STATUS__" in text else ""
    sweep_part = text.split("__SWEEP__", 1)[-1] if "__SWEEP__" in text else ""
    walk_tool = next((l[len("__WALKTOOL__"):] for l in lines if l.startswith("__WALKTOOL__")), "")
    return {"ok": True, "running": running, "walk_service": walk.strip(), "walk_tool_running": walk_tool.strip() == "RUNNING",
            "torque": _json_or_empty(torque_part.strip()), "status": _json_or_empty(status_part.strip()),
            "sweep": _json_or_empty(sweep_part.strip())}


def get_status(ssh: SshFn | None = None) -> dict[str, Any]:
    ssh = ssh or hang_api._ssh
    try:
        proc = ssh(STATUS_CMD, timeout=SSH_TIMEOUT_SEC)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}
    if proc.returncode != 0:
        return {"ok": False, "error": proc.stderr.strip() or f"exit {proc.returncode}"}
    res = parse_status_output(proc.stdout)
    HINT["running"] = res["running"]
    return res


# pose_tool.py の SWEEP_KP_MIN/MAX・SWEEP_TRAVEL_MIN/MAX と同じ
SWEEP_JOINT_NAMES = tuple(f"{side}_{j}" for j in ("hip_pitch", "knee", "ankle") for side in ("left", "right"))
SWEEP_OPTIONS = {"kp": ((5.0, 30.0), "--kp"), "max_travel": ((10.0, 70.0), "--max-travel")}


def sweep_options(data: dict[str, Any]) -> list[str]:
    """sweep の任意指定（kp・max_travel）を検証して、pose_tool.py の引数にする。"""
    args: list[str] = []
    for key, ((lo, hi), flag) in SWEEP_OPTIONS.items():
        value = data.get(key)
        if value is None:
            continue
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not lo <= value <= hi:
            raise ValueError(f"{key} は {lo:g}〜{hi:g} の数値で指定してください")
        args += [flag, f"{float(value):g}"]
    joints = data.get("joints")
    if joints is not None:
        if (not isinstance(joints, list) or not joints or not all(isinstance(j, str) for j in joints)
                or any(j not in SWEEP_JOINT_NAMES for j in joints)):
            raise ValueError(f"joints は {list(SWEEP_JOINT_NAMES)} の中から選んだ文字列の配列で指定してください")
        args += ["--joints", ",".join(joints)]
    return args


def validate_start(data: dict[str, Any]) -> tuple[str, str | None]:
    mode = data.get("mode")
    if mode not in MODES:
        raise ValueError("mode は monitor か hold か sweep を指定してください")
    if mode == "monitor":
        return mode, None
    if mode == "sweep":
        if data.get("supported") is not True:
            raise ValueError("ロボットを支えていることの確認（supported）が必要です")
        sweep_options(data)
        return mode, None
    pose = data.get("pose")
    if pose not in POSES:
        raise ValueError("pose は init か zero を指定してください")
    if data.get("supported") is not True:
        raise ValueError("ロボットを支えていることの確認（supported）が必要です")
    return mode, pose


def start(data: dict[str, Any], hang_running: Callable[[], bool], ssh: SshFn | None = None) -> tuple[dict[str, Any], int]:
    ssh = ssh or hang_api._ssh
    try:
        mode, pose = validate_start(data)
    except ValueError as exc:
        return {"ok": False, "error": str(exc)}, 400
    st = get_status(ssh)
    if not st.get("ok"):
        return {"ok": False, "error": f"Pi の状態を取得できません: {st.get('error')}"}, 502
    if st["running"]:
        return {"ok": False, "error": "すでに実行中です。先に停止してください。"}, 409
    if st["walk_service"] == "active" or st["walk_tool_running"]:
        return {"ok": False, "error": "歩行（openduck-walk または歩行確認）が動いています。先に止めてください。"}, 409
    if hang_running():
        return {"ok": False, "error": "吊るしテストが実行中です。"}, 409
    args = [mode] + (["--pose", pose] if pose else [])
    if mode == "sweep":
        args += sweep_options(data)
    try:
        dep = ssh("cat > ~/pose_tool.py", stdin=RUNNER_SRC.read_text(encoding="utf-8"), timeout=SSH_TIMEOUT_SEC)
        if dep.returncode != 0:
            return {"ok": False, "error": f"ランナーの配置に失敗: {dep.stderr.strip()}"}, 502
        launch = ssh(
            "cd ~ && rm -f pose_tool.stop && : > pose_tool.log && "
            f"(setsid nohup ~/venv-duck/bin/python ~/pose_tool.py {shlex.join(args)} "
            "> ~/pose_tool.log 2>&1 < /dev/null &) ; echo launched",
            timeout=SSH_TIMEOUT_SEC,
        )
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}, 504
    if launch.returncode != 0:
        return {"ok": False, "error": f"起動に失敗: {launch.stderr.strip()}"}, 502
    HINT["running"] = True
    return {"ok": True, "args": args}, 200


def stop(ssh: SshFn | None = None) -> dict[str, Any]:
    """pose_tool.py を終わらせる。トルクは変えない。"""
    ssh = ssh or hang_api._ssh
    try:
        proc = ssh(STOP_CMD, timeout=25)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "停止の SSH がタイムアウトしました"}
    stopped = "__STOPPED__" in proc.stdout
    if stopped:
        HINT["running"] = False
    return {"ok": proc.returncode == 0, "stopped": stopped, "torque_changed": False}


def torque_off(data: dict[str, Any], ssh: SshFn | None = None) -> tuple[dict[str, Any], int]:
    """唯一のトルク切断。確認ダイアログの承諾（confirm）と、支えている確認（supported）の両方が要る。"""
    ssh = ssh or hang_api._ssh
    if data.get("confirm") is not True or data.get("supported") is not True:
        return {"ok": False, "error": "トルクを切るには、確認（confirm）と、ロボットを支えている確認（supported）が必要です"}, 400
    st = get_status(ssh)
    if not st.get("ok"):
        return {"ok": False, "error": f"Pi の状態を取得できません: {st.get('error')}"}, 502
    if st["running"] or st["walk_tool_running"]:
        return {"ok": False, "error": "姿勢確認または歩行確認が実行中です。先に停止してください。"}, 409
    try:
        dep = ssh("cat > ~/pose_tool.py", stdin=RUNNER_SRC.read_text(encoding="utf-8"), timeout=SSH_TIMEOUT_SEC)
        if dep.returncode != 0:
            return {"ok": False, "error": f"ランナーの配置に失敗: {dep.stderr.strip()}"}, 502
        proc = ssh("cd ~ && ~/venv-duck/bin/python ~/pose_tool.py torque_off", timeout=25)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}, 504
    if proc.returncode != 0:
        return {"ok": False, "error": proc.stdout.strip() or proc.stderr.strip() or f"exit {proc.returncode}"}, 502
    return {"ok": True, "torque": "off"}, 200


# --- 姿勢の記録（手で動かした姿勢を残す。サーボにもトルクにも触れない） ---
RECORDS_FILE = "~/pose_records.json"
MAX_RECORDS = 200
MAX_NAME_LEN = 60
RECORD_STATES = ("monitoring", "holding")


def parse_records(text: str) -> list[dict[str, Any]]:
    try:
        parsed = json.loads(text)
    except json.JSONDecodeError:
        return []
    items = parsed.get("records") if isinstance(parsed, dict) else None
    return [r for r in items if isinstance(r, dict)] if isinstance(items, list) else []


def get_records(ssh: SshFn | None = None) -> dict[str, Any]:
    ssh = ssh or hang_api._ssh
    try:
        proc = ssh(f"cat {RECORDS_FILE} 2>/dev/null || echo '{{}}'", timeout=SSH_TIMEOUT_SEC)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}
    if proc.returncode != 0:
        return {"ok": False, "error": proc.stderr.strip() or f"exit {proc.returncode}"}
    return {"ok": True, "records": parse_records(proc.stdout)}


def build_record(name: str, status: dict[str, Any], now: float) -> dict[str, Any]:
    """読み取り中の status から、全関節の現在角とその時点の最小・最大を取り出す。"""
    joints: dict[str, Any] = {}
    for joint, j in (status.get("joints") or {}).items():
        if not isinstance(j, dict) or j.get("meas") is None:
            raise ValueError(f"{joint} の現在角を読めていません")
        joints[joint] = {"deg": j["meas"], "min": j.get("min"), "max": j.get("max")}
    if not joints:
        raise ValueError("関節角がまだありません")
    return {"name": name, "at": now, "at_text": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(now)),
            "mode": status.get("mode"), "joints": joints}


def record_pose(data: dict[str, Any], ssh: SshFn | None = None, now: float | None = None) -> tuple[dict[str, Any], int]:
    """いまの関節角を名前を付けて ~/pose_records.json に追記する（読み取りまたは保持の実行中だけ）。"""
    ssh = ssh or hang_api._ssh
    name = data.get("name")
    if not isinstance(name, str) or not name.strip() or len(name.strip()) > MAX_NAME_LEN:
        return {"ok": False, "error": f"記録名を 1〜{MAX_NAME_LEN} 文字で入れてください"}, 400
    st = get_status(ssh)
    if not st.get("ok"):
        return {"ok": False, "error": f"Pi の状態を取得できません: {st.get('error')}"}, 502
    if not st["running"] or st["status"].get("state") not in RECORD_STATES:
        return {"ok": False, "error": "読み取り中ではありません。先に「読み取りを開始」してください。"}, 409
    try:
        rec = build_record(name.strip(), st["status"], time.time() if now is None else now)
    except ValueError as exc:
        return {"ok": False, "error": str(exc)}, 409
    cur = get_records(ssh)
    if not cur["ok"]:
        return cur, 502
    records = (cur["records"] + [rec])[-MAX_RECORDS:]
    payload = json.dumps({"records": records}, ensure_ascii=False)
    try:
        proc = ssh(f"cat > {RECORDS_FILE}.tmp && mv {RECORDS_FILE}.tmp {RECORDS_FILE}", stdin=payload, timeout=SSH_TIMEOUT_SEC)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}, 504
    if proc.returncode != 0:
        return {"ok": False, "error": f"記録の保存に失敗: {proc.stderr.strip()}"}, 502
    return {"ok": True, "record": rec, "records": records, "torque_changed": False}, 200


def reset_range(ssh: SshFn | None = None) -> tuple[dict[str, Any], int]:
    """表の最小・最大を現在値から取り直す。pose_tool.py が置かれたファイルを見て、自分の記録を消すだけ。"""
    ssh = ssh or hang_api._ssh
    st = get_status(ssh)
    if not st.get("ok"):
        return {"ok": False, "error": f"Pi の状態を取得できません: {st.get('error')}"}, 502
    if not st["running"]:
        return {"ok": False, "error": "読み取り中ではありません。先に「読み取りを開始」してください。"}, 409
    try:
        proc = ssh("touch ~/pose_tool.reset", timeout=SSH_TIMEOUT_SEC)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}, 504
    if proc.returncode != 0:
        return {"ok": False, "error": proc.stderr.strip() or f"exit {proc.returncode}"}, 502
    return {"ok": True, "torque_changed": False}, 200
