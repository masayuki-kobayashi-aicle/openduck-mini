"""歩行確認 API（openduck_wiring_server.py から呼ばれる）。

人が GUI で「直立（方策・無入力）→ 画面リモコン → 実機コントローラ」を順に進める。
Pi 上の walk_tool.py を起動・停止・監視し、入力の送信元（画面／実機コントローラ）を切り替え、
人の操作（開始・停止・入力元・合否・メモ）を時刻つきで記録して、Pi のログと突き合わせて解析できるようにする。
絶対ルール: 停止してもトルクは切らない。切るのは openduck_pose_api.torque_off()（確認つき）だけ。
"""

from __future__ import annotations

import atexit
import glob
import json
import re
import shlex
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any, Callable

import openduck_hang_api as hang_api
import openduck_pose_api as pose_api

SCRIPTS_DIR = Path(__file__).resolve().parent
RUNNER_SRC = SCRIPTS_DIR / "openduck_controller" / "walk_tool.py"
SENDER_SRC = SCRIPTS_DIR / "openduck_controller" / "host_gamepad_sender.py"
RECORD_DIR_NAME = "walk-records"
RUN_ID_RE = re.compile(r"^\d{8}-\d{6}$")
LIMITS = {"action_scale": (0.05, 0.30), "kp": (4, 32)}
SSH_TIMEOUT_SEC = 10
SOURCES = ("none", "screen", "controller")

SshFn = Callable[..., subprocess.CompletedProcess]
HINT = {"running": False}

STATUS_CMD = (
    'alive() { p=$(cat ~/$1 2>/dev/null); [ -n "$p" ] && kill -0 "$p" 2>/dev/null; }; '
    "alive walk_tool.pid && echo __RUNNING__ || echo __IDLE__; "
    "alive pose_tool.pid && echo __POSE__RUNNING || echo __POSE__IDLE; "
    "echo __WALKSVC__$(systemctl is-active openduck-walk 2>/dev/null); "
    "echo __PADSVC__$(systemctl is-active openduck-gamepad 2>/dev/null); "
    "echo __TORQUE__; cat ~/pose_tool_torque.json 2>/dev/null || echo '{}'; "
    "echo __STATUS__; cat ~/walk_tool_status.json 2>/dev/null || echo '{}'; "
    "echo __EVENTS__; d=$(ls -t ~/walk_runs 2>/dev/null | head -1); "
    '[ -n "$d" ] && tail -n 25 ~/walk_runs/$d/events.jsonl 2>/dev/null; true'
)

STOP_CMD = (
    "touch ~/walk_tool.stop; "
    'alive() { p=$(cat ~/walk_tool.pid 2>/dev/null); [ -n "$p" ] && kill -0 "$p" 2>/dev/null; }; '
    "for i in $(seq 1 24); do alive || break; sleep 0.5; done; "
    'if alive; then kill -INT "$p"; sleep 2; fi; '
    'if alive; then kill -KILL "$p"; sleep 0.5; fi; '
    "alive && echo __ALIVE__ || echo __STOPPED__"
)


def _section(text: str, start: str, end: str | None) -> str:
    part = text.split(start, 1)[-1] if start in text else ""
    return part.split(end, 1)[0] if end and end in part else part


def _json(text: str) -> dict[str, Any]:
    try:
        parsed = json.loads(text.strip() or "{}")
        return parsed if isinstance(parsed, dict) else {}
    except json.JSONDecodeError:
        return {}


def parse_status_output(stdout: str) -> dict[str, Any]:
    lines = stdout.splitlines()
    marker = lambda p: next((l[len(p):] for l in lines if l.startswith(p)), "").strip()  # noqa: E731
    events = []
    for line in _section(stdout, "__EVENTS__", None).strip().splitlines():
        parsed = _json(line)
        if parsed:
            events.append(parsed)
    return {
        "ok": True,
        "running": bool(lines) and lines[0] == "__RUNNING__",
        "pose_running": marker("__POSE__") == "RUNNING",
        "walk_service": marker("__WALKSVC__"),
        "gamepad_service": marker("__PADSVC__"),
        "torque": _json(_section(stdout, "__TORQUE__", "__STATUS__")),
        "status": _json(_section(stdout, "__STATUS__", "__EVENTS__")),
        "events": events,
    }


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


def _num(data: dict[str, Any], key: str, default: float) -> float:
    raw = data.get(key, default)
    lo, hi = LIMITS[key]
    if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not lo <= float(raw) <= hi:
        raise ValueError(f"{key} は {lo}〜{hi} の数値で指定してください（指定値: {raw}）")
    return float(raw)


# Pi の ~/models/ に置いてある公式の方策。任意のパスは受け付けない
MODELS = ("BEST_WALK_ONNX_2.onnx", "BEST_WALK_ONNX.onnx")


def validate_start(data: dict[str, Any]) -> dict[str, Any]:
    if data.get("supported") is not True:
        raise ValueError("ロボットを支えていることの確認（supported）が必要です")
    params: dict[str, Any] = {"action_scale": _num(data, "action_scale", 0.25), "kp": int(_num(data, "kp", 30))}
    model = data.get("model")
    if model is not None:
        if model not in MODELS:
            raise ValueError(f"model は {list(MODELS)} のどれかを指定してください")
        params["model"] = model
    return params


# ---- 人の操作の記録（Pi のログと突き合わせるため、時刻つきで追記する） ----
_human_lock = threading.Lock()


def log_human(base: str, kind: str, **data: Any) -> None:
    folder = Path(base) / RECORD_DIR_NAME
    folder.mkdir(parents=True, exist_ok=True)
    line = json.dumps({"epoch": round(time.time(), 3), "at": time.strftime("%Y-%m-%d %H:%M:%S"), "kind": kind, **data},
                      ensure_ascii=False)
    with _human_lock, (folder / "human-events.jsonl").open("a", encoding="utf-8") as fh:
        fh.write(line + "\n")


def start(data: dict[str, Any], base: str, before_start: Callable[[], None], hang_running: Callable[[], bool],
          ssh: SshFn | None = None) -> tuple[dict[str, Any], int]:
    ssh = ssh or hang_api._ssh
    try:
        params = validate_start(data)
    except ValueError as exc:
        return {"ok": False, "error": str(exc)}, 400
    st = get_status(ssh)
    if not st.get("ok"):
        return {"ok": False, "error": f"Pi の状態を取得できません: {st.get('error')}"}, 502
    for cond, msg in ((st["running"], "すでに実行中です。先に停止してください。"),
                      (st["pose_running"], "姿勢確認が実行中です。先に停止してください。"),
                      (st["walk_service"] == "active", "openduck-walk サービスが動いています。"),
                      (st["gamepad_service"] != "active", "仮想ゲームパッド（openduck-gamepad）が動いていません。"),
                      (hang_running(), "吊るしテストが実行中です。")):
        if cond:
            return {"ok": False, "error": msg}, 409
    run_id = time.strftime("%Y%m%d-%H%M%S")
    args = ["--run-id", run_id, "--action-scale", str(params["action_scale"]), "--kp", str(params["kp"])]
    if "model" in params:
        args += ["--onnx", f"/home/duck/models/{params['model']}"]
    before_start()  # IMU 配信（I2C）を止める
    try:
        dep = ssh("cat > ~/walk_tool.py", stdin=RUNNER_SRC.read_text(encoding="utf-8"), timeout=SSH_TIMEOUT_SEC)
        if dep.returncode != 0:
            return {"ok": False, "error": f"ランナーの配置に失敗: {dep.stderr.strip()}"}, 502
        launch = ssh(
            "cd ~ && rm -f walk_tool.stop && : > walk_tool.log && "
            f"(setsid nohup ~/venv-duck/bin/python ~/walk_tool.py {shlex.join(args)} "
            "> ~/walk_tool.log 2>&1 < /dev/null &) ; echo launched",
            timeout=SSH_TIMEOUT_SEC,
        )
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}, 504
    if launch.returncode != 0:
        return {"ok": False, "error": f"起動に失敗: {launch.stderr.strip()}"}, 502
    HINT["running"] = True
    log_human(base, "start", run_id=run_id, **params)
    return {"ok": True, "run_id": run_id, "args": args}, 200


def stop(base: str, ssh: SshFn | None = None) -> dict[str, Any]:
    """walk_tool.py を終わらせる。トルクは変えない。"""
    ssh = ssh or hang_api._ssh
    log_human(base, "stop_requested")
    try:
        proc = ssh(STOP_CMD, timeout=30)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "停止の SSH がタイムアウトしました"}
    stopped = "__STOPPED__" in proc.stdout
    if stopped:
        HINT["running"] = False
    log_human(base, "stopped" if stopped else "stop_failed")
    return {"ok": proc.returncode == 0, "stopped": stopped, "torque_changed": False}


def pi_poweroff(data: dict[str, Any], base: str, ssh: SshFn | None = None) -> tuple[dict[str, Any], int]:
    """Pi をシャットダウンする。確認（confirm）が要り、歩行確認・姿勢確認が動いている間は断る。
    トルクは変えない（ON のサーボは最後の目標を保持したまま）。Pi は遠隔では起動できない。"""
    ssh = ssh or hang_api._ssh
    if data.get("confirm") is not True:
        return {"ok": False, "error": "シャットダウンには確認（confirm）が必要です"}, 400
    st = get_status(ssh)
    if not st.get("ok"):
        return {"ok": False, "error": f"Pi の状態を取得できません: {st.get('error')}"}, 502
    if st["running"] or st["pose_running"]:
        return {"ok": False, "error": "歩行確認または姿勢確認が実行中です。先に停止してください。"}, 409
    log_human(base, "pi_poweroff", torque=(st.get("torque") or {}).get("state", "unknown"))
    try:
        proc = ssh("sudo -n systemctl poweroff", timeout=SSH_TIMEOUT_SEC)
    except subprocess.TimeoutExpired:
        return {"ok": True, "note": "接続が切れました（シャットダウン中の可能性）"}, 200
    if proc.returncode not in (0, 255):  # 255 は切断（シャットダウン開始後に起こりうる）
        return {"ok": False, "error": proc.stderr.strip() or f"exit {proc.returncode}"}, 502
    return {"ok": True, "torque_changed": False, "note": "シャットダウンを開始しました。緑の LED が消えてから電源を切ってください"}, 200


# ---- 入力元（画面リモコン / 実機コントローラ）。同じ Pi の UDP 5555 へ送るので、同時には使わない ----
_input: dict[str, Any] = {"source": "none", "proc": None, "log": None}


def controller_detected() -> bool:
    return bool(glob.glob("/dev/input/js*"))


def _stop_controller() -> None:
    proc = _input["proc"]
    if proc is not None and proc.poll() is None:
        proc.terminate()  # 送信側は終了時に中立を 2 回送る
        try:
            proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            proc.kill()
    _input["proc"] = None


def set_input(source: str, base: str) -> tuple[dict[str, Any], int]:
    if source not in SOURCES:
        return {"ok": False, "error": f"source は {SOURCES} のいずれかです"}, 400
    if source == "controller" and not controller_detected():
        return {"ok": False, "error": "実機コントローラが ホスト PC に認識されていません（/dev/input/js* なし）。電源・ペアリングを確認してください。"}, 409
    _stop_controller()
    hang_api.sender_stop() if source != "screen" else hang_api.sender_start()
    if source == "controller":
        folder = Path(base) / RECORD_DIR_NAME
        folder.mkdir(parents=True, exist_ok=True)
        _input["log"] = open(folder / "controller-sender.log", "ab")  # noqa: SIM115 - プロセスの寿命と同じ
        _input["proc"] = subprocess.Popen(
            [sys.executable, str(SENDER_SRC), "--host", hang_api.PI_HOST.split("@")[-1]],
            stdin=subprocess.DEVNULL, stdout=_input["log"], stderr=subprocess.STDOUT, start_new_session=True)
    _input["source"] = source
    log_human(base, "input_source", source=source)
    return {"ok": True, "input": input_status()}, 200


def input_status() -> dict[str, Any]:
    proc = _input["proc"]
    running = proc is not None and proc.poll() is None
    return {"source": _input["source"], "controller_detected": controller_detected(),
            "controller_process": running, "screen_sender": hang_api.PAD.running(), "last": hang_api.PAD.last}


def pad(data: dict[str, Any]) -> tuple[dict[str, Any], int]:
    if _input["source"] != "screen":
        return {"ok": False, "error": "入力元が「画面リモコン」ではありません"}, 409
    try:
        sticks, button = hang_api.parse_pad_command(data)
    except ValueError as exc:
        return {"ok": False, "error": str(exc)}, 400
    if sticks is not None:
        hang_api.PAD.set_sticks(sticks["lx"], sticks["ly"], sticks["rx"])
    if button is not None:
        hang_api.PAD.press(button)
    return {"ok": True}, 200


atexit.register(_stop_controller)


# ---- 人の記録（各ステップの合否・メモ）とログの取り込み ----
RECORD_MAX_BYTES = 512 * 1024


def load_record(base: str) -> dict[str, Any]:
    path = Path(base) / RECORD_DIR_NAME / "current.json"
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError):
        return {}


def save_record(base: str, record: Any) -> dict[str, Any]:
    if not isinstance(record, dict):
        raise ValueError("record はオブジェクトで指定してください")
    text = json.dumps(record, ensure_ascii=False)
    if len(text.encode("utf-8")) > RECORD_MAX_BYTES:
        raise ValueError("記録が大きすぎます")
    folder = Path(base) / RECORD_DIR_NAME
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "current.json").write_text(text, encoding="utf-8")
    log_human(base, "record_saved", steps={k: (v or {}).get("verdict") for k, v in (record.get("steps") or {}).items()})
    return {"ok": True}


def fetch_run(run_id: str, base: str) -> tuple[dict[str, Any], int]:
    """Pi の ~/walk_runs/<run_id> を ホスト PC の walk-records/runs/ へ複製し、解析結果（テキスト）を返す。"""
    if not RUN_ID_RE.match(run_id or ""):
        return {"ok": False, "error": "run_id が不正です"}, 400
    dest = Path(base) / RECORD_DIR_NAME / "runs"
    dest.mkdir(parents=True, exist_ok=True)
    try:
        proc = subprocess.run(
            ["scp", "-r", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-i", hang_api.PI_KEY,
             f"{hang_api.PI_HOST}:walk_runs/{run_id}", str(dest)],
            capture_output=True, text=True, timeout=90, check=False)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "ログの複製がタイムアウトしました"}, 504
    if proc.returncode != 0:
        return {"ok": False, "error": f"ログの複製に失敗: {proc.stderr.strip()}"}, 502
    import analyze_walk_run

    run_dir = dest / run_id
    report = analyze_walk_run.report(run_dir, Path(base) / RECORD_DIR_NAME / "human-events.jsonl")
    (run_dir / "analysis.txt").write_text(report, encoding="utf-8")
    log_human(base, "log_fetched", run_id=run_id)
    return {"ok": True, "path": str(run_dir), "report": report}, 200
