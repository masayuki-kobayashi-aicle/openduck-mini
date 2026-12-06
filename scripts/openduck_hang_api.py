"""吊るしテスト用 API（openduck_wiring_server.py から呼ばれる）。

Pi 上の hang_test.py を起動・停止・監視し、テスト記録（JSON）をサーバー側に保存する。
入力はここで上限つきに検証する（ブラウザ側の値を信用しない）。
"""

from __future__ import annotations

import atexit
import json
import os
import re
import shlex
import socket
import subprocess
import threading
import time
from pathlib import Path
from typing import Any, Callable

PI_HOST = os.environ.get("OPENDUCK_PI_HOST", "duck@duck.local")  # ssh 先（user@host）
PI_KEY = os.path.expanduser(os.environ.get("OPENDUCK_SSH_KEY", "~/.ssh/id_ed25519"))  # ssh 秘密鍵
RUNNER_SRC = Path(__file__).resolve().parent / "openduck_controller" / "hang_test.py"
RECORD_DIR_NAME = "hang-test-records"
RECORD_MAX_BYTES = 512 * 1024
CONTROL_PATH = "/tmp/openduck-hang-ssh-%C"
STEP_RE = re.compile(r"^[a-z0-9_-]{0,16}$")

# パラメータの許容範囲（lo, hi）。live はさらに厳しい duration 上限を使う。
LIMITS = {
    "action_scale": (0.01, 0.30),
    "kp": (4, 30),
    "max_step": (0.005, 0.08),
    "max_offset": (0.1, 0.8),
    "imu_fault_for": (0.5, 10.0),
}
DURATION_MAX = {"dry": 120.0, "live": 90.0}
DURATION_MIN = 3.0

RunPy = Callable[..., dict[str, Any]]

# 実行中かどうかの手がかり。他のサーボ操作 API が同じバスを触らないための判定に使う。
HINT = {"running": False}

STATUS_SCRIPT = r"""
import json, os, subprocess
from pathlib import Path
h = Path.home()
def alive():
    try:
        pid = int((h / "hang_test.pid").read_text().strip())
        os.kill(pid, 0)
        return pid
    except Exception:
        return None
def tail(path, n=50):
    try:
        return path.read_text(errors="replace").splitlines()[-n:]
    except Exception:
        return []
def svc(name):
    r = subprocess.run(["systemctl", "is-active", name], capture_output=True, text=True)
    return r.stdout.strip() or "unknown"
last = None
try:
    last = json.loads((h / "hang_test_last.json").read_text())
except Exception:
    pass
pid = alive()
print(json.dumps({
    "ok": True,
    "running": pid is not None,
    "pid": pid,
    "log": [l for l in tail(h / "hang_test.log") if "[HANG]" in l or "[IMU]" in l or "ERROR" in l or "Error" in l],
    "last": last,
    "walk_service": svc("openduck-walk"),
    "gamepad_service": svc("openduck-gamepad"),
    "gamepad_device": os.path.exists("/dev/input/js0"),
    "runner_deployed": (h / "hang_test.py").exists(),
}, ensure_ascii=False))
"""

STOP_SCRIPT = r"""
import json, os, signal, subprocess, time
from pathlib import Path
h = Path.home()
def alive():
    try:
        pid = int((h / "hang_test.pid").read_text().strip())
        os.kill(pid, 0)
        return pid
    except Exception:
        return None
def wait(sec):
    end = time.time() + sec
    while time.time() < end:
        if alive() is None:
            return True
        time.sleep(0.1)
    return alive() is None
pid = alive()
steps = []
if pid is None:
    print(json.dumps({"ok": True, "was_running": False, "steps": steps}))
    raise SystemExit
(h / "hang_test.stop").write_text("stop")
steps.append("stop-file")
if not wait(3):
    os.kill(pid, signal.SIGINT)
    steps.append("SIGINT")
    if not wait(4):
        os.kill(pid, signal.SIGKILL)
        steps.append("SIGKILL")
        time.sleep(0.5)
        subprocess.run([str(h / "venv-duck/bin/python"), str(h / "Open_Duck_Mini_Runtime/scripts/turn_off.py")],
                       cwd=str(h), timeout=20)
        steps.append("turn_off.py")
        (h / "hang_test.pid").unlink(missing_ok=True)
print(json.dumps({"ok": True, "was_running": True, "stopped": alive() is None, "steps": steps}))
"""


def _ssh(remote_cmd: str, stdin: str | None = None, timeout: int = 20) -> subprocess.CompletedProcess:
    return subprocess.run(
        [
            "ssh", "-o", "ConnectTimeout=5", "-o", "BatchMode=yes",
            # 接続を使い回す。毎回の鍵交換が Pi Zero 2 W の CPU を奪って 50Hz ループを乱すため
            "-o", "ControlMaster=auto", "-o", f"ControlPath={CONTROL_PATH}", "-o", "ControlPersist=120",
            "-i", PI_KEY, PI_HOST, remote_cmd,
        ],
        input=stdin,
        capture_output=True,
        text=True,
        timeout=timeout,
        check=False,
    )


LIGHT_CMD = (
    'p=$(cat ~/hang_test.pid 2>/dev/null); '
    'if [ -n "$p" ] && kill -0 "$p" 2>/dev/null; then echo __RUNNING__; else echo __IDLE__; fi; '
    "tail -n 40 ~/hang_test.log 2>/dev/null"
)


# 実行中に Pi へ問い合わせると 50Hz ループが数周期遅れて測定が狂う（実測: 25ms 超 2→22/500 周期）。
# 自分が開始した実行は、終了予定時刻まで Pi に問い合わせず「実行中」を返す。
# サーバー側で止めるのは、画面を複数開いていても全員の問い合わせを止めるため。
QUIET_MARGIN_SEC = 8  # 起動の 3〜4 秒＋終了処理
WINDOW: dict[str, Any] = {"until": 0.0, "step": ""}


def _quiet_response() -> dict[str, Any] | None:
    if time.time() >= WINDOW["until"]:
        return None
    return {"ok": True, "running": True, "light": True, "quiet": True, "until": WINDOW["until"],
            "step": WINDOW["step"], "log": []}


def get_status_light() -> dict[str, Any]:
    """実行中の監視用。Pi 側で Python を起動しない（50Hz ループの CPU を奪わないため）。"""
    quiet = _quiet_response()
    if quiet:
        return quiet
    try:
        proc = _ssh(LIGHT_CMD, timeout=8)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}
    if proc.returncode != 0:
        return {"ok": False, "error": proc.stderr.strip() or f"exit {proc.returncode}"}
    lines = proc.stdout.splitlines()
    running = bool(lines) and lines[0] == "__RUNNING__"
    HINT["running"] = running
    log = [l for l in lines[1:] if any(k in l for k in ("[HANG]", "[IMU]", "ERROR", "Error"))]
    return {"ok": True, "running": running, "light": True, "log": log}


def get_status(run_py: RunPy) -> dict[str, Any]:
    quiet = _quiet_response()
    if quiet:
        return quiet
    try:
        res = run_py(STATUS_SCRIPT, timeout=12)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}
    if res.get("ok"):
        HINT["running"] = bool(res.get("running"))
    return res


def _num(data: dict, key: str, default: float, lo: float, hi: float) -> float:
    raw = data.get(key, default)
    if isinstance(raw, bool) or not isinstance(raw, (int, float)):
        raise ValueError(f"{key} は数値で指定してください")
    if not lo <= float(raw) <= hi:
        raise ValueError(f"{key} は {lo}〜{hi} の範囲で指定してください（指定値: {raw}）")
    return float(raw)


def build_runner_args(data: dict[str, Any]) -> list[str]:
    """リクエストを検証し、hang_test.py の引数リストにする。範囲外は ValueError。"""
    mode = data.get("mode")
    if mode not in ("dry", "live"):
        raise ValueError("mode は dry か live")
    if mode == "live" and data.get("confirm_hanging") is not True:
        raise ValueError("live は「吊り下げ確認」のチェックを全て済ませたときだけ開始できます")
    step = str(data.get("step", ""))
    if not STEP_RE.match(step):
        raise ValueError("step の形式が不正です")
    dur = _num(data, "duration", 20.0, DURATION_MIN, DURATION_MAX[mode])
    args = ["--mode", mode, "--step", step, "--duration", f"{dur:g}"]
    for key, flag, default in [
        ("action_scale", "--action-scale", 0.05),
        ("max_step", "--max-step", 0.04),
        ("max_offset", "--max-offset", 0.6),
    ]:
        lo, hi = LIMITS[key]
        args += [flag, f"{_num(data, key, default, lo, hi):g}"]
    lo, hi = LIMITS["kp"]
    args += ["--kp", str(int(_num(data, "kp", 30, lo, hi)))]
    if data.get("imu_fault_at") is not None:
        at = _num(data, "imu_fault_at", 0.0, 0.0, dur)
        lo, hi = LIMITS["imu_fault_for"]
        args += ["--imu-fault-at", f"{at:g}", "--imu-fault-for", f"{_num(data, 'imu_fault_for', 3.0, lo, hi):g}"]
    return args


def start_run(data: dict[str, Any], run_py: RunPy, before_start: Callable[[], None]) -> tuple[dict[str, Any], int]:
    """(JSON, HTTP ステータス)を返す。"""
    try:
        args = build_runner_args(data)
        pad_level = _num(data, "pad_level", 0.5, 0.1, 1.0)
        pattern = str(data.get("auto_pattern", "demo"))
        if pattern not in AUTO_PATTERNS:
            raise ValueError("auto_pattern が不正です")
    except ValueError as exc:
        return {"ok": False, "error": str(exc)}, 400
    st = get_status(run_py)
    if not st.get("ok"):
        return {"ok": False, "error": f"Pi の状態を取得できません: {st.get('error')}"}, 502
    if st.get("running"):
        return {"ok": False, "error": "すでに実行中です。先に停止してください。"}, 409
    if st.get("walk_service") == "active":
        return {"ok": False, "error": "openduck-walk サービスが動いています。止めてから実行してください。"}, 409
    before_start()  # IMU 配信（I2C を使う）を止める
    sender_start()  # 画面リモコンの送信を開始（起動済みなら何もしない）
    try:
        dep = _ssh("cat > ~/hang_test.py", stdin=RUNNER_SRC.read_text(encoding="utf-8"))
        if dep.returncode != 0:
            return {"ok": False, "error": f"ランナーの配置に失敗: {dep.stderr.strip()}"}, 502
        cmd = (
            # 全体を & に回すと ssh のパイプを子が掴んだまま返らないので、起動だけを括弧で包む
            "cd ~ && rm -f hang_test.stop && : > hang_test.log && "
            f"(setsid nohup ~/venv-duck/bin/python ~/hang_test.py {shlex.join(args)} "
            "> ~/hang_test.log 2>&1 < /dev/null &) ; echo launched"
        )
        launch = _ssh(cmd)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}, 504
    if launch.returncode != 0:
        return {"ok": False, "error": f"起動に失敗: {launch.stderr.strip()}"}, 502
    HINT["running"] = True
    time.sleep(2.0)
    st = get_status(run_py)
    if not st.get("running"):
        log = "\n".join(st.get("log") or [])
        return {"ok": False, "error": "起動直後に終了しました", "log": log, "last": st.get("last")}, 500
    WINDOW["until"] = time.time() + float(data.get("duration", 20.0)) + QUIET_MARGIN_SEC
    WINDOW["step"] = str(data.get("step", ""))
    if data.get("auto_input") is True:
        start_auto_input(pad_level, pattern)
    return {"ok": True, "args": args, "status": st}, 200


def stop_run(run_py: RunPy) -> dict[str, Any]:
    _batch_abort.set()
    WINDOW["until"] = 0.0
    stop_auto_input()
    try:
        res = run_py(STOP_SCRIPT, timeout=25)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "停止の SSH がタイムアウト。電源スイッチを切ってください"}
    HINT["running"] = False if res.get("ok") and res.get("stopped", True) else HINT["running"]
    return res


# ---- 足裏スイッチの手動確認 ----
# 1 秒間サンプリングして、状態と「変化の回数」を返す（画面が 1 秒ごとに繰り返し呼ぶので、押して離す操作を取りこぼさない）。
FEET_SCRIPT = r"""
import json, sys, time
sys.path.insert(0, "/home/duck/Open_Duck_Mini_Runtime/scripts")
from mini_bdx_runtime.feet_contacts import FeetContacts
f = FeetContacts()
t0 = time.time(); prev = None; edges = [0, 0]
while time.time() - t0 < 1.0:
    l, r = f.get(); cur = (bool(l), bool(r))
    if prev is not None:
        edges[0] += cur[0] != prev[0]; edges[1] += cur[1] != prev[1]
    prev = cur; time.sleep(0.005)
f.stop()
print(json.dumps({"ok": True, "left": prev[0], "right": prev[1], "left_edges": edges[0], "right_edges": edges[1]}))
"""


def feet_sample(run_py: RunPy) -> tuple[dict[str, Any], int]:
    """足裏スイッチを 1 秒間読む。歩行ランナーが GPIO を使っている間は読めない。"""
    if HINT["running"] and get_status(run_py).get("running"):
        return {"ok": False, "error": "吊るしテスト実行中は足裏スイッチを読めません"}, 409
    try:
        res = run_py(FEET_SCRIPT, timeout=15)
    except subprocess.TimeoutExpired:
        return {"ok": False, "error": "Pi への SSH がタイムアウトしました"}, 504
    return res, 200 if res.get("ok") else 502


# ---- テスト記録（サーバー側の JSON）----


def _record_dir(base: str) -> Path:
    d = Path(base) / RECORD_DIR_NAME
    d.mkdir(parents=True, exist_ok=True)
    return d


def load_record(base: str) -> dict[str, Any]:
    path = _record_dir(base) / "current.json"
    if not path.exists():
        return {}
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError:
        return {"error": "current.json が壊れています"}


def save_record(base: str, record: Any) -> dict[str, Any]:
    if not isinstance(record, dict):
        raise ValueError("record は JSON オブジェクト")
    text = json.dumps(record, ensure_ascii=False, indent=1)
    if len(text.encode("utf-8")) > RECORD_MAX_BYTES:
        raise ValueError("記録が大きすぎます")
    d = _record_dir(base)
    tmp = d / "current.json.tmp"
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, d / "current.json")
    return {"ok": True, "saved_at": time.strftime("%Y-%m-%d %H:%M:%S")}


def archive_record(base: str) -> dict[str, Any]:
    d = _record_dir(base)
    cur = d / "current.json"
    if not cur.exists():
        return {"ok": True, "archived": None}
    name = f"hang-test-{time.strftime('%Y%m%d-%H%M%S')}.json"
    os.replace(cur, d / name)
    return {"ok": True, "archived": name}


# ---- 画面リモコン（仮想ゲームパッド）----
# 画面のボタン操作を、Pi の仮想ゲームパッド受信側（pi_virtual_gamepad.py, UDP 5555）へ 25Hz で送る。
# 物理コントローラ用の host_gamepad_sender.py と同じ宛先・同じ JSON なので、同時には動かさないこと。
# 画面からの指示は TTL を過ぎるとニュートラルに戻す（ブラウザが固まっても歩行入力が残らない）。

PAD_PORT = 5555
PAD_HZ = 25.0
PAD_TTL_SEC = 0.5
PAD_PULSE_SEC = 0.14  # ボタンは押しっぱなしにせず短く押す（キーボード版と同じ）
PAD_BUTTONS = ("A", "B", "X", "Y")


class VirtualPad:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._sticks = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
        self._sticks_at = 0.0
        self._pulse_until: dict[str, float] = {}
        self._lb_latch = False
        self._dpad_y = 0
        self._dpad_until = 0.0
        self.last = ""

    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        with self._lock:
            if self.running():
                return
            self._stop.clear()
            self._thread = threading.Thread(target=self._loop, daemon=True)
            self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=2)

    def set_sticks(self, lx: float, ly: float, rx: float, ry: float = 0.0) -> None:
        with self._lock:
            self._sticks = {"lx": lx, "ly": ly, "rx": rx, "ry": ry}
            self._sticks_at = time.monotonic()

    def press(self, name: str) -> None:
        now = time.monotonic()
        with self._lock:
            if name in PAD_BUTTONS:
                self._pulse_until[name] = now + PAD_PULSE_SEC
            elif name == "LB":
                self._lb_latch = not self._lb_latch
            elif name in ("dpad_up", "dpad_down"):
                self._dpad_y = 1 if name == "dpad_up" else -1
                self._dpad_until = now + PAD_PULSE_SEC

    def _state(self) -> dict[str, Any]:
        now = time.monotonic()
        with self._lock:
            fresh = now - self._sticks_at <= PAD_TTL_SEC
            sticks = dict(self._sticks) if fresh else {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0}
            buttons = {k: now < self._pulse_until.get(k, 0.0) for k in PAD_BUTTONS}
            buttons.update({"LB": self._lb_latch, "RB": False})
            return {**sticks, "lt": 0.0, "rt": 0.0, "dpad_x": 0,
                    "dpad_y": self._dpad_y if now < self._dpad_until else 0, "buttons": buttons}

    def _loop(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        target = (PI_HOST.split("@")[-1], PAD_PORT)
        try:
            while not self._stop.is_set():
                state = self._state()
                self.last = (
                    f"fwd={-state['ly']:+.2f} lat={-state['lx']:+.2f} yaw={-state['rx']:+.2f} "
                    f"btn={''.join(k for k, v in state['buttons'].items() if v) or '-'}"
                )
                sock.sendto(json.dumps(state, separators=(",", ":")).encode(), target)
                time.sleep(1.0 / PAD_HZ)
        finally:
            # 止めるときは必ずニュートラルを送る（Pi 側も 0.5 秒途絶で戻すが、即座に戻す）
            neutral = {"lx": 0.0, "ly": 0.0, "rx": 0.0, "ry": 0.0, "lt": 0.0, "rt": 0.0, "dpad_x": 0, "dpad_y": 0,
                       "buttons": {k: False for k in ("A", "B", "X", "Y", "LB", "RB")}}
            for _ in range(2):
                sock.sendto(json.dumps(neutral, separators=(",", ":")).encode(), target)
            sock.close()


PAD = VirtualPad()

# 自動入力: マウス 1 つでは「開始」と「前進」を同時に押せないため、入力を順に自動で送る。
# 時刻は「ランナーのループ開始」から数える（起動時間はドライとライブで違い、実測でも 5 秒前後ばらつくため、
# Pi のログに出る最初の "[HANG] t=" を待ってから始める）。
_V = {"fwd": (0, -1, 0), "back": (0, 1, 0), "left": (-1, 0, 0), "right": (1, 0, 0), "ccw": (0, 0, -1), "cw": (0, 0, 1)}
AUTO_PATTERNS: dict[str, list[tuple[float, str | None]]] = {
    # 前進→後退→左→右→左旋回→右旋回（各間は 2 秒の無入力）。合計 34 秒
    "demo": [(2.0, None), (4.0, "fwd"), (2.0, None), (4.0, "back"), (2.0, None), (3.0, "left"), (2.0, None),
             (3.0, "right"), (2.0, None), (3.0, "ccw"), (2.0, None), (3.0, "cw"), (2.0, None)],
    # 歩き続ける（IMU 異常の途中で動いていることが必要なため）
    "forward": [(2.0, None), (30.0, "fwd")],
}
LOOP_START_MARK = "[HANG] t="
_auto_stop = threading.Event()


def wait_loop_start(timeout: float = 20.0) -> bool:
    """ランナーのループが始まるまで待つ（起動中の問い合わせなので、ループへの影響は最小）。"""
    end = time.time() + timeout
    while time.time() < end and not _auto_stop.is_set():
        try:
            proc = _ssh(LIGHT_CMD, timeout=8)
            if proc.returncode == 0 and LOOP_START_MARK in proc.stdout:
                return True
        except subprocess.TimeoutExpired:
            pass
        time.sleep(0.3)
    return False


def start_auto_input(level: float, pattern: str = "demo") -> None:
    """パターンを別スレッドで送る。stop_auto_input() か終了で止まり、最後は必ず入力 0。"""
    stop_auto_input()
    _auto_stop.clear()
    PAD.start()
    segments = AUTO_PATTERNS[pattern]

    def run() -> None:
        try:
            wait_loop_start()
            for seconds, name in segments:
                vec = _V[name] if name else (0, 0, 0)
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    if _auto_stop.is_set():
                        return
                    PAD.set_sticks(vec[0] * level, vec[1] * level, vec[2] * level)
                    time.sleep(0.1)
        finally:
            PAD.set_sticks(0.0, 0.0, 0.0)

    threading.Thread(target=run, daemon=True).start()


def stop_auto_input() -> None:
    _auto_stop.set()


def parse_pad_command(data: dict[str, Any]) -> tuple[dict[str, float] | None, str | None]:
    """/api/hang/pad の本文を検証する。(スティック値 or None, 押すボタン or None)。範囲外は ValueError。"""
    sticks = None
    if any(k in data for k in ("lx", "ly", "rx")):
        vals = {}
        for key in ("lx", "ly", "rx"):
            raw = data.get(key, 0.0)
            if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not -1.0 <= float(raw) <= 1.0:
                raise ValueError(f"{key} は -1〜1 の数値で指定してください")
            vals[key] = round(float(raw), 3)
        sticks = vals
    button = data.get("press")
    if button is not None and button not in (*PAD_BUTTONS, "LB", "dpad_up", "dpad_down"):
        raise ValueError("press の指定が不正です")
    return sticks, button


def sender_start() -> dict[str, Any]:
    PAD.start()
    return sender_status()


def sender_stop() -> dict[str, Any]:
    PAD.stop()
    return sender_status()


def sender_status() -> dict[str, Any]:
    return {"running": PAD.running(), "source": "screen", "last": PAD.last}


atexit.register(sender_stop)


# ---- 一括実行（最終テスト）----
# ボタン 1 回で、事前確認 → 入力応答（最大入力）→ IMU 異常の擬似注入 を順に自動実行する。
# 各実行の結果・サーボ電圧と温度・Pi の電源異常フラグ・ランナーのログを、実行ごとに記録する。

BATCH: dict[str, Any] = {"state": "idle", "phase": "", "error": "", "summaries": [], "snapshots": [], "warnings": [], "rehearsal": False}
_batch_abort = threading.Event()
_batch_lock = threading.Lock()
BATCH_PLAN: list[dict[str, Any]] = [
    {"step": "s5b", "label": "入力応答（scale 0.25・入力最大）", "duration": 38, "action_scale": 0.25,
     "auto_input": True, "pad_level": 1.0, "auto_pattern": "demo"},
    {"step": "s6", "label": "IMU 異常の擬似注入（歩行中）", "duration": 25, "action_scale": 0.25,
     "auto_input": True, "pad_level": 1.0, "auto_pattern": "forward", "imu_fault_at": 8, "imu_fault_for": 4},
]
MIN_SERVO_VOLT = 4.5
THROTTLE_CMD = "vcgencmd get_throttled; vcgencmd measure_temp"


def _snapshot(run_py: RunPy, ping_script: str, label: str) -> dict[str, Any]:
    """サーボ（応答・電圧・温度）と Pi（電源異常フラグ・温度）の状態。トルクが切れている時にだけ呼ぶ。"""
    snap: dict[str, Any] = {"label": label, "at": time.strftime("%H:%M:%S")}
    try:
        res = run_py(ping_script, timeout=20)
        servos = res.get("servos", {}) if res.get("ok") else {}
        ok = [v for v in servos.values() if v.get("ok")]
        snap.update(servos_ok=len(ok), volt_min=min((v["volt"] for v in ok), default=None),
                    temp_max=max((v["temp"] for v in ok), default=None))
        feet = run_py(FEET_SCRIPT, timeout=15)
        snap["feet"] = f"左={'接触' if feet.get('left') else '離'} 右={'接触' if feet.get('right') else '離'}" if feet.get("ok") else None
    except subprocess.TimeoutExpired:
        snap.update(servos_ok=0, volt_min=None, temp_max=None, error="サーボの読み取りがタイムアウト")
    try:
        out = _ssh(THROTTLE_CMD, timeout=10).stdout
        snap["pi_throttled"] = (re.search(r"throttled=(0x[0-9a-fA-F]+)", out) or [None, None])[1]
        snap["pi_temp"] = (re.search(r"temp=([\d.]+)", out) or [None, None])[1]
    except subprocess.TimeoutExpired:
        snap["pi_throttled"] = None
    return snap


def _wait_run_end(run_py: RunPy) -> bool:
    while time.time() < WINDOW["until"]:
        if _batch_abort.is_set():
            return False
        time.sleep(0.5)
    end = time.time() + 40
    while time.time() < end and not _batch_abort.is_set():
        if not get_status_light().get("running", True):
            return True
        time.sleep(1.0)
    return False


def _fetch_run_files(run_id: str, dest: Path) -> str | None:
    """Pi の ~/hang_test_runs/<run_id>.{json,npz,log} を ホスト PC へ複製する（ホスト PC 側にも残すため）。失敗は警告にとどめる。"""
    dest.mkdir(parents=True, exist_ok=True)
    try:
        proc = subprocess.run(
            ["scp", "-o", "BatchMode=yes", "-o", "ConnectTimeout=5", "-i", PI_KEY, f"{PI_HOST}:hang_test_runs/{run_id}.*", str(dest)],
            capture_output=True, text=True, timeout=60, check=False)
    except subprocess.TimeoutExpired:
        return f"{run_id}: 生データの複製がタイムアウト"
    return None if proc.returncode == 0 else f"{run_id}: 生データの複製に失敗: {proc.stderr.strip()}"


def _run_batch(data: dict[str, Any], run_py: RunPy, before_start: Callable[[], None], ping_script: str, base: str) -> None:
    rehearsal = bool(data.get("rehearsal"))
    rec_dir = _record_dir(base)
    common = {k: data[k] for k in ("kp", "max_step", "max_offset") if k in data}
    try:
        BATCH["phase"] = "事前確認（サーボ応答・電圧）"
        snap = _snapshot(run_py, ping_script, "開始前")
        BATCH["snapshots"].append(snap)
        if snap.get("servos_ok") != 14 or (snap.get("volt_min") or 0) < MIN_SERVO_VOLT:
            raise RuntimeError(f"事前確認に失敗: 応答 {snap.get('servos_ok')}/14・最低電圧 {snap.get('volt_min')} V（{MIN_SERVO_VOLT}V 以上が必要）")
        for item in BATCH_PLAN:
            if _batch_abort.is_set():
                break
            body = {**common, **item, "mode": "dry" if rehearsal else "live", "confirm_hanging": True}
            if rehearsal:
                body["step"] = f"rh-{item['step']}"
            BATCH["phase"] = f"{item['label']} を実行中（{item['duration']} 秒）"
            res, _status = start_run(body, run_py, before_start)
            if not res.get("ok"):
                raise RuntimeError(f"{item['label']} を開始できません: {res.get('error')}")
            finished = _wait_run_end(run_py)
            stop_auto_input()
            if _batch_abort.is_set():
                break
            if not finished:
                raise RuntimeError(f"{item['label']} が終了しません。🛑 で停止してください")
            last = get_status(run_py).get("last") or {}
            if last.get("step") != body["step"]:
                raise RuntimeError(f"{item['label']} の結果を取得できません")
            BATCH["summaries"].append(last)
            _ssh(f"cp ~/hang_test.log ~/hang_test_runs/{last['run_id']}.log", timeout=10)
            warn = _fetch_run_files(last["run_id"], rec_dir / "runs")
            if warn:
                BATCH["warnings"].append(warn)
            BATCH["snapshots"].append(_snapshot(run_py, ping_script, f"{item['step']} の後"))
            if last.get("error") or (not rehearsal and last.get("torque_off_ok") is not True):
                raise RuntimeError(f"{item['label']} が異常終了しました（{last.get('error') or 'トルク OFF 未確認'}）")
            time.sleep(2.0)
        BATCH["state"] = "aborted" if _batch_abort.is_set() else "done"
        BATCH["phase"] = "中断しました" if _batch_abort.is_set() else "すべて完了しました"
    except Exception as exc:  # noqa: BLE001 — 失敗は画面に出し、実行は止めたままにする
        BATCH["state"] = "error"
        BATCH["error"] = str(exc)
        BATCH["phase"] = "エラーで中止しました"
    finally:
        stop_auto_input()
        PAD.set_sticks(0.0, 0.0, 0.0)
        try:  # 結果は ホスト PC が再起動しても残るようにファイルへも保存する
            (rec_dir / f"batch-{time.strftime('%Y%m%d-%H%M%S')}.json").write_text(
                json.dumps(BATCH, ensure_ascii=False, indent=1), encoding="utf-8")
        except OSError as exc:
            BATCH["warnings"].append(f"一括実行の結果を保存できません: {exc}")


def start_batch(data: dict[str, Any], run_py: RunPy, before_start: Callable[[], None], ping_script: str, base: str) -> tuple[dict[str, Any], int]:
    if not data.get("rehearsal") and data.get("confirm_hanging") is not True:
        return {"ok": False, "error": "吊り下げの確認が必要です"}, 400
    with _batch_lock:
        if BATCH["state"] == "running":
            return {"ok": False, "error": "一括実行がすでに動いています"}, 409
        BATCH.update(state="running", phase="開始中", error="", summaries=[], snapshots=[], warnings=[], rehearsal=bool(data.get("rehearsal")))
        _batch_abort.clear()
    threading.Thread(target=_run_batch, args=(data, run_py, before_start, ping_script, base), daemon=True).start()
    return {"ok": True}, 200


def batch_status() -> dict[str, Any]:
    return {"ok": True, **BATCH}
