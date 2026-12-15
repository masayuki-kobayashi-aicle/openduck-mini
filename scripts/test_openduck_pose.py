"""姿勢確認（pose_tool.py / openduck_pose_api.py）のテスト。実機にも SSH にも触れない（偽物で検証）。

実行: python3 -I -m unittest scripts/test_openduck_pose.py  （リポジトリ直下から）
最重要: トルクを切る呼び出し（turn_off / disable_torque）が torque_off 以外に存在しないこと。
"""

from __future__ import annotations

import ast
import importlib.util
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

SCRIPTS = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS))
TOOL_PATH = SCRIPTS / "openduck_controller" / "pose_tool.py"
spec = importlib.util.spec_from_file_location("pose_tool", TOOL_PATH)
pose_tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pose_tool)

import openduck_pose_api as api  # noqa: E402

CUT_NAMES = {"turn_off", "disable_torque"}
JOINTS = ["left_hip_pitch", "right_hip_pitch", "left_knee"]


class FakeIo:
    def __init__(self, calls):
        self.calls = calls

    def set_kps(self, ids, kps):
        self.calls.append("set_kps")


class FakeHwi:
    def __init__(self):
        self.calls: list[str] = []
        self.joints = {n: i for i, n in enumerate(JOINTS)}
        self.init_pos = {"left_hip_pitch": -0.63, "right_hip_pitch": -0.63, "left_knee": 1.37}
        self.low_torque_kps = [2, 2, 2]
        self.io = FakeIo(self.calls)
        self.reads = 0

    def turn_on(self):
        self.calls.append("turn_on")

    def turn_off(self):
        self.calls.append("turn_off")

    def set_position_all(self, positions):
        self.calls.append("set_position_all")

    def get_present_positions(self):
        self.reads += 1
        return [0.1 * self.reads, 0.0, 0.5]


class PoseToolStaticGuard(unittest.TestCase):
    def test_torque_cut_only_inside_torque_off(self):
        tree = ast.parse(TOOL_PATH.read_text(encoding="utf-8"))
        offenders = []
        for fn in [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef)]:
            for call in [c for c in ast.walk(fn) if isinstance(c, ast.Call)]:
                name = getattr(call.func, "attr", getattr(call.func, "id", ""))
                if name in CUT_NAMES and fn.name != "torque_off":
                    offenders.append((fn.name, name))
        self.assertEqual(offenders, [], "torque_off 以外にトルクを切る呼び出しがあります")


class PoseToolRun(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        base = Path(self.tmp.name)
        for attr, name in (("STATUS_FILE", "status.json"), ("STOP_FILE", "stop"), ("TORQUE_FILE", "torque.json"),
                           ("RESET_FILE", "reset")):
            setattr(pose_tool, attr, base / name)
        pose_tool.STOP_REQUESTED["flag"] = False

    def tearDown(self):
        self.tmp.cleanup()

    def run_until_stop(self, mode, pose, stop_after=3):
        hwi = FakeHwi()
        ticks = {"n": 0}

        def sleep(_):
            ticks["n"] += 1
            if ticks["n"] >= stop_after:
                pose_tool.STOP_FILE.write_text("stop")

        args = SimpleNamespace(mode=mode, pose=pose)
        code = pose_tool.run(hwi, args, sleep=sleep)
        return hwi, code, json.loads(pose_tool.STATUS_FILE.read_text())

    def test_monitor_never_touches_torque(self):
        hwi, code, st = self.run_until_stop("monitor", None)
        self.assertEqual(code, 0)
        self.assertNotIn("turn_on", hwi.calls)
        self.assertNotIn("turn_off", hwi.calls)
        self.assertFalse(pose_tool.TORQUE_FILE.exists())
        self.assertEqual(st["state"], "stopped")
        self.assertIsNotNone(st["joints"]["left_hip_pitch"]["min"])

    def test_reset_file_restarts_min_max_without_stopping_or_torque(self):
        hwi = FakeHwi()  # left_hip_pitch は読むたびに 0.1 rad ずつ増える
        seen = {}

        def sleep(_):
            n = hwi.reads
            if n == 3:
                pose_tool.RESET_FILE.write_text("")
            if n == 4:  # リセット直後の読み取りの後
                seen["st"] = json.loads(pose_tool.STATUS_FILE.read_text())
                pose_tool.STOP_FILE.write_text("stop")

        code = pose_tool.run(hwi, SimpleNamespace(mode="monitor", pose=None), sleep=sleep)
        j = seen["st"]["joints"]["left_hip_pitch"]
        self.assertEqual(code, 0)
        self.assertEqual(j["min"], j["max"])  # 現在値から取り直し
        self.assertEqual(j["min"], j["meas"])
        self.assertEqual(seen["st"]["range_resets"], 1)
        self.assertFalse(pose_tool.RESET_FILE.exists())
        self.assertEqual(hwi.calls, [])  # サーボへの指令なし

    def test_hold_init_turns_on_and_does_not_cut_on_stop(self):
        hwi, code, st = self.run_until_stop("hold", "init")
        self.assertEqual(code, 0)
        self.assertIn("turn_on", hwi.calls)
        self.assertNotIn("turn_off", hwi.calls)
        self.assertEqual(json.loads(pose_tool.TORQUE_FILE.read_text())["state"], "on")
        self.assertIn("トルクは変えていません", st["note"])
        self.assertAlmostEqual(st["joints"]["left_knee"]["target"], 78.5, places=1)

    def test_hold_zero_ramps_without_cutting(self):
        hwi, code, _ = self.run_until_stop("hold", "zero")
        self.assertEqual(code, 0)
        self.assertGreater(hwi.calls.count("set_position_all"), 5)
        self.assertNotIn("turn_off", hwi.calls)

    def test_exception_does_not_cut_torque(self):
        hwi = FakeHwi()
        hwi.get_present_positions = lambda: (_ for _ in ()).throw(RuntimeError("boom"))
        code = pose_tool.run(hwi, SimpleNamespace(mode="hold", pose="init"), sleep=lambda _: None)
        self.assertEqual(code, 1)
        self.assertNotIn("turn_off", hwi.calls)
        self.assertEqual(json.loads(pose_tool.STATUS_FILE.read_text())["state"], "error")

    def test_read_failures_end_with_error_not_cut(self):
        hwi = FakeHwi()
        hwi.get_present_positions = lambda: None
        code = pose_tool.run(hwi, SimpleNamespace(mode="monitor", pose=None), sleep=lambda _: None)
        self.assertEqual(code, 1)
        self.assertNotIn("turn_off", hwi.calls)

    def test_torque_off_is_the_cut_path(self):
        hwi = FakeHwi()
        self.assertEqual(pose_tool.torque_off(hwi), {"ok": True})
        self.assertEqual(hwi.calls, ["turn_off"])
        self.assertEqual(json.loads(pose_tool.TORQUE_FILE.read_text())["state"], "off")

    def test_hold_requires_pose(self):
        with self.assertRaises(SystemExit):
            pose_tool.parse_args(["hold"])


def fake_ssh(stdout="", returncode=0, log=None):
    def ssh(cmd, stdin=None, timeout=20):
        if log is not None:
            log.append(cmd)
        return subprocess.CompletedProcess([], returncode, stdout, "")
    return ssh


IDLE = "__IDLE__\n__WALK__inactive\n__TORQUE__\n{\"state\":\"on\"}\n__STATUS__\n{\"state\":\"stopped\"}\n"
RUNNING = IDLE.replace("__IDLE__", "__RUNNING__")


class PoseApi(unittest.TestCase):
    def test_validate_start(self):
        self.assertEqual(api.validate_start({"mode": "monitor"}), ("monitor", None))
        self.assertEqual(api.validate_start({"mode": "hold", "pose": "zero", "supported": True}), ("hold", "zero"))
        self.assertEqual(api.validate_start({"mode": "sweep", "supported": True}), ("sweep", None))
        for bad in ({}, {"mode": "walk"}, {"mode": "hold", "pose": "init"}, {"mode": "sweep"},
                    {"mode": "sweep", "supported": "yes"},
                    {"mode": "hold", "pose": "x", "supported": True},
                    {"mode": "hold", "pose": "init", "supported": "yes"}):
            with self.assertRaises(ValueError):
                api.validate_start(bad)

    def test_parse_status(self):
        res = api.parse_status_output(RUNNING)
        self.assertTrue(res["running"])
        self.assertEqual(res["torque"]["state"], "on")
        self.assertEqual(res["walk_service"], "inactive")
        self.assertFalse(api.parse_status_output("__IDLE__\n")["running"])

    def test_start_refusals(self):
        no_hang = lambda: False  # noqa: E731
        body, code = api.start({"mode": "monitor"}, no_hang, ssh=fake_ssh(RUNNING))
        self.assertEqual(code, 409)
        body, code = api.start({"mode": "monitor"}, no_hang, ssh=fake_ssh(IDLE.replace("inactive", "active")))
        self.assertEqual(code, 409)
        body, code = api.start({"mode": "monitor"}, lambda: True, ssh=fake_ssh(IDLE))
        self.assertEqual(code, 409)
        body, code = api.start({"mode": "hold", "pose": "init"}, no_hang, ssh=fake_ssh(IDLE))
        self.assertEqual(code, 400)

    def test_start_launches_with_args(self):
        log: list[str] = []
        body, code = api.start({"mode": "hold", "pose": "zero", "supported": True}, lambda: False, ssh=fake_ssh(IDLE, log=log))
        self.assertEqual(code, 200)
        self.assertEqual(body["args"], ["hold", "--pose", "zero"])
        self.assertTrue(any("pose_tool.py hold --pose zero" in c for c in log))

    def test_start_sweep_launches_without_pose(self):
        log: list[str] = []
        body, code = api.start({"mode": "sweep", "supported": True}, lambda: False, ssh=fake_ssh(IDLE, log=log))
        self.assertEqual((code, body["args"]), (200, ["sweep"]))
        self.assertTrue(any(c.rstrip().endswith("pose_tool.py sweep > ~/pose_tool.log 2>&1 < /dev/null &) ; echo launched") for c in log))

    def test_sweep_kp_is_validated_and_passed(self):
        self.assertEqual(api.validate_start({"mode": "sweep", "supported": True, "kp": 20}), ("sweep", None))
        for bad in (1, 99, "20", True):
            with self.assertRaises(ValueError):
                api.validate_start({"mode": "sweep", "supported": True, "kp": bad})
        log: list[str] = []
        body, code = api.start({"mode": "sweep", "supported": True, "kp": 20}, lambda: False, ssh=fake_ssh(IDLE, log=log))
        self.assertEqual((code, body["args"]), (200, ["sweep", "--kp", "20"]))
        for bad in (5, 100, "45", False):
            with self.assertRaises(ValueError):
                api.validate_start({"mode": "sweep", "supported": True, "max_travel": bad})
        body, code = api.start({"mode": "sweep", "supported": True, "kp": 20, "max_travel": 70}, lambda: False, ssh=fake_ssh(IDLE))
        self.assertEqual(body["args"], ["sweep", "--kp", "20", "--max-travel", "70"])
        body, code = api.start({"mode": "sweep", "supported": True, "joints": ["left_knee"]}, lambda: False, ssh=fake_ssh(IDLE))
        self.assertEqual(body["args"], ["sweep", "--joints", "left_knee"])
        for bad in ([], ["left_hip_yaw"], "left_knee", [1]):
            with self.assertRaises(ValueError):
                api.validate_start({"mode": "sweep", "supported": True, "joints": bad})

    def test_status_carries_sweep_result(self):
        out = RUNNING + "__SWEEP__\n{\"finished\": true, \"joints\": {}}\n"
        res = api.parse_status_output(out)
        self.assertEqual(res["sweep"]["finished"], True)
        self.assertEqual(res["status"]["state"], "stopped")  # __STATUS__ の中身に sweep が混ざらない

    def test_stop_command_never_cuts_torque(self):
        self.assertNotIn("turn_off", api.STOP_CMD)
        self.assertNotIn("torque_off", api.STOP_CMD)
        res = api.stop(ssh=fake_ssh("__STOPPED__\n"))
        self.assertEqual(res, {"ok": True, "stopped": True, "torque_changed": False})

    def test_torque_off_needs_both_confirmations(self):
        log: list[str] = []
        for bad in ({}, {"confirm": True}, {"supported": True}, {"confirm": "true", "supported": True}):
            body, code = api.torque_off(bad, ssh=fake_ssh(IDLE, log=log))
            self.assertEqual(code, 400)
        self.assertEqual(log, [])  # 確認が揃わないときは Pi に何も送らない

    def test_torque_off_refused_while_running(self):
        log: list[str] = []
        body, code = api.torque_off({"confirm": True, "supported": True}, ssh=fake_ssh(RUNNING, log=log))
        self.assertEqual(code, 409)
        self.assertFalse(any("torque_off" in c for c in log))

    def test_torque_off_runs_when_confirmed(self):
        log: list[str] = []
        body, code = api.torque_off({"confirm": True, "supported": True}, ssh=fake_ssh(IDLE, log=log))
        self.assertEqual((code, body["ok"]), (200, True))
        self.assertTrue(any(c.endswith("pose_tool.py torque_off") for c in log))


REC_STATUS = {"mode": "monitor", "state": "monitoring", "joints": {
    "left_knee": {"meas": 70.5, "target": None, "err": None, "min": 20.0, "max": 71.0},
    "right_knee": {"meas": 69.0, "target": None, "err": None, "min": 21.0, "max": 70.0}}}


def rec_ssh(status=REC_STATUS, running=True, stored="{}", log=None, stdin_log=None):
    """記録用の偽 ssh。status 取得・records 読み書き・touch を見分けて返す。"""
    text = (RUNNING if running else IDLE).split("__STATUS__")[0] + "__STATUS__\n" + json.dumps(status) + "\n"

    def ssh(cmd, stdin=None, timeout=20):
        if log is not None:
            log.append(cmd)
        if stdin_log is not None and stdin is not None:
            stdin_log.append(stdin)
        out = text if "pose_tool_status" in cmd else stored if cmd.startswith("cat ~/pose_records") else ""
        return subprocess.CompletedProcess([], 0, out, "")
    return ssh


class PoseRecords(unittest.TestCase):
    def test_record_appends_all_joints_with_min_max(self):
        saved: list[str] = []
        log: list[str] = []
        stored = json.dumps({"records": [{"name": "前の記録"}]})
        body, code = api.record_pose({"name": " 膝を最大に曲げた "}, ssh=rec_ssh(stored=stored, log=log, stdin_log=saved), now=1000.0)
        self.assertEqual(code, 200)
        self.assertEqual(body["record"]["name"], "膝を最大に曲げた")
        self.assertEqual(body["record"]["joints"]["left_knee"], {"deg": 70.5, "min": 20.0, "max": 71.0})
        self.assertEqual([r["name"] for r in json.loads(saved[0])["records"]], ["前の記録", "膝を最大に曲げた"])
        self.assertTrue(any("pose_records.json.tmp" in c and "mv" in c for c in log))
        self.assertFalse(body["torque_changed"])

    def test_record_commands_never_touch_servo_or_torque(self):
        log: list[str] = []
        api.record_pose({"name": "a"}, ssh=rec_ssh(log=log))
        api.reset_range(ssh=rec_ssh(log=log))
        for c in log:
            self.assertNotIn("pose_tool.py", c)  # ランナーを起動・配置しない
            self.assertNotIn("torque_off", c)

    def test_record_refusals(self):
        for bad in ({}, {"name": ""}, {"name": "  "}, {"name": 1}, {"name": "x" * 61}):
            self.assertEqual(api.record_pose(bad, ssh=rec_ssh())[1], 400)
        self.assertEqual(api.record_pose({"name": "a"}, ssh=rec_ssh(running=False))[1], 409)
        starting = {**REC_STATUS, "state": "starting"}
        self.assertEqual(api.record_pose({"name": "a"}, ssh=rec_ssh(status=starting))[1], 409)
        unread = {"state": "monitoring", "joints": {"left_knee": {"meas": None}}}
        self.assertEqual(api.record_pose({"name": "a"}, ssh=rec_ssh(status=unread))[1], 409)

    def test_record_keeps_latest_max(self):
        stored = json.dumps({"records": [{"name": str(i)} for i in range(api.MAX_RECORDS)]})
        saved: list[str] = []
        api.record_pose({"name": "new"}, ssh=rec_ssh(stored=stored, stdin_log=saved))
        recs = json.loads(saved[0])["records"]
        self.assertEqual((len(recs), recs[-1]["name"], recs[0]["name"]), (api.MAX_RECORDS, "new", "1"))

    def test_reset_range_touches_file_only_while_running(self):
        log: list[str] = []
        self.assertEqual(api.reset_range(ssh=rec_ssh(running=False, log=log))[1], 409)
        self.assertFalse(any("touch" in c for c in log))
        body, code = api.reset_range(ssh=rec_ssh(log=log))
        self.assertEqual((code, body["ok"]), (200, True))
        self.assertTrue(any(c == "touch ~/pose_tool.reset" for c in log))

    def test_get_records_tolerates_missing_or_broken_file(self):
        self.assertEqual(api.get_records(ssh=fake_ssh("{}\n"))["records"], [])
        self.assertEqual(api.get_records(ssh=fake_ssh("not json"))["records"], [])
        got = api.get_records(ssh=fake_ssh(json.dumps({"records": [{"name": "a"}, 3]})))
        self.assertEqual(got["records"], [{"name": "a"}])


SWEEP_NAMES = [f"{side}_{j}" for j in ("hip_pitch", "knee", "ankle") for side in ("left", "right")]
SWEEP_LIMITS = {n: (-15.0, 20.0) for n in SWEEP_NAMES}  # 端のあるシミュレート関節（度）


class SweepHwi(FakeHwi):
    """目標へ即座に追従し、機構の端（SWEEP_LIMITS）で止まる関節。実機のサーボの代わり。"""

    def __init__(self, fail_after=None):
        super().__init__()
        self.joints = {n: i for i, n in enumerate(SWEEP_NAMES)}
        self.pos = {n: 5.0 for n in SWEEP_NAMES}
        self.kp_calls: list[tuple[int, float]] = []
        self.fail_after = fail_after
        self.sends = 0

    def set_kp(self, joint_id, kp):
        self.kp_calls.append((joint_id, kp))

    def set_position(self, name, rad):
        import math
        self.sends += 1
        if self.fail_after is not None and self.sends > self.fail_after:
            raise RuntimeError("boom")
        lo, hi = SWEEP_LIMITS[name]
        self.pos[name] = min(max(math.degrees(rad), lo), hi)

    def set_position_all(self, positions):
        import math
        self.calls.append("set_position_all")
        for n, r in positions.items():
            self.pos[n] = math.degrees(r)

    def get_present_positions(self):
        import math
        return [math.radians(self.pos[n]) for n in self.joints]


class SweepDirection(unittest.TestCase):
    PARAMS = pose_tool.SWEEP_PARAMS

    def make(self, lo=-15.0, hi=20.0, start=5.0):
        state = {"pos": start}

        def read():
            return state["pos"]

        def send(deg):
            state["pos"] = min(max(deg, lo), hi)

        return read, send

    def test_finds_hard_stop_on_both_sides(self):
        read, send = self.make()
        up = pose_tool.sweep_direction(read, send, lambda _: None, lambda: False, 5.0, 1, self.PARAMS)
        self.assertEqual(up["reason"], "stall")
        self.assertAlmostEqual(up["limit_deg"], 20.0, delta=0.5)
        read, send = self.make(start=5.0)
        down = pose_tool.sweep_direction(read, send, lambda _: None, lambda: False, 5.0, -1, self.PARAMS)
        self.assertAlmostEqual(down["limit_deg"], -15.0, delta=0.5)

    def test_no_stop_within_max_travel(self):
        read, send = self.make(lo=-100, hi=100, start=0.0)
        res = pose_tool.sweep_direction(read, send, lambda _: None, lambda: False, 0.0, 1, self.PARAMS)
        self.assertEqual(res["reason"], "max_travel")
        self.assertIsNone(res["limit_deg"])

    def test_gravity_lag_before_moving_is_not_a_stall(self):
        state = {"pos": 3.0}  # 目標 5.0 に対し、動かす前から 2° 遅れている
        send = lambda deg: state.update(pos=deg - 2.0)  # noqa: E731
        res = pose_tool.sweep_direction(lambda: state["pos"], send, lambda _: None, lambda: False, 5.0, 1, self.PARAMS)
        self.assertEqual(res["reason"], "max_travel")

    def test_weak_servo_dragged_along_is_not_a_stall(self):
        """kp が弱く、目標に遅れてはいるが角度は進み続ける（重さの遅れ）。端ではない。"""
        state = {"pos": 0.0}
        send = lambda deg: state.update(pos=0.7 * deg)  # noqa: E731  遅れは動くほど増えるが、角度は進む
        res = pose_tool.sweep_direction(lambda: state["pos"], send, lambda _: None, lambda: False, 0.0, 1, self.PARAMS)
        self.assertEqual(res["reason"], "max_travel")

    def test_stall_reports_progress(self):
        read, send = self.make()
        res = pose_tool.sweep_direction(read, send, lambda _: None, lambda: False, 5.0, 1, self.PARAMS)
        self.assertLess(res["progress_deg"], self.PARAMS["min_progress"])

    def test_stop_request_ends_sweep(self):
        read, send = self.make()
        res = pose_tool.sweep_direction(read, send, lambda _: None, lambda: True, 5.0, 1, self.PARAMS)
        self.assertEqual(res["reason"], "stopped")

    def test_return_goes_back_to_start(self):
        read, send = self.make()
        send(20.0)
        pose_tool.sweep_return(read, send, lambda _: None, 5.0, self.PARAMS)
        self.assertAlmostEqual(read(), 5.0, places=3)


class SweepRun(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        base = Path(self.tmp.name)
        for attr, name in (("STATUS_FILE", "status.json"), ("STOP_FILE", "stop"), ("TORQUE_FILE", "torque.json"),
                           ("SWEEP_FILE", "sweep.json")):
            setattr(pose_tool, attr, base / name)
        pose_tool.STOP_REQUESTED["flag"] = False

    def tearDown(self):
        self.tmp.cleanup()

    def test_measures_all_six_joints_and_returns_to_start(self):
        hwi = SweepHwi()
        code = pose_tool.run_sweep(hwi, SimpleNamespace(mode="sweep", pose=None), sleep=lambda _: None)
        self.assertEqual(code, 0)
        self.assertNotIn("turn_off", hwi.calls)
        self.assertNotIn("turn_on", hwi.calls)
        result = json.loads(pose_tool.SWEEP_FILE.read_text())
        self.assertTrue(result["finished"])
        self.assertEqual(list(result["joints"]), pose_tool.sweep_order())
        for name, r in result["joints"].items():
            self.assertAlmostEqual(r["plus"]["limit_deg"], 20.0, delta=0.5, msg=name)
            self.assertAlmostEqual(r["minus"]["limit_deg"], -15.0, delta=0.5, msg=name)
            self.assertAlmostEqual(hwi.pos[name], 5.0, places=1, msg=name)  # 測り終えたら始めの姿勢
        self.assertEqual(json.loads(pose_tool.TORQUE_FILE.read_text())["state"], "on")

    def test_exception_holds_start_pose_and_never_cuts(self):
        hwi = SweepHwi(fail_after=30)
        code = pose_tool.run_sweep(hwi, SimpleNamespace(mode="sweep", pose=None), sleep=lambda _: None)
        self.assertEqual(code, 1)
        self.assertNotIn("turn_off", hwi.calls)
        self.assertEqual(json.loads(pose_tool.STATUS_FILE.read_text())["state"], "error")
        self.assertTrue(all(abs(v - 5.0) < 1e-6 for v in hwi.pos.values()))

    def test_stop_file_ends_early_without_cut(self):
        hwi = SweepHwi()
        pose_tool.STOP_FILE.write_text("stop")
        code = pose_tool.run_sweep(hwi, SimpleNamespace(mode="sweep", pose=None), sleep=lambda _: None)
        self.assertEqual(code, 0)
        self.assertNotIn("turn_off", hwi.calls)
        self.assertEqual(json.loads(pose_tool.STATUS_FILE.read_text())["state"], "stopped")

    def test_unreadable_start_does_not_move_or_cut(self):
        hwi = SweepHwi()
        hwi.get_present_positions = lambda: None
        code = pose_tool.run_sweep(hwi, SimpleNamespace(mode="sweep", pose=None), sleep=lambda _: None)
        self.assertEqual(code, 1)
        self.assertEqual(hwi.calls, [])

    def test_kp_option_is_used_and_bounded(self):
        self.assertEqual(pose_tool.parse_args(["sweep", "--kp", "20"]).kp, 20.0)
        for bad in ("1", "99"):
            with self.assertRaises(SystemExit):
                pose_tool.parse_args(["sweep", "--kp", bad])
        hwi = SweepHwi()
        pose_tool.run_sweep(hwi, SimpleNamespace(mode="sweep", pose=None, kp=20.0), sleep=lambda _: None)
        self.assertEqual(json.loads(pose_tool.SWEEP_FILE.read_text())["params"]["kp"], 20.0)
        self.assertIn(20.0, [kp for _, kp in hwi.kp_calls])

    def test_max_travel_option_is_used_and_bounded(self):
        self.assertEqual(pose_tool.parse_args(["sweep", "--max-travel", "70"]).max_travel, 70.0)
        for bad in ("5", "200"):
            with self.assertRaises(SystemExit):
                pose_tool.parse_args(["sweep", "--max-travel", bad])
        pose_tool.run_sweep(SweepHwi(), SimpleNamespace(mode="sweep", pose=None, max_travel=45.0), sleep=lambda _: None)
        self.assertEqual(json.loads(pose_tool.SWEEP_FILE.read_text())["params"]["max_travel"], 45.0)

    def test_joints_filter_measures_only_those(self):
        self.assertEqual(pose_tool.sweep_order(["left_knee"]), ["left_knee"])
        self.assertEqual(len(pose_tool.sweep_order()), 6)
        self.assertEqual(pose_tool.parse_args(["sweep", "--joints", "left_knee"]).joints, ["left_knee"])
        for bad in ("left_hip_yaw", "", "left_knee,nope"):
            with self.assertRaises(SystemExit):
                pose_tool.parse_args(["sweep", "--joints", bad])
        hwi = SweepHwi()
        pose_tool.run_sweep(hwi, SimpleNamespace(mode="sweep", pose=None, joints=["left_knee"]), sleep=lambda _: None)
        self.assertEqual(list(json.loads(pose_tool.SWEEP_FILE.read_text())["joints"]), ["left_knee"])
        self.assertNotIn("turn_off", hwi.calls)

    def test_sweep_needs_no_pose_arg(self):
        self.assertEqual(pose_tool.parse_args(["sweep"]).mode, "sweep")


if __name__ == "__main__":
    unittest.main()
