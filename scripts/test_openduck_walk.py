"""歩行確認（walk_tool.py / openduck_walk_api.py / analyze_walk_run.py）のテスト。実機にも SSH にも触れない。

実行: python3 -I scripts/test_openduck_walk.py
最重要: walk_tool.py がトルクを切る呼び出しを持たず、公式 run() の turn_off を無効化していること。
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

import numpy as np

SCRIPTS = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS))
TOOL_PATH = SCRIPTS / "openduck_controller" / "walk_tool.py"
spec = importlib.util.spec_from_file_location("walk_tool", TOOL_PATH)
walk_tool = importlib.util.module_from_spec(spec)
spec.loader.exec_module(walk_tool)

import analyze_walk_run  # noqa: E402
import openduck_walk_api as api  # noqa: E402

JOINTS = list(analyze_walk_run.JOINTS)
N = len(JOINTS)


class WalkToolStaticGuard(unittest.TestCase):
    def test_no_torque_cut_calls(self):
        tree = ast.parse(TOOL_PATH.read_text(encoding="utf-8"))
        names = {getattr(c.func, "attr", getattr(c.func, "id", "")) for c in ast.walk(tree) if isinstance(c, ast.Call)}
        self.assertFalse(names & {"turn_off", "disable_torque"}, "walk_tool.py にトルクを切る呼び出しがあります")
        self.assertNotIn("turn_off.py", TOOL_PATH.read_text(encoding="utf-8").replace("turn_off.py のような", ""))


class FakeHwi:
    def __init__(self):
        self.joints = {n: i for i, n in enumerate(JOINTS)}
        self.init_pos = {n: 0.0 for n in JOINTS}
        self.sent: list[dict] = []
        self.cut = 0
        self.io = SimpleNamespace(disable_torque=self._cut)

    def _cut(self, *a):
        self.cut += 1

    def turn_off(self):
        self.cut += 1

    def set_position_all(self, positions):
        self.sent.append(positions)


class FakeWalk:
    def __init__(self):
        self.hwi = FakeHwi()
        self.policy = SimpleNamespace(infer=lambda obs: np.ones(N) * 0.1)
        self.imu = SimpleNamespace(is_healthy=lambda: True)
        self.imu_holding = False
        self.last_commands = [0.0] * 7
        self.obs = np.concatenate([np.zeros(3), [0.0, 0.0, 9.8], np.zeros(7), np.zeros(N), np.zeros(10)])

    def get_obs(self):
        return self.obs


class WalkToolMonitor(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.log = walk_tool.RunLog(Path(self.tmp.name) / "run")
        self.walk = FakeWalk()
        args = SimpleNamespace(run_id="20261130-150000", action_scale=0.25, kp=30)
        self.mon = walk_tool.Monitor(JOINTS, np.zeros(N), self.log, args)
        walk_tool.install(self.walk, self.mon)

    def tearDown(self):
        self.tmp.cleanup()

    def cycle(self):
        self.walk.get_obs()
        self.walk.policy.infer(self.walk.obs)
        self.walk.hwi.set_position_all({n: 0.01 for n in JOINTS})

    def test_official_turn_off_is_suppressed(self):
        self.walk.hwi.turn_off()
        self.walk.hwi.io.disable_torque([1, 2])
        self.assertEqual(self.walk.hwi.cut, 0)
        kinds = [json.loads(l)["kind"] for l in (self.log.dir / "events.jsonl").read_text().splitlines()]
        self.assertEqual(kinds.count("torque_cut_suppressed"), 2)

    def test_targets_are_forwarded_and_logged(self):
        self.cycle()
        self.assertEqual(len(self.walk.hwi.sent), 1)
        self.assertEqual(len(self.log.rows["t"]), 1)
        self.assertIsNotNone(self.mon.ref_acc)

    def test_nonfinite_target_is_replaced_not_sent(self):
        self.walk.get_obs()
        self.walk.hwi.set_position_all({n: float("nan") for n in JOINTS})
        self.assertTrue(np.all(np.isfinite(list(self.walk.hwi.sent[0].values()))))

    def test_input_change_and_tilt_warning_are_logged_without_stopping(self):
        self.cycle()
        self.walk.last_commands = [0.3, 0, 0, 0, 0, 0, 0]
        self.walk.obs = self.walk.obs.copy()
        self.walk.obs[3:6] = [9.8, 0.0, 0.0]  # 基準から 90° 傾く
        self.cycle()
        kinds = [json.loads(l)["kind"] for l in (self.log.dir / "events.jsonl").read_text().splitlines()]
        self.assertIn("input", kinds)
        self.assertIn("warn_tilt", kinds)
        self.assertEqual(self.walk.hwi.cut, 0)
        self.assertGreater(self.mon.status()["tilt_deg"], 80)

    def test_status_shape(self):
        self.cycle()
        st = self.mon.status()
        self.assertEqual(set(st["joints"]), set(JOINTS))
        self.assertIn("p50", st["loop_ms"])

    def test_log_roundtrip_and_analysis(self):
        for _ in range(60):
            self.cycle()
        self.log.flush()
        self.log.event("probe", note="x")
        report = analyze_walk_run.report(self.log.dir)
        self.assertIn("60 周期", report)
        self.assertIn("left_hip_pitch", report)
        self.assertIn("probe", report)


def fake_ssh(stdout="", returncode=0, log=None):
    def ssh(cmd, stdin=None, timeout=20):
        if log is not None:
            log.append(cmd)
        return subprocess.CompletedProcess([], returncode, stdout, "")
    return ssh


def status_text(running=False, pose=False, svc="inactive", pad="active"):
    return (f"{'__RUNNING__' if running else '__IDLE__'}\n{'__POSE__RUNNING' if pose else '__POSE__IDLE'}\n"
            f"__WALKSVC__{svc}\n__PADSVC__{pad}\n__TORQUE__\n{{\"state\":\"on\"}}\n__STATUS__\n{{\"state\":\"running\"}}\n"
            "__EVENTS__\n{\"t\":1.0,\"kind\":\"start\"}\n")


class WalkApi(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.base = self.tmp.name

    def tearDown(self):
        self.tmp.cleanup()

    def start(self, text, hang=False, data=None):
        return api.start(data if data is not None else {"supported": True}, self.base, lambda: None, lambda: hang, ssh=fake_ssh(text))

    def test_parse_status(self):
        res = api.parse_status_output(status_text(running=True, pose=True, svc="active", pad="inactive"))
        self.assertTrue(res["running"] and res["pose_running"])
        self.assertEqual((res["walk_service"], res["gamepad_service"]), ("active", "inactive"))
        self.assertEqual(res["torque"]["state"], "on")
        self.assertEqual(res["events"][0]["kind"], "start")

    def test_model_choice_is_whitelisted(self):
        ok = api.validate_start({"supported": True, "model": "BEST_WALK_ONNX.onnx"})
        self.assertEqual(ok["model"], "BEST_WALK_ONNX.onnx")
        for bad in ("../../etc/passwd", "/tmp/x.onnx", "BEST_WALK_ONNX_3.onnx", 1):
            with self.assertRaises(ValueError):
                api.validate_start({"supported": True, "model": bad})

    def test_validate_start(self):
        self.assertEqual(api.validate_start({"supported": True}), {"action_scale": 0.25, "kp": 30})
        for bad in ({}, {"supported": False}, {"supported": True, "action_scale": 0.9},
                    {"supported": True, "kp": 99}, {"supported": True, "action_scale": True}):
            with self.assertRaises(ValueError):
                api.validate_start(bad)

    def test_start_refusals(self):
        self.assertEqual(self.start(status_text(running=True))[1], 409)
        self.assertEqual(self.start(status_text(pose=True))[1], 409)
        self.assertEqual(self.start(status_text(svc="active"))[1], 409)
        self.assertEqual(self.start(status_text(pad="inactive"))[1], 409)
        self.assertEqual(self.start(status_text(), hang=True)[1], 409)
        self.assertEqual(self.start(status_text(), data={})[1], 400)

    def test_start_launches_and_logs_human_event(self):
        log: list[str] = []
        body, code = api.start({"supported": True, "action_scale": 0.2}, self.base, lambda: None, lambda: False,
                               ssh=fake_ssh(status_text(), log=log))
        self.assertEqual(code, 200)
        self.assertTrue(any("walk_tool.py --run-id" in c and "--action-scale 0.2" in c for c in log))
        events = (Path(self.base) / "walk-records" / "human-events.jsonl").read_text().splitlines()
        self.assertEqual(json.loads(events[0])["kind"], "start")

    def test_stop_never_cuts_torque(self):
        for word in ("turn_off", "torque_off", "disable"):
            self.assertNotIn(word, api.STOP_CMD)
        res = api.stop(self.base, ssh=fake_ssh("__STOPPED__\n"))
        self.assertEqual(res, {"ok": True, "stopped": True, "torque_changed": False})

    def test_input_source_validation(self):
        self.assertEqual(api.set_input("bogus", self.base)[1], 400)
        original = api.controller_detected
        api.controller_detected = lambda: False
        try:
            self.assertEqual(api.set_input("controller", self.base)[1], 409)
        finally:
            api.controller_detected = original

    def test_pad_requires_screen_source(self):
        api._input["source"] = "none"
        self.assertEqual(api.pad({"lx": 0, "ly": 0, "rx": 0})[1], 409)
        api._input["source"] = "controller"
        self.assertEqual(api.pad({"lx": 0, "ly": 0, "rx": 0})[1], 409)
        api._input["source"] = "none"

    def test_record_roundtrip_and_limits(self):
        rec = {"steps": {"s2": {"verdict": "pass", "note": "立てた"}}, "runs": ["20261130-150000"]}
        self.assertEqual(api.save_record(self.base, rec), {"ok": True})
        self.assertEqual(api.load_record(self.base), rec)
        with self.assertRaises(ValueError):
            api.save_record(self.base, "x")
        with self.assertRaises(ValueError):
            api.save_record(self.base, {"big": "x" * (api.RECORD_MAX_BYTES + 1)})

    def test_poweroff_needs_confirm_and_idle(self):
        log: list[str] = []
        self.assertEqual(api.pi_poweroff({}, self.base, ssh=fake_ssh(status_text(), log=log))[1], 400)
        self.assertEqual(api.pi_poweroff({"confirm": True}, self.base, ssh=fake_ssh(status_text(running=True)))[1], 409)
        self.assertEqual(api.pi_poweroff({"confirm": True}, self.base, ssh=fake_ssh(status_text(pose=True)))[1], 409)
        self.assertFalse(any("poweroff" in c for c in log))
        body, code = api.pi_poweroff({"confirm": True}, self.base, ssh=fake_ssh(status_text(), log=log))
        self.assertEqual((code, body["torque_changed"]), (200, False))
        self.assertTrue(any(c == "sudo -n systemctl poweroff" for c in log))

    def test_fetch_rejects_bad_run_id(self):
        for bad in ("", "../etc", "20261130-15000", "x; rm"):
            self.assertEqual(api.fetch_run(bad, self.base)[1], 400)


if __name__ == "__main__":
    unittest.main()
