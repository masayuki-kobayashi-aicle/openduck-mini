"""IMU の取り付け角補正（walk_tool.py / openduck_imu_mount_api.py）のテスト。実機にも SSH にも触れない。

実行: python3 -m pytest -q scripts/test_openduck_imu_mount.py
"""

from __future__ import annotations

import base64
import json
import os
import subprocess
import sys
import tempfile
import unittest
from datetime import datetime
from pathlib import Path
from types import SimpleNamespace

import numpy as np

SCRIPTS = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPTS))

import openduck_imu_mount_api as api  # noqa: E402

walk_tool = api.walk_tool
G = 9.81
# 実機 run 20261215-204014 の水平時の値（チップの生値 [-0.55,-0.49,-9.74] を imu_upside_down=true で並べ替えたもの）
LEVEL_RUN = [0.49, 0.55, 9.74]


def tilted(roll_deg: float, pitch_deg: float, g: float = G) -> np.ndarray:
    """水平な [0,0,g] を、ロール・ピッチだけ傾いた IMU から見た加速度。"""
    r, p = np.radians(roll_deg), np.radians(pitch_deg)
    rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    return (rx @ ry).T @ np.array([0.0, 0.0, g])


class LevelRotation(unittest.TestCase):
    def test_level_acc_becomes_vertical(self):
        for v in (LEVEL_RUN, tilted(3.0, -2.0), tilted(-4.3, 1.0, 9.7), tilted(0.0, 9.5)):
            rot = walk_tool.level_rotation(v)
            out = rot @ np.asarray(v, dtype=float)
            np.testing.assert_allclose(out, [0.0, 0.0, np.linalg.norm(v)], atol=1e-9)

    def test_rotation_is_proper(self):
        rot = walk_tool.level_rotation(LEVEL_RUN)
        np.testing.assert_allclose(rot @ rot.T, np.eye(3), atol=1e-12)
        self.assertAlmostEqual(float(np.linalg.det(rot)), 1.0, places=12)

    def test_already_level_is_identity(self):
        np.testing.assert_allclose(walk_tool.level_rotation([0.0, 0.0, G]), np.eye(3), atol=1e-12)

    def test_rejects_bad_values(self):
        bad = ([0, 0, -G], tilted(20.0, 0.0), [0, 0, 5.0], [0, 0, 15.0], [0, 0], [np.nan, 0, G], "abc")
        for v in bad:
            with self.assertRaises(ValueError, msg=repr(v)):
                walk_tool.level_rotation(v)


class LoadAndApply(unittest.TestCase):
    def obs(self) -> np.ndarray:
        rng = np.random.default_rng(0)
        o = rng.normal(size=60)
        o[3:6] = LEVEL_RUN
        return o

    def test_no_key_means_no_correction(self):
        self.assertIsNone(walk_tool.load_mount_rotation({"imu_upside_down": True}))
        self.assertIsNone(walk_tool.load_mount_rotation({walk_tool.MOUNT_KEY: None}))
        o = self.obs()
        out = walk_tool.apply_mount(o, None)
        self.assertIs(out, o)
        np.testing.assert_array_equal(out, self.obs())

    def test_missing_file_means_no_correction(self):
        self.assertIsNone(walk_tool.read_mount_rotation(Path(tempfile.mkdtemp()) / "none.json"))

    def test_broken_key_fails_fast(self):
        for entry in ({"x": 1}, [1, 2, 3], {"level_acc": [0, 0, -G]}):
            with self.assertRaises(ValueError):
                walk_tool.load_mount_rotation({walk_tool.MOUNT_KEY: entry})

    def test_apply_rotates_only_gyro_and_acc(self):
        rot = walk_tool.load_mount_rotation({walk_tool.MOUNT_KEY: {"level_acc": LEVEL_RUN}})
        o = self.obs()
        before = o.copy()
        out = walk_tool.apply_mount(o, rot)
        np.testing.assert_array_equal(o, before)  # 元の obs は変えない
        np.testing.assert_allclose(out[3:6], [0, 0, np.linalg.norm(LEVEL_RUN)], atol=1e-9)
        np.testing.assert_allclose(out[0:3], rot @ before[0:3])
        np.testing.assert_array_equal(out[6:], before[6:])

    def test_install_feeds_corrected_obs_to_policy(self):
        o = self.obs()
        seen = {}

        def infer(x):
            seen["obs"] = x
            return np.zeros(14)

        walk = SimpleNamespace(get_obs=lambda: o.copy(), policy=SimpleNamespace(infer=infer),
                               hwi=SimpleNamespace(set_position_all=lambda _p: None, turn_off=lambda: None))
        mon = SimpleNamespace(joints=[f"j{i}" for i in range(14)], init=np.zeros(14), last_obs=None)
        rot = walk_tool.level_rotation(LEVEL_RUN)
        walk_tool.install(walk, mon, rot)
        walk.policy.infer(walk.get_obs())
        np.testing.assert_allclose(seen["obs"][3:6], [0, 0, np.linalg.norm(LEVEL_RUN)], atol=1e-9)
        np.testing.assert_array_equal(mon.last_obs, seen["obs"])

    def test_install_without_mount_is_unchanged(self):
        o = self.obs()
        walk = SimpleNamespace(get_obs=lambda: o, policy=SimpleNamespace(infer=lambda x: np.zeros(14)),
                               hwi=SimpleNamespace(set_position_all=lambda _p: None, turn_off=lambda: None))
        mon = SimpleNamespace(joints=[f"j{i}" for i in range(14)], init=np.zeros(14), last_obs=None)
        walk_tool.install(walk, mon)
        self.assertIs(walk.get_obs(), o)


class Api(unittest.TestCase):
    def test_measure_returns_candidate_without_saving(self):
        calls = []

        def run_pi(script, args=None, timeout=0):
            calls.append(script)
            return {"ok": True, "level_acc": LEVEL_RUN, "std": [0.02, 0.03, 0.02], "samples": 50,
                    "imu_upside_down": True, "chip_remap": "runtime"}

        body, status = api.measure(run_pi)
        self.assertEqual(status, 200, body)
        self.assertEqual(calls, [api.MEASURE_REMOTE_SCRIPT])
        self.assertAlmostEqual(body["tilt_deg"], 4.3, delta=0.1)
        np.testing.assert_allclose(body["corrected_acc"], [0, 0, round(np.linalg.norm(LEVEL_RUN), 4)], atol=1e-3)

    def test_measure_rejects_shaking_or_tilted(self):
        shaky = {"ok": True, "level_acc": LEVEL_RUN, "std": [0.5, 0.0, 0.0], "samples": 50}
        self.assertEqual(api.evaluate_measurement(shaky)[1], 409)
        tilt = {"ok": True, "level_acc": list(tilted(25, 0)), "std": [0, 0, 0], "samples": 50}
        self.assertEqual(api.evaluate_measurement(tilt)[1], 409)

    def test_measure_passes_pi_error(self):
        body, status = api.measure(lambda *a, **k: {"ok": False, "error": "実行中のため測りません"})
        self.assertEqual(status, 502)
        self.assertFalse(body["ok"])

    def test_save_requires_confirm(self):
        def never(*_a, **_k):
            raise AssertionError("確認なしで Pi に書いてはいけない")

        for data in ({"level_acc": LEVEL_RUN}, {"level_acc": LEVEL_RUN, "confirm": "yes"}):
            self.assertEqual(api.save(data, never)[1], 400)
        self.assertEqual(api.clear({}, never)[1], 400)
        self.assertEqual(api.save({"level_acc": [0, 0, -G], "confirm": True}, never)[1], 400)

    def test_save_sends_entry_safe_for_shell(self):
        sent = {}

        def run_pi(script, args=None, timeout=0):
            sent["args"] = args
            return {"ok": True}

        body, status = api.save({"level_acc": LEVEL_RUN, "confirm": True}, run_pi)
        self.assertEqual(status, 200)
        key, arg = sent["args"]
        self.assertEqual(key, walk_tool.MOUNT_KEY)
        self.assertRegex(arg, r"^[A-Za-z0-9_\-=]+$")
        entry = json.loads(base64.urlsafe_b64decode(arg))
        self.assertEqual(entry["level_acc"], LEVEL_RUN)
        self.assertIsNotNone(walk_tool.load_mount_rotation({key: entry}))  # Pi 側でそのまま読める

    def test_build_entry(self):
        entry = api.build_entry({"level_acc": LEVEL_RUN, "confirm": True}, now=lambda: datetime(2026, 12, 15, 21))
        self.assertEqual(entry["saved_at"], "2026-12-15 21:00:00")
        self.assertEqual(set(entry), {"level_acc", "tilt_deg", "roll_deg", "pitch_deg", "saved_at"})

    def run_save_script(self, home: Path, value) -> dict:
        proc = subprocess.run([sys.executable, "-I", "-", walk_tool.MOUNT_KEY, api.encode_arg(value)],
                              input=api.SAVE_REMOTE_SCRIPT, capture_output=True, text=True, check=True,
                              env={**os.environ, "HOME": str(home)})
        return json.loads(proc.stdout)

    def test_save_script_keeps_other_keys_and_backs_up(self):
        home = Path(tempfile.mkdtemp())
        cfg = home / "duck_config.json"
        cfg.write_text(json.dumps({"imu_upside_down": True, "joints_offsets": {"left_knee": 0.1}}), encoding="utf-8")
        entry = api.build_entry({"level_acc": LEVEL_RUN, "confirm": True})
        res = self.run_save_script(home, entry)
        self.assertTrue(res["ok"], res)
        saved = json.loads(cfg.read_text(encoding="utf-8"))
        self.assertEqual(saved[walk_tool.MOUNT_KEY], entry)
        self.assertEqual(saved["joints_offsets"], {"left_knee": 0.1})
        self.assertTrue(Path(res["backup_path"]).exists())
        self.assertIsNotNone(walk_tool.read_mount_rotation(cfg))
        self.run_save_script(home, None)
        self.assertNotIn(walk_tool.MOUNT_KEY, json.loads(cfg.read_text(encoding="utf-8")))
        self.assertIsNone(walk_tool.read_mount_rotation(cfg))

    def test_save_script_needs_existing_config(self):
        self.assertFalse(self.run_save_script(Path(tempfile.mkdtemp()), {"level_acc": LEVEL_RUN})["ok"])

    STUB_BNO = """
AXIS_REMAP_X, AXIS_REMAP_Y, AXIS_REMAP_Z = 0, 1, 2
AXIS_REMAP_POSITIVE, AXIS_REMAP_NEGATIVE = 0, 1
import json, os
class BNO055_I2C:
    axis_remap = tuple(json.loads(os.environ["STUB_REMAP"]))
    acceleration = tuple(json.loads(os.environ["STUB_ACC"]))

    def _read_register(self, register):
        return json.loads(os.environ.get("STUB_REGS", "{}")).get(str(register), 0)
"""

    def run_measure_script(self, home: Path, chip_remap, chip_acc) -> dict:
        stubs = home / "stubs"
        (stubs / "adafruit_bus_device").mkdir(parents=True, exist_ok=True)
        (stubs / "adafruit_bno055.py").write_text(self.STUB_BNO, encoding="utf-8")
        (stubs / "board.py").write_text("SCL = SDA = None\n", encoding="utf-8")
        (stubs / "busio.py").write_text("def I2C(*_a):\n    return None\n", encoding="utf-8")
        (stubs / "adafruit_bus_device" / "__init__.py").write_text("", encoding="utf-8")
        (stubs / "adafruit_bus_device" / "i2c_device.py").write_text("def I2CDevice(*_a):\n    return None\n",
                                                                    encoding="utf-8")
        env = {**os.environ, "HOME": str(home), "PYTHONPATH": str(stubs),
               "STUB_REMAP": json.dumps(chip_remap), "STUB_ACC": json.dumps(chip_acc)}
        proc = subprocess.run([sys.executable, "-", "5", "0"], input=api.MEASURE_REMOTE_SCRIPT,
                              capture_output=True, text=True, check=True, env=env)
        return json.loads(proc.stdout)

    def test_measure_script_maps_chip_values_to_obs_frame(self):
        home = Path(tempfile.mkdtemp())
        (home / "duck_config.json").write_text(json.dumps({"imu_upside_down": True}), encoding="utf-8")
        raw = [-0.55, -0.49, -9.74]  # 実機の水平時のチップ生値
        res = self.run_measure_script(home, [0, 1, 2, 0, 0, 0], raw)  # チップは初期の割り当て
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["chip_remap"], "default")
        np.testing.assert_allclose(res["level_acc"], LEVEL_RUN)
        res = self.run_measure_script(home, [1, 0, 2, 1, 1, 1], LEVEL_RUN)  # raw_imu.py の割り当て済み
        self.assertEqual(res["chip_remap"], "runtime")
        np.testing.assert_allclose(res["level_acc"], LEVEL_RUN)
        self.assertFalse(self.run_measure_script(home, [2, 1, 0, 0, 0, 0], raw)["ok"])

    def test_measure_script_treats_unreadable_remap_as_default(self):
        # 実機で観測: OPR_MODE・AXIS_MAP_CONFIG・AXIS_MAP_SIGN がすべて 0 と読め、axis_remap が (0,0,0,0,0,0)。
        # ストリームは並べ替え前の生値 [-0.55,-0.49,-9.74] を出していた → 初期値と同じソフトの並べ替えをする
        home = Path(tempfile.mkdtemp())
        (home / "duck_config.json").write_text(json.dumps({"imu_upside_down": True}), encoding="utf-8")
        res = self.run_measure_script(home, [0, 0, 0, 0, 0, 0], [-0.55, -0.49, -9.74])
        self.assertTrue(res["ok"], res)
        self.assertEqual(res["chip_remap"], "unreadable")
        self.assertEqual(res["chip_map"], [0, 0, 0, 0, 0, 0])
        self.assertEqual(res["registers"], {"0x07": 0, "0x3d": 0, "0x41": 0, "0x42": 0})
        np.testing.assert_allclose(res["level_acc"], LEVEL_RUN)
        body, status = api.evaluate_measurement({**res, "std": [0.02, 0.02, 0.02]})
        self.assertEqual(status, 200, body)
        self.assertEqual(body["chip_remap"], "unreadable")
        np.testing.assert_allclose(body["corrected_acc"], [0, 0, round(np.linalg.norm(LEVEL_RUN), 4)], atol=1e-3)
        # 同じ並べ替えでも、実は並べ替え済みの値（z>0）だった場合は z が負になり、保存できる値にならない
        wrong = self.run_measure_script(home, [0, 0, 0, 0, 0, 0], LEVEL_RUN)
        self.assertEqual(api.evaluate_measurement({**wrong, "std": [0, 0, 0]})[1], 409)

    def test_measure_script_refuses_while_walking(self):
        home = Path(tempfile.mkdtemp())
        (home / "walk_tool.pid").write_text(str(os.getpid()), encoding="utf-8")
        res = self.run_measure_script(home, [0, 1, 2, 0, 0, 0], [0, 0, -G])
        self.assertFalse(res["ok"])
        self.assertIn("walk_tool.pid", res["error"])

    def test_remote_scripts_compile(self):
        for src in (api.MEASURE_REMOTE_SCRIPT, api.SAVE_REMOTE_SCRIPT):
            compile(src, "<remote>", "exec")


if __name__ == "__main__":
    unittest.main()
