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
    RAW_LEVEL = [-0.55, -0.49, -9.74]  # 実機のストリームの水平時の生値（並べ替え前）

    def fake_stream(self, accs, ok=True):
        """呼ばれるたびに次のサンプルを返す、ImuStreamManager.get_latest の代わり。最後は同じ値を返し続ける。"""
        state = {"i": 0}

        def get_latest():
            i = min(state["i"], len(accs) - 1)
            state["i"] += 1
            if not ok:
                return {"ok": False, "ready": False, "error": "ssh: 接続できません"}
            return {"ok": True, "ready": True, "sample": {"t": float(i), "accel": list(accs[i])}}

        return get_latest

    def fake_clock(self):
        now = {"t": 0.0}
        return {"clock": lambda: now["t"], "sleep": lambda dt: now.__setitem__("t", now["t"] + dt)}

    def config_pi(self, upside_down=True):
        calls = []

        def run_pi(script, args=None, timeout=0):
            calls.append(script)
            return {"ok": True, "imu_upside_down": upside_down}

        return run_pi, calls

    def noisy(self, base, n=50, sd=0.02, seed=0):
        rng = np.random.default_rng(seed)
        return [list(np.asarray(base) + rng.normal(scale=sd, size=3)) for _ in range(n)]

    def test_raw_to_obs_matches_raw_imu_remap(self):
        np.testing.assert_allclose(api.raw_to_obs(self.RAW_LEVEL, True), LEVEL_RUN)
        self.assertEqual(api.raw_to_obs([1, 2, 3], False), [-2.0, 1.0, 3.0])

    def test_measure_uses_stream_and_remaps(self):
        run_pi, calls = self.config_pi(True)
        body, status = api.measure(self.fake_stream(self.noisy(self.RAW_LEVEL)), run_pi, **self.fake_clock())
        self.assertEqual(status, 200, body)
        self.assertEqual(calls, [api.CONFIG_REMOTE_SCRIPT])  # Pi では設定を読むだけ（I2C は開かない）
        self.assertEqual(body["samples"], 50)
        np.testing.assert_allclose(body["level_acc"], LEVEL_RUN, atol=0.02)
        np.testing.assert_allclose(body["raw_mean"], self.RAW_LEVEL, atol=0.02)
        self.assertAlmostEqual(body["tilt_deg"], 4.3, delta=0.2)
        self.assertLess(max(body["std"]), api.MEASURE_MAX_STD)
        np.testing.assert_allclose(body["corrected_acc"][:2], [0, 0], atol=1e-3)
        self.assertGreater(body["corrected_acc"][2], 9.0)

    def test_measure_counts_only_new_samples(self):
        # 同じ t のサンプルは 1 回と数える（ストリームの更新より速く見に行っても水増ししない）
        accs = self.noisy(self.RAW_LEVEL, n=10)
        run_pi, _ = self.config_pi(True)
        body, status = api.measure(self.fake_stream(accs), run_pi, **self.fake_clock())
        self.assertEqual(status, 502)
        self.assertIn("10/50", body["error"])

    def test_measure_skips_zero_samples(self):
        accs = [[0.0, 0.0, 0.0]] * 5 + self.noisy(self.RAW_LEVEL)
        run_pi, _ = self.config_pi(True)
        body, status = api.measure(self.fake_stream(accs), run_pi, **self.fake_clock())
        self.assertEqual(status, 200, body)

    def test_measure_rejects_shaking(self):
        run_pi, _ = self.config_pi(True)
        body, status = api.measure(self.fake_stream(self.noisy(self.RAW_LEVEL, sd=0.6)), run_pi, **self.fake_clock())
        self.assertEqual(status, 409)
        self.assertIn("揺れて", body["error"])

    def test_measure_rejects_negative_z_after_remap(self):
        # 並べ替えの前提が違う（例: imu_upside_down の設定が逆）と補正後の z が負になり、保存できる値にならない
        run_pi, _ = self.config_pi(False)
        body, status = api.measure(self.fake_stream(self.noisy(self.RAW_LEVEL)), run_pi, **self.fake_clock())
        self.assertEqual(status, 409, body)

    def test_measure_rejects_shaking_or_tilted(self):
        shaky = {"ok": True, "level_acc": LEVEL_RUN, "std": [0.5, 0.0, 0.0], "samples": 50}
        self.assertEqual(api.evaluate_measurement(shaky)[1], 409)
        tilt = {"ok": True, "level_acc": list(tilted(25, 0)), "std": [0, 0, 0], "samples": 50}
        self.assertEqual(api.evaluate_measurement(tilt)[1], 409)

    def test_measure_passes_errors(self):
        body, status = api.measure(self.fake_stream([self.RAW_LEVEL]),
                                   lambda *a, **k: {"ok": False, "error": "ssh 失敗"}, **self.fake_clock())
        self.assertEqual(status, 502)
        self.assertFalse(body["ok"])
        run_pi, _ = self.config_pi(True)
        body, status = api.measure(self.fake_stream([self.RAW_LEVEL], ok=False), run_pi, **self.fake_clock())
        self.assertEqual(status, 502)
        self.assertIn("ssh: 接続できません", body["error"])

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

    def test_remote_scripts_compile(self):
        for src in (api.CONFIG_REMOTE_SCRIPT, api.SAVE_REMOTE_SCRIPT):
            compile(src, "<remote>", "exec")


if __name__ == "__main__":
    unittest.main()
