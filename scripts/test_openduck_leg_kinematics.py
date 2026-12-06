"""脚の順運動学・符号の当てはめ（leg_kinematics.py）のテスト。実機にも SSH にも触れない。

実行: python3 -I -m unittest scripts/test_openduck_leg_kinematics.py  （リポジトリ直下から）
"""

from __future__ import annotations

import importlib.util
import sys
import unittest
from pathlib import Path

PATH = Path(__file__).resolve().parent / "openduck_controller" / "leg_kinematics.py"
spec = importlib.util.spec_from_file_location("leg_kinematics", PATH)
lk = importlib.util.module_from_spec(spec)
sys.modules["leg_kinematics"] = lk  # dataclass が自分のモジュールを引くため
spec.loader.exec_module(lk)


class ForwardKinematicsTest(unittest.TestCase):
    def test_zero_pose_is_flat_and_symmetric(self):
        left, right = lk.foot_pose("left", {}), lk.foot_pose("right", {})
        self.assertAlmostEqual(left.tilt_deg, 0.0, places=3)
        self.assertAlmostEqual(right.tilt_deg, 0.0, places=3)
        self.assertAlmostEqual(left.x, right.x, places=3)
        self.assertAlmostEqual(left.z, right.z, places=3)

    def test_official_init_is_nearly_symmetric(self):
        left = lk.pose_from_raw("left", lk.OFFICIAL_INIT_DEG["left"], (1, 1, 1))
        right = lk.pose_from_raw("right", lk.OFFICIAL_INIT_DEG["right"], (1, 1, 1))
        self.assertLess(abs(left.tilt_deg), lk.PARALLEL_TOL_DEG)
        self.assertLess(abs(right.tilt_deg), lk.PARALLEL_TOL_DEG)
        self.assertAlmostEqual(left.x, right.x, delta=0.005)
        self.assertAlmostEqual(left.z, right.z, delta=0.005)


class SignFitTest(unittest.TestCase):
    def test_unique_signs_are_right_knee_and_ankle_only(self):
        found = lk.consistent_signs()
        self.assertEqual(found["left"], [(1, 1, 1)])
        self.assertEqual(found["right"], [(1, -1, -1)])

    def test_hip_stop_evidence_rejects_flipped_hip(self):
        for leg in ("left", "right"):
            self.assertTrue(lk.hip_stop_is_back(leg, 1))
            self.assertFalse(lk.hip_stop_is_back(leg, -1))

    def test_one_observation_alone_is_not_enough(self):
        only_a = lk.consistent_signs(lk.OBSERVATIONS[:1])
        self.assertGreater(len(only_a["left"]) + len(only_a["right"]), 2)


class MirrorReportTest(unittest.TestCase):
    @staticmethod
    def joint(lo, hi):
        mk = lambda v: {"limit_deg": v, "reason": "stall"} if v is not None else {"limit_deg": None, "reason": "max_travel"}  # noqa: E731
        return {"minus": mk(lo), "plus": mk(hi)}

    def test_symmetric_legs_have_zero_difference(self):
        joints = {"left_hip_pitch": self.joint(None, 12.3), "right_hip_pitch": self.joint(-12.3, None),
                  "left_knee": self.joint(-1.0, None), "right_knee": self.joint(-1.0, None)}
        report = lk.mirror_report(joints)
        self.assertEqual(report["hip_pitch"], {"minus": 0.0, "plus": None})  # 後ろ側の端は鏡像で一致。前側は端なしで比べられない
        joints["right_hip_pitch"] = self.joint(-12.3, 40.0)
        joints["left_hip_pitch"] = self.joint(-40.0, 12.3)
        self.assertEqual(lk.mirror_report(joints)["hip_pitch"], {"minus": 0.0, "plus": 0.0})
        self.assertEqual(report["knee"]["minus"], 0.0)

    def test_zero_offset_shows_as_difference(self):
        joints = {"left_hip_pitch": self.joint(-40.0, 9.0), "right_hip_pitch": self.joint(-13.5, 40.0)}
        self.assertEqual(lk.mirror_report(joints)["hip_pitch"]["minus"], -4.5)


class KneeOffsetTest(unittest.TestCase):
    def test_offset_aligns_left_stop_with_right_stop(self):
        mk = lambda v: {"limit_deg": v, "reason": "stall"}  # noqa: E731
        joints = {"left_knee": {"minus": mk(-30.0), "plus": {"reason": "max_travel"}},
                  "right_knee": {"minus": mk(-1.8), "plus": {"reason": "max_travel"}}}
        offset = lk.propose_knee_offset_deg(joints)
        self.assertEqual(offset, -28.2)
        self.assertAlmostEqual(-30.0 - offset, -1.8)  # 読み戻し角 = raw - offset

    def test_none_when_a_stop_is_missing(self):
        free = {"minus": {"reason": "max_travel"}, "plus": {"reason": "max_travel"}}
        self.assertIsNone(lk.propose_knee_offset_deg({"left_knee": free, "right_knee": free}))
        self.assertIsNone(lk.propose_knee_offset_deg({}))


if __name__ == "__main__":
    unittest.main()
