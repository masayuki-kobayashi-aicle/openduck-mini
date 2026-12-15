"""台車シミュレーション（scripts/openduck_sim）のテスト。実機にも SSH にも触れない（MuJoCo の中だけ）。

実行: python3 -m pytest -q scripts/test_openduck_sim.py  （mujoco が要る: pip install -r requirements-dev.txt）
"""

from __future__ import annotations

import json
import math
import sys
import unittest
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

try:
    import mujoco  # noqa: F401

    HAVE_MUJOCO = True
except ImportError:  # mujoco が無い環境では、純計算のテストだけ走らせる
    HAVE_MUJOCO = False

from openduck_sim import servo  # noqa: E402

if HAVE_MUJOCO:
    from openduck_sim import desk, model, scenarios


class ServoTest(unittest.TestCase):
    def test_kgcm_conversion(self):
        self.assertAlmostEqual(servo.CANDIDATES[0].stall_nm, 19 * 0.0980665, places=6)

    def test_torque_limits_follow_line(self):
        s = servo.CANDIDATES[1]
        lo, hi = s.torque_limits(0.0)
        self.assertAlmostEqual(hi, s.stall_nm)
        self.assertAlmostEqual(lo, -s.stall_nm)
        _, hi0 = s.torque_limits(s.noload_rad_s)
        self.assertAlmostEqual(hi0, 0.0, places=9)  # 無負荷回転数では、押すトルクがない
        lo2, _ = s.torque_limits(s.noload_rad_s)
        self.assertAlmostEqual(lo2, -s.stall_nm)  # 逆向きの制動は、停動トルクで頭打ち

    def test_current_proportional_to_torque(self):
        s = servo.CANDIDATES[2]
        self.assertAlmostEqual(s.current(s.stall_nm), s.stall_current_a)
        self.assertAlmostEqual(s.current(s.stall_nm / 2), s.stall_current_a / 2)

    def test_armature_scales_with_gear_squared(self):
        a, b = servo.CANDIDATES[0], servo.CANDIDATES[2]
        self.assertAlmostEqual(b.armature / a.armature, (147 / 345) ** 2)

    def test_candidates_mark_assumptions(self):
        # 回転数は仮定値。docstring で、仮定であることを明記している
        self.assertIn("仮定", servo.__doc__)
        self.assertEqual([s.gear for s in servo.CANDIDATES], [345, 191, 147])


@unittest.skipUnless(HAVE_MUJOCO, "mujoco がない")
class DeskGeometryTest(unittest.TestCase):
    def test_hull_and_ray(self):
        sq = desk.hull([(0, 0), (1, 0), (1, 1), (0, 1), (0.5, 0.5)])
        self.assertEqual(len(sq), 4)
        self.assertAlmostEqual(desk.ray_distance(sq, (0.25, 0.5), (1, 0)), 0.75)
        self.assertAlmostEqual(desk.ray_distance(sq, (0.25, 0.5), (-1, 0)), 0.25)
        self.assertAlmostEqual(desk.edge_distance(sq, (0.25, 0.5)), 0.25)

    def test_inradius_of_triangle(self):
        tri = [(0, 0), (4, 0), (0, 3)]  # 3-4-5 の直角三角形: r = (3+4-5)/2 = 1
        self.assertAlmostEqual(desk.inradius(tri), 1.0, places=1)


@unittest.skipUnless(HAVE_MUJOCO, "mujoco がない")
class DuckDataTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.duck = model.load_duck()

    def test_masses_match_upstream_notes(self):
        # 上流 robot.xml: 機体 約 2.06kg、脚 約 830g、胴体 約 700g、頭 約 350g（docs の記録）
        self.assertAlmostEqual(self.duck.mass, 2.0615, places=3)
        self.assertAlmostEqual(self.duck.group_mass["legs"], 0.827, places=3)
        trunk = [b for b in self.duck.bodies if b["mass"] > 0.69][0]
        self.assertAlmostEqual(trunk["mass"], 0.6985, places=3)

    def test_legs_extended_backward_and_horizontal(self):
        pose = self.duck.pose
        self.assertAlmostEqual(pose["left_hip_pitch"], -1.22173, places=4)  # 可動域の端
        self.assertAlmostEqual(pose["right_hip_pitch"], 1.22173, places=4)
        self.assertLess(
            self.duck.bbox_legs["min"][0], -0.2
        )  # 脚の先が、胴体の後ろ（-0.154）より後ろへ出る
        # 重心は、胴体の基準より後ろ
        self.assertLess(self.duck.com_x, -0.04)

    def test_inertia_matrices_are_positive_definite(self):
        import numpy as np

        for b in self.duck.bodies:
            w = np.linalg.eigvalsh(np.array(b["inertia_about_com"]))
            self.assertTrue((w > 0).all(), b["name"])

    def test_data_file_has_provenance(self):
        raw = json.loads(model.DATA.read_text())
        self.assertIn("Apache-2.0", raw["source"])
        self.assertLess(raw["mirror_error_m"], 2e-3)


@unittest.skipUnless(HAVE_MUJOCO, "mujoco がない")
class ModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.duck = model.load_duck()

    def test_com_offset_is_honoured(self):
        for c in (-0.04, 0.0, 0.03):
            p = model.CarriageParams(com_offset=c)
            cx, cz, mass = desk.static_com(p, self.duck)
            self.assertAlmostEqual(cx, c, places=4)
            self.assertGreater(cz, 0.1)
            self.assertAlmostEqual(
                mass, model.layout(p, self.duck)["total_mass"], places=4
            )

    def test_static_loads_sum_to_weight(self):
        for p in (
            model.CarriageParams(),
            model.CarriageParams(caster_xs=(-0.12,), com_offset=-0.04),
            model.CarriageParams(caster_spring=2000.0),
        ):
            sim = scenarios.Sim(p, self.duck, servo.CANDIDATES[1])
            sim.settle(0.6)
            self.assertAlmostEqual(
                sum(sim.normal_forces().values()), sim.weight, delta=0.03 * sim.weight
            )
            self.assertLess(abs(sim.pitch_deg), 0.5)

    def test_single_caster_static_loads_match_moment_balance(self):
        # 後ろ 1 個: 重心が軸の後ろ 40mm、キャスターが 120mm 後ろ → キャスター荷重 = W·(40/120)
        p = model.CarriageParams(caster_xs=(-0.12,), com_offset=-0.04)
        sim = scenarios.Sim(p, self.duck, servo.CANDIDATES[1])
        sim.settle(0.6)
        f = sim.normal_forces()
        self.assertAlmostEqual(f["caster0"] / sim.weight, 0.04 / 0.12, delta=0.02)

    def test_caster_friction_is_not_the_floors(self):
        # priority を付けないと、接触の摩擦は大きいほう（床の 1.0）になってしまう
        sim = scenarios.Sim(model.CarriageParams(), self.duck, servo.CANDIDATES[1])
        sim.settle(0.3)
        for i in range(sim.d.ncon):
            c = sim.d.contact[i]
            names = {sim.m.geom(c.geom1).name, sim.m.geom(c.geom2).name}
            if "caster0" in names:
                self.assertAlmostEqual(c.friction[0], 0.03)
            if "wheel_l" in names:
                self.assertAlmostEqual(c.friction[0], 0.8)


@unittest.skipUnless(HAVE_MUJOCO, "mujoco がない")
class DynamicsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.duck = model.load_duck()

    def test_tip_threshold_is_below_but_near_desk_value(self):
        p = model.CarriageParams(caster_xs=(-0.12,), com_offset=-0.04)
        dl = desk.desk_limits(p, self.duck)
        for direction, key in (("accel", "a_accel_tip_g"), ("brake", "a_brake_tip_g")):
            a = scenarios.lift_threshold(p, self.duck, direction, "tip")
            self.assertIsNotNone(a)
            ratio = a / model.G / dl[key]
            self.assertGreater(ratio, 0.6, (direction, ratio))
            self.assertLess(ratio, 1.05, (direction, ratio))

    def test_com_over_axle_with_one_caster_tips_immediately_on_braking(self):
        p = model.CarriageParams(caster_xs=(-0.12,), com_offset=0.0)
        self.assertAlmostEqual(
            desk.desk_limits(p, self.duck)["a_brake_tip_g"], 0.0, places=6
        )
        self.assertLess(scenarios.lift_threshold(p, self.duck, "brake", "tip"), 0.5)

    def test_full_drive_respects_servo_limits(self):
        p = model.CarriageParams(caster_spring=2000.0)
        for sv in servo.CANDIDATES:
            r = scenarios.full_drive(p, self.duck, sv, t_run=1.5)
            self.assertLessEqual(r.top_speed, sv.top_speed(p.wheel_r) * 1.02)
            self.assertGreater(r.top_speed, sv.top_speed(p.wheel_r) * 0.9)
            self.assertLessEqual(r.peak_torque, sv.stall_nm * 1.01)

    def test_spin_in_place_reaches_command_and_stays_flat(self):
        p = model.CarriageParams(caster_spring=2000.0)
        r = scenarios.spin_in_place(
            p, self.duck, servo.CANDIDATES[1], yaw_cmd=1.5, t_run=1.5
        )
        self.assertAlmostEqual(r.yaw_rate_max, 1.5, delta=0.15)
        self.assertLess(r.max_roll_deg, 1.0)

    def test_sill_5mm_passes_and_sill_above_caster_radius_does_not(self):
        p = model.CarriageParams(caster_spring=2000.0)
        sv = servo.CANDIDATES[2]
        self.assertTrue(
            scenarios.cross_sill(p, self.duck, sv, 0.005, 1, speed=0.1).passed
        )
        # キャスター（半径 12.5mm）より高い 30mm の敷居は、車輪（半径 35mm）でも乗り越えられない
        self.assertFalse(
            scenarios.cross_sill(
                p, self.duck, sv, 0.030, 1, speed=0.1, t_max=8.0
            ).passed
        )

    def test_wheel_leading_sill_matches_friction_limit(self):
        # 後ろ 1 個のキャスターで前進（車輪が先頭）。机上の限界 h ≤ r(1-1/√(1+μ²)) と比べる。
        # μ=0.8、r=40mm なら 8.8mm: 0.6 倍（5mm）は越え、1.3 倍超（12mm）は越えない。
        sv = servo.CANDIDATES[2]
        p = model.CarriageParams(
            wheel_r=0.04, caster_xs=(-0.12,), com_offset=-0.04, mu_wheel=0.8
        )
        lim = desk.max_wheel_step(0.04, 0.8)
        self.assertAlmostEqual(lim, 0.0088, places=4)
        self.assertTrue(
            scenarios.cross_sill(p, self.duck, sv, 0.6 * lim, 1, speed=0.1).passed
        )
        self.assertFalse(
            scenarios.cross_sill(
                p, self.duck, sv, 1.4 * lim, 1, speed=0.1, t_max=8.0
            ).passed
        )
        # μ=0.6 なら限界は 5.7mm。8mm は越えない。
        q = replace(p, mu_wheel=0.6)
        self.assertFalse(
            scenarios.cross_sill(
                q, self.duck, sv, 0.008, 1, speed=0.1, t_max=8.0
            ).passed
        )

    def test_max_wheel_step_formula(self):
        self.assertAlmostEqual(desk.max_wheel_step(0.05, 0.0), 0.0)
        self.assertLess(desk.max_wheel_step(0.05, 1.0), 0.05)  # 車輪の半径を超えない
        self.assertGreater(
            desk.max_wheel_step(0.05, 1.2), desk.max_wheel_step(0.05, 0.8)
        )

    def test_clearances_leave_room_above_20mm_sill(self):
        for r in (0.03, 0.035, 0.04):
            c = desk.clearances(model.CarriageParams(wheel_r=r), self.duck)
            self.assertGreater(c["leg_lowest_above_floor_m"], 0.03)
            self.assertGreater(c["tilt_to_leg_touch_deg"], 10)
            self.assertGreater(
                c["wheel_to_leg_y_gap_m"], 0.0
            )  # 外形箱どうしでも、車輪は脚に触れない

    def test_ideal_params_removes_traction_limit(self):
        q = scenarios.ideal_params(model.CarriageParams())
        self.assertEqual(q.mu_caster, 0.0)
        self.assertGreater(q.mu_wheel, 2.0)
        self.assertTrue(math.isfinite(q.kv))


@unittest.skipUnless(HAVE_MUJOCO, "mujoco がない")
@unittest.skipUnless(HAVE_MUJOCO, "mujoco が必要")
class StaticStabilityTest(unittest.TestCase):
    """電源オフの静的安定（台車の支持多角形と重心）。"""

    @classmethod
    def setUpClass(cls):
        cls.duck = model.load_duck()

    def test_front_caster_layout_is_weak_backwards(self):
        p = model.CarriageParams(caster_xs=(0.12,), com_offset=0.04)
        s = desk.static_stability(p, self.duck)
        self.assertGreater(s["margin_min_mm"], 0)
        self.assertLess(s["slope_nose_up_deg"], s["slope_nose_down_deg"])

    def test_wide_track_improves_side_margin(self):
        base = dict(caster_xs=(-0.12, 0.12), com_offset=0.0)
        narrow = desk.static_stability(
            model.CarriageParams(track=0.11, **base), self.duck
        )
        wide = desk.static_stability(
            model.CarriageParams(track=0.28, **base), self.duck
        )
        self.assertGreater(wide["slope_sideways_deg"], narrow["slope_sideways_deg"])

    def test_longer_caster_span_improves_pitch_margin(self):
        s = [
            desk.static_stability(
                model.CarriageParams(caster_xs=(-L, L), com_offset=0.0), self.duck
            )
            for L in (0.08, 0.16)
        ]
        self.assertGreater(s[1]["slope_nose_down_deg"], s[0]["slope_nose_down_deg"])

    def test_tips_on_slope_matches_analytic_for_front_caster(self):
        p = model.CarriageParams(caster_xs=(0.12,), com_offset=0.04)
        s = desk.static_stability(p, self.duck)
        self.assertFalse(
            scenarios.tips_on_slope(
                p, self.duck, s["slope_nose_up_deg"] - 4.0, "nose_up"
            )
        )
        self.assertTrue(
            scenarios.tips_on_slope(
                p, self.duck, s["slope_nose_up_deg"] + 4.0, "nose_up"
            )
        )


@unittest.skipUnless(HAVE_MUJOCO, "mujoco が必要")
class PowerOffTest(unittest.TestCase):
    """電源オフのトラブルケース（描画に依存しない）。"""

    @classmethod
    def setUpClass(cls):
        global poweroff
        from openduck_sim import poweroff as po

        poweroff = po
        cls.duck = model.load_duck()

    def test_passive_legs_keep_mass_and_com(self):
        import mujoco

        p = poweroff.layout_d()
        res = []
        for legs in (None, {"friction": 0.0, "damping": 0.0}):
            m = mujoco.MjModel.from_xml_string(
                model.build_mjcf(p, self.duck, passive_legs=legs)
            )
            d = mujoco.MjData(m)
            mujoco.mj_forward(m, d)
            b = m.body("chassis").id
            res.append((float(m.body_subtreemass[b]), d.subtree_com[b].copy()))
        self.assertAlmostEqual(res[0][0], res[1][0], places=6)
        self.assertLess(abs(res[0][1] - res[1][1]).max(), 1e-6)

    def test_slope_tilts_chassis_with_floor(self):
        sim = scenarios.Sim(
            poweroff.layout_d(), self.duck, poweroff.SERVO, slope_deg=10.0
        )
        sim.settle(0.5)
        self.assertAlmostEqual(sim.pitch_deg, 10.0, delta=1.5)
        self.assertAlmostEqual(sim.pitch_rel, 0.0, delta=1.5)

    def test_cruise_cut_coasts_to_a_stop_without_tipping(self):
        o = poweroff.cruise_cut(0.3).run().outcome()
        self.assertTrue(o["stopped"])
        self.assertFalse(o["tipped"])
        self.assertGreater(o["stop_dist_m"], 0.05)

    def test_backdrive_stops_shorter_than_free_roll(self):
        free = poweroff.cruise_cut(0.3).run().outcome()["stop_dist_m"]
        lock = poweroff.backdrive_cut(0.3, "強（ロック）").run().outcome()
        self.assertLess(lock["stop_dist_m"], free)
        self.assertFalse(lock["tipped"])

    def test_legs_droop_and_land_on_floor(self):
        c = poweroff.legs_droop(0.0).run()
        angle = c.sim.d.qpos[c.sim.hip_qadr[0]]
        self.assertLess(angle, -0.2)  # 後方水平から下がった
        self.assertFalse(c.outcome()["tipped"])

    def test_power_off_zeroes_wheel_torque(self):
        sim = scenarios.Sim(poweroff.layout_d(), self.duck, poweroff.SERVO)
        sim.power_off(0.0)
        sim.step(5.0, 5.0)
        self.assertEqual(sim.wheel_torques(), (0.0, 0.0))


class RenderHelpersTest(unittest.TestCase):
    """動画用の補助。描画（EGL）には依存しない。"""

    def test_visual_geoms_do_not_change_mass_or_com(self):
        duck = model.load_duck()
        p = model.CarriageParams(caster_xs=(0.12,), com_offset=0.04)
        import mujoco

        res = []
        for vis in (False, True):
            m = mujoco.MjModel.from_xml_string(model.build_mjcf(p, duck, visual=vis))
            d = mujoco.MjData(m)
            mujoco.mj_forward(m, d)
            b = m.body("chassis").id
            res.append((float(m.body_subtreemass[b]), d.subtree_com[b].copy()))
        self.assertAlmostEqual(res[0][0], res[1][0], places=6)
        for a, b in zip(res[0][1], res[1][1]):
            self.assertAlmostEqual(a, b, places=6)

    def test_speed_profile(self):
        from openduck_sim.render_videos import speed_profile

        self.assertEqual(speed_profile(-1, 0.3, 1.5, 2.0), 0.0)
        self.assertAlmostEqual(speed_profile(0.1, 0.3, 1.5, 2.0), 0.15)
        self.assertAlmostEqual(speed_profile(1.0, 0.3, 1.5, 2.0), 0.3)
        self.assertAlmostEqual(speed_profile(2.0 + 0.1, 0.3, 1.5, 2.0), 0.15)
        self.assertEqual(speed_profile(5.0, 0.3, 1.5, 2.0), 0.0)

    def test_save_gif_and_overlay(self):
        try:
            from PIL import Image
        except ImportError:
            self.skipTest("Pillow がない")
        import tempfile

        from openduck_sim import render_videos as rv

        frames = [
            rv.overlay(Image.new("RGB", (rv.W, rv.H), (c, c, c)), ["test"])
            for c in (0, 80, 160)
        ]
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "a.gif"
            rv.save_gif(frames, path)
            self.assertEqual(Image.open(path).n_frames, 3)

    def test_refuses_output_inside_repo(self):
        from openduck_sim import render_videos as rv

        repo = Path(__file__).resolve().parents[1]
        sys.argv = ["render_videos", "--out", str(repo / "videos_tmp")]
        with self.assertRaises(SystemExit):
            rv.main()
        self.assertFalse((repo / "videos_tmp").exists())


if __name__ == "__main__":
    unittest.main()
