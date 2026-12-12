"""配置 D の受け入れ試験（オーナー承認済みのケースと合否基準）。基準値は openduck_sim/acceptance.py の Criteria の 1 か所。

通常の `pytest -q` は、軽量なスモーク版（各ケースの代表条件）だけを走らせる。全組み合わせと感度（E2）は
`pytest --runslow scripts/test_openduck_sim_acceptance.py`（または `python -m openduck_sim.run_acceptance`）。

基準を満たさないケース（NG）は、KNOWN_NG に理由とともに載せ、`xfail(strict=True)` で扱う。
基準の数値を結果に合わせて変えない（変更はオーナーの判断）。NG が直れば、strict の xfail が失敗して知らせる。
"""

from __future__ import annotations

import sys
from dataclasses import FrozenInstanceError, fields
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

mujoco = pytest.importorskip("mujoco")

from openduck_sim import acceptance as acc  # noqa: E402

# 現時点で、基準を満たさないケース（NG）。理由は docs/wheel-sim-acceptance.md
KNOWN_NG = {
    "A2-動き-nose_down": "電源オフで車輪が自由に回り、坂を転がる。機械的なブレーキ（またはセルフロックする減速機）が要る",
    "A2-動き-nose_up": "同上（後ろ向きに転がり下る）",
    "D6-坂-動き": "A2 と同じ基準・同じ結果",
    "B1": "ばね予荷重 5N（暫定。2026-12-12 のオーナー決定: 運用の加減速は 0.2 g 以下）では、0.22 g で支えが浮く。10N なら浮かないが、5mm・10mm の敷居を越えない（docs/wheel-sim/preload-sweep.md）。許容した NG",
    "B2": "同上（減速側）",
}
SMOKE_IDS = [
    "A1", "A2-転倒-nose_down", "A2-動き-nose_down", "A2-転倒-nose_up", "A2-動き-nose_up", "A2-転倒-side", "A2-動き-side", "A3",
    "B1", "B2", "B1'", "B2'", "B3", "B4",
    "C1-前進", "C1-後退", "C2", "C3", "C4-15mm-前進", "C4-15mm-後退", "C4-20mm-前進", "C4-20mm-後退", "C5",
    "D1", "D2", "D3", "D4", "D5", "D6-脚", "D6-坂-転倒", "D6-坂-動き",
]  # fmt: skip


@pytest.fixture(scope="module")
def smoke():
    env = acc.default_env(quick=True)
    groups = [g for g in acc.GROUPS if g != "E1"]
    return {r.id: r for r in acc.evaluate(env, groups)}


@pytest.mark.parametrize("cid", SMOKE_IDS)
def test_case_meets_criterion(cid, request, smoke):
    if cid in KNOWN_NG:
        request.applymarker(pytest.mark.xfail(strict=True, reason=KNOWN_NG[cid]))
    r = smoke[cid]
    assert r.ok, f"{cid}: {r.name}: {r.value}（基準 {r.criterion}）"


def test_all_smoke_ids_are_covered(smoke):
    assert set(smoke) == set(SMOKE_IDS)


def test_criteria_are_defined_in_one_place_and_frozen():
    c = acc.CRITERIA
    with pytest.raises(FrozenInstanceError):
        c.tip_deg = 30.0  # type: ignore[misc]
    assert {f.name for f in fields(c)} >= {
        "tip_deg",
        "lift_frac",
        "a1_margin_mm",
        "c1_rate",
        "e1_tol",
    }


def test_criteria_match_the_owner_approval():
    """オーナーが承認した数値（出典なしの提案値）。変えるときは、オーナーの判断で、ここと文書を一緒に直す。"""
    c = acc.CRITERIA
    assert (c.tip_deg, c.lift_frac) == (20.0, 0.01)
    assert (
        c.a1_margin_mm,
        c.a2_slopes,
        c.a2_must_not_tip_to_deg,
        c.a3_leg_lift_mm,
    ) == (50.0, (5.0, 10.0, 15.0), 10.0, 10.0)
    assert (c.b1_accel_g, c.b2_brake_g, c.b3_spin_rad_s, c.b3_torque_frac) == (
        0.3,
        0.3,
        2.0,
        0.5,
    )
    assert (c.b4_speed, c.b4_radius, c.b4_lat_frac) == (0.3, 0.5, 0.5)
    assert (c.c1_h, c.c1_rate, c.c2_h, c.c2_rate, c.c2_min_speed, c.c2_min_mu) == (
        0.005,
        0.9,
        0.010,
        0.9,
        0.10,
        0.8,
    )
    assert (c.c_speeds, c.c_mus, c.c4_heights, c.c5_yaw_deg) == (
        (0.06, 0.10, 0.13),
        (0.6, 0.8, 1.2),
        (0.015, 0.020),
        30.0,
    )
    assert (
        c.e1_tol,
        c.e2_mass,
        c.e2_com_m,
        c.e2_mus,
        c.e2_spring,
        c.e2_rpm,
        c.e2_cart_mass,
    ) == (0.30, 0.20, 0.020, (0.6, 1.2), 0.50, 0.30, 0.30)


def test_layout_d_matches_the_approved_configuration():
    p = acc.po.layout_d()
    assert p.wheel_r == 0.05 and p.caster_r == 0.03 and p.track == 0.28
    assert p.caster_xs == (-0.16, 0.16) and p.caster_spring == 1000


def test_layout_d_preload_is_the_single_defined_value():
    """予荷重は sim_conditions.D_PRELOAD_N の 1 か所（暫定 5N。10N は比較用に残す）。"""
    from openduck_sim import sim_conditions as sc

    assert (sc.D_PRELOAD_N, sc.D_PRELOAD_N_COMPARE) == (5.0, 10.0)
    p = acc.po.layout_d()
    assert p.caster_spring * p.caster_preload == pytest.approx(sc.D_PRELOAD_N)
    alt = acc.po.layout_d(preload_n=sc.D_PRELOAD_N_COMPARE)
    assert alt.caster_spring * alt.caster_preload == pytest.approx(10.0)


def test_conditions_are_recorded_with_basis_and_match_the_model():
    from openduck_sim import sim_conditions as sc

    env = acc.default_env(quick=True)
    conds = sc.conditions(env.p, env.duck, env.servo, sweeps={"速度": [0.1]})
    by = {c.key: c for c in conds}
    assert all(c.basis == sc.ASSUME or c.basis.startswith("出典あり") for c in conds)
    assert by["バネの予荷重（キャスター 1 個の静荷重）"].value == pytest.approx(5.0)
    assert by["バネの予荷重（キャスター 1 個の静荷重）"].basis == "仮定"
    assert by["機体の質量"].sourced and not by["車輪と床の摩擦係数 μ"].sourced
    assert by["停動電流"].basis == "仮定"  # 使うサーボは 1:191（電流の出典なし）
    j = sc.to_json(conds)
    assert {"meta", "items"} <= set(j) and {
        "MuJoCo",
        "スクリプトの git ハッシュ",
    } <= set(j["meta"])
    md = sc.to_markdown(conds)
    assert "予荷重" in md and "仮定" in md and "出典あり" in md


def test_servo_sources_follow_the_owner_decision():
    from openduck_sim.servo import CANDIDATES, SERVO_SOURCES

    s345, s191, s147 = CANDIDATES
    assert (
        s345.stall_current_a == 2.5
        and "Waveshare" in SERVO_SOURCES[s345.name]["current"][0]
    )
    assert s191.stall_kgcm == 16.0 and "27.4" in SERVO_SOURCES[s191.name]["torque"][1]
    assert SERVO_SOURCES[s147.name]["torque"][0] == "仮定"


def test_support_margin_is_positive_at_rest_and_negative_when_outside():
    env = acc.default_env(quick=True)
    sim = acc.po._mk(env.p, env.servo)
    assert sim.support_margin_mm() > 50
    sim.d.subtree_com[sim.chassis][0] += 1.0  # 重心を、多角形の外へ（確認用）
    assert sim.support_margin_mm() < 0


def test_sill_time_limit_scales_with_slow_approach():
    """遅い接近速度（0.06 m/s）を、時間切れで「越えられない」と数えない（長い軸間でも）。"""
    from openduck_sim.scenarios import cross_sill

    env = acc.default_env(quick=True, preload_n=5.0)
    r = cross_sill(env.p, env.duck, env.servo, 0.005, 1, speed=0.06)
    assert r.passed


@pytest.mark.slow
def test_full_acceptance_matches_known_verdicts():
    env = acc.default_env()
    res = acc.evaluate(env)
    bad = [
        r
        for r in res
        if r.ok is False and r.id not in KNOWN_NG and r.id not in KNOWN_NG_FULL
    ]
    assert not bad, [(r.id, r.value) for r in bad]
    fixed = [r.id for r in res if r.ok and (r.id in KNOWN_NG or r.id in KNOWN_NG_FULL)]
    assert not fixed, f"NG だったケースが OK になった（KNOWN_NG を直す）: {fixed}"


@pytest.mark.slow
def test_sensitivity_flips_are_documented():
    env = acc.default_env()
    nominal = acc.evaluate(env)
    sens = acc.sensitivity(env, nominal, jobs=8)
    new = set(sens["flips"]) - set(DOCUMENTED_SENSITIVE)
    assert (
        not new
    ), f"仮定値で OK/NG が変わるケース（要・実測の項目に追記）: { {k: sens['flips'][k] for k in new} }"


# 全組み合わせ（slow）だけで NG になるもの、感度で変わるもの。docs/wheel-sim-acceptance.md と同じ
KNOWN_NG_FULL: dict[str, str] = {
    "E1-2": "減速の転倒限界が、机上値より 31% 低い（基準は ±30%）。バネ式キャスターが縮んで傾くため、剛体の机上式より早く荷重が抜ける。E1-1（加速）は −29.4% でぎりぎり OK",
}
DOCUMENTED_SENSITIVE: dict[str, str] = {
    "C2": "10mm（前進）の成否が、バネ +50% と機体質量 −20% で NG になる。バネの硬さと質量は実測が要る",
    "B1'": "0.2 g で浮かないかが、機体質量 +20% と重心 −20mm で NG になる（浮き始めが 0.22 g で、余裕が小さい）",
    "B2'": "同上（減速側。機体質量 +20% と重心 +20mm）",
}


# ---- 実形状（上流 STL の凸包）-------------------------------------------------------------


def test_hull_data_matches_the_inertial_data_and_is_small():
    import json

    from openduck_sim import model

    h = json.loads(model.HULLS.read_text())
    d = json.loads(model.DATA.read_text())
    assert h["pose"] == d["pose"]  # 同じ姿勢
    assert set(h["bodies"]) == {b["name"] for b in d["bodies"]}  # 質量・慣性と同じ部品
    assert h["max_hull_vert"] == 24 and h["n_hulls"] == 131
    assert max(len(v) for hs in h["bodies"].values() for v in hs) <= 24
    assert h["max_simplification_error_m"] < 0.005  # 元のメッシュとの最大の差 3.1 mm


def test_hull_shape_keeps_mass_and_inertia():
    """形状だけを差し替える。質量・慣性は、箱と同じ。"""
    import mujoco
    from dataclasses import replace

    from openduck_sim.model import build_mjcf, load_duck

    duck = load_duck()
    p = acc.po.layout_d()
    ms = []
    for sh in ("box", "hull"):
        for legs in (None, {"friction": 0.0}):
            m = mujoco.MjModel.from_xml_string(
                build_mjcf(replace(p, duck_shape=sh), duck, passive_legs=legs)
            )
            ms.append(float(m.body_subtreemass[m.body("chassis").id]))
    assert max(ms) - min(ms) < 1e-6


def test_hull_clearances_are_positive_at_rest():
    """脚と車輪・デッキ・キャスターは、静止の姿勢で食い込まない。デッキと脚の隙間は 2.0 mm（箱と同じ）。"""
    from openduck_sim.model import load_duck
    from openduck_sim.run_hull_check import static_table

    rows = {
        (r["part"], r["target"]): r["gap_mm"]
        for r in static_table(acc.po.layout_d(), load_duck())
    }
    assert rows[("脚", "wheel_l")] > 5 and rows[("脚", "wheel_r")] > 5
    assert 1.0 < rows[("脚", "deck")] < 3.5
    assert rows[("脚", "caster0")] > 30 and rows[("脚", "caster1")] > 30


@pytest.mark.parametrize("cid", ["A1", "A3", "B1'", "B2'", "B3", "D1", "D6-脚"])
def test_hull_shape_gives_the_same_verdict_as_box(cid):
    envs = [acc.default_env(quick=True, shape=sh) for sh in ("box", "hull")]
    groups = {
        "A1": ["A1"],
        "A3": ["A3"],
        "B1'": ["B12"],
        "B2'": ["B12"],
        "B3": ["B3"],
        "D1": ["D"],
        "D6-脚": ["D"],
    }[cid]
    res = [{r.id: r for r in acc.evaluate(e, groups)}[cid] for e in envs]
    assert res[0].ok == res[1].ok, (cid, res[0].value, res[1].value)


# ---- キャスターのストローク（予荷重つきの型。BOM: TSS-55200）-------------------------------


def _stroke_env(stroke, load, prot=0.5, fric=1.0):
    from openduck_sim.run_stroke_study import caster_kw

    return acc.default_env(
        quick=True,
        preload_n=load,
        caster=caster_kw(stroke, load, fric, 1000.0, 0.0, prot),
    )


def test_preloaded_stop_model_rests_at_the_stop_with_the_static_load():
    from openduck_sim.scenarios import Sim

    env = _stroke_env(10, 5.0)
    sim = Sim(env.p, env.duck, env.servo)
    sim.settle(1.0)
    f = sim.normal_forces()
    assert f["caster0"] == pytest.approx(5.0, abs=0.3) and f[
        "caster1"
    ] == pytest.approx(5.0, abs=0.3)
    q = [float(sim.d.qpos[sim.m.joint(f"cj{i}").qposadr[0]]) for i in (0, 1)]
    assert max(q) < 0.001  # 下端のすぐ上（突き出し 0.5 mm）。下向きの余裕はほぼない


def test_stroke_10mm_clears_a_10mm_sill_at_5N_but_not_at_10N():
    """発注前の確認: BOM の構成（ストローク 10mm、予荷重 5N）は 10mm を越える。10N は車輪の荷重が足りず越えない。"""
    from openduck_sim.scenarios import cross_sill

    ok = _stroke_env(10, 5.0)
    r = cross_sill(ok.p, ok.duck, ok.servo, 0.010, 1, speed=0.10)
    assert r.passed and not r.caster_bottomed and r.caster_q_max < 0.010
    ng = _stroke_env(10, 10.0)
    assert not cross_sill(ng.p, ng.duck, ng.servo, 0.010, 1, speed=0.10).passed


def test_a_short_stroke_bottoms_out_on_the_hard_stop():
    from openduck_sim.scenarios import cross_sill

    env = _stroke_env(5, 5.0)
    r = cross_sill(env.p, env.duck, env.servo, 0.010, 1, speed=0.30)
    assert r.caster_bottomed and r.caster_q_max >= 0.0047


def test_stroke_conditions_record_the_spring_part_and_its_basis():
    from openduck_sim import sim_conditions as sc

    env = _stroke_env(10, 5.0)
    by = {c.key: c for c in sc.conditions(env.p, env.duck, env.servo)}
    assert by["バネの可動量（ストローク）"].value == pytest.approx(10.0)
    assert by["許容荷重"].value == 21.97 and by["許容荷重"].sourced
    assert by["ブッシュのクーロン摩擦"].basis == "仮定"
