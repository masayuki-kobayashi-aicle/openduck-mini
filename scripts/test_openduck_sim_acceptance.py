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
    "C1-前進": "予荷重 10N では、5mm も越えない（成功率 0%）。キャスター 2 個が静荷重の約 8 割（20N）を受け、車輪の荷重が足りない。予荷重 5N では 100% だった",
    "C1-後退": "同上（後退）",
    "C2": "予荷重 10N では、10mm も越えない（成功率 0%。5N では 100%）。浮かない（B1・B2）と両立する予荷重は、6〜10N の掃引では見つからなかった（docs/wheel-sim/preload-sweep.md）",
}
SMOKE_IDS = [
    "A1", "A2-転倒-nose_down", "A2-動き-nose_down", "A2-転倒-nose_up", "A2-動き-nose_up", "A2-転倒-side", "A2-動き-side", "A3",
    "B1", "B2", "B3", "B4",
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
    """予荷重は sim_conditions.D_PRELOAD_N の 1 か所（2026-12-12 に 5N → 10N）。旧値は比較用にだけ残す。"""
    from openduck_sim import sim_conditions as sc

    assert (sc.D_PRELOAD_N, sc.D_PRELOAD_N_OLD) == (10.0, 5.0)
    p = acc.po.layout_d()
    assert p.caster_spring * p.caster_preload == pytest.approx(sc.D_PRELOAD_N)
    old = acc.po.layout_d(preload_n=sc.D_PRELOAD_N_OLD)
    assert old.caster_spring * old.caster_preload == pytest.approx(5.0)


def test_conditions_are_recorded_with_basis_and_match_the_model():
    from openduck_sim import sim_conditions as sc

    env = acc.default_env(quick=True)
    conds = sc.conditions(env.p, env.duck, env.servo, sweeps={"速度": [0.1]})
    by = {c.key: c for c in conds}
    assert all(c.basis == sc.ASSUME or c.basis.startswith("出典あり") for c in conds)
    assert by["バネの予荷重（キャスター 1 個の静荷重）"].value == pytest.approx(10.0)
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

    # 打ち切り時間の試験なので、5mm を越える旧い予荷重（5N）で行う（10N は C1 が NG で、時間に関係なく越えない）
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
KNOWN_NG_FULL: dict[str, str] = {}
DOCUMENTED_SENSITIVE: dict[str, str] = {
    "A2-動き-side": "横向きの坂で動くかが、重心位置 ±20mm と μ 0.6 で NG になる",
    "B1": "加速で浮かないかが、機体質量 −20% で NG になる（軽いと、同じ予荷重で浮きやすい）",
    "B2": "同上（減速側）",
    "B3": "その場旋回の判定が、機体質量 −20% で変わる",
}
