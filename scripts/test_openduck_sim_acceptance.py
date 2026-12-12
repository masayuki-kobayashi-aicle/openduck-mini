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
    "B1": "ばね予荷重 5N（仮定）では、0.22 g で支えが浮く。予荷重を 8〜10N にすると 0.3 g で浮かない（仮定の範囲内の設計余地）",
    "B2": "同上（減速側）",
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


def test_support_margin_is_positive_at_rest_and_negative_when_outside():
    env = acc.default_env(quick=True)
    sim = acc.po._mk(env.p, env.servo)
    assert sim.support_margin_mm() > 50
    sim.d.subtree_com[sim.chassis][0] += 1.0  # 重心を、多角形の外へ（確認用）
    assert sim.support_margin_mm() < 0


def test_sill_time_limit_scales_with_slow_approach():
    """遅い接近速度（0.06 m/s）を、時間切れで「越えられない」と数えない（長い軸間でも）。"""
    from openduck_sim.scenarios import cross_sill

    env = acc.default_env(quick=True)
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
}
