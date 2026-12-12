"""差動二輪＋ボールキャスターの台車に、機体（脚を後ろへ水平に伸ばした姿勢）を載せた MuJoCo モデルを作る。

座標: x 前, y 左, z 上。台車の原点は「車輪軸の真下の床」ではなく、車輪軸の中心（高さ r）。
機体は、上流 robot.xml の質量・慣性を、脚の関節をロックした剛体（関節なし）として台車に固定する。
床・敷居は priority 0、車輪・キャスターは priority 1（接触の摩擦は、優先度の高い側＝車輪・キャスターの値を使う。
既定の「大きいほう」だと、キャスターが床の摩擦係数 1.0 になってしまう）。
機体の形状（メッシュ）は衝突に使わない（接触は、車輪・キャスター・段差だけ）。脚と床・台車の干渉は、別に外形で調べる。

数字の確度:
  出典あり : 機体の質量・重心・慣性・外形（上流 robot.xml v2。data/duck_v2_legs_back.json）
  仮定     : 台車の部品の質量、デッキの高さ、トレッド、摩擦係数、キャスターの転がり抵抗（下の CarriageParams と ASSUMPTIONS）
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field, replace
from pathlib import Path

DATA = Path(__file__).resolve().parent / "data" / "duck_v2_legs_back.json"
HULLS = Path(__file__).resolve().parent / "data" / "duck_v2_hulls.json"
G = 9.81

ASSUMPTIONS = {
    "サーボ 1 台の質量": "0.055 kg（仮定。実測する）",
    "車輪（タイヤ込み）の質量": "0.03 kg 1 個（仮定）",
    "デッキ＋ブラケットの質量": "0.12 kg（仮定）",
    "キャスター 1 個の質量": "0.02 kg（仮定）",
    "車輪の幅": "16 mm（仮定）",
    "トレッド（左右の車輪の中心間）": "110 mm（仮定。脚の最内側 |y|≈68mm の内側に収める）",
    "デッキの上面の高さ": "2r + 10 mm（仮定。車輪をデッキの下に収める）",
    "車輪と床の摩擦係数": "0.8（仮定。ゴムのタイヤと室内の床）",
    "キャスターの転がり抵抗": "0.03（仮定。ボールを、滑る球として、摩擦係数で近似する）",
    "サーボの速度ループのゲイン": "3 N·m·s/rad（仮定）",
    "ロータ慣性": "servo.py を参照（仮定）",
}


@dataclass(frozen=True)
class Duck:
    mass: float
    bodies: list
    bbox_trunk: dict
    bbox_legs: dict
    bbox_head: dict
    leg_parts: dict
    pose: dict
    com: tuple[float, float, float]
    group_mass: dict
    hulls: dict = field(
        default_factory=dict
    )  # 上流の部品名 → 凸包の頂点の列（機体座標）。duck_v2_hulls.json

    @property
    def com_x(self) -> float:
        return self.com[0]


def load_duck(path: Path = DATA) -> Duck:
    d = json.loads(path.read_text())
    m = sum(b["mass"] for b in d["bodies"])
    com = tuple(sum(b["mass"] * b["com"][i] for b in d["bodies"]) / m for i in range(3))
    return Duck(
        m,
        d["bodies"],
        d["bbox"]["trunk"],
        d["bbox"]["legs"],
        d["bbox"]["head"],
        d["left_leg_parts_bbox"],
        d["pose"],
        com,
        d["group_mass_kg"],
        json.loads(HULLS.read_text())["bodies"] if HULLS.exists() else {},
    )


@dataclass(frozen=True)
class CarriageParams:
    wheel_r: float = 0.035
    caster_r: float = 0.0125
    caster_xs: tuple[float, ...] = (-0.12, 0.12)  # 車輪軸からの前後位置（前が +）
    com_offset: float = 0.0  # 全体の重心の x − 車輪軸の x（+ で重心が前）
    track: float = 0.11
    wheel_halfwidth: float = 0.008
    wheel_mass: float = 0.03
    servo_mass: float = 0.055
    deck_mass: float = 0.12
    caster_mass: float = 0.02
    mu_wheel: float = 0.8
    mu_caster: float = 0.03
    kv: float = 3.0
    caster_spring: float | None = (
        None  # N/m。None=剛結合。値があれば、キャスターを上下にバネで支える（仮定）
    )
    caster_preload: float = 0.0025  # バネ式の初期の伸び（m）。静荷重 = バネ定数 × 伸び
    caster_travel: float = 0.020  # バネ式の可動量（m）
    caster_damping: float = 30.0  # N·s/m（仮定）
    # 組み付けたバネ（予荷重のスペーサー）の型。None なら従来の型（バネの自由長が q=0。静荷重 = k × caster_preload）。
    # 値があれば、予荷重つきの型: 可動板は下端（q=0）で、バネは P' = 静荷重 − k × 突き出し だけ押している。
    # 静荷重 F の下で、q=caster_protrusion だけ縮み、さらに上へ caster_travel（ストローク）まで動く。上端に当たると硬いストッパ
    caster_static_load: float | None = (
        None  # 静止時の荷重 [N]（= 予荷重。オーナーの設計の考え方。仮定）
    )
    caster_protrusion: float = (
        0.0005  # 下端でのキャスターの突き出し [m]（仮定。静荷重 = P' + k × 突き出し）
    )
    caster_friction: float = (
        0.0  # ブッシュのクーロン摩擦 [N]（仮定。ダンパなしの設計ではこれが減衰）
    )
    deck_margin: float = 0.010
    deck_halfwidth: float = 0.065
    deck_length: float = 0.30
    duck_shape: str = (
        "box"  # 機体の衝突形状: "box"（外形箱。従来）か "hull"（上流 STL の凸包。duck_v2_hulls.json）
    )

    @property
    def deck_top(self) -> float:
        return 2 * self.wheel_r + self.deck_margin


def _fmt(v) -> str:
    return " ".join(f"{x:.9g}" for x in v)


def layout(p: CarriageParams, duck: Duck) -> dict:
    """機体の取り付け位置（車輪軸が x=0、高さ r を原点とする台車座標）と、全体の重心を返す。"""
    base_z = (
        p.deck_top + 0.0351 - p.wheel_r
    )  # 胴体の底が、デッキ上面に載る（原点は軸の高さ）
    m_other = (
        p.deck_mass
        + 2 * p.servo_mass
        + 2 * p.wheel_mass
        + len(p.caster_xs) * p.caster_mass
    )
    mx_other = sum(
        p.caster_mass * x for x in p.caster_xs
    )  # デッキ・サーボ・車輪は軸の真上
    total = duck.mass + m_other
    # (duck_x + duck.com_x) * M_duck + mx_other = (c) * total
    duck_x = (p.com_offset * total - mx_other) / duck.mass - duck.com_x
    return {
        "duck_x": duck_x,
        "base_z": base_z,
        "total_mass": total,
        "other_mass": m_other,
    }


def _box(bb: dict, dx: float, dz: float, rgba: str, mirror: bool = False) -> str:
    lo, hi = bb["min"], bb["max"]
    y0, y1 = (-hi[1], -lo[1]) if mirror else (lo[1], hi[1])
    c = (dx + (lo[0] + hi[0]) / 2, (y0 + y1) / 2, dz + (lo[2] + hi[2]) / 2)
    h = ((hi[0] - lo[0]) / 2, (y1 - y0) / 2, (hi[2] - lo[2]) / 2)
    return (
        f'<geom type="box" size="{_fmt(h)}" pos="{_fmt(c)}" rgba="{rgba}" '
        'contype="0" conaffinity="0" mass="0"/>'
    )


def _visual_geoms(p: CarriageParams, duck: Duck, skip_legs: bool = False) -> str:
    """動画用: 胴体・頭・脚の外形箱を、質量のない body に入れる（衝突・慣性に影響しない）。"""
    lay = layout(p, duck)
    dx, dz = lay["duck_x"], lay["base_z"]
    out = [
        _box(duck.bbox_trunk, dx, dz, "0.55 0.6 0.7 1"),
        _box(duck.bbox_head, dx, dz, "0.95 0.8 0.2 1"),
    ]
    for bb in () if skip_legs else duck.leg_parts.values():
        out.append(_box(bb, dx, dz, "0.9 0.5 0.15 1"))
        out.append(_box(bb, dx, dz, "0.9 0.5 0.15 1", mirror=True))
    return (
        '<body name="vis"><inertial pos="0 0 0" mass="1e-9" diaginertia="1e-12 1e-12 1e-12"/>'
        + "".join(out)
        + "</body>"
    )


_RGBA = {"trunk": "0.55 0.6 0.7 1", "head": "0.95 0.8 0.2 1", "leg": "0.9 0.5 0.15 1"}


def _hull_assets(duck: Duck) -> str:
    """凸包の mesh 資産（頂点を直接与える。MuJoCo が凸包にする）。名前は h_<部品の番号>_<k>。"""
    out = []
    for i, b in enumerate(duck.bodies):
        for k, v in enumerate(duck.hulls[b["name"]]):
            out.append(
                f'<mesh name="h{i}_{k}" vertex="{" ".join(f"{x:.4f}" for pt in v for x in pt)}"/>'
            )
    return "<asset>" + "".join(out) + "</asset>"


def _hull_geoms(
    duck: Duck, idxs, off, visual: bool, prefix: str, group: str, mirror=False
) -> str:
    """部品 idxs の凸包の geom。頂点は機体座標なので、geom の位置は、機体座標の原点（off）にする。"""
    out = []
    rgba = f' rgba="{_RGBA[group]}"' if visual else ""
    for i in idxs:
        for k in range(len(duck.hulls[duck.bodies[i]["name"]])):
            out.append(
                f'<geom name="{prefix}{i}_{k}" type="mesh" mesh="h{i}_{k}" pos="{_fmt(off)}" mass="0" '
                f'friction="0.6 0.005 0.0001" solref="0.004 1" margin="0.001" gap="0.001"{rgba}/>'
            )
    return "".join(out)


_HEAD_IDX = (6, 7, 8, 9, 10, 11)


def _chassis_hulls(p: CarriageParams, duck: Duck, passive: bool, visual: bool) -> str:
    """胴体・頭（と、脚が固定なら脚）の凸包。質量のない body に入れる（質量・慣性は duck の各 body のまま）。"""
    lay = layout(p, duck)
    off = (lay["duck_x"], 0.0, lay["base_z"])
    idxs = [0] + list(_HEAD_IDX) + ([] if passive else list(LEG_L + LEG_R))
    parts = []
    for grp, ids in (
        ("trunk", [0]),
        ("head", list(_HEAD_IDX)),
        ("leg", [] if passive else list(LEG_L + LEG_R)),
    ):
        parts.append(_hull_geoms(duck, ids, (0, 0, 0), visual, f"hs_{grp}_", grp))
    return (
        f'<body name="shape" pos="{_fmt(off)}"><inertial pos="0 0 0" mass="1e-9" diaginertia="1e-12 1e-12 1e-12"/>'
        + "".join(parts)
        + "</body>"
    )


LEG_L = (1, 2, 3, 4, 5)  # duck.bodies の脚の部品（左）。右は +11
LEG_R = (12, 13, 14, 15, 16)
HIP_X, HIP_Z = (
    -0.020,
    0.0,
)  # 仮定: 股関節ピッチ軸の位置（機体座標）。上流の roll_to_pitch 部品の重心 (x=-0.020, z≈0) に置く


def _passive_legs(
    p: CarriageParams, duck: Duck, cfg: dict, visual: bool = False
) -> str:
    """両脚を、股関節ピッチ軸の受動ヒンジ 1 つ（脚全体が 1 つの剛体）として作る。脚の外形箱は、床と衝突する。
    ヒンジの向き: 角度が負で、脚の先が下がる。0 は後方水平（ロック姿勢）。"""
    lay = layout(p, duck)
    dx, dz = lay["duck_x"], lay["base_z"]
    names = list(duck.leg_parts)
    hull = p.duck_shape == "hull"
    out = []
    for side, idx in (("l", LEG_L), ("r", LEG_R)):
        sign = 1.0 if side == "l" else -1.0
        hy = sign * abs(
            duck.bodies[LEG_L[1]]["com"][1]
        )  # 股関節の y: roll_to_pitch 部品の重心の y
        subs = []
        for k, i in enumerate(idx):
            b = duck.bodies[i]
            com = b["com"]
            I = b["inertia_about_com"]
            full = (I[0][0], I[1][1], I[2][2], I[0][1], I[0][2], I[1][2])
            rel = (com[0] - HIP_X, com[1] - hy, com[2] - HIP_Z)
            if hull:
                subs.append(
                    f'<body pos="{_fmt(rel)}"><inertial pos="0 0 0" mass="{b["mass"]:.9g}" fullinertia="{_fmt(full)}"/></body>'
                )
                continue
            bb = duck.leg_parts[names[k]]
            lo, hi = bb["min"], bb["max"]
            y0, y1 = (lo[1], hi[1]) if side == "l" else (-hi[1], -lo[1])
            c = ((lo[0] + hi[0]) / 2, (y0 + y1) / 2, (lo[2] + hi[2]) / 2)
            half = ((hi[0] - lo[0]) / 2, (y1 - y0) / 2, (hi[2] - lo[2]) / 2)
            subs.append(
                f'<body pos="{_fmt(rel)}"><inertial pos="0 0 0" mass="{b["mass"]:.9g}" fullinertia="{_fmt(full)}"/>'
                f'<geom type="box" size="{_fmt(half)}" pos="{_fmt((c[0] - com[0], c[1] - com[1], c[2] - com[2]))}" '
                f'rgba="0.9 0.5 0.15 1" friction="0.6 0.005 0.0001" solref="0.004 1" margin="0.001" gap="0.001" mass="1e-9"/></body>'
            )
        hulls_xml = (
            _hull_geoms(duck, idx, (-HIP_X, -hy, -HIP_Z), visual, f"hl_{side}_", "leg")
            if hull
            else ""
        )
        out.append(
            f'<body name="leg_{side}" pos="{_fmt((dx + HIP_X, hy, dz + HIP_Z))}">'
            f'<joint name="hip_{side}" type="hinge" axis="0 1 0" range="-100 17" limited="true" '
            f'frictionloss="{cfg.get("friction", 0.0)}" damping="{cfg.get("damping", 0.0)}"/>'
            + "".join(subs)
            + hulls_xml
            + "</body>"
        )
    return "".join(out)


def build_mjcf(
    p: CarriageParams,
    duck: Duck,
    steps: tuple[tuple, ...] = (),
    servo_forcerange: float = 100.0,
    armature: float = 0.0,
    start_x: float = 0.0,
    visual: bool = False,
    slope_deg: float = 0.0,
    passive_legs: dict | None = None,
    slope_side_deg: float = 0.0,
) -> str:
    """steps: (x の中心, 幅, 高さ) の敷居。y は ±0.5m。visual=True は、動画用の見た目の箱（衝突・質量なし）を足す。

    slope_deg: 床を、機首上げを + として傾ける（台車も床に沿って置く。start_x は 0 のみ）。
    slope_side_deg: 床を横（x 軸まわり）に傾ける（左側が上がる向きが +）。slope_deg とは同時に使わない。
    passive_legs: None なら脚は台車に固定（関節ロック）。dict なら、両脚を股関節のピッチ軸まわりの受動ヒンジにする
      （トルクなし。friction=クーロン摩擦 [N·m]、damping=粘性 [N·m·s/rad]。脚は 1 つの剛体で、ひざ・足首は固定のまま）。
    """
    lay = layout(p, duck)
    r, rc = p.wheel_r, p.caster_r
    z0 = r  # 台車の原点の高さ（車輪軸）
    body_lines = []
    hull = p.duck_shape == "hull"
    assert not hull or duck.hulls, "duck_v2_hulls.json がない（extract_duck_hulls.py）"
    leg_idx = set(LEG_L + LEG_R) if passive_legs is not None else set()
    for i, b in enumerate(duck.bodies):
        if i in leg_idx:
            continue
        I = b["inertia_about_com"]
        full = (I[0][0], I[1][1], I[2][2], I[0][1], I[0][2], I[1][2])
        pos = (lay["duck_x"] + b["com"][0], b["com"][1], lay["base_z"] + b["com"][2])
        body_lines.append(
            f'<body name="duck{i}" pos="{_fmt(pos)}">'
            f'<inertial pos="0 0 0" mass="{b["mass"]:.9g}" fullinertia="{_fmt(full)}"/></body>'
        )
    if passive_legs is not None:
        body_lines.append(_passive_legs(p, duck, passive_legs, visual))
    casters = ""
    for i, x in enumerate(p.caster_xs):
        geom = (
            f'<geom name="caster{i}" type="sphere" size="{rc}" mass="{p.caster_mass}" '
            f'friction="{p.mu_caster} 0.0005 0.0001" solref="0.004 1" margin="0.001" gap="0.001" priority="1"/>'
        )
        if p.caster_spring is None:
            casters += f'<body name="cb{i}" pos="{x:.6f} 0 {rc - r:.6f}">{geom}</body>'
        else:  # バネ式: 伸びきった位置（q=0）が、剛結合の位置より preload だけ低い。q は縮み（上向き）
            if p.caster_static_load is not None:  # 予荷重つきの型
                p0 = p.caster_static_load - p.caster_spring * p.caster_protrusion
                assert p0 >= 0, "静荷重が、k × 突き出しより小さい"
                casters += (
                    f'<body name="cb{i}" pos="{x:.6f} 0 {rc - r - p.caster_protrusion:.6f}">'
                    f'<joint name="cj{i}" type="slide" axis="0 0 1" range="0 {p.caster_travel}" limited="true" '
                    f'stiffness="{p.caster_spring}" springref="{-p0 / p.caster_spring:.9f}" damping="{p.caster_damping}" '
                    f'frictionloss="{p.caster_friction}" solreflimit="0.004 1"/>{geom}</body>'
                )
            else:
                casters += (
                    f'<body name="cb{i}" pos="{x:.6f} 0 {rc - r - p.caster_preload:.6f}">'
                    f'<joint name="cj{i}" type="slide" axis="0 0 1" range="0 {p.caster_travel}" limited="true" '
                    f'stiffness="{p.caster_spring}" damping="{p.caster_damping}"/>{geom}</body>'
                )
    wheels = ""
    acts = ""
    for side, y in (("l", p.track / 2), ("r", -p.track / 2)):
        wheels += (
            f'<body name="w{side}" pos="0 {y} 0"><joint name="j{side}" axis="0 1 0" armature="{armature}" damping="0.0005"/>'
            f'<geom name="wheel_{side}" type="cylinder" size="{r} {p.wheel_halfwidth}" euler="90 0 0" mass="{p.wheel_mass}" '
            f'friction="{p.mu_wheel} 0.003 0.0001" solref="0.004 1" margin="0.001" gap="0.001" priority="1"/></body>'
        )
        acts += (
            f'<velocity name="a{side}" joint="j{side}" kv="{p.kv}" ctrllimited="true" ctrlrange="-200 200" '
            f'forcelimited="true" forcerange="-{servo_forcerange} {servo_forcerange}"/>'
        )
    deck_z = p.deck_top - r - 0.003  # デッキ板の中心の高さ（厚さ 6mm）
    servo_boxes = "".join(
        f'<geom type="box" size="0.012 0.0115 0.0143" pos="0 {s * (p.track / 2 - 0.02):.4f} {deck_z - 0.0143 - 0.003:.4f}" mass="{p.servo_mass}" contype="0" conaffinity="0"/>'
        for s in (1, -1)
    )
    step_geoms = ""
    for i, st in enumerate(steps):
        x, w, h = st[:3]
        ramp = (
            st[3] if len(st) > 3 else 0.0
        )  # 手前に、長さ ramp のスロープ（縁の面取り・毛足の近似）
        soft = (
            st[4] if len(st) > 4 else False
        )  # やわらかい接触（カーペットの沈みの近似）
        solref = "0.02 1" if soft else "0.004 1"
        step_geoms += (
            f'<geom name="step{i}" type="box" size="{w / 2} 0.5 {h / 2}" pos="{x} 0 {h / 2}" '
            f'friction="1.0 0.005 0.0001" solref="{solref}"/>'
        )
        if ramp > 0:
            ln = math.hypot(ramp, h)
            ang = math.degrees(math.atan2(h, ramp))
            step_geoms += (
                f'<geom name="stepramp{i}" type="box" size="{ln / 2} 0.5 0.002" '
                f'pos="{x - w / 2 - ramp / 2} 0 {h / 2 - 0.002}" euler="0 {-ang} 0" '
                f'friction="1.0 0.005 0.0001" solref="{solref}"/>'
            )
    assert not (slope_deg and slope_side_deg), "傾斜は、前後か横のどちらか一方"
    beta = -slope_deg  # 床・台車の、y 軸まわりの回転 [°]（機首上げの坂は beta<0）
    euler = f"{slope_side_deg} {beta} 0"
    ticks = (
        f'<body euler="{euler}">'
        + "".join(
            f'<geom type="box" size="0.002 0.3 0.0005" pos="{x / 10:.1f} 0 0.0005" rgba="0.3 0.3 0.3 1" contype="0" conaffinity="0"/>'
            for x in range(-20, 121)
        )
        + "</body>"
        if visual
        else ""
    )
    nb = (math.sin(math.radians(beta)), math.cos(math.radians(beta)))  # 床の法線の x, z
    chassis_pos = (
        f"{start_x} 0 {z0}"
        if slope_deg == 0
        else f"{z0 * nb[0]:.6f} 0 {z0 * nb[1]:.6f}"
    )
    vis_opts = (
        '<visual><headlight ambient="0.5 0.5 0.5" diffuse="0.7 0.7 0.7" specular="0.1 0.1 0.1"/>'
        '<global offwidth="640" offheight="400"/></visual>'
        if visual
        else ""
    )
    floor_rgba = ' rgba="0.82 0.84 0.86 1"' if visual else ""
    contacts = ""
    if hull:
        # 脚（受動ヒンジ）は胴体の子なので、デッキ（胴体の geom）とは、既定では衝突しない → 明示の組で足す。
        # 脚と胴体・頭の凸包は、股関節の付け根で重なるので除く。
        ex = (
            '<exclude body1="shape" body2="leg_l"/><exclude body1="shape" body2="leg_r"/>'
            if passive_legs is not None
            else ""
        )
        pairs = ""
        if passive_legs is not None:
            for side, idx in (("l", LEG_L), ("r", LEG_R)):
                for i in idx:
                    for k in range(len(duck.hulls[duck.bodies[i]["name"]])):
                        pairs += f'<pair geom1="hl_{side}_{i}_{k}" geom2="deck"/>'
        contacts = f"<contact>{ex}{pairs}</contact>"
    hull_assets = _hull_assets(duck) if hull else ""
    return f"""<mujoco model="duck_cart">
  <option timestep="0.0005" gravity="0 0 -{G}" integrator="implicitfast" cone="elliptic" impratio="5"/>
  {vis_opts}
  {hull_assets}
  <worldbody>
    <geom name="floor" type="plane" size="20 5 0.1" euler="{euler}" friction="1.0 0.005 0.0001" solref="0.004 1"{floor_rgba}/>
    {step_geoms}
    {ticks}
    <body name="chassis" pos="{chassis_pos}" euler="{euler}">
      <freejoint name="root"/>
      <geom name="deck" type="box" size="{p.deck_length / 2} {p.deck_halfwidth} 0.003" pos="0 0 {deck_z:.5f}" mass="{p.deck_mass}" contype="0" conaffinity="0"/>
      {servo_boxes}
      {casters}
      {wheels}
      {"".join(body_lines)}
      {_chassis_hulls(p, duck, passive_legs is not None, visual) if hull else ""}
      {_visual_geoms(p, duck, skip_legs=passive_legs is not None) if (visual and not hull) else ""}
    </body>
  </worldbody>
  {contacts}
  <actuator>{acts}</actuator>
</mujoco>"""
