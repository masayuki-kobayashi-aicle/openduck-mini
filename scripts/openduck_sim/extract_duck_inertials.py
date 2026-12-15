"""上流 `robot.xml`（Open Duck Mini v2）から、載せる姿勢の剛体データを取り出して JSON にする（1 回だけ走らせるツール）。

出典: apirrone/Open_Duck_Mini（Apache License 2.0）の
`mini_bdx/robots/open_duck_mini_v2/robot.xml` と、同じ場所の STL（形状の外形だけを使う）。
上流のファイルそのものはコピーせず、質量・重心・慣性・外形の数値（事実）だけを `data/duck_v2_legs_back.json` に書く。

使い方（上流の robot.xml と STL を 1 つのディレクトリに置く）:
    python extract_duck_inertials.py <上流のディレクトリ> [出力先 JSON]

姿勢（両脚を後ろへ水平に伸ばす）:
    股ピッチを可動域の端（-1.22 rad）に倒し、膝で、すねを水平にする。足首は 0。
    （股ピッチの可動域が約 70° なので、太ももだけでは水平にならない。すねで補う）
    右脚は、左脚の鏡像になる符号で与える（鏡像の誤差を検証する）。
脚の関節はロックされた剛体として近似する（質量・慣性はそのまま、関節は動かさない）。
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import mujoco
import numpy as np

HIP_PITCH = -1.22173  # 左脚の股ピッチ（可動域の端）。右脚は符号反転
LEG_BODIES = (
    "hip_roll_assembly",
    "left_roll_to_pitch_assembly",
    "knee_and_ankle_assembly",
    "knee_and_ankle_assembly_2",
    "foot_assembly",
    "hip_roll_assembly_2",
    "right_roll_to_pitch_assembly",
    "knee_and_ankle_assembly_3",
    "knee_and_ankle_assembly_4",
    "foot_assembly_2",
)
LEFT_LEG = LEG_BODIES[:5]
RIGHT_LEG = LEG_BODIES[5:]
HEAD_BODIES = (
    "neck_pitch_assembly",
    "head_pitch_to_yaw",
    "neck_yaw_assembly",
    "head_assembly",
    "left_antenna_holder",
    "right_antenna_holder",
)


def _mesh_points(m: mujoco.MjModel, d: mujoco.MjData, body_names) -> np.ndarray:
    pts = []
    for g in range(m.ngeom):
        if m.body(m.geom_bodyid[g]).name in body_names:
            a = m.geom_dataid[g]
            v = m.mesh_vert[m.mesh_vertadr[a] : m.mesh_vertadr[a] + m.mesh_vertnum[a]]
            pts.append(v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    return np.vstack(pts)


def _pose(m, d, q):
    d.qpos[:] = 0
    for k, v in q.items():
        d.qpos[m.joint(k).qposadr[0]] = v
    mujoco.mj_forward(m, d)


def _shank_dz(m, d, knee):
    _pose(m, d, {"left_hip_pitch": HIP_PITCH, "left_knee": knee})
    k = d.xpos[m.body("knee_and_ankle_assembly_2").id]
    a = d.xpos[m.body("foot_assembly").id]
    return a[2] - k[2]


def solve_pose(m, d) -> tuple[dict, float]:
    """すねが水平になる膝角（二分法）と、足首角を求め、左右の関節角と鏡像の誤差を返す。"""
    lo, hi = -1.5, 0.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        if _shank_dz(m, d, mid) > 0:  # すねの先が上がっている → 膝を戻す
            lo = mid
        else:
            hi = mid
    knee = 0.5 * (lo + hi)
    # 足首: 足裏の板を寝かせる向きのうち、足の最下点が高いほうを選ぶ（可動域 ±1.5708 の内）
    ankle, best_z = 0.0, -1e9
    for a in np.linspace(-1.5708, 1.5708, 25):
        _pose(m, d, {"left_hip_pitch": HIP_PITCH, "left_knee": knee, "left_ankle": a})
        z = _mesh_points(m, d, ["foot_assembly"])[:, 2].min()
        if z > best_z + 1e-9:
            ankle, best_z = float(a), z
    # 右脚は、鏡像（y 反転）になる符号を探す
    best = None
    for sp in (1, -1):
        for sk in (1, -1):
            for sa in (1, -1):
                q = {
                    "left_hip_pitch": HIP_PITCH,
                    "left_knee": knee,
                    "left_ankle": ankle,
                    "right_hip_pitch": sp * HIP_PITCH,
                    "right_knee": sk * knee,
                    "right_ankle": sa * ankle,
                }
                _pose(m, d, q)
                err = 0.0
                for lb, rb in zip(LEFT_LEG, RIGHT_LEG):
                    pl, pr = d.xipos[m.body(lb).id], d.xipos[m.body(rb).id]
                    err = max(
                        err, abs(pl[0] - pr[0]), abs(pl[1] + pr[1]), abs(pl[2] - pr[2])
                    )
                if best is None or err < best[0]:
                    best = (err, q)
    assert best[0] < 2e-3, f"右脚が左脚の鏡像にならない: {best[0]}"
    return best[1], best[0]


def main(src: Path, out: Path) -> None:
    m = mujoco.MjModel.from_xml_path(str(src / "robot.xml"))
    d = mujoco.MjData(m)
    q, mirror_err = solve_pose(m, d)
    _pose(m, d, q)
    base = m.body("base").id
    R0, p0 = (
        d.xmat[base].reshape(3, 3),
        d.xpos[base],
    )  # 機体の原点（胴体の基準）を原点に取り直す

    bodies = []
    for b in range(1, m.nbody):
        if m.body_mass[b] < 1e-6:
            continue
        R = d.ximat[b].reshape(3, 3)  # 慣性主軸の向き（world）
        I_world = R @ np.diag(m.body_inertia[b]) @ R.T
        I_base = R0.T @ I_world @ R0
        bodies.append(
            {
                "name": m.body(b).name,
                "mass": float(m.body_mass[b]),
                "com": (R0.T @ (d.xipos[b] - p0)).round(6).tolist(),
                "inertia_about_com": I_base.round(10).tolist(),
            }
        )

    def bbox(names):
        P = (_mesh_points(m, d, names) - p0) @ R0
        return {"min": P.min(0).round(4).tolist(), "max": P.max(0).round(4).tolist()}

    trunk = bbox(["trunk_assembly"])
    legs = bbox(LEG_BODIES)
    head = bbox(HEAD_BODIES)
    # 脚ごとの外形（左脚だけ。右は鏡像）
    data = {
        "source": "apirrone/Open_Duck_Mini branch v2 mini_bdx/robots/open_duck_mini_v2/robot.xml (Apache-2.0)",
        "frame": "x 前, y 左, z 上。原点は上流の base 座標（胴体）。単位 m, kg, kg·m²",
        "pose": {k: round(float(v), 5) for k, v in q.items()},
        "mirror_error_m": round(float(mirror_err), 6),
        "total_mass_kg": round(float(sum(b["mass"] for b in bodies)), 5),
        "bodies": bodies,
        "bbox": {"trunk": trunk, "legs": legs, "head": head},
        "left_leg_parts_bbox": {
            n: bbox([n]) for n in LEFT_LEG
        },  # 右脚は y を反転した鏡像（誤差 mirror_error_m）
        "group_mass_kg": {
            "legs": round(
                float(sum(b["mass"] for b in bodies if b["name"] in LEG_BODIES)), 5
            ),
            "head_and_neck": round(
                float(sum(b["mass"] for b in bodies if b["name"] in HEAD_BODIES)), 5
            ),
        },
    }
    out.write_text(json.dumps(data, indent=1, ensure_ascii=False) + "\n")
    print(
        json.dumps(
            {
                k: data[k]
                for k in (
                    "pose",
                    "mirror_error_m",
                    "total_mass_kg",
                    "bbox",
                    "group_mass_kg",
                )
            },
            indent=1,
        )
    )


if __name__ == "__main__":
    src = Path(sys.argv[1])
    out = (
        Path(sys.argv[2])
        if len(sys.argv) > 2
        else Path(__file__).parent / "data" / "duck_v2_legs_back.json"
    )
    main(src, out)
