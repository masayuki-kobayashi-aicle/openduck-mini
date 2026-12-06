"""脚の順運動学と、関節の回転方向（符号）の当てはめ。実機にも Pi にも触れない純粋な計算（標準ライブラリのみ）。

寸法は公式 `apirrone/Open_Duck_Mini` v2 の `mini_bdx/robots/open_duck_mini_v2/robot.xml`（MuJoCo）の
股ヨー〜足首の各リンクの位置・姿勢をそのまま写したもの。関節はすべて各リンク座標の z 軸まわり。

用語:
  raw   : サーボへ送る値＝読み戻した値（度）。HWI の符号補正より後ろの値
  theta : 公式モデルの関節角（度）。公式の方策の出力や初期姿勢の座標系
  signs : theta = signs * raw の符号（+1=公式どおり、-1=この実機は逆向き）。(股ピッチ, 膝, 足首)
"""

from __future__ import annotations

import itertools
import math
from dataclasses import dataclass
from typing import Callable

Vec = tuple[float, float, float]
Mat = list[list[float]]
Signs = tuple[int, int, int]

PARALLEL_TOL_DEG = 10.0  # これ以内なら「足裏が平行」。公式の初期姿勢も約 3° 傾く
FAR_BACK_M = 0.08  # 公式の初期姿勢の足位置より、これ以上後ろなら「大きく後ろ」
NORMAL_X_TOL_M = 0.03

# (関節名, 位置, 姿勢 quat(w,x,y,z))。先頭が体幹基準、末尾が足首。
_LEFT = (
    ("left_hip_yaw", (-0.019, 0.035, 0.0459409), (1, 0, 0, 0)),
    ("left_hip_roll", (0.01905, 0, -0.046015), (0.5, -0.5, -0.5, 0.5)),
    ("left_hip_pitch", (0.07415, 0, 0.03511), (0, 0.707107, 0, -0.707107)),
    ("left_knee", (0, -0.07865, 0.0001), (1, 0, 0, 0)),
    ("left_ankle", (0, -0.07865, 0.0001), (1, 0, 0, 0)),
)
_RIGHT = (
    ("right_hip_yaw", (-0.019, -0.035, 0.0459409), (1, 0, 0, 0)),
    ("right_hip_roll", (0.01905, 0, -0.046015), (0.5, -0.5, -0.5, 0.5)),
    ("right_hip_pitch", (-0.07415, 0, 0.03511), (0.707107, 0, 0.707107, 0)),
    ("right_knee", (0, 0.07865, 0.037), (0, 1, 0, 0)),
    ("right_ankle", (0, -0.07865, 0.0001), (1, 0, 0, 0)),
)
CHAINS = {"left": _LEFT, "right": _RIGHT}
_FOOT = ((0.0005, -0.036225, 0.01955), (0.707107, -0.707107, 0, 0))
# 公式 robot.xml の股ピッチの範囲（度）。短い側が「後ろ」（足を後ろへ引く向きは機構上あまり動かない）
HIP_PITCH_RANGE_DEG = {"left": (-70.0, 30.0), "right": (-30.0, 70.0)}
# 公式の初期姿勢（theta・度）: (股ピッチ, 膝, 足首)
OFFICIAL_INIT_DEG = {"left": (-36.0, 78.0, -45.0), "right": (36.0, 79.0, -46.0)}


def _quat_to_mat(w: float, x: float, y: float, z: float) -> Mat:
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def _mat_mul(a: Mat, b: Mat) -> Mat:
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def _mat_vec(a: Mat, v: Vec) -> Vec:
    return tuple(sum(a[i][k] * v[k] for k in range(3)) for i in range(3))  # type: ignore[return-value]


def _rot_z(rad: float) -> Mat:
    c, s = math.cos(rad), math.sin(rad)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


@dataclass(frozen=True)
class FootPose:
    x: float  # 体幹基準の前後（前が +）[m]
    z: float  # 体幹基準の上下 [m]
    tilt_deg: float  # 足裏の前後の傾き。0 で水平


def foot_pose(leg: str, theta_deg: dict[str, float]) -> FootPose:
    """theta_deg: 関節名 -> 公式モデルの角度（度）。未指定の関節は 0。"""
    rot: Mat = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    pos: Vec = (0.0, 0.0, 0.0)
    for name, offset, quat in CHAINS[leg]:
        moved = _mat_vec(rot, offset)
        pos = (pos[0] + moved[0], pos[1] + moved[1], pos[2] + moved[2])
        rot = _mat_mul(_mat_mul(rot, _quat_to_mat(*quat)), _rot_z(math.radians(theta_deg.get(name, 0.0))))
    moved = _mat_vec(rot, _FOOT[0])
    pos = (pos[0] + moved[0], pos[1] + moved[1], pos[2] + moved[2])
    rot = _mat_mul(rot, _quat_to_mat(*_FOOT[1]))
    return FootPose(pos[0], pos[2], math.degrees(math.atan2(rot[0][2], rot[2][2])))


def pose_from_raw(leg: str, raw: tuple[float, ...], signs: Signs) -> FootPose:
    """raw=(股ピッチ, 膝, 足首) をサーボの読み値（度）として、符号仮説 signs で足の姿勢を出す。"""
    names = (f"{leg}_hip_pitch", f"{leg}_knee", f"{leg}_ankle")
    return foot_pose(leg, {n: s * r for n, s, r in zip(names, signs, raw)})


def _reference_x(leg: str) -> float:
    return pose_from_raw(leg, OFFICIAL_INIT_DEG[leg], (1, 1, 1)).x


# 足の状態の判定。どれも「公式の符号なら起きないこと」ではなく、観察した状態の言い換え。
def _parallel(leg: str, p: FootPose) -> bool:
    return abs(p.tilt_deg) <= PARALLEL_TOL_DEG


def _tilted(leg: str, p: FootPose) -> bool:
    return abs(p.tilt_deg) > PARALLEL_TOL_DEG


def _far_back(leg: str, p: FootPose) -> bool:
    return p.x <= _reference_x(leg) - FAR_BACK_M


def _normal(leg: str, p: FootPose) -> bool:
    return _parallel(leg, p) and abs(p.x - _reference_x(leg)) <= NORMAL_X_TOL_M


CHECKS: dict[str, Callable[[str, FootPose], bool]] = {
    "parallel": _parallel, "tilted": _tilted, "far_back": _far_back, "normal": _normal,
}


@dataclass(frozen=True)
class Observation:
    """保持試験 1 回。raw はサーボへ送った値、expect は脚ごとに観察した足の状態（CHECKS のキー）。"""

    label: str
    raw: dict[str, tuple[float, float, float]]
    expect: dict[str, str]


# 2026-11-30 の保持試験（10-pre-walk-handoff.md の観察表）。S1/S2 の足の位置は定量記録がなく、停止位置だけを使う。
OBSERVATIONS = (
    Observation("A 公式の指令そのまま", {"left": (-36, 78, -45), "right": (36, 79, -46)},
                {"left": "parallel", "right": "tilted"}),
    Observation("S3 膝・足首の 4 関節を反転した指令", {"left": (-36, -78, 45), "right": (36, -79, 45.6)},
                {"left": "far_back", "right": "normal"}),
)

# 股ピッチの停止位置（raw・度）。後ろへ引く向きの機構の端で止まったもの（S1 右 -13.5 / S2 左 +12.3 / 手で動かした範囲）。
HIP_BACK_STOP_RAW = {"left": 12.3, "right": -13.5}


def hip_stop_is_back(leg: str, hip_sign: int) -> bool:
    """この符号なら、止まった位置は公式モデルで「後ろ」側（可動範囲の短い側）にあるか。"""
    lo, hi = HIP_PITCH_RANGE_DEG[leg]
    theta = hip_sign * HIP_BACK_STOP_RAW[leg]
    return (theta > 0) == (abs(hi) < abs(lo))


def consistent_leg_signs(leg: str, observations=OBSERVATIONS) -> list[Signs]:
    """脚 1 本の符号 8 通りのうち、全観察と股の停止位置に矛盾しないもの。"""
    found = []
    for signs in itertools.product((1, -1), repeat=3):
        if not hip_stop_is_back(leg, signs[0]):
            continue
        if all(CHECKS[o.expect[leg]](leg, pose_from_raw(leg, o.raw[leg], signs)) for o in observations):
            found.append(signs)
    return found


def consistent_signs(observations=OBSERVATIONS) -> dict[str, list[Signs]]:
    """左右（8×8=64 通り。脚は独立なので脚ごとに絞る）で矛盾しない符号。"""
    return {leg: consistent_leg_signs(leg, observations) for leg in ("left", "right")}


def _limits(joint: dict) -> tuple[float | None, float | None]:
    """sweep の 1 関節の結果から (下端, 上端)。端に当たらなかった側は None。"""
    lo, hi = joint.get("minus", {}), joint.get("plus", {})
    return (lo.get("limit_deg") if lo.get("reason") == "stall" else None,
            hi.get("limit_deg") if hi.get("reason") == "stall" else None)


def mirror_report(sweep_joints: dict[str, dict]) -> dict[str, dict[str, float | None]]:
    """pose_tool の sweep 結果（`joints`）で、左右の端が鏡像になっているかを度で返す。

    公式の符号どおり（右の膝・足首は HWI が反転済み）なら、膝・足首は左右で同じ値、
    股ピッチは右 = −左 の関係になる。差が小さい（目安 ±3° 以内）ならゼロ点・符号は左右で揃っている。
    差が大きい関節は、サーボ中点の取り直し（校正）か符号の見直し対象。None は端に当たらず比べられない。
    """
    report: dict[str, dict[str, float | None]] = {}
    for key in ("hip_pitch", "knee", "ankle"):
        left, right = sweep_joints.get(f"left_{key}"), sweep_joints.get(f"right_{key}")
        if not left or not right:
            continue
        (l_lo, l_hi), (r_lo, r_hi) = _limits(left), _limits(right)
        if key == "hip_pitch":  # 右の下端は左の上端の鏡像
            pairs = {"minus": (r_lo, -l_hi if l_hi is not None else None), "plus": (r_hi, -l_lo if l_lo is not None else None)}
        else:
            pairs = {"minus": (r_lo, l_lo), "plus": (r_hi, l_hi)}
        report[key] = {side: (None if a is None or b is None else round(a - b, 2)) for side, (a, b) in pairs.items()}
    return report


def propose_knee_offset_deg(sweep_joints: dict[str, dict]) -> float | None:
    """左膝の伸び切り（下端）を、右膝の伸び切りに揃えるための `joints_offsets.left_knee`（度）。

    HWI は 読み戻し角 = raw - offset なので、offset = 左の端 - 右の端 にすると、左の端が右の端と同じ角度に読める。
    どちらかの端が測れていない（端に当たらなかった）ときは None。右膝を基準にするのは、右は端が 0 付近に出ていて
    直立の膝（伸び切り）と整合しているため。
    """
    left, right = sweep_joints.get("left_knee"), sweep_joints.get("right_knee")
    if not left or not right:
        return None
    (l_lo, _), (r_lo, _) = _limits(left), _limits(right)
    return None if l_lo is None or r_lo is None else round(l_lo - r_lo, 2)
