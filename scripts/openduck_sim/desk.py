"""机上の判定（シミュレーションと比べるための式）。`a/g < d/h`（d: 重心の足元から、倒れる辺までの水平距離、h: 重心高さ）。

倒れる辺は、接地点（車輪 2 点とキャスター）の凸包の辺。向きごとに、重心から出る光線が凸包の辺と交わる距離を d とする。
Issue #22 の「内接円半径 r」版（質点近似）も出す。向きによっては、内接円より遠い辺で倒れるので、向きごとの値のほうが正確。
"""

from __future__ import annotations

import math

import mujoco

from .model import CarriageParams, Duck, build_mjcf


def static_com(p: CarriageParams, duck: Duck) -> tuple[float, float, float]:
    """(x, z, 全質量)。x は車輪軸から、z は床から。"""
    m = mujoco.MjModel.from_xml_string(build_mjcf(p, duck))
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    c = d.subtree_com[m.body("chassis").id]
    return float(c[0]), float(c[2]), float(m.body_subtreemass[m.body("chassis").id])


def support_points(p: CarriageParams) -> list[tuple[float, float]]:
    pts = [(0.0, p.track / 2), (0.0, -p.track / 2)]
    pts += [(x, 0.0) for x in p.caster_xs]
    return pts


def hull(points):
    pts = sorted(set(points))
    if len(pts) <= 2:
        return pts

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for q in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], q) <= 0:
            lower.pop()
        lower.append(q)
    for q in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], q) <= 0:
            upper.pop()
        upper.append(q)
    return lower[:-1] + upper[:-1]


def ray_distance(poly, origin, direction) -> float:
    """origin から direction（単位ベクトル）へ進んで、凸多角形の境界に当たるまでの距離。外にいれば 0。"""
    best = math.inf
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        ex, ey = b[0] - a[0], b[1] - a[1]
        den = direction[0] * ey - direction[1] * ex
        if abs(den) < 1e-12:
            continue
        t = ((a[0] - origin[0]) * ey - (a[1] - origin[1]) * ex) / den
        u = (
            (a[0] - origin[0]) * direction[1] - (a[1] - origin[1]) * direction[0]
        ) / den
        if t >= 0 and -1e-9 <= u <= 1 + 1e-9:
            best = min(best, t)
    return 0.0 if best is math.inf else best


def edge_distance(poly, point) -> float:
    """点から、各辺（直線）までの距離の最小（点が凸包の内側のとき、最も近い辺までの距離）。"""
    best = math.inf
    n = len(poly)
    for i in range(n):
        a, b = poly[i], poly[(i + 1) % n]
        ex, ey = b[0] - a[0], b[1] - a[1]
        L = math.hypot(ex, ey)
        best = min(best, abs(ex * (point[1] - a[1]) - ey * (point[0] - a[0])) / L)
    return best


def inradius(poly) -> float:
    """凸多角形の最大内接円の半径（格子で探す）。三角形なら 2A/周長 に一致する。"""
    xs = [q[0] for q in poly]
    ys = [q[1] for q in poly]
    best = 0.0
    n = 80
    for i in range(n + 1):
        for j in range(n + 1):
            pt = (
                min(xs) + (max(xs) - min(xs)) * i / n,
                min(ys) + (max(ys) - min(ys)) * j / n,
            )
            if ray_distance(poly, pt, (1.0, 0.0)) > 0:
                best = max(best, edge_distance(poly, pt))
    return best


def desk_limits(p: CarriageParams, duck: Duck) -> dict:
    cx, cz, mass = static_com(p, duck)
    poly = hull(support_points(p))
    o = (cx, 0.0)
    d_front = ray_distance(poly, o, (1.0, 0.0))
    d_back = ray_distance(poly, o, (-1.0, 0.0))
    d_side = ray_distance(poly, o, (0.0, 1.0))
    d_min = edge_distance(poly, o)
    r_in = inradius(poly)
    return {
        "com_x_from_axle_m": cx,
        "com_height_m": cz,
        "mass_kg": mass,
        "inside_support": d_front > 0 and d_back > 0,
        "a_accel_tip_g": d_back / cz,  # 前進の加速で後ろへ倒れる限界（a/g）
        "a_brake_tip_g": d_front / cz,  # 前進の減速で前へ倒れる限界
        "a_lateral_g": d_side / cz,
        "a_min_edge_g": d_min / cz,
        "a_incircle_g": r_in / cz,  # Issue #22 の r/h（内接円）
    }


def clearances(p: CarriageParams, duck: Duck) -> dict:
    """脚の外形（上流のメッシュの外形箱）と、床・デッキ・車輪の間隔（m）。

    脚は後ろへ水平に出ているが、すね・太ももの箱は胴体の底より下に出る。外形箱は、実形状より大きめ（安全側）。
    """
    from .model import layout

    lay = layout(p, duck)
    dx = lay["duck_x"]  # 機体の原点の x（車輪軸が 0）
    z_base = lay["base_z"] + p.wheel_r  # 機体の原点の、床からの高さ
    legs = duck.bbox_legs
    leg_low = z_base + legs["min"][2]
    leg_rear = dx + legs["min"][0]
    # 車輪（x: ±r、y: track/2 ± 幅/2）と、脚の部品の箱との、y 方向の間隔（x が重なるものだけ）
    w0, w1 = p.track / 2 - p.wheel_halfwidth, p.track / 2 + p.wheel_halfwidth
    gaps = []
    for name, bb in duck.leg_parts.items():
        x0, x1 = dx + bb["min"][0], dx + bb["max"][0]
        y_lo, y_hi = (
            bb["min"][1],
            bb["max"][1],
        )  # 左脚の箱の y の範囲（左の車輪と比べる）
        z0 = z_base + bb["min"][2]
        if (
            x1 > -p.wheel_r and x0 < p.wheel_r and z0 < 2 * p.wheel_r
        ):  # 車輪と、x・z が重なる
            gaps.append(max(w0 - y_hi, y_lo - w1))  # 負なら、y が重なる（干渉）
    rear_support = min([0.0] + list(p.caster_xs))
    # 後ろへ倒れる向き（機首上げ）に、後ろの支えを軸に回したとき、脚が床に着く角度
    corners = []
    for bb in duck.leg_parts.values():
        corners.append((dx + bb["min"][0], z_base + bb["min"][2]))
    tilt_deg = None
    for k in range(0, 600):
        th = math.radians(k * 0.1)
        zs = [
            (c[1] * math.cos(th) + (c[0] - rear_support) * math.sin(th))
            for c in corners
        ]
        if min(zs) <= 0:
            tilt_deg = k * 0.1
            break
    return {
        "leg_lowest_above_floor_m": leg_low,
        "leg_rear_tip_x_from_axle_m": leg_rear,
        "wheel_to_leg_y_gap_m": min(gaps) if gaps else None,
        "deck_edge_to_leg_y_gap_m": (
            min(
                abs(bb["min"][1])
                for bb in duck.leg_parts.values()
                if bb["min"][2] + z_base < p.deck_top
            )
            - p.deck_halfwidth
            if any(bb["min"][2] + z_base < p.deck_top for bb in duck.leg_parts.values())
            else None
        ),
        "tilt_to_leg_touch_deg": tilt_deg,
    }


def max_wheel_step(wheel_r: float, mu: float) -> float:
    """摩擦だけで、駆動輪が垂直の段差の角を登れる最大の高さ h（m）。

    角の接触の法線が鉛直から θ（cos θ = (r-h)/r）傾くとき、車輪を前へ押せる条件は μ ≥ tan θ。
    よって h ≤ r·(1 − 1/√(1+μ²))。他の部品が押してくれる分は含まない（車輪が先頭のときの下限）。
    """
    return wheel_r * (1.0 - 1.0 / math.sqrt(1.0 + mu * mu))


def static_stability(p: CarriageParams, duck: Duck) -> dict:
    """電源オフ（サーボのトルクなし、車輪は固定されているとみなす）の静的な安定。

    余裕 d [mm]: 重心の足元から、接地点の凸包の辺までの水平距離（前・後・横、最も近い辺）。
    傾斜面で倒れない最大角: 斜面の向きごとに atan(d/h)（h: 重心高さ）。滑り・車輪の転がりは含まない（別に見る）。
    重心高さ h・位置は、機体の脚を後ろへ水平に伸ばした姿勢のもの（脚の関節はロックされている前提）。
    """
    cx, cz, mass = static_com(p, duck)
    poly = hull(support_points(p))
    o = (cx, 0.0)
    d_front = ray_distance(poly, o, (1.0, 0.0))
    d_back = ray_distance(poly, o, (-1.0, 0.0))
    d_side = ray_distance(poly, o, (0.0, 1.0))
    d_min = edge_distance(poly, o) if d_front > 0 and d_back > 0 else 0.0

    def ang(d):
        return math.degrees(math.atan2(d, cz))

    return {
        "margin_front_mm": d_front * 1000,
        "margin_back_mm": d_back * 1000,
        "margin_side_mm": d_side * 1000,
        "margin_min_mm": d_min * 1000,
        "slope_nose_down_deg": ang(d_front),  # 機首を下にして坂に置いたとき
        "slope_nose_up_deg": ang(d_back),
        "slope_sideways_deg": ang(d_side),
        "slope_worst_deg": ang(d_min),
        "com_height_mm": cz * 1000,
    }
