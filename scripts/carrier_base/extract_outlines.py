"""3D モデルから、レイアウト図に使う外形線と数値だけを取り出す（1 回だけ走らせる。結果は outlines.json）。

使い方（どちらも読むだけ。元のモデルはリポジトリに入れない）:
    uv run --with numpy,matplotlib,pillow,mujoco python scripts/carrier_base/extract_outlines.py \
        <wheel_calibrated_mm.stl> <wheel_calibrated_color_mm.ply> <上流の open_duck_mini_v2 ディレクトリ>

出典:
- 車輪アッシー: オーナーの 3D スキャン（mm。実測に合わせて縮尺を補正済み）
- duck: apirrone/Open_Duck_Mini `v2`（b23317a、Apache-2.0）の robot.xml と STL。質量・重心・外形の数値だけを使う

座標（アッシー）: 原点 = 車輪の中心。x = モーターの箱の向き、out = 湾曲した外側の面の向き、
drop = ケースの閉じた面（台に付く面）から下向きの距離。スキャンは車輪が上なので、上下を逆にする。
"""

import json
import sys
from pathlib import Path

import contourpy
import mujoco
import numpy as np
from PIL import Image, ImageDraw

HERE = Path(__file__).parent
LONG_AXIS_DEG = 118.0  # スキャン座標での、ケースの長手方向（校正時に求めた値）
WHEEL_X, WHEEL_Y, CASE_FACE_Z = 16.0, 2.9, -1.5  # 車輪の中心と、ケースの閉じた面（メッシュから）


def silhouette(tris, s=4, eps=0.4):
    """三角形の束（n,3,2）の影の外形線。いちばん大きい輪郭だけ返す。"""
    lo = tris.min((0, 1)) - 2
    w, h = np.ceil((tris.max((0, 1)) + 2 - lo) * s).astype(int)
    im = Image.new("L", (int(w), int(h)))
    dr = ImageDraw.Draw(im)
    for t in (tris - lo) * s:
        dr.polygon([tuple(p) for p in t], fill=1, outline=1)
    lines = contourpy.contour_generator(z=np.asarray(im, float)).lines(0.5)
    line = max(lines, key=lambda p: abs(np.sum(p[:-1, 0] * p[1:, 1] - p[1:, 0] * p[:-1, 1])))
    return (simplify(line / s + lo, eps)).round(1).tolist()


def simplify(p, eps):
    """Douglas–Peucker（閉じた線は半分ずつ処理する）。"""

    def dp(q):
        if len(q) < 3:
            return q
        a, b = q[0], q[-1]
        n = np.linalg.norm(b - a) + 1e-9
        d = abs((b[0] - a[0]) * (q[:, 1] - a[1]) - (b[1] - a[1]) * (q[:, 0] - a[0])) / n
        i = int(d.argmax())
        return q[[0, -1]] if d[i] < eps else np.vstack([dp(q[: i + 1])[:-1], dp(q[i:])])

    m = len(p) // 2
    return np.vstack([dp(p[: m + 1])[:-1], dp(p[m:])])


def to_module(p):
    t = np.radians(LONG_AXIS_DEG)
    u, v = np.array([np.cos(t), np.sin(t)]), np.array([-np.sin(t), np.cos(t)])
    return np.stack(
        [-(p[..., :2] @ u - WHEEL_X), -(p[..., :2] @ v - WHEEL_Y), p[..., 2] - CASE_FACE_Z], -1
    )


def module(stl):
    raw = np.fromfile(stl, np.uint8)
    n = int(raw[80:84].view("<u4")[0])
    rec = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
    v = np.frombuffer(raw[84:].tobytes(), rec, n)["v"].astype(float)
    q = to_module(v)
    case = q[q[..., 2].max(1) < 52]
    pts = q.reshape(-1, 3)
    lo, hi = np.percentile(pts, [0.05, 99.95], axis=0)
    tyre = pts[pts[:, 2] > 88]
    return {
        "top": silhouette(q[..., :2]),
        "case_side": silhouette(case[..., [0, 2]]),
        "x_range": [round(float(lo[0]), 1), round(float(hi[0]), 1)],
        "out_range": [round(float(lo[1]), 1), round(float(hi[1]), 1)],
        "tyre_width": round(float(np.ptp(np.percentile(tyre[:, 1], [0.5, 99.5]))), 1),
        "drop_extended": round(float(hi[2]), 1),
    }


def render(ply, out):
    """実測の説明図に使う、アッシーの色つきの絵（外側の横・下・内側の横から）。"""
    with open(ply, "rb") as f:
        head = b""
        while not head.endswith(b"end_header\n"):
            head += f.readline()
        n = int(head.split(b"element vertex ")[1].split()[0])
        props = head.split(b"element face")[0].split(b"property ")[1:]
        ty = {b"float": "<f4", b"double": "<f8", b"uchar": "u1"}
        dt = np.dtype([(p.split()[1].decode(), ty[p.split()[0]]) for p in props])
        a = np.frombuffer(f.read(n * dt.itemsize), dt, n)
    q = to_module(np.stack([a["x"], a["y"], a["z"]], -1).astype(float))
    c = np.stack([a["red"], a["green"], a["blue"]], -1)
    s, m = 5, 10  # px/mm, 余白 mm
    for name, h, w, depth in (
        ("side", q[:, 0], -q[:, 2], q[:, 1]),
        ("top", q[:, 0], q[:, 1], q[:, 2]),
        ("inner", -q[:, 0], -q[:, 2], -q[:, 1]),  # 内側（モーターの箱の側）から。前が左になる
    ):
        x, y = ((h - h.min() + m) * s).astype(int), ((w.max() - w + m) * s).astype(int)
        im = np.full((y.max() + m * s, x.max() + m * s, 3), 255, np.uint8)
        o = np.argsort(depth)
        for dx in (0, 1):
            for dy in (0, 1):
                im[y[o] + dy, x[o] + dx] = np.clip(c[o] * 1.35, 0, 255)
        Image.fromarray(im).save(out / f"module_{name}.jpg", quality=85)
        ext = [h.min() - m, h.min() - m + im.shape[1] / s, w.max() + m - im.shape[0] / s, w.max() + m]
        yield name, [round(float(e), 1) for e in ext]


STAND = dict(  # 実機の Runtime の init_pos（立ち姿勢）。値だけを引用
    left_hip_yaw=0.002, left_hip_roll=0.053, left_hip_pitch=-0.63, left_knee=1.368, left_ankle=-0.784,
    right_hip_yaw=-0.003, right_hip_roll=-0.065, right_hip_pitch=0.635, right_knee=1.379, right_ankle=-0.796,
)  # fmt: skip
LEGS_BACK = dict(  # オーナー指定（2026-12-12）の「両脚を後ろへ水平に伸ばす」。PR #42 と同じ角度
    left_hip_pitch=-1.22173, left_knee=-0.34907, left_ankle=-1.5708,
    right_hip_pitch=1.22173, right_knee=-0.34907, right_ankle=-1.5708,
)  # fmt: skip
FEET = ("foot_assembly", "foot_assembly_2")


def duck(src, pose):
    m = mujoco.MjModel.from_xml_path(str(Path(src) / "robot.xml"))
    d = mujoco.MjData(m)
    for k, v in pose.items():
        d.qpos[m.joint(k).qposadr[0]] = v
    mujoco.mj_forward(m, d)
    b = m.body("base").id
    p0, R = d.xpos[b].copy(), d.xmat[b].reshape(3, 3)
    com = ((m.body_mass[:, None] * d.xipos).sum(0) / m.body_mass.sum() - p0) @ R * 1000
    groups = {"foot_l": [], "foot_r": [], "legs": [], "trunk": [], "head": []}
    for g in range(m.ngeom):
        a = m.geom_dataid[g]
        name = m.body(m.geom_bodyid[g]).name
        if a < 0:
            continue
        v = m.mesh_vert[m.mesh_vertadr[a] :][: m.mesh_vertnum[a]]
        f = m.mesh_face[m.mesh_faceadr[a] :][: m.mesh_facenum[a]]
        p = ((v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g] - p0) @ R * 1000 - com)[f]
        if name in FEET:
            key = "foot_l" if name == FEET[0] else "foot_r"
        elif "knee" in name or "hip" in name or "roll_to_pitch" in name:
            key = "legs"
        else:
            key = "trunk" if name == "trunk_assembly" else "head"
        groups[key].append(p)
    out = {"mass_kg": round(float(m.body_mass.sum()), 3), "parts": {}}
    for k, v in groups.items():
        t = np.concatenate(v)
        r = lambda q: q.round(1).tolist()  # noqa: E731
        out["parts"][k] = {
            "min": r(t.min((0, 1))),
            "max": r(t.max((0, 1))),
            "top": silhouette(t[..., :2], 3, 0.6),
            "side": silhouette(t[..., [0, 2]], 3, 0.6),
        }
    return out


if __name__ == "__main__":
    stl, ply, src = sys.argv[1:4]
    mod = module(stl)
    mod["image_extent"] = dict(render(ply, HERE))
    data = {
        "units": "mm。duck の原点は機体全体の重心（x 前, y 左, z 上）",
        "sources": __doc__.split("出典:")[1].split("座標")[0].strip(),
        "module": mod,
        "duck": {"stand": duck(src, STAND), "legs_back": duck(src, LEGS_BACK)},
    }
    (HERE / "outlines.json").write_text(json.dumps(data, ensure_ascii=False) + "\n")
    print({k: v for k, v in mod.items() if k not in ("top", "case_side")})
    for k, v in data["duck"].items():
        print(k, v["mass_kg"], {n: (p["min"], p["max"]) for n, p in v["parts"].items()})
