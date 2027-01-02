"""ルンバ純正の前輪キャスター（手持ちの 1 個）の 3D モデル（STL）と、確認用の画像を作る。

    uv run --no-project --with manifold3d,numpy,trimesh,matplotlib python scripts/carrier_base/caster_model.py
単位 mm。床（車輪の下端）が z=0、首を回す軸が z 軸、車輪は +x の側。
寸法の出どころ（実測か、写真からの推定か）は docs/carrier-base/caster.md の表。
"""

from pathlib import Path

import matplotlib
import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

ROOT = Path(__file__).parent.parent.parent / "docs" / "carrier-base"

# ---- 実測 -------------------------------------------------------------------
STEM_D, GROOVE_D, STEM_L, M, N, GROOVE_FLAT = 5.8, 4.2, 21, 9.5, 4, 2.1
B, A = 29, 22  # 床 → 首を振る部分の上の面（中央の出っ張りの上）、首振り半径
# ---- 写真からの推定（±1〜2mm）------------------------------------------------
HUB_D = 13  # 中央の出っ張りの直径
HUB_H = 4.5  # 同じく厚み
RIM_DROP = 5.5  # 出っ張りの上の面 → 外周の輪の上の端
WALL = 1.8  # 輪の厚み
E = 9.5  # 首を回す軸 → 車輪の中心（横のずれ）
WHEEL_R, WHEEL_W, CROWN = 12, 23, 3  # 車輪の半径、幅、端の丸まり
AXLE_D = 4


def revolve(pts):
    """(半径, 高さ) の折れ線を、z 軸のまわりに回す。"""
    return Manifold.revolve(CrossSection([pts]), 120)


def box(x0, x1, y0, y1, z0, z1):
    return Manifold.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def wheel(grow=0.0):
    half = WHEEL_W / 2 + grow
    ys = np.linspace(-half, half, 25)
    pts = [(0, -half)] + [(WHEEL_R + grow - CROWN * (min(abs(y), WHEEL_W / 2) / (WHEEL_W / 2)) ** 2, y) for y in ys] + [(0, half)]
    return revolve(pts).rotate((-90, 0, 0)).translate((E, 0, WHEEL_R))


def stem():
    r, g, slope = STEM_D / 2, GROOVE_D / 2, (N - GROOVE_FLAT) / 2
    z = [(0, -1), (r, -1), (r, M), (g, M + slope), (g, M + N - slope), (r, M + N), (r, STEM_L - 0.3), (r - 0.3, STEM_L), (0, STEM_L)]
    return revolve(z).translate((0, 0, B))


def cup():
    """外周の輪。上（出っ張り側）が開いたおわん形で、下に行くほどすぼまる。車輪の所は切り欠く。"""
    top = B - RIM_DROP
    outer = revolve([(0, top - 13), (15.5, top - 13), (A, top - 5), (A, top - 0.5), (A - 0.5, top), (0, top)])
    inner = revolve([(0, top - 11), (14.5, top - 11), (A - WALL, top - 4), (A - WALL, top + 1), (0, top + 1)])
    slot = box(E - 2, A + 5, -WHEEL_W / 2 - 0.6, WHEEL_W / 2 + 0.6, 0, top - 3.5)
    return outer - inner - slot


def model():
    top = B - RIM_DROP
    hub = revolve([(0, B - HUB_H), (HUB_D / 2, B - HUB_H), (HUB_D / 2, B - 0.3), (HUB_D / 2 - 0.3, B), (0, B)])
    body = cup() + hub
    inside = revolve([(0, 0), (A - 0.3, 0), (A - 0.3, B), (0, B)])
    for s in (1, -1):
        y0, y1 = sorted((s * (WHEEL_W / 2 + 0.6), s * (WHEEL_W / 2 + 3)))
        legs = box(E - 5, E + 7, y0, y1, WHEEL_R - 4, top - 1)  # 車軸を持つ脚
        arm = Manifold.batch_hull([box(-3, 3, s * 1.5 - 1.5, s * 1.5 + 1.5, B - HUB_H, B - 1),
                                   box(E - 4, E + 4, y0, y1, top - 5, top - 1)])  # 出っ張り → 脚  # fmt: skip
        body += (legs + arm) ^ inside
        # 出っ張りから輪の奥へ伸びる薄いリブ（上の端は斜め）
        rib = Manifold.batch_hull([box(0, HUB_D / 2 - 0.5, -0.6, 0.6, top - 5, B - 1),
                                   box(A - WALL - 0.3, A - WALL + 0.5, -0.6, 0.6, top - 5, top - 0.5)])  # fmt: skip
        body += rib.rotate((0, 0, s * 130))
    body -= wheel(0.6)
    axle = Manifold.cylinder(WHEEL_W + 3, AXLE_D / 2, AXLE_D / 2, 48).rotate((-90, 0, 0)).translate((E, -WHEEL_W / 2 - 1.5, WHEEL_R))
    return body + wheel() + axle + stem()


def to_mesh(m):
    g = m.to_mesh()
    return trimesh.Trimesh(np.asarray(g.vert_properties)[:, :3], np.asarray(g.tri_verts))


def render(t):
    font = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
    if Path(font).exists():
        font_manager.fontManager.addfont(font)
        plt.rcParams["font.family"] = "Noto Sans CJK JP"
    tri = t.vertices[t.faces]
    light = np.array([0.4, -0.5, 0.75])
    shade = 0.3 + 0.65 * np.abs(t.face_normals @ (light / np.linalg.norm(light)))
    col = np.outer(shade, [0.72, 0.78, 0.88])
    col[tri[:, :, 2].mean(1) > B + 0.05] = np.outer(shade, [0.85, 0.85, 0.85])[tri[:, :, 2].mean(1) > B + 0.05]
    fig = plt.figure(figsize=(12, 9.5))
    views = [("斜め上", 35, 35), ("真上（右が車輪の側）", 90, -90), ("真横", 0, -90), ("車輪の側から", 12, 0)]
    for i, (name, el, az) in enumerate(views):
        ax = fig.add_subplot(2, 2, i + 1, projection="3d", proj_type="ortho")
        ax.add_collection3d(Poly3DCollection(tri, facecolors=col, edgecolors=col, linewidths=0.2))
        ax.set(xlim=(-27, 27), ylim=(-27, 27), zlim=(-2, 52))
        ax.set_box_aspect((1, 1, 1), zoom=1.25)
        ax.view_init(el, az)
        ax.axis("off")
        ax.set_title(name)
    fig.suptitle(f"ルンバ純正キャスターのモデル（首振り半径 {A}、床〜出っ張り {B}、軸の長さ {STEM_L}mm）", fontsize=15)
    fig.tight_layout()
    fig.savefig(ROOT / "caster-model.png", dpi=110, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    m = model()
    t = to_mesh(m)
    assert t.is_watertight and len(m.decompose()) == 1, (t.is_watertight, len(m.decompose()))
    r = np.hypot(*t.vertices[:, :2].T).max()
    assert r <= A + 0.6 and abs(t.bounds[0][2]) < 0.05, (r, t.bounds)
    (ROOT / "stl").mkdir(exist_ok=True)
    t.export(ROOT / "stl" / "roomba_caster.stl")
    print("大きさ", np.round(t.extents, 1), f"首振り半径 {r:.1f}", f"体積 {t.volume / 1000:.1f}cm3")
    render(t)
