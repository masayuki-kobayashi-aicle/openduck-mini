"""ルンバ純正キャスターの受け（柱）と、穴の大きさを選ぶ試し片の STL を作る。

    uv run --no-project --with manifold3d,numpy,trimesh python scripts/carrier_base/socket_stl.py   # → docs/carrier-base/stl/
単位 mm。どちらも、このままの向き（穴が上を向く）で、サポートなしで印刷する。
"""

from pathlib import Path

import numpy as np
import trimesh
from manifold3d import Manifold

OUT = Path(__file__).parent.parent.parent / "docs" / "carrier-base" / "stl"

# ---- 軸の実測（2027-01-02）-------------------------------------------------
STEM_L, M, N = 21, 9.5, 4  # 軸の長さ、首を振る部分の上の面 → くぼみの下の端、くぼみの幅
POST_H = 104 - 29  # 天板の裏の高さ − キャスターの B

# ---- 設計で決めた値 ---------------------------------------------------------
BORE = 6.1  # 軸の入る穴（軸は 5.8）。試し片の結果で 5.9 / 6.1 / 6.3 から選ぶ
DEPTH = STEM_L + 1.5  # 穴の深さ。軸の先は突き当てない
PAD_D = 12  # 先の当たる面の直径（キャスター中央の出っ張りは約 13）
PIN_Z = M + N / 2  # 受けの下の面 → ピンの中心
PIN_X = 3.2  # 穴の中心 → ピンの中心（M2 ねじの内側が、くぼみの直径 4.2 の外を 0.1 あけて通る）
CLEAR, THREAD, HEAD = 2.3, 1.8, 4.4  # ピンの穴: ねじが通る側、ねじが噛む側、頭の座ぐり
HEAD_SEAT = 6  # 中心から頭の座面まで。M2 × 12 の先が反対側に 6 入る


def cyl(h, r1, r2=None, at=(0, 0, 0)):
    return Manifold.cylinder(h, r1, r1 if r2 is None else r2, 96).translate(at)


def along_y(y0, y1, d, x, z):
    return Manifold.cylinder(y1 - y0, d / 2, d / 2, 48).rotate((-90, 0, 0)).translate((x, y0, z))


def socket_holes(x, top, bore):
    """上の面（高さ top）から下へあける軸の穴と、横のピンの穴。"""
    z = top - PIN_Z
    return (cyl(DEPTH + 0.1, bore / 2, at=(x, 0, top - DEPTH))
            + cyl(0.6, bore / 2, bore / 2 + 0.6, at=(x, 0, top - 0.5))  # 入口の面取り
            + along_y(0, 20, CLEAR, x + PIN_X, z) + along_y(-20, 0.1, THREAD, x + PIN_X, z)
            + along_y(HEAD_SEAT, 20, HEAD, x + PIN_X, z))  # fmt: skip


def post():
    """下（z=0）が天板に付く板。上の先（直径 12）がキャスター中央の出っ張りに当たる。"""
    body = Manifold.cube((40, 40, 5)).translate((-20, -20, 0))
    body += cyl(44, 15, at=(0, 0, 4)) + cyl(10, 15, 8, at=(0, 0, 48)) + cyl(POST_H - 59, 8, at=(0, 0, 58))
    body += cyl(1, 8, PAD_D / 2, at=(0, 0, POST_H - 1))  # 先だけ細くして、中央の出っ張りにだけ当てる
    for x in (-15, 15):
        for y in (-15, 15):
            body -= cyl(7, 1.7, at=(x, y, -1))  # M3 の通し穴
    return body - socket_holes(0, POST_H, BORE)


def test_piece():
    """穴が 5.9・6.1・6.3 の受けを 3 つ並べた物。手前の面の刻みの数が 1・2・3。"""
    h = DEPTH + 3.5
    body = Manifold.cube((54, 16, h)).translate((-27, -8, 0))
    for i, (x, bore) in enumerate(zip((-18, 0, 18), (5.9, 6.1, 6.3))):
        body -= socket_holes(x, h, bore)
        for j in range(i + 1):
            body -= Manifold.cube((1, 1.2, 6)).translate((x - 4.5 + 2.2 * j, -8.1, -0.1))
    return body


def save(m, name):
    mesh = m.to_mesh()
    t = trimesh.Trimesh(np.asarray(mesh.vert_properties)[:, :3], np.asarray(mesh.tri_verts))
    assert t.is_watertight and len(m.decompose()) == 1, name
    t.export(OUT / name)
    print(name, "大きさ", np.round(t.extents, 1), f"体積 {t.volume / 1000:.1f}cm3")


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    save(post(), "caster_post.stl")
    save(test_piece(), "caster_socket_test.stl")
