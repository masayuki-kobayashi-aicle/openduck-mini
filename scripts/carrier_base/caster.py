"""ルンバ純正キャスターの受けの図。

    uv run --no-project --with manifold3d,numpy,trimesh,matplotlib python scripts/carrier_base/caster.py
受けの寸法は socket_stl.py と同じ値。
"""

import layout as l
from matplotlib.patches import Circle, Ellipse, Polygon, Rectangle
from socket_stl import BORE, DEPTH, HEAD_SEAT, M, N, PAD_D, PIN_X, PIN_Z, STEM_L

STEEL, CUT = "#b8bec5", "#dfe5ea"


def stem(ax, z0, up=1, **kw):
    """軸の形（くぼみは斜めの壁。上端の幅 4、底の幅 2.1 と読んだ）。z0 は首を振る部分の上の面。"""
    half = [(2.9, 0), (2.9, M), (2.1, M + (N - 2.1) / 2), (2.1, M + (N + 2.1) / 2), (2.9, M + N), (2.9, STEM_L)]
    pts = [(x, z0 + up * z) for x, z in half] + [(-x, z0 + up * z) for x, z in reversed(half)]
    ax.add_patch(Polygon(pts, fc=STEEL, ec=l.INK, **kw))


def fig_socket():
    fig = l.canvas(12, 7.8, "受け（ソケット）: 印刷した柱の穴に軸を差し、M2 ねじをくぼみに通して抜け止め",
                   "左は横から切った図、右は柱を輪切りにした図（ねじの高さで）。重さは首を振る部分の上の面で受ける")  # fmt: skip
    ax = l.axes(fig, [0.02, 0.04, 0.5, 0.8], (-27, 31), (-9, 33))
    ax.add_patch(Polygon([(-PAD_D / 2, 0), (PAD_D / 2, 0), (8, 1), (8, 28), (-8, 28), (-8, 1)], fc=CUT, ec=l.INK, hatch="//"))
    ax.add_patch(Rectangle((-BORE / 2, 0), BORE, DEPTH, fc="white", ec=l.INK))
    stem(ax, 0, zorder=3)
    ax.add_patch(Rectangle((-14, -6), 28, 6, fc=l.C_CAST, ec="#7d5ba6", zorder=4))
    ax.add_patch(Circle((PIN_X, PIN_Z), 1.0, fc=l.RED, ec=l.INK, zorder=5))
    l.dim(ax, (-BORE / 2, 0), (-BORE / 2, PIN_Z), f"{PIN_Z:g}", (-9, 0), l.RED, 12)
    l.dim(ax, (BORE / 2, 0), (BORE / 2, DEPTH), f"穴の深さ {DEPTH:g}", (16, 0), l.RED, 12)
    l.note(ax, (PIN_X + 0.6, PIN_Z + 0.6), (10, 27), "M2 ねじ", l.RED)
    l.note(ax, (-2, -3), (-26, -8), "キャスター")
    l.note(ax, (-6, 26), (-26, 31), "印刷の柱（上は天板へ）")
    l.note(ax, (PAD_D / 2 - 0.5, 0.3), (10, -7), f"当たる面は直径 {PAD_D}")
    ax = l.axes(fig, [0.55, 0.1, 0.42, 0.68], (-12, 12), (-12, 12))
    ax.add_patch(Circle((0, 0), 8, fc=CUT, ec=l.INK, hatch="//"))
    ax.add_patch(Circle((0, 0), BORE / 2, fc="white", ec=l.INK))
    ax.add_patch(Rectangle((PIN_X - 1, -6), 2, 12, fc=l.RED, ec=l.INK, zorder=3))
    ax.add_patch(Ellipse((PIN_X, HEAD_SEAT + 0.8), 3.8, 1.6, fc=l.RED, ec=l.INK, zorder=3))
    ax.add_patch(Circle((0, 0), 2.1, fc=STEEL, ec=l.INK, zorder=4))
    ax.add_patch(Circle((0, 0), 2.9, fc="none", ec=l.INK, ls="--", zorder=5))
    ax.text(0, -10.5, "ねじは、くぼみをかすめて通る。\n軸は回れるが、抜けない", ha="center", va="center", fontsize=12)
    l.note(ax, (PIN_X, -4), (7, -7), "ねじ", l.RED)
    l.note(ax, (-1.5, 1), (-11.5, 9), "くぼみの底 4.2")
    l.dim(ax, (0, 0), (PIN_X, 0), f"{PIN_X:g}", (0, 10), l.RED, 12)
    l.finish(fig, "caster-socket.png")


if __name__ == "__main__":
    fig_socket()
