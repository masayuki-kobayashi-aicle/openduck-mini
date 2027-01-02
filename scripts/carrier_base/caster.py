"""ルンバ純正キャスターの確認の図と、受けの図。

    uv run --no-project --with manifold3d,numpy,trimesh,matplotlib python scripts/carrier_base/caster.py
受けの寸法は socket_stl.py と同じ値。
"""

import layout as l
from matplotlib.patches import Circle, Ellipse, Polygon, Rectangle
from socket_stl import BORE, DEPTH, HEAD_SEAT, M, N, PIN_X, PIN_Z, STEM_L

STEEL, CUT = "#b8bec5", "#dfe5ea"


def stem(ax, z0, up=1, **kw):
    """軸の形（くぼみは斜めの壁。上端の幅 4、底の幅 2.1 と読んだ）。z0 は首を振る部分の上の面。"""
    half = [(2.9, 0), (2.9, M), (2.1, M + (N - 2.1) / 2), (2.1, M + (N + 2.1) / 2), (2.9, M + N), (2.9, STEM_L)]
    pts = [(x, z0 + up * z) for x, z in half] + [(-x, z0 + up * z) for x, z in reversed(half)]
    ax.add_patch(Polygon(pts, fc=STEEL, ec=l.INK, **kw))


def fig_check():
    fig = l.canvas(14, 9.2, "確認: 5.8mm の軸は「首を振る軸」ですか？ 下の A と B のどちらかを教えてください",
                   "下は形を単純にした想像図。真横の写真を 1 枚（定規を一緒に写す）いただければ、こちらで見分けます")  # fmt: skip
    fig.text(0.04, 0.85, "A: 首を振る軸（この想定で設計した）", fontsize=15, weight="bold", color="#1e7d34")
    ax = l.axes(fig, [0.02, 0.2, 0.46, 0.62], (-46, 46), (-14, 56))
    ax.plot([-40, 40], [0, 0], color=l.INK, lw=2)
    ax.add_patch(Circle((-8, 14), 14, fc=l.C_TYRE, ec=l.INK))
    ax.add_patch(Circle((-8, 14), 2.5, fc="white", zorder=2))
    ax.add_patch(Rectangle((-18, 18), 36, 11, fc=l.C_CAST, ec="#7d5ba6", alpha=0.8, zorder=3))
    stem(ax, 29, zorder=4)
    ax.plot([0, 0], [4, 54], color=l.RED, lw=1, ls="-.", zorder=5)
    ax.plot([-8, -8], [-5, 14], color=l.RED, lw=1, ls="-.", zorder=5)
    l.dim(ax, (-8, 0), (0, 0), "E", (0, -8), l.RED, 16)
    l.note(ax, (2.9, 46), (16, 50), "軸は床に対して\n縦に立つ")
    l.note(ax, (14, 24), (20, 38), "ここが軸を中心に\n水平にくるくる回る")
    l.note(ax, (-17, 8), (-45, -8), "車輪")
    fig.text(0.53, 0.85, "B: 車輪の軸（この場合は設計し直し）", fontsize=15, weight="bold", color=l.RED)
    ax = l.axes(fig, [0.51, 0.2, 0.46, 0.62], (-46, 46), (-14, 56))
    ax.plot([-40, 40], [0, 0], color=l.INK, lw=2)
    ax.add_patch(Rectangle((-7, 0), 14, 28, fc=l.C_TYRE, ec=l.INK, zorder=2))
    for x in (-10.5, 7.5):
        ax.add_patch(Rectangle((x, 9), 3, 22, fc=l.C_CAST, ec="#7d5ba6", zorder=3))
    ax.add_patch(Rectangle((-10.5, 31), 21, 4, fc=l.C_CAST, ec="#7d5ba6", zorder=3))
    ax.add_patch(Rectangle((-10.5, 12.5), 21, 3, fc=STEEL, ec=l.INK, zorder=4))
    l.note(ax, (6, 14), (18, 20), "軸は床と平行で、\n車輪のまん中を通る")
    l.note(ax, (-4, 5), (-44, 22), "車輪（前から\n見たところ）")
    fig.text(0.04, 0.15,
             "見分け方: 軸を指でつまんで持ち上げる。\n"
             "　A … 車輪の付いた部分が、軸を中心にコマのように向きを変える。車輪はその下で別に転がる。\n"
             "　B … 軸のまわりで車輪そのものが転がる。\n"
             "A なら、真横から見た E（軸の中心 → 車輪の中心の、横のずれ）も測ってください。台の奥行きが決まります。",
             fontsize=13, va="top", linespacing=1.6)  # fmt: skip
    l.finish(fig, "caster-check.png")


def fig_socket():
    fig = l.canvas(12, 7.8, "受け（ソケット）: 印刷した柱の穴に軸を差し、M2 ねじをくぼみに通して抜け止め",
                   "左は横から切った図、右は柱を輪切りにした図（ねじの高さで）。重さは首を振る部分の上の面で受ける")  # fmt: skip
    ax = l.axes(fig, [0.02, 0.04, 0.5, 0.8], (-27, 31), (-9, 33))
    ax.add_patch(Rectangle((-8, 0), 16, 28, fc=CUT, ec=l.INK, hatch="//"))
    ax.add_patch(Rectangle((-BORE / 2, 0), BORE, DEPTH, fc="white", ec=l.INK))
    stem(ax, 0, zorder=3)
    ax.add_patch(Rectangle((-14, -6), 28, 6, fc=l.C_CAST, ec="#7d5ba6", zorder=4))
    ax.add_patch(Circle((PIN_X, PIN_Z), 1.0, fc=l.RED, ec=l.INK, zorder=5))
    l.dim(ax, (-BORE / 2, 0), (-BORE / 2, PIN_Z), f"{PIN_Z:g}", (-9, 0), l.RED, 12)
    l.dim(ax, (BORE / 2, 0), (BORE / 2, DEPTH), f"穴の深さ {DEPTH:g}", (16, 0), l.RED, 12)
    l.note(ax, (PIN_X + 0.6, PIN_Z + 0.6), (10, 27), "M2 ねじ", l.RED)
    l.note(ax, (-2, -3), (-26, -8), "キャスター")
    l.note(ax, (-6, 26), (-26, 31), "印刷の柱（上は天板へ）")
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
    fig_check()
    fig_socket()
