"""ルンバ純正キャスターを流用する場合の比較計算と、図の作成。

    uv run --no-project --with numpy,matplotlib python scripts/carrier_base/caster.py
数値の前提（重さ・重心・車輪の位置）は layout.py と同じ。キャスターの寸法は layout.py の仮定（未測定）。
"""

import math

import layout as l
from matplotlib.patches import Circle, Polygon, Rectangle

H = max(l.com_height(), l.com_height(battery=l.BATTERY))
ENDS = -l.BACK + l.WALL + l.CASTER_R  # 後ろの端〜軸 ＋ キャスターの中心〜前の端


def one_caster(W, D, trail):
    """キャスター 1 個（3 点支持）。どの向きでも残る余裕 ÷ 高さと、その重心位置 c を返す。"""
    tread, L = W - 2 * (l.OUTER + l.WALL), D - ENDS
    tips = [(L + trail * math.cos(a), trail * math.sin(a)) for a in (math.radians(d) for d in range(0, 360, 10))]
    polys = [[(0, -tread / 2), p, (0, tread / 2)] for p in tips]
    best = max((min(l.edge_margin(q, (c, 0)) for q in polys), c) for c in range(30, 110))
    return best[0] / H, best[1]


def min_depth(W, trail):
    D = 180
    while round(one_caster(W, D, trail)[0], 2) < l.CRITERION:
        D += 5
    return D


def fig_compare(two, d1):
    fig = l.canvas(14, 7.6, "キャスター 1 個と 2 個の比べ（上から見た図。右が前）",
                   "赤い破線の内側に全体の重心があれば倒れない。1 個だと破線が三角になり、横の余裕が減る")  # fmt: skip
    cases = [
        (0.02, f"2 個（推奨）: 幅 {two['W']} × 奥行き {two['D']}", two["W"], two["D"], two["poly"], two["c"],
         [(two["L"], s * two["cy"]) for s in (1, -1)], two["tread"]),  # fmt: skip
        (0.51, f"1 個（3 点支持）: 幅 250 × 奥行き {d1}", 250, d1, None, one_caster(250, d1, l.CASTER_TRAIL)[1],
         [(d1 - ENDS, 0)], 250 - 2 * (l.OUTER + l.WALL)),  # fmt: skip
    ]
    for x0, title, W, D, pts, c, casters, tread in cases:
        fig.text(x0 + 0.02, 0.84, title, fontsize=15, weight="bold")
        ax = l.axes(fig, [x0, 0.04, 0.47, 0.76], (l.BACK - 25, l.BACK + 285), (-150, 150))
        ax.add_patch(Rectangle((l.BACK, -W / 2), D, W, fc="#f4f6f8", ec=l.INK, lw=2))
        for s in (1, -1):
            l.poly(ax, l.MOD["top"], 0, s * tread / 2, 1, s, fc=l.C_MOD, ec="#4f77ab")
            ax.add_patch(Rectangle((-l.WHEEL_R, s * tread / 2 - 9), 2 * l.WHEEL_R, 18, fc=l.C_TYRE))
        for x, y in casters:
            ax.add_patch(Circle((x, y), l.CASTER_R, fc=l.C_CAST, ec="#7d5ba6", ls="--"))
        if pts is None:
            pts = [(0, -tread / 2), (casters[0][0] - l.CASTER_TRAIL, 0), (0, tread / 2)]
        ax.add_patch(Polygon(pts, fc="none", ec=l.RED, lw=1.8, ls="--", zorder=7))
        l.com_mark(ax, c, 0, 6)
    l.finish(fig, "caster-compare.png")


def fig_measure():
    fig = l.canvas(14, 8.4, "ルンバのキャスターで、あと測ってほしい所（寸法 5 つと、写真 1 枚）",
                   "下は形を単純にした想像図。測り済み: 軸の太い所 5.8mm、くぼみ 4.2mm。くぼみの高さや幅は仮の形")  # fmt: skip
    ax = l.axes(fig, [0.01, 0.06, 0.55, 0.8], (-62, 68), (-16, 72))
    ax.plot([-55, 62], [0, 0], color=l.INK, lw=2)
    ax.add_patch(Circle((-8, 14), 14, fc=l.C_TYRE, ec=l.INK))
    ax.add_patch(Circle((-8, 14), 2.5, fc="white"))
    ax.add_patch(Polygon([(-18, 18), (-18, 32), (18, 32), (18, 18)], fc=l.C_CAST, ec="#7d5ba6", alpha=0.75, zorder=3))
    stem = [(-4, 32), (-4, 46), (-2.6, 46), (-2.6, 51), (-4, 51), (-4, 58), (4, 58), (4, 51), (2.6, 51), (2.6, 46), (4, 46), (4, 32)]
    ax.add_patch(Polygon(stem, fc="#b8bec5", ec=l.INK, zorder=4))
    ax.plot([0, 0], [-6, 66], color=l.RED, lw=1, ls="-.", zorder=5)
    l.dim(ax, (0, 0), (-22, 0), "A", (0, -6), l.RED, 16)
    l.dim(ax, (18, 0), (18, 32), "B", (14, 0), l.RED, 16)
    l.dim(ax, (4, 32), (4, 58), "L", (44, 0), l.RED, 16)
    l.dim(ax, (4, 32), (4, 46), "M", (26, 0), l.RED, 16)
    l.dim(ax, (-4, 46), (-4, 51), "", (-18, 0), l.RED)
    ax.text(-27, 48.5, "N", color=l.RED, fontsize=16, ha="right", va="center")
    l.note(ax, (2.6, 50), (14, 66), "くぼみ（直径 4.2）")
    l.note(ax, (-4, 55), (-34, 66), "軸（直径 5.8）")
    l.note(ax, (-16, 28), (-58, 38), "首を振る部分\n（上の面が受けに当たる）")
    ax.text(2, -12, "赤い一点鎖線 = 首を回す中心（軸の中心）", color=l.RED, fontsize=11)
    fig.text(0.6, 0.83,
             "定規でよい（1mm 単位）。ノギスがあれば 0.1mm\n\n"
             "L  軸の長さ（首を振る部分の上の面 → 軸の先）\n"
             "M  上の面 → くぼみの下の端\n"
             "N  くぼみの幅\n"
             "      → L・M・N で受けの穴と抜け止めが決まる\n\n"
             "B  床 → 首を振る部分の上の面\n"
             "      → 印刷する柱の高さ（104 − B）が決まる\n\n"
             "A  軸の中心 → 首をぐるっと回して\n"
             "      いちばん遠くに出る所（床に置いて測る）\n"
             "      → 25mm 以下なら台は今の大きさのまま\n\n"
             "写真: 真横から 1 枚（定規を一緒に写す）",
             fontsize=12.5, va="top", linespacing=1.55)  # fmt: skip
    l.finish(fig, "caster-measure.png")


def fig_socket():
    fig = l.canvas(12, 7.6, "受け（ソケット）の作り方: 印刷した柱の穴に軸を差し、細いピンで抜け止め",
                   "左は横から切った図、右は柱を上から切った図（くぼみの高さで）。重さは首を振る部分の上の面で受ける")  # fmt: skip
    ax = l.axes(fig, [0.02, 0.04, 0.5, 0.78], (-26, 30), (-8, 34))
    ax.add_patch(Rectangle((-11, 0), 22, 28, fc="#dfe5ea", ec=l.INK, hatch="//"))
    ax.add_patch(Rectangle((-3.05, 0), 6.1, 24, fc="white", ec=l.INK))
    stem = [(-2.9, -3), (-2.9, 13), (-2.1, 13), (-2.1, 17), (-2.9, 17), (-2.9, 22), (2.9, 22), (2.9, 17), (2.1, 17), (2.1, 13), (2.9, 13), (2.9, -3)]
    ax.add_patch(Polygon(stem, fc="#b8bec5", ec=l.INK, zorder=3))
    ax.add_patch(Rectangle((-9, -5), 18, 5, fc=l.C_CAST, ec="#7d5ba6", zorder=4))
    ax.add_patch(Circle((3.1, 15), 1.0, fc=l.RED, ec=l.INK, zorder=5))
    l.note(ax, (3.8, 15.5), (13, 19), "抜け止めのピン\n（M2 ねじなど）", l.RED)
    l.note(ax, (2, 23), (13, 27), "穴は軸より少し深く\n（先を突き当てない）")
    l.note(ax, (-8, -2), (-25, -6), "キャスター")
    l.note(ax, (-9, 22), (-25, 30), "印刷の柱（天板の裏へ）")
    ax = l.axes(fig, [0.55, 0.1, 0.42, 0.66], (-13, 13), (-13, 13))
    ax.add_patch(Circle((0, 0), 11, fc="#dfe5ea", ec=l.INK, hatch="//"))
    ax.add_patch(Circle((0, 0), 3.05, fc="white", ec=l.INK))
    ax.add_patch(Rectangle((2.1, -11), 2.0, 22, fc=l.RED, ec=l.INK, zorder=3))
    ax.add_patch(Circle((0, 0), 2.1, fc="#b8bec5", ec=l.INK, zorder=4))
    ax.add_patch(Circle((0, 0), 2.9, fc="none", ec=l.INK, ls="--", zorder=5))
    ax.text(0, -12.4, "ピンはくぼみをかすめて通る。軸は回れるが、抜けない", ha="center", fontsize=11.5)
    l.note(ax, (3.5, 8), (6, 11), "ピン", l.RED)
    l.note(ax, (-2, 2), (-12.5, 11), "くぼみ 4.2")
    l.finish(fig, "caster-socket.png")


if __name__ == "__main__":
    print(f"重心の高さ {H:.0f}mm、要る余裕 {l.CRITERION * H:.0f}mm")
    for trail in (0, l.CASTER_TRAIL):
        for W in (200, 225, 250):
            print(f"1 個: 首振りのずれ {trail}mm、幅 {W} → 奥行き {min_depth(W, trail)}")
    for trail in (0, l.CASTER_TRAIL):
        m = one_caster(180, 195, trail)[0]
        print(f"1 個を今の 180×195 に付ける: ずれ {trail}mm → {m:.2f}（{math.degrees(math.atan(m)):.0f}°）")
    for R in (23, 25, 27, 30):
        base, l.CASTER_R = l.CASTER_R, R
        r = l.solve()
        l.CASTER_R = base
        print(f"2 個: A={R} → {r['W']} × {r['D']}")
    fig_compare(l.solve(), min_depth(250, l.CASTER_TRAIL))
    fig_measure()
    fig_socket()
