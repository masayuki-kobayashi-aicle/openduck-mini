"""小型台車（案B: 脚を後ろに伸ばし、胴体で載せる。キャスターはルンバ純正 1 個を後ろ）の寸法・転倒の計算と、図の作成。

数値を変えて走らせると、図と計算結果が全部作り直される。
    uv run --no-project --with numpy,matplotlib python scripts/carrier_base/layout.py     # → docs/carrier-base/
座標: x 前（車輪の軸が 0）、y 左、z 上（床が 0）。単位 mm・kg。
"""

import json
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle

HERE = Path(__file__).parent
OUT = HERE.parent.parent / "docs" / "carrier-base"
DATA = json.loads((HERE / "outlines.json").read_text())
MOD, DUCK = DATA["module"], DATA["duck"]["legs_back"]
PARTS, M_DUCK = DUCK["parts"], DUCK["mass_kg"]

# ---- オーナーの実測と決定 ---------------------------------------------------
LIMIT = 250  # 外形の上限
WHEEL_R = 35  # 車輪の半径
FREE_H, PRESSED_H = 104, 74  # 床〜ケース上面: 無負荷／押し込み切った状態
MODULE_W = 77  # アッシーの幅（約）
# ルンバ純正の前輪キャスター（2027-01-02 の実測）: A 首を振る半径、B 床〜首を振る部分の上の面
CASTER_R, CASTER_H = 22, 29

# ---- 設計で決めた値 ---------------------------------------------------------
CASE_TOP = FREE_H  # 腕を止める高さ（床〜ケース上面）。ばねは外さず、腕が伸び切った位置で固定する
BLOCK = {"x": (-18, 18), "gap": 24, "deep": 15, "flange": 8}  # 詰め物。gap はスキャンの値（仮）、deep は差し込む深さ
PLATE = 5  # 天板の厚み
WALL = 2  # アッシーの外側・キャスターの外側に残す縁
GAP = 3  # 部品どうしのすき間
LEG_CLEAR = 3  # 脚のいちばん低い所と天板のすき間
CRITERION = 0.30  # 倒れるまでの距離 ÷ 重心の高さ（走行 0.2g ÷ 机上計算の甘さ 約 0.67）

# ---- 仮定（未測定） ---------------------------------------------------------
CASTER_TRAIL = 8  # 首を回す中心から接地点までのずれ（未測定。車輪の半径を 14 とみた値）
CASE_H = 51.5  # ケースの高さ（スキャン）
CART = {  # 質量 kg, 重心の前後位置 x（None は計算で決める）
    "車輪アッシー ×2": (0.60, -20),  # モーターの箱を後ろに向ける
    "印刷部品": (0.35, None),
    "基板・線・キャスター": (0.12, None),
}
BATTERY = 0.25  # あとで電池を載せるとき
CART_COM_Z = 74  # 台車だけの重心の高さ（腕を縮めた位置で 46 と見込み、28 上げた値）

LOBE, TAIL = MOD["x_range"][1], -MOD["x_range"][0]  # 車輪の中心 → モーターの箱の端／反対の端（スキャン）
OUTER = MOD["out_range"][1]  # 車輪の中心 → 外側の面（スキャン）
INNER = MODULE_W - OUTER
FRONT = max(WHEEL_R, TAIL) + WALL  # 車輪の軸〜台の前の端（モーターの箱は後ろ向き）
WHEEL_IN = 11  # 車輪の中心 → アッシーの内側の縁（スキャン）
C_BLOCK = "#e0524a"
DUCK_LOW = -min(p["min"][2] for p in PARTS.values())  # duck の重心 → 脚のいちばん低い所
TRUNK_LOW = -PARTS["trunk"]["min"][2]
SADDLE_H = DUCK_LOW + LEG_CLEAR - TRUNK_LOW
SADDLE = (-3, 80, 80)  # 胴体の受け台: duck の重心からの後ろ端、長さ、幅
STEM = {"d": 5.8, "groove_d": 4.2, "L": 21, "M": 9.5, "N": 4}  # 軸の実測
HOLES = {"A": (75.8, 13.6), "B": (55.6, -37.2), "C": (15.8, 29.4)}  # 穴の見分け用。寸法としては使わない


def com_height(case_top=CASE_TOP, m_duck=M_DUCK, battery=0.0, extra=(0, 0)):
    m_cart = sum(m for m, _ in CART.values()) + battery
    zd = case_top + PLATE + DUCK_LOW + LEG_CLEAR
    return (m_duck * zd + m_cart * (CART_COM_Z + case_top - CASE_TOP) + extra[0] * (zd + extra[1])) / (m_duck + m_cart + extra[0])


def edge_margin(pts, p):
    """接地点を結んだ四角形（凸、左回り）の中の点から、各辺までの距離の最小。"""
    pts, best = np.asarray(pts, float), 1e9
    for a, b in zip(pts, np.roll(pts, -1, 0)):
        n = b - a
        best = min(best, (n[0] * (p[1] - a[1]) - n[1] * (p[0] - a[0])) / np.hypot(*n))
    return best


def up5(v):
    return int(math.ceil(v / 5 - 1e-6) * 5)


def supports(tread, L, trail):
    """首がどの向きでも考えられるように、接地点 3 つの組を 10° ごとに作る（左回り）。"""
    tips = [(-L + trail * math.cos(a), trail * math.sin(a)) for a in np.radians(np.arange(0, 360, 10))]
    return [[(0, -tread / 2), (0, tread / 2), t] for t in tips]


def edge_lines(polys):
    """全部の辺を「重心の位置 x → 辺までの距離 = k * x + b」の形にする。"""
    a = np.asarray(polys, float)
    n = np.roll(a, -1, 1) - a
    length = np.hypot(n[..., 0], n[..., 1])
    k = -n[..., 1] / length
    b = (n[..., 1] * a[..., 0] - n[..., 0] * a[..., 1]) / length
    return k.ravel(), b.ravel()


def margin(polys, x):
    k, b = edge_lines(polys)
    return float((k * x + b).min())


def layout_at(W, D, h, trail=CASTER_TRAIL, front=FRONT):
    """外形を決めたときの配置。c は余裕がいちばん大きくなる全体の重心の位置。"""
    tread, L = W - 2 * (OUTER + WALL), D - front - CASTER_R - WALL
    polys = supports(tread, L, trail)
    k, b = edge_lines(polys)
    xs = np.arange(-110.0, -9.5, 0.5)
    m = (np.outer(xs, k) + b).min(1)
    i = int(m.argmax())
    return dict(W=W, D=D, tread=tread, L=L, c=float(xs[i]), h=h, polys=polys, ratio=float(m[i]) / h, front=front, back=front - D, trail=trail)  # fmt: skip


def smallest(h, criterion=CRITERION, trail=CASTER_TRAIL, front=FRONT):
    """25cm 以下で基準を満たす、面積がいちばん小さい外形。無ければ None。"""
    found = []
    for W in range(200, LIMIT + 1, 5):
        for D in range(180, LIMIT + 1, 5):
            r = layout_at(W, D, h, trail, front)
            if round(r["ratio"], 2) >= criterion:
                found.append(r)
                break
    return min(found, key=lambda r: (r["W"] * r["D"], r["D"]), default=None)


def solve():
    h = max(com_height(), com_height(battery=BATTERY))
    r = smallest(h)
    r["xd"] = ((M_DUCK + cart_mass()) * r["c"] - cart_moment(r)) / M_DUCK  # 重心が c に来る duck の位置（有線）
    return r


def cart_mass(battery=0.0):
    return sum(m for m, _ in CART.values()) + battery


def cart_moment(r, battery=0.0):
    x = {"印刷部品": (r["front"] + r["back"]) / 2, "基板・線・キャスター": boxes()[1][0] + 20}
    return sum(m * (x[k] if xx is None else xx) for k, (m, xx) in CART.items()) + battery * (boxes()[0][0] + 37)


def com_x(r, m_duck=M_DUCK, battery=0.0, shift=0, extra=0):
    m = m_duck + extra
    return (m * (r["xd"] + shift) + cart_moment(r, battery)) / (m + cart_mass(battery))


def boxes():
    """天板の下の、電池（あとで。左右のアッシーの間）と基板（後ろ）の置き場所（x, y, 長さ, 幅）。"""
    return (-89, -32, 75, 64), (-135, -28, 40, 56)


def pads(r):
    """脚受け（x, 長さ, 高さ）。電源が切れたとき、もも・すねが下がりきらないように受ける。"""
    return (r["xd"] - 50, 85, LEG_CLEAR), (r["xd"] - 107, 22, 14)


# ---- 作図の道具 -------------------------------------------------------------
INK, SUB, RED = "#1f2933", "#66727f", "#c0392b"
C_MOD, C_TYRE, C_BATT, C_PCB, C_CAST, C_DUCK = "#a9c4e8", "#4a4f57", "#f3c987", "#a8d5a2", "#c9b3dd", "#e8a13a"
FONT = "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"
if Path(FONT).exists():
    font_manager.fontManager.addfont(FONT)
plt.rcParams.update({"font.family": ["Noto Sans CJK JP", "sans-serif"], "font.size": 11, "text.color": INK})


def dim(ax, a, b, text, off=(0, 0), color=INK, size=12, bg="white"):
    a, b, off = np.array(a, float), np.array(b, float), np.array(off, float)
    for p in (a, b):
        ax.plot(*zip(p, p + off), color=color, lw=0.6, zorder=8)
    ax.annotate("", a + off, b + off, arrowprops=dict(arrowstyle="<->", color=color, lw=1.2, shrinkA=0, shrinkB=0), zorder=9)  # fmt: skip
    vert = abs(a[0] - b[0]) < 1e-6
    ax.text(*((a + b) / 2 + off), text, ha="center", va="center", rotation=90 if vert else 0, color=color,
            fontsize=size, zorder=10, bbox=dict(fc=bg, ec="none", pad=1.5))  # fmt: skip


def note(ax, xy, at, text, color=INK, ha="left", size=11):
    ax.annotate(text, xy, at, color=color, ha=ha, va="center", fontsize=size, zorder=12,
                arrowprops=dict(arrowstyle="-", color=color, lw=0.8, shrinkB=0),
                bbox=dict(fc="white", ec="none", pad=1.5))  # fmt: skip


def poly(ax, pts, dx=0, dy=0, sx=1, sy=1, **kw):
    ax.add_patch(Polygon(np.asarray(pts) * [sx, sy] + [dx, dy], **kw))


def com_mark(ax, x, y, s=7, z=11):
    ax.add_patch(Circle((x, y), s, fc="white", ec=RED, lw=1.5, zorder=z))
    ax.plot([x - s, x + s], [y, y], color=RED, lw=1.2, zorder=z)
    ax.plot([x, x], [y - s, y + s], color=RED, lw=1.2, zorder=z)


def finish(fig, name):
    fig.savefig(OUT / name, dpi=130, facecolor="white")
    plt.close(fig)


def canvas(w, h, title, sub):
    fig = plt.figure(figsize=(w, h))
    fig.text(0.03, 0.965, title, fontsize=18, weight="bold", va="top")
    fig.text(0.03, 0.965 - 0.42 / h, sub, fontsize=11, color=SUB, va="top")
    return fig


def axes(fig, rect, xl, yl):
    ax = fig.add_axes(rect)
    ax.set(xlim=xl, ylim=yl, aspect="equal")
    ax.axis("off")
    return ax


def draw_module_side(ax, top, alpha=1.0, wheel_dx=0):
    poly(ax, np.asarray(MOD["case_side"]) * [1, -1], 0, top, fc=C_MOD, ec="#4f77ab", lw=1.2, zorder=4, alpha=alpha)
    ax.add_patch(Circle((wheel_dx, WHEEL_R), WHEEL_R, fc=C_TYRE, ec=INK, lw=1.2, alpha=0.85, zorder=4))
    ax.add_patch(Circle((wheel_dx, WHEEL_R), 3, fc="white", zorder=5))


def block_shape(top, wheel_x=0, flip=1):
    """詰め物を横から見た形。上は平ら、下は車輪カバーの丸みに沿う。"""
    x0, x1 = BLOCK["x"]
    rg = WHEEL_R + 3  # 車輪カバーの外側の半径（スキャンで約 38）
    zg = WHEEL_R
    arc = [(x, zg + math.sqrt(rg**2 - x**2)) for x in np.linspace(x1, x0, 15)]
    lift = top - 7 - BLOCK["gap"] - (zg + rg)
    return [(flip * x + wheel_x, z) for x, z in [(x0, top - 7), (x1, top - 7), *[(x, z + lift) for x, z in arc]]]


# ---- 図 ---------------------------------------------------------------------
def fig_top(r):
    W, D, front, back, cx = r["W"], r["D"], r["front"], r["back"], -r["L"]
    fig = canvas(12.5, 10.2, f"上面図  台の外形 幅 {W} × 奥行き {D} mm",
                 "上から透かして見た図。右が前。青・灰・赤・緑・紫は天板の下。オレンジは duck（脚は後ろへ伸ばす）")  # fmt: skip
    ax = axes(fig, [0.01, 0.01, 0.98, 0.88], (-360, 220), (-205, 205))
    ax.add_patch(FancyBboxPatch((back + 10, -W / 2 + 10), D - 20, W - 20, boxstyle="round,pad=10", fc="#f4f6f8", ec=INK, lw=2.4, zorder=1))  # fmt: skip
    b, p = boxes()
    for s in (1, -1):
        y = s * r["tread"] / 2
        poly(ax, MOD["top"], 0, y, -1, s, fc=C_MOD, ec="#4f77ab", lw=1, zorder=2)
        ax.add_patch(Rectangle((-WHEEL_R, y - 9), 2 * WHEEL_R, 18, fc=C_TYRE, ec=INK, lw=1, zorder=3))
        poly(ax, PARTS["legs"]["top"], r["xd"], 0, 1, s, fc=C_DUCK, ec="#8a5a0c", lw=1, alpha=0.25, zorder=5)
        for x, w, _ in pads(r):
            ax.add_patch(Rectangle((x, min(s * 68, s * W / 2)), w, W / 2 - 68, fc="white", ec=SUB, hatch="////", lw=1, zorder=6))  # fmt: skip
        yi = r["tread"] / 2 - WHEEL_IN  # アッシーの内側の縁
        bx = BLOCK["x"]
        ax.add_patch(Rectangle((bx[0], min(s * (yi - BLOCK["flange"]), s * (yi + BLOCK["deep"]))), bx[1] - bx[0], BLOCK["flange"] + BLOCK["deep"], fc=C_BLOCK, ec=INK, lw=1.2, zorder=4))  # fmt: skip
    ax.add_patch(Circle((cx, 0), CASTER_R, fc=C_CAST, ec="#7d5ba6", ls="--", alpha=0.8, zorder=3))
    ax.add_patch(Rectangle((cx - 20, -20), 40, 40, fc="none", ec="#7d5ba6", lw=1.3, zorder=4))
    ax.add_patch(Circle((cx, 0), 3, fc="#7d5ba6", zorder=5))
    for n in ("foot_l", "foot_r"):
        poly(ax, PARTS[n]["top"], r["xd"], 0, fc=C_DUCK, ec="#8a5a0c", lw=1.5, alpha=0.5, zorder=6)
    for n in ("trunk", "head"):
        poly(ax, PARTS[n]["top"], r["xd"], 0, fc="none", ec="#c98212", lw=1.2, ls=":", zorder=5)
    ax.add_patch(Rectangle(b[:2], *b[2:], fc="none", ec="#a8741a", ls="--", lw=1.3, zorder=3))
    ax.add_patch(Rectangle(p[:2], *p[2:], fc=C_PCB, ec="#3f8a3a", zorder=2))
    ax.add_patch(Rectangle((r["xd"] + SADDLE[0], -SADDLE[2] / 2), SADDLE[1], SADDLE[2], fc="none", ec=INK, lw=1.8, hatch="..", alpha=0.35, zorder=6))
    ax.add_patch(Polygon([(0, -r["tread"] / 2), (0, r["tread"] / 2), (cx + r["trail"], 0)], fc="none", ec=RED, lw=1.4, ls="--", zorder=7))
    com_mark(ax, r["c"], 0, 6)
    dim(ax, (back, -W / 2), (front, -W / 2), f"奥行き {D}", (0, -66), size=14)
    dim(ax, (cx, -W / 2), (0, -W / 2), f"車輪の軸〜キャスター {r['L']:.0f}", (0, -40), size=11)
    dim(ax, (front, -W / 2), (front, W / 2), f"幅 {W}", (40, 0), size=14)
    dim(ax, (front, -r["tread"] / 2), (front, r["tread"] / 2), f"車輪の間隔 {r['tread']:.0f}", (16, 0), size=11)
    note(ax, (25, r["tread"] / 2 + 3), (75, 175), "車輪 φ70")
    note(ax, (10, -(r["tread"] / 2 - 12)), (120, -30), "詰め物（赤）", C_BLOCK)
    note(ax, (-55, r["tread"] / 2 + 5), (-120, 185), "車輪アッシー（左右を入れ替え、箱を後ろへ）")
    note(ax, (r["xd"] - 100, W / 2 - 6), (-350, 172), "脚受け（印刷、左右）")
    note(ax, (cx - 10, 18), (-350, 135), "ルンバ純正キャスター 1 個\n破線の円 = 首を振る範囲")
    note(ax, (r["c"], 5), (70, 60), "全体の重心", RED)
    note(ax, (cx / 2, -r["tread"] / 4 - 2), (-350, -130), "赤い破線 = 床に着く 3 点", RED)
    note(ax, (p[0] + 5, -20), (-350, -62), "基板（天板の下）")
    note(ax, (b[0] + 20, b[1] + 5), (-350, -96), "電池をあとで載せる場所\n（75×64×30 まで）")
    note(ax, (r["xd"] - 170, -90), (-350, -160), "duck の足（台の外まで出る）", "#8a5a0c")
    ax.text(70, -175, f"25cm 以内（余り 幅 {LIMIT - W}、奥行き {LIMIT - D}）", color="#1e7d34", fontsize=12)
    finish(fig, "top-view.png")


def fig_side(r):
    D, front, back, deck, cx = r["D"], r["front"], r["back"], CASE_TOP + PLATE, -r["L"]
    dz = deck + DUCK_LOW + LEG_CLEAR
    top = dz + PARTS["head"]["max"][2]
    fig = canvas(12.5, 11.6, f"側面図  奥行き {D} mm、天板の高さ {deck} mm",
                 "右側から見た図。右が前。duck の形は公式 v2 の 3D モデル（脚を後ろへ伸ばした姿勢）")  # fmt: skip
    ax = axes(fig, [0.01, 0.01, 0.98, 0.9], (-365, 260), (-85, 505))
    ax.plot([-355, 210], [0, 0], color=INK, lw=2)
    for n, a in (("head", 0.30), ("trunk", 0.40), ("legs", 0.55), ("foot_l", 0.8)):
        poly(ax, PARTS[n]["side"], r["xd"], dz, fc=C_DUCK, ec="#8a5a0c", lw=1, alpha=a, zorder=3)
    ax.add_patch(Rectangle((r["xd"] + SADDLE[0], deck), SADDLE[1], SADDLE_H, fc="#dfe5ea", ec=SUB, hatch="//", zorder=2))
    for x, w, hh in pads(r):
        ax.add_patch(Rectangle((x, deck), w, hh, fc="white", ec=SUB, hatch="////", zorder=6))
    ax.add_patch(Rectangle((back, CASE_TOP), D, PLATE, fc="#cfd6dd", ec=INK, lw=1.5, zorder=5))
    poly(ax, MOD["case_side"], 0, CASE_TOP, -1, -1, fc=C_MOD, ec="#4f77ab", lw=1.2, zorder=4)
    ax.add_patch(Circle((0, WHEEL_R), WHEEL_R, fc=C_TYRE, ec=INK, lw=1.2, alpha=0.85, zorder=4))
    ax.add_patch(Circle((0, WHEEL_R), 3, fc="white", zorder=5))
    ax.add_patch(Polygon(block_shape(CASE_TOP), fc=C_BLOCK, ec=INK, lw=1, alpha=0.85, zorder=6))
    p = boxes()[1]
    ax.add_patch(Rectangle((p[0], CASE_TOP - 20), p[2], 16, fc=C_PCB, ec="#3f8a3a", zorder=4))
    # キャスター（首を後ろに振った向き）と、印刷の柱
    ax.add_patch(Circle((cx - r["trail"], 12), 12, fc="#7d5ba6", ec=INK, zorder=6))
    ax.add_patch(Polygon([(cx - 14, 15), (cx - 14, CASTER_H), (cx + 14, CASTER_H), (cx + 14, 15)], fc=C_CAST, ec="#7d5ba6", alpha=0.9, zorder=7))  # fmt: skip
    ax.add_patch(Polygon([(cx - 8, CASTER_H), (cx + 8, CASTER_H), (cx + 8, CASTER_H + 17), (cx + 15, CASTER_H + 27), (cx + 15, CASE_TOP - 5),
                          (cx + 20, CASE_TOP - 5), (cx + 20, CASE_TOP), (cx - 20, CASE_TOP), (cx - 20, CASE_TOP - 5), (cx - 15, CASE_TOP - 5),
                          (cx - 15, CASTER_H + 27), (cx - 8, CASTER_H + 17)], fc="#dfe5ea", ec=SUB, hatch="//", zorder=4))  # fmt: skip
    com_mark(ax, r["c"], r["h"], 6)
    dim(ax, (back, 0), (front, 0), f"奥行き {D}", (0, -44), size=14)
    dim(ax, (cx, 0), (0, 0), f"車輪の軸〜キャスター {r['L']:.0f}", (0, -20), size=11)
    x0, x1 = r["xd"] + PARTS["foot_l"]["min"][0], r["xd"] + PARTS["head"]["max"][0]
    dim(ax, (x0, 0), (x1, 0), f"duck を含む長さ 約 {max(x1, front) - min(x0, back):.0f}", (0, -70), SUB, 11)
    dim(ax, (back, 0), (back, CASTER_H), f"{CASTER_H}", (-22, 0), size=10)
    dim(ax, (back, CASTER_H), (back, CASE_TOP), f"柱 {CASE_TOP - CASTER_H}", (-22, 0), RED, 12)
    dim(ax, (front, 0), (front, CASE_TOP), f"{CASE_TOP}", (40, 0), RED, 13)
    dim(ax, (front, 0), (front, deck), f"天板 {deck}", (72, 0), size=11)
    dim(ax, (r["c"], 0), (r["c"], r["h"]), f"全体の重心 {r['h']:.0f}", (215, 0), RED, 11)
    dim(ax, (r["c"], 0), (r["c"], top), f"全高 約 {top:.0f}", (265, 0), size=11)
    note(ax, (r["xd"] + 70, deck + 12), (130, 165), f"胴体の受け台（高さ {SADDLE_H:.0f}）")
    note(ax, (r["xd"] - 96, deck + 10), (-355, 205), "すね受け（高さ 約 14）")
    note(ax, (r["xd"] - 45, deck + 1.5), (-355, 235), "もも受け（高さ 約 3）")
    note(ax, (cx - 12, 24), (-355, 65), "ルンバ純正\nキャスター")
    note(ax, (45, 85), (-135, 30), "車輪アッシー\n（箱は後ろ向き）")
    finish(fig, "side-view.png")


def fig_stop():
    fig = canvas(14, 11.6, f"車輪の腕の止め方: 伸び切った位置（床〜ケース上面 {CASE_TOP} mm）で、縮まないようにする",
                 "ばねは外さない。ばねが腕を下へ押し、詰め物が上への動きを止めるので、腕はどちらにも動かなくなる")  # fmt: skip
    fig.text(0.03, 0.87, "どこに詰めるか（台の内側から見た所。右が前）", fontsize=14, weight="bold")
    ax = axes(fig, [0.0, 0.36, 0.56, 0.5], (-108, 92), (-8, 122))
    e = MOD["image_extent"]["inner"]
    ax.imshow(plt.imread(HERE / "module_inner.jpg"), extent=[e[0], e[1], e[2] + CASE_TOP, e[3] + CASE_TOP], zorder=1)
    ax.set(xlim=(-108, 92), ylim=(-8, 122))
    ax.plot([-105, 75], [0, 0], color=INK, lw=2)
    ax.add_patch(Rectangle((-85, CASE_TOP), 140, PLATE, fc="#cfd6dd", ec=INK, zorder=5))
    ax.add_patch(Polygon(block_shape(CASE_TOP, flip=-1), fc=C_BLOCK, ec="white", lw=2, alpha=0.92, zorder=6))
    ax.text(0, 86, "詰め物", ha="center", va="center", color="white", fontsize=14, weight="bold", zorder=7)
    note(ax, (24, 65), (58, 88), "車輪カバー\n（腕と一緒に動く）")
    note(ax, (-45, CASE_TOP + 3), (-105, 118), "天板")
    note(ax, (-3, 45), (58, 30), "車輪（ここには\n触れさせない）")
    dim(ax, (51, 0), (51, CASE_TOP), f"{CASE_TOP}", (-108 - 46, 0), RED, 13)
    fig.text(0.57, 0.87, "輪切りにした所（後ろから見た略図。右の車輪）", fontsize=14, weight="bold")
    ax = axes(fig, [0.57, 0.36, 0.42, 0.5], (-52, 78), (-8, 122))
    T = CASE_TOP
    ax.plot([-50, 75], [0, 0], color=INK, lw=2)
    ax.add_patch(Rectangle((-48, T), 88, PLATE, fc="#cfd6dd", ec=INK, zorder=5))
    ax.add_patch(Polygon([(-11, T), (35, T), (35, T - 48), (31, T - 48), (30, T - 7), (-11, T - 7)], fc=C_MOD, ec="#4f77ab", zorder=4))
    ax.add_patch(Rectangle((-9, 0), 18, 70, fc=C_TYRE, ec=INK, zorder=4))
    ax.add_patch(Polygon([(-11, 73), (22, 73), (22, 28), (13, 28), (13, 70.5), (-11, 70.5)], fc="#8d9299", ec=INK, zorder=5))
    y0 = -11 - BLOCK["flange"]
    ax.add_patch(Polygon([(y0, T), (-11.5, T), (-11.5, T - 7), (BLOCK["deep"] - 11, T - 7), (BLOCK["deep"] - 11, 73.3), (y0, 73.3)], fc=C_BLOCK, ec=INK, lw=1.3, zorder=6))  # fmt: skip
    ax.add_patch(Rectangle((y0 + 2.5, T - 12), 3, 20, fc="#f2f2f2", ec=INK, zorder=7))
    ax.annotate("", (-22, 85), (-44, 85), arrowprops=dict(arrowstyle="-|>", color=RED, lw=3))
    ax.text(-34, 91, "内側から\n差し込む", color=RED, ha="center", va="bottom", fontsize=11)
    note(ax, (y0 + 4, T + 8), (-50, 119), "根元を天板にねじで留める")
    note(ax, (20, T - 3), (42, 92), "ケースの天井")
    note(ax, (18, 72), (42, 72), "車輪カバー")
    note(ax, (17, 45), (42, 48), "腕")
    note(ax, (6, 20), (42, 22), "車輪")
    dim(ax, (4, 73), (4, T - 7), f"約 {BLOCK['gap']}", (7, 0), RED, 11)
    fig.text(0.03, 0.315, "やること", fontsize=14, weight="bold")
    fig.text(0.03, 0.285,
             "1. 腕が伸び切った状態（床〜ケース上面 104mm）のまま、車輪カバーとケースの天井のすき間を測る。\n"
             "2. そのすき間にぴったりの詰め物を印刷し、台の内側から差し込む。左右に 1 個ずつ。\n"
             "3. 詰め物の根元を、天板の裏にねじで留める（抜け落ちないように）。\n"
             "4. 天板を手で押して、沈まないことと、車輪が軽く回ることを確かめる。",
             fontsize=12.5, va="top", linespacing=1.7)  # fmt: skip
    fig.text(0.03, 0.125,
             f"注意: 詰め物の厚さは、可動量の {FREE_H - PRESSED_H}mm ではない。スキャンでは、すき間は約 {BLOCK['gap']}mm（手前で 21〜25mm。奥は写っていない）。\n"
             "　　　厚すぎると入らず、薄いとそのぶん台が沈んで傾く。左右の差が 1mm あると、台は約 0.5° 傾く。",
             fontsize=12, va="top", color=RED, linespacing=1.7)  # fmt: skip
    finish(fig, "arm-stop.png")


def fig_wiring():
    fig = canvas(14, 9.6, "配線図（有線電源。車輪 2 個 ＋ DRV8871 ×2 ＋ RP2040-Zero）",
                 "太線 = 12V とモーター（AWG22 か、それより太い線）。細線 = 信号。ピン番号は firmware/roomba_wheel_test/main.py と同じ")  # fmt: skip
    ax = axes(fig, [0.01, 0.01, 0.98, 0.88], (0, 1400), (-20, 830))
    ax.set_aspect("auto")

    def box(x, y, w, h, title, sub="", fc="#f4f6f8"):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=8", fc=fc, ec=INK, lw=1.6, zorder=3))  # fmt: skip
        ax.text(x + w / 2, y + h - 22, title, ha="center", va="center", fontsize=13, weight="bold", zorder=5)
        ax.text(x + w / 2, y + h - 50, sub, ha="center", va="top" if "\n" in sub else "center", fontsize=10, color=SUB, zorder=5)

    def wire(pts, color, lw=1.8):
        ax.plot(*zip(*pts), color=color, lw=lw, zorder=2, solid_joinstyle="round")

    def pin(x, y, t, ha):
        ax.text(x + (10 if ha == "left" else -10), y, t, ha=ha, va="center", fontsize=10.5, zorder=5)
        ax.plot(x, y, "o", color=INK, ms=4, zorder=6)

    P12, GND, MOT, S1, S2 = "#c0392b", "#222222", "#8e44ad", "#d2691e", "#1f6fc4"
    ax.add_patch(Rectangle((505, 80), 885, 730, fc="none", ec=SUB, ls="--", lw=1.3))
    ax.text(1380, 795, "破線の中 = 台車の上", ha="right", color=SUB, fontsize=11)
    box(20, 610, 190, 120, "安定化電源", "12.0V\n電流制限 1.5〜2.0A", "#fdeeda")
    box(245, 640, 100, 70, "ヒューズ", "3A（仮）")
    box(375, 640, 110, 70, "スイッチ", "手元に置く")
    box(520, 625, 110, 165, "コネクタ", "XT60\n台の後ろに\nひもで固定")
    box(520, 230, 230, 250, "RP2040-Zero", "")
    box(20, 300, 190, 100, "PC か Pi", "USB（給電＋指令）")
    for i, (side, y) in enumerate((("左", 400), ("右", 110))):
        box(860, y, 210, 220, f"DRV8871（{side}）", "VM ピンは つながない")
        box(1190, y + 20, 190, 180, f"{side}の車輪", "A = 赤、B = 黒")
        for lab, yy in (("IN1", y + 130), ("IN2", y + 95), ("GND", y + 60)):
            pin(860, yy, lab, "left")
        for lab, yy in (("POWER(+)", y + 145), ("POWER(−)", y + 115), ("MOTOR(1)", y + 75), ("MOTOR(2)", y + 40)):
            pin(1070, yy, lab, "right")
        pin(1190, y + 75, "A", "left")
        pin(1190, y + 40, "B", "left")
        wire([(1070, y + 75), (1190, y + 75)], MOT, 3.5)
        wire([(1070, y + 40), (1190, y + 40)], MOT, 3.5)
        wire([(1070, y + 145), (1110, y + 145), (1110, 675)], P12, 3.5)
        wire([(1070, y + 115), (1150, y + 115), (1150, 760)], GND, 3.5)
        g = (("GP2", 420), ("GP3", 385)) if i == 0 else (("GP4", 350), ("GP5", 315))
        for (lab, yy), yd, col, xm in ((g[0], y + 130, S1, 772 + 22 * i), (g[1], y + 95, S2, 783 + 22 * i)):
            pin(750, yy, lab, "right")
            wire([(750, yy), (xm, yy), (xm, yd), (860, yd)], col)
    pin(750, 265, "GND", "right")
    wire([(750, 265), (830, 265)], GND)
    wire([(860, 460), (830, 460), (830, 170), (860, 170)], GND)
    wire([(210, 350), (520, 350)], SUB, 3)
    for a, b in ((210, 245), (345, 375), (485, 520), (630, 1110)):
        wire([(a, 675), (b, 675)], P12, 3.5)
    wire([(115, 730), (115, 760), (520, 760)], GND, 3.5)
    wire([(630, 760), (1150, 760)], GND, 3.5)
    ax.text(900, 690, "+12V", color=P12, fontsize=12, weight="bold")
    ax.text(900, 773, "−（GND）", fontsize=12, weight="bold")
    for x, y in ((1110, 545), (1150, 515), (830, 265)):
        ax.plot(x, y, "o", color=INK, ms=7, zorder=6)
    ax.text(20, 215, "・危ないときは、手元のスイッチを切る\n"
            "・左右の車輪は鏡写しなので、同じ指令だと\n  逆向きに回る見込み。浮かせて向きを見て、\n  プログラムで片方を反転する\n"
            "・今のプログラムの速度上限（100）では回らない。\n  MAX を 150 くらいに上げて試す\n"
            "・duck の 7.4V 電源とは、別の線のまま",
            fontsize=10.5, va="top", linespacing=1.55)  # fmt: skip
    ax.text(520, 60, "・電流の見込み: 車輪 1 個が止められたとき 12V ÷ 12.9Ω ≒ 0.93A、2 個で約 1.9A（計算値）\n"
            "・車輪の回転センサー（ENC）は次の段階。信号の引き上げ先は 3.3V（5V は不可）",
            fontsize=10.5, va="top", linespacing=1.6)  # fmt: skip
    finish(fig, "wiring.png")


def fig_measure():
    fig = canvas(14, 10.4, "天板の印刷モデルを作る前に、確かめてほしいこと 3 つ",
                 "①は車輪アッシー 1 個だけでよい。②は左右とも測る。番号は文書の表と同じ")  # fmt: skip
    fig.text(0.03, 0.875, "① ねじ穴の間隔（車輪の側から見た所）", color=RED, fontsize=14, weight="bold")
    ax = axes(fig, [0.0, 0.42, 0.56, 0.44], (-65, 118), (-62, 50))
    ax.imshow(plt.imread(HERE / "module_top.jpg"), extent=MOD["image_extent"]["top"], zorder=1)
    ax.set(xlim=(-65, 118), ylim=(-62, 50))
    for a, b in (("A", "B"), ("A", "C"), ("B", "C")):
        ax.plot(*zip(HOLES[a], HOLES[b]), color=RED, lw=1.6, ls="--", zorder=5)
    for k, (x, y) in HOLES.items():
        ax.add_patch(Circle((x, y), 4, fc="none", ec=RED, lw=2.5, zorder=6))
        ax.text(x + (9 if k == "A" else 0), y + (0 if k == "A" else 9 if k == "C" else -11), k, color=RED, fontsize=17, weight="bold", ha="center", va="center", zorder=7, bbox=dict(fc="white", ec="none", pad=0.5))  # fmt: skip
    fig.text(0.56, 0.85, "A〜C は、スキャンで穴らしく見える所。2.5mm の穴が\n別の所なら、写真に印を付けて教えてください。\n\n"
             "・穴の中心どうしの距離 3 つ: A–B、A–C、B–C\n"
             "・それぞれ、突き抜けているか。行き止まりなら深さ\n"
             "・それぞれ、ケース上面（車輪と反対の平らな面）から\n  穴の口までの高さ\n\n"
             "コツ: 2.5mm の穴に同じ太さの棒（ドリルの軸など）を\n差し、棒の外側どうしを測って 2.5 を引くと、\n中心どうしの距離になる。",
             fontsize=12, va="top", linespacing=1.5)  # fmt: skip
    fig.text(0.03, 0.385, "② 車輪カバーの上のすき間（左右とも）", color=RED, fontsize=14, weight="bold")
    ax = axes(fig, [0.01, 0.12, 0.31, 0.25], (-92, 75), (8, 112))
    e = MOD["image_extent"]["inner"]
    ax.imshow(plt.imread(HERE / "module_inner.jpg"), extent=[e[0], e[1], e[2] + CASE_TOP, e[3] + CASE_TOP], zorder=1)
    ax.set(xlim=(-92, 75), ylim=(8, 112))
    ax.annotate("", (0, 73), (0, 97), arrowprops=dict(arrowstyle="<->", color=RED, lw=3, shrinkA=0, shrinkB=0), zorder=6)
    ax.text(5, 85, "?", color=RED, fontsize=18, weight="bold", va="center", bbox=dict(fc="white", ec="none", pad=1), zorder=6)
    fig.text(0.03, 0.105, "・何も載せない状態で、車輪の真上の\n  カバーと天井のすき間（予想 21〜25）\n・手前と、奥へ 15mm 入った所の 2 か所\n・内側から撮った写真", fontsize=11.5, va="top", linespacing=1.45)  # fmt: skip
    fig.text(0.36, 0.385, "③ duck の胴体の底", color=RED, fontsize=14, weight="bold")
    ax = axes(fig, [0.35, 0.12, 0.27, 0.25], (-130, 130), (-95, 85))
    poly(ax, PARTS["trunk"]["top"], 0, 0, fc=C_DUCK, ec="#8a5a0c", alpha=0.5, lw=1.5)
    ax.add_patch(Rectangle((SADDLE[0], -SADDLE[2] / 2), SADDLE[1], SADDLE[2], fc="none", ec=RED, lw=2, ls="--"))
    ax.text(37, 0, "受け台が\n当たる所\n80×80", ha="center", va="center", color=RED, fontsize=11)
    ax.text(112, 0, "前", ha="center", va="center", fontsize=12)
    fig.text(0.36, 0.105, "・底の写真（定規を添えて真下から）\n・赤枠の中に、ねじの頭・線・\n  出っ張りがあれば、その高さ", fontsize=11.5, va="top", linespacing=1.45)  # fmt: skip
    fig.text(0.68, 0.385, "キャスターの確認は別の図", color=SUB, fontsize=14, weight="bold")
    fig.text(0.68, 0.34, "caster-check.png\n（文書は caster.md）", color=SUB, fontsize=12, va="top")
    finish(fig, "measure.png")


# ---- 表 ---------------------------------------------------------------------
def report(r):
    W, D, h = r["W"], r["D"], r["h"]
    deg = lambda q: f"{math.degrees(math.atan(q)):.0f}°"  # noqa: E731
    L = ["<!-- scripts/carrier_base/layout.py が作る。手で直さない -->", "# 計算結果（案B、後ろに純正キャスター 1 個）", "",
         f"外形 **{W} × {D} mm**。腕を止める高さ（床〜ケース上面）{CASE_TOP}mm、天板の上面 {CASE_TOP + PLATE}mm。", "",
         "## 転倒（基準は、余裕 ÷ 高さ が 0.30 以上）", "", "首がどの向きでも残る、いちばん小さい余裕。", "",
         "| 条件 | 重心の高さ | 倒れるまでの距離 | 余裕（÷高さ） | 倒れる傾き |", "|---|---|---|---|---|"]  # fmt: skip
    rows = [
        ("基準（有線、電池なし）", com_height(), com_x(r)),
        ("あとで電池 0.25kg を載せた", com_height(battery=BATTERY), com_x(r, battery=BATTERY)),
        ("duck が 1.0kg", com_height(m_duck=1.0), com_x(r, m_duck=1.0)),
        ("duck が 2.5kg", com_height(m_duck=2.5), com_x(r, m_duck=2.5)),
        ("頭の上（duck の重心の 250mm 上）に 0.3kg 追加", com_height(extra=(0.3, 250)), com_x(r, extra=0.3)),
        ("duck を 10mm 前にずらして載せた", com_height(), com_x(r, shift=10)),
        ("duck を 10mm 後ろにずらして載せた", com_height(), com_x(r, shift=-10)),
    ]
    for name, hh, x in rows:
        m = margin(r["polys"], x)
        L.append(f"| {name} | {hh:.0f} | {m:.0f} | {m / hh:.2f} | {deg(m / hh)} |")

    def size(q):
        return f"{q['W']} × {q['D']}" if q else "25cm に収まらない"

    L += ["", "## 外形の比べ", "", "| 条件 | 幅 × 奥行き [mm] |", "|---|---|"]
    L += [f"| 接地点のずれ {t}mm、基準 0.30（17°） | {size(smallest(h, trail=t))} |" for t in (0, CASTER_TRAIL, 12)]
    L += [f"| ずれ {CASTER_TRAIL}mm、余裕を {c:.2f}（{deg(c)}）に下げる | {size(smallest(h, criterion=c))} |" for c in (0.27, 0.25)]
    L += [f"| モーターの箱を前に向ける（基準 0.30） | {size(smallest(h, front=LOBE + WALL))} |"]
    for W, D in ((250, 250), (220, 220), (180, 195)):
        q = layout_at(W, D, h)
        L.append(f"| 参考: {W} × {D} にした場合の余裕 | {q['ratio']:.2f}（{deg(q['ratio'])}） |")
    low = (h * (M_DUCK + cart_mass()) + 50 * 0.5) / (M_DUCK + cart_mass() + 0.5)  # 床から 50mm に 0.5kg のおもり
    L += [f"| 参考: 天板の下（床から 50mm）におもり 0.5kg を足す | {size(smallest(low))} |"]

    mass, g = M_DUCK + cart_mass(), 9.8
    rear = mass * (-r["c"]) / r["L"]
    zc = CASE_TOP + PLATE + DUCK_LOW + LEG_CLEAR
    fwd = -mass * g * com_x(r)
    L += ["", "## ほかの数値", "",
          f"- 全体の重心: 車輪の軸の {-r['c']:.0f}mm 後ろ。duck の重心: 車輪の軸の {-r['xd']:.0f}mm 後ろ。",
          f"- 全体の重さ {mass:.2f}kg のうち、後ろのキャスターに約 {rear:.1f}kg、駆動輪 1 個に約 {(mass - rear) / 2:.1f}kg。",
          f"- 電源の線に前へ引かれて倒れる力: 天板の高さで約 {fwd / (CASE_TOP + PLATE) / g:.1f}kg 重、duck の重心の高さで約 {fwd / zc / g:.1f}kg 重（後ろへ引く向きは、これより倒れにくい）。",
          f"- 詰め物 1 個が受ける力: 静止時は最大で約 {(mass - rear) / 2:.1f}kg。段差などに備えて、3kg で考える。",
          f"- 床とケースの下端のすき間: 約 {CASE_TOP - CASE_H:.0f}mm。キャスターの柱の高さ: {CASE_TOP - CASTER_H}mm。"]  # fmt: skip
    (OUT / "results.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    R = solve()
    report(R)
    fig_top(R)
    fig_side(R)
    fig_stop()
    fig_wiring()
    fig_measure()
