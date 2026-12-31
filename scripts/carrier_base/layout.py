"""小型台車の最小寸法・転倒の計算と、レイアウト図の作成。数値を変えて走らせると、図と表が全部作り直される。

    uv run --with numpy,matplotlib python scripts/carrier_base/layout.py     # → docs/carrier-base/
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
MOD, DUCK = DATA["module"], DATA["duck"]

# ---- 設計の入力 -------------------------------------------------------------
LIMIT = 250  # オーナーの上限
CRITERION = 0.30  # 倒れるまでの距離 ÷ 重心の高さ。走行の加減速 0.2g を、机上計算の甘さ（約 0.67 倍）で割った値
WHEEL_R = 35  # オーナー実測（直径 70）
CASE_TOP = 80  # 【仮定】床からケース上面まで。ばねの縮み具合で決まる。要実測
CASE_H = 51.5  # ケースの高さ（メッシュ）
PLATE = 5  # 【仮定】天板の厚み
WALL = 2  # 【仮定】アッシーの外側に付ける縁
GAP = 3  # 【仮定】部品どうしのすき間
WHEEL_HALF = 11  # 車輪の中心から、内側の出っ張りまで（メッシュ）
FOOT_RIM = 2  # 【仮定】足の外側に残す縁
SADDLE_CLEAR = 3  # 【仮定】脚を伸ばす案で、脚と天板のすき間
# 【仮定】台車側の質量 kg と、その重心の高さ
CART_PARTS = {"車輪アッシー ×2": 0.60, "電池": 0.25, "印刷部品": 0.35, "基板・線・キャスター": 0.12}
CART_COM_Z = 50
MODULE_COM_X = 20  # 【仮定】車輪アッシーの重心は、車輪の軸よりモーターの箱の側に寄っている
CASTERS = {  # 【仮定】r: 首を振ったときに要る半径、trail: 首振りで接地点がずれる量
    "自在": {"r": 25, "trail": 12, "wheel_r": 12.5, "label": "自在キャスター（車輪 25mm）"},
    "ボール": {"r": 15, "trail": 0, "wheel_r": 8, "label": "ボールキャスター"},
}
LOBE = MOD["x_range"][1]  # 車輪の中心 → モーターの箱の端
TAIL = -MOD["x_range"][0]  # 車輪の中心 → 反対側の端
OUTER = MOD["out_range"][1]  # 車輪の中心 → 外側の面
INNER = -MOD["out_range"][0]  # 車輪の中心 → モーターの箱の内側の面
M_CART = sum(CART_PARTS.values())
DECK = CASE_TOP + PLATE


def duck_above_deck(pose):
    """天板の上面から、duck の重心までの高さ。"""
    low = min(p["min"][2] for p in DUCK[pose]["parts"].values())
    return -low + (SADDLE_CLEAR if pose == "legs_back" else 0)


def total_com_height(pose, m_duck=None, deck=DECK, extra=(0, 0)):
    m = DUCK[pose]["mass_kg"] if m_duck is None else m_duck
    zd = deck + duck_above_deck(pose)
    return (m * zd + M_CART * (CART_COM_Z + deck - DECK) + extra[0] * (zd + extra[1])) / (
        m + M_CART + extra[0]
    )


def edge_margin(pts, p):
    """接地点を結んだ四角形（凸）の中の点から、各辺までの距離の最小。"""
    pts, best = np.asarray(pts, float), 1e9
    for a, b in zip(pts, np.roll(pts, -1, 0)):
        n = b - a
        best = min(best, (n[0] * (p[1] - a[1]) - n[1] * (p[0] - a[0])) / np.hypot(*n))
    return best


def cart_com_x(r):
    """台車だけの重心の前後位置。電池と車輪が後ろにあるので、キャスターとの真ん中より後ろになる。"""
    b, p = boxes(r)
    x = {"車輪アッシー ×2": MODULE_COM_X, "電池": b[0] + b[2] / 2, "印刷部品": r["D"] / 2 - TAIL - WALL,
         "基板・線・キャスター": p[0] + p[2] / 2}  # fmt: skip
    return sum(CART_PARTS[k] * x[k] for k in CART_PARTS) / M_CART


def total_com_x(r, m_duck=None, shift=0, extra=0):
    m = (DUCK[r["pose"]]["mass_kg"] if m_duck is None else m_duck) + extra
    return (m * (r["xd"] + shift) + M_CART * cart_com_x(r)) / (m + M_CART)


def up5(v):
    return int(math.ceil(v / 5 - 1e-6) * 5)


def solve(pose, caster, full_foot=True):
    k = CASTERS[caster]
    h = total_com_height(pose)
    need = CRITERION * h
    foot = max(abs(DUCK[pose]["parts"][f][s][1]) for f in ("foot_l", "foot_r") for s in ("min", "max"))
    width = {
        "横に倒れない": 2 * (need + OUTER + WALL),
        "アッシー 2 個が並ぶ": 2 * (INNER + GAP / 2 + OUTER + WALL),
    }
    if pose == "stand" and full_foot:
        width["duck の足が全部載る"] = 2 * (foot + FOOT_RIM)
    ends = TAIL + WALL + k["r"] + WALL
    depth = {
        "前後に倒れない": ends + 2 * need + k["trail"],
        "キャスターがアッシーに当たらない": ends + LOBE + GAP + k["r"],
    }
    W, D = up5(max(width.values())), up5(max(depth.values()))
    tread, L = W - 2 * (OUTER + WALL), D - ends
    cy = W / 2 - k["r"] - WALL
    c = (L - k["trail"]) / 2  # 重心を、いちばん悪い向きの接地点の真ん中に置く
    poly = [(0, -tread / 2), (L - k["trail"], -cy + k["trail"]), (L - k["trail"], cy - k["trail"]), (0, tread / 2)]
    m = {"前後": min(c, L - k["trail"] - c), "全方向": edge_margin(poly, (c, 0))}
    m["左右"] = min(tread / 2, m["全方向"] if cy - k["trail"] < tread / 2 else 1e9)
    r = dict(pose=pose, caster=caster, W=W, D=D, tread=tread, L=L, cy=cy, c=c, h=h, width=width, depth=depth,
             margin=m, ratio=m["全方向"] / h, angle=math.degrees(math.atan(m["全方向"] / h)), poly=poly)  # fmt: skip
    md = DUCK[pose]["mass_kg"]
    r["xd"] = ((md + M_CART) * c - M_CART * cart_com_x(r)) / md  # 全体の重心が c に来るように、duck を前へずらす
    return r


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


def boxes(r):
    """電池と基板の置き場所（x, y, 長さ, 幅）。寸法は仮の枠。"""
    x0 = LOBE + GAP
    if r["pose"] == "stand":
        return (-42, -55, 70, 110), (x0 + 4, -40, 50, 80)
    return (-42, -33, 75, 66), (x0 + 2, -28, 40, 56)


def draw_top(ax, r, duck=True, body=True):
    W, D = r["W"], r["D"]
    back = -(TAIL + WALL)
    ax.add_patch(FancyBboxPatch((back + 12, -W / 2 + 12), D - 24, W - 24, boxstyle="round,pad=12", fc="#f4f6f8", ec=INK, lw=2.2, zorder=1))  # fmt: skip
    for s in (1, -1):
        y = s * r["tread"] / 2
        poly(ax, MOD["top"], 0, y, 1, s, fc=C_MOD, ec="#4f77ab", lw=1, zorder=2)
        ax.add_patch(Rectangle((-WHEEL_R, y - 9), 2 * WHEEL_R, 18, fc=C_TYRE, ec=INK, lw=1, zorder=3))
        k = CASTERS[r["caster"]]
        ax.add_patch(Circle((r["L"], s * r["cy"]), k["r"], fc=C_CAST, ec="#7d5ba6", lw=1, ls="--", alpha=0.75, zorder=2))  # fmt: skip
        ax.add_patch(Rectangle((r["L"] - k["trail"] - k["wheel_r"], s * r["cy"] - 5), 2 * k["wheel_r"], 10, fc="#7d5ba6", zorder=3))  # fmt: skip
    b, p = boxes(r)
    ax.add_patch(Rectangle(b[:2], *b[2:], fc=C_BATT, ec="#a8741a", zorder=2))
    ax.add_patch(Rectangle(p[:2], *p[2:], fc=C_PCB, ec="#3f8a3a", zorder=2))
    if duck:
        parts = DUCK[r["pose"]]["parts"]
        if body:
            for n in ("head", "trunk", "legs"):
                for s in (1, -1) if n == "legs" else (1,):  # 外形線は片脚だけなので、反対側は鏡写しで描く
                    poly(ax, parts[n]["top"], r["xd"], 0, 1, s, fc="none", ec=C_DUCK, lw=1, ls=":", zorder=5)
        for n in ("foot_l", "foot_r"):
            poly(ax, parts[n]["top"], r["xd"], 0, fc=C_DUCK, ec="#8a5a0c", lw=1.8, alpha=0.45, zorder=6)
            poly(ax, parts[n]["top"], r["xd"], 0, fc="none", ec="#8a5a0c", lw=1.8, zorder=6)
    ax.add_patch(Polygon(r["poly"], fc="none", ec=RED, lw=1.3, ls="--", zorder=7))
    com_mark(ax, r["c"], 0)


def draw_side(ax, r, post=True):
    W, D = r["W"], r["D"]
    back, k = -(TAIL + WALL), CASTERS[r["caster"]]
    ax.plot([-260, 330], [0, 0], color=INK, lw=2)
    dz = DECK + duck_above_deck(r["pose"])
    parts = DUCK[r["pose"]]["parts"]
    for n, a in (("head", 0.30), ("trunk", 0.40), ("legs", 0.55), ("foot_l", 0.8)):
        poly(ax, parts[n]["side"], r["xd"], dz, fc=C_DUCK, ec="#8a5a0c", lw=1, alpha=a, zorder=3)
    if post:
        top = dz + parts["trunk"]["min"][2]
        ax.add_patch(Rectangle((r["xd"] - 32, DECK), 64, top - DECK, fc="#dfe5ea", ec=SUB, lw=1.3, hatch="//", zorder=2))
    ax.add_patch(Rectangle((back, CASE_TOP), D, PLATE, fc="#cfd6dd", ec=INK, lw=1.5, zorder=5))
    poly(ax, np.asarray(MOD["case_side"]) * [1, -1], 0, CASE_TOP, fc=C_MOD, ec="#4f77ab", lw=1.2, zorder=4)
    ax.add_patch(Circle((0, WHEEL_R), WHEEL_R, fc=C_TYRE, ec=INK, lw=1.2, alpha=0.85, zorder=4))
    ax.add_patch(Circle((0, WHEEL_R), 3, fc="white", zorder=5))
    b, p = boxes(r)
    ax.add_patch(Rectangle((b[0], CASE_TOP - 34), b[2], 30, fc="none", ec="#a8741a", lw=1.5, ls="--", zorder=6))
    ax.add_patch(Rectangle((p[0], CASE_TOP - 22), p[2], 18, fc=C_PCB, ec="#3f8a3a", zorder=4))
    wr, xw = k["wheel_r"], r["L"] - k["trail"]
    ax.add_patch(Circle((xw, wr), wr, fc="#7d5ba6", ec=INK, zorder=6))
    ax.add_patch(Polygon([(xw - 3, wr), (xw + 3, wr), (r["L"] + 10, 33), (r["L"] - 10, 33)], fc=C_CAST, ec="#7d5ba6", zorder=5))  # fmt: skip
    ax.add_patch(Rectangle((r["L"] - 15, 33), 30, CASE_TOP - 33, fc="#dfe5ea", ec=SUB, hatch="//", zorder=3))
    com_mark(ax, r["c"], r["h"])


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


# ---- 図 ---------------------------------------------------------------------
def fig_top(r):
    W, D = r["W"], r["D"]
    back, front = -(TAIL + WALL), D - TAIL - WALL
    fig = canvas(12, 9.6, f"上面図（案A: 立ったまま載せる）  幅 {W} × 奥行き {D} mm",
                 "上から透かして見た図。右が前。青・灰・黄・緑・紫は天板の下、オレンジ（足）は天板の上。点線は duck の体の影")  # fmt: skip
    ax = axes(fig, [0.02, 0.02, 0.96, 0.86], (-190, 300), (-185, 180))
    draw_top(ax, r)
    feet = [DUCK["stand"]["parts"][f] for f in ("foot_l", "foot_r")]
    fy = (feet[1]["min"][1], feet[0]["max"][1])
    dim(ax, (back, -W / 2), (front, -W / 2), f"奥行き {D}", (0, -40), size=14)
    dim(ax, (0, -W / 2), (r["L"], -W / 2), f"車輪の軸〜キャスター {r['L']:.0f}", (0, -18))
    dim(ax, (back, -W / 2), (back, W / 2), f"幅 {W}", (-62, 0), size=14)
    dim(ax, (back, -r["tread"] / 2), (back, r["tread"] / 2), f"左右の車輪の間隔 {r['tread']:.0f}", (-32, 0))
    dim(ax, (front, fy[0]), (front, fy[1]), f"足の外幅 {fy[1] - fy[0]:.0f}", (18, 0), "#8a5a0c")
    note(ax, (-20, W / 2 - 38), (-150, 150), "車輪 φ70（ルンバ）")
    note(ax, (60, W / 2 - 14), (-20, 165), "車輪アッシー（左右で鏡写し）")
    note(ax, (r["L"] + 8, r["cy"] + 15), (185, 150), "キャスター（前に 2 個）\n破線の円 = 首を振る範囲")
    note(ax, (r["xd"] + 35, W / 2 - 35), (195, 80), "duck の足（天板の上）", "#8a5a0c")
    note(ax, (r["c"] + 5, 5), (195, 40), "duck ＋ 台車の重心", RED)
    note(ax, (r["L"] - 12, -48), (195, -48), "赤い破線 = 床に着く 4 点。\n重心がこの外に出ると倒れる", RED)
    b, p = boxes(r)
    ax.text(b[0] + b[2] / 2, 0, "電池\n110×70×30\nまで", ha="center", va="center", zorder=9, bbox=dict(fc=C_BATT, ec="none", pad=1))
    ax.text(p[0] + p[2] / 2, 0, "基板\nRP2040\nDRV8871\n×2", ha="center", va="center", zorder=9, fontsize=9.5, bbox=dict(fc=C_PCB, ec="none", pad=1))
    note(ax, (front - 5, -W / 2 + 10), (190, -130), f"判定: 25cm 以内に収まる\n（余り 幅 {LIMIT - W}、奥行き {LIMIT - D} mm）", "#1e7d34", size=13)  # fmt: skip
    finish(fig, "top-view.png")


def fig_side(r):
    D = r["D"]
    back, front = -(TAIL + WALL), D - TAIL - WALL
    dz = DECK + duck_above_deck("stand")
    top = dz + DUCK["stand"]["parts"]["head"]["max"][2]
    fig = canvas(11, 12.2, f"側面図（案A: 立ったまま載せる）  奥行き {D} mm、全高 約 {top:.0f} mm",
                 "右側から見た図。右が前。duck の形は公式 v2 の 3D モデル（立ち姿勢）から")  # fmt: skip
    ax = axes(fig, [0.02, 0.01, 0.96, 0.9], (-235, 335), (-70, 600))
    draw_side(ax, r)
    dim(ax, (back, 0), (front, 0), f"奥行き {D}", (0, -50), size=14)
    dim(ax, (0, 0), (r["L"], 0), f"車輪の軸〜キャスター {r['L']:.0f}", (0, -22))
    dim(ax, (back, 0), (back, DECK), f"{DECK}", (-28, 0))
    ax.text(-225, 28, "天板の高さ 85 は仮。\n実測①で決まる", ha="left", va="center")
    dim(ax, (r["c"], 0), (r["c"], r["h"]), f"全体の重心 {r['h']:.0f}", (195, 0), RED)
    dim(ax, (r["c"], 0), (r["c"], top), f"全高 約 {top:.0f}", (232, 0))
    note(ax, (r["xd"] - 32, DECK + 90), (-225, 215), "胴体の支え（印刷）\n電源が切れても\nduck が崩れない")
    note(ax, (r["c"] - 5, r["h"] + 5), (-225, 300), "duck ＋ 台車の重心", RED)
    note(ax, (-20, 60), (-225, 140), "車輪アッシー（青）")
    note(ax, (boxes(r)[0][0], CASE_TOP - 25), (-225, 100), "電池（車輪の間）")
    note(ax, (r["L"] + 12, 60), (165, 118), "キャスターの台")
    note(ax, (boxes(r)[1][0] + 30, CASE_TOP - 10), (165, 150), "基板（緑）")
    finish(fig, "side-view.png")




def fig_compare(a, c):
    fig = canvas(13, 11.6, "載せ方で、台の最小寸法が変わる",
                 "同じ縮尺。灰色の点線 = 上限の 25cm 四方。倒れにくさの基準は両方とも同じ")  # fmt: skip
    for i, (r, name) in enumerate(((a, "案A: 立ったまま、足を天板に置く"), (c, "案B: 脚を後ろに伸ばし、胴体で載せる"))):
        x = 0.01 + 0.5 * i
        ax = axes(fig, [x, 0.44, 0.48, 0.45], (-215, 285), (-165, 185))
        mid = r["D"] / 2 - TAIL - WALL
        ax.add_patch(Rectangle((mid - 125, -125), 250, 250, fc="none", ec=SUB, ls=":", lw=1.2))
        draw_top(ax, r)
        ax.text(35, 176, name, ha="center", fontsize=14, weight="bold")
        ax.text(35, 152, f"幅 {r['W']} × 奥行き {r['D']} mm", ha="center", fontsize=14, color="#1e7d34")
        dim(ax, (-TAIL - WALL, -r["W"] / 2), (r["D"] - TAIL - WALL, -r["W"] / 2), f"{r['D']}", (0, r["W"] / 2 - 145))  # fmt: skip
        right = r["D"] - TAIL - WALL
        dim(ax, (right, -r["W"] / 2), (right, r["W"] / 2), f"{r['W']}", (62, 0))
        ax = axes(fig, [x, 0.0, 0.48, 0.44], (-235, 335), (-20, 590))
        draw_side(ax, r, post=i == 0)
        if i == 1:
            z = duck_above_deck("legs_back") + DUCK["legs_back"]["parts"]["trunk"]["min"][2]
            ax.add_patch(Rectangle((r["xd"] - 32, DECK), 64, z, fc="#dfe5ea", ec=SUB, hatch="//", zorder=2))
        note(ax, (r["c"] + 7, r["h"]), (225, r["h"]), f"重心 {r['h']:.0f}", RED)
    finish(fig, "compare.png")


def fig_wiring():
    fig = canvas(14, 9.4, "配線図（車輪 2 個 ＋ DRV8871 ×2 ＋ RP2040-Zero）",
                 "太線 = 12V とモーター（AWG22 くらい）。細線 = 信号。ピン番号は firmware/roomba_wheel_test/main.py と同じ")  # fmt: skip
    ax = axes(fig, [0.01, 0.01, 0.98, 0.88], (0, 1400), (0, 830))
    ax.set_aspect("auto")

    def box(x, y, w, h, title, sub="", fc="#f4f6f8"):
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=8", fc=fc, ec=INK, lw=1.6, zorder=3))  # fmt: skip
        ax.text(x + w / 2, y + h - 22, title, ha="center", va="center", fontsize=13, weight="bold", zorder=5)
        ax.text(x + w / 2, y + h - 50, sub, ha="center", va="center", fontsize=10, color=SUB, zorder=5)

    def wire(pts, color, lw=1.8, ls="-"):
        ax.plot(*zip(*pts), color=color, lw=lw, ls=ls, zorder=2, solid_joinstyle="round")

    def pin(x, y, t, ha):
        ax.text(x + (10 if ha == "left" else -10), y, t, ha=ha, va="center", fontsize=10.5, zorder=5)
        ax.plot(x, y, "o", color=INK, ms=4, zorder=6)

    P12, GND, MOT, S1, S2 = "#c0392b", "#222222", "#8e44ad", "#d2691e", "#1f6fc4"
    box(40, 600, 190, 130, "電源 12V", "未決（左下の候補）", "#fdeeda")
    box(285, 640, 110, 70, "ヒューズ", "3A（仮）")
    box(450, 640, 130, 70, "主スイッチ", "手で切る")
    box(250, 230, 230, 250, "RP2040-Zero", "")
    box(20, 300, 150, 100, "Pi か PC", "USB（給電＋指令）")
    for i, (side, y) in enumerate((("左", 400), ("右", 110))):
        box(700, y, 250, 220, f"DRV8871（{side}）", "VM ピンは つながない")
        box(1130, y + 20, 240, 180, f"{side}の車輪アッシー", "A = 赤の線、B = 黒の線")
        for lab, yy, col in (("IN1", y + 130, S1), ("IN2", y + 95, S2), ("GND", y + 60, GND)):
            pin(700, yy, lab, "left")
        for lab, yy in (("POWER(+)", y + 145), ("POWER(−)", y + 115), ("MOTOR(1)", y + 75), ("MOTOR(2)", y + 40)):
            pin(950, yy, lab, "right")
        pin(1130, y + 75, "A", "left")
        pin(1130, y + 40, "B", "left")
        wire([(950, y + 75), (1130, y + 75)], MOT, 3.5)
        wire([(950, y + 40), (1130, y + 40)], MOT, 3.5)
        wire([(950, y + 145), (1010, y + 145), (1010, 675)], P12, 3.5)
        wire([(950, y + 115), (1060, y + 115), (1060, 770)], GND, 3.5)
        g1, g2 = (("GP2", 420), ("GP3", 385)) if i == 0 else (("GP4", 350), ("GP5", 315))
        for (lab, yy), yd, col, xm in ((g1, y + 130, S1, 560 + 45 * i), (g2, y + 95, S2, 580 + 45 * i)):
            pin(480, yy, lab, "right")
            wire([(480, yy), (xm, yy), (xm, yd), (700, yd)], col)
    pin(480, 265, "GND", "right")
    wire([(480, 265), (660, 265)], GND)
    wire([(660, 170), (660, 460)], GND)
    for y in (460, 170):
        wire([(660, y), (700, y)], GND)
    wire([(170, 350), (250, 350)], SUB, 3)
    wire([(230, 675), (285, 675)], P12, 3.5)
    wire([(395, 675), (450, 675)], P12, 3.5)
    wire([(580, 675), (1010, 675)], P12, 3.5)
    wire([(135, 730), (135, 770), (1060, 770)], GND, 3.5)
    ax.text(780, 690, "+12V", color=P12, fontsize=12, weight="bold")
    ax.text(780, 783, "−（GND）", fontsize=12, weight="bold")
    for x, y in ((1010, 545), (1060, 515), (660, 265)):
        ax.plot(x, y, "o", color=INK, ms=7, zorder=6)
    ax.text(20, 195, "電源の候補（どれか 1 つ）", fontsize=12.5, weight="bold", va="top")
    ax.text(20, 165, "1. 安定化電源 12V を線で引く … 手持ち。最初の試験はこれ\n"
            "2. USB PD モバイルバッテリー ＋ 12V 取り出し基板 … 充電が簡単。\n    12V・3A が出る機種に限る。軽い負荷で切れないかを試す\n"
            "3. 3 セル リチウム電池（11.1V、保護回路つき） … 小さいが、\n    専用充電器と扱いの注意が要る",
            fontsize=10.5, va="top", linespacing=1.5)  # fmt: skip
    ax.text(700, 75, "・電流の上限の見込み: 12V ÷ 12.9Ω ≒ 0.93A（車輪 1 個が止められたとき。計算値）\n"
            "・車輪の回転センサー（ENC）は次の段階。信号の引き上げ先は 3.3V（5V は不可）\n"
            "・duck の 7.4V 電源とは分ける。つなぐのは USB だけ",
            fontsize=10.5, va="top", linespacing=1.6)  # fmt: skip
    finish(fig, "wiring.png")


def fig_measure():
    fig = canvas(14, 9.6, "実物で測ってほしい所は 6 つ（番号は文書の表と同じ）",
                 "左 = 車輪アッシーを横から（車輪を下にした向き）。右 = 下から（車輪の側から）見た所。絵は 3D スキャン")  # fmt: skip
    ax = axes(fig, [0.0, 0.33, 0.5, 0.56], (-85, 110), (-122, 40))
    ax.imshow(plt.imread(HERE / "module_side.jpg"), extent=MOD["image_extent"]["side"], zorder=1)
    ax.set(xlim=(-85, 110), ylim=(-122, 40))
    wb = -MOD["drop_extended"]
    ax.plot([-80, 105], [wb, wb], color=INK, lw=2)
    ax.text(104, wb - 4, "床", ha="right", va="top")
    dim(ax, (-50, wb), (-50, 0), "① 床〜ケース上面", (-18, 0), RED, 13)
    ax.annotate("", (15, 3), (15, 27), arrowprops=dict(arrowstyle="-|>", color=RED, lw=2.5))
    ax.text(20, 20, "2 回測る: 1kg を載せて／\nいっぱいまで押し込んで", color=RED, fontsize=11.5, va="center")
    ax = axes(fig, [0.5, 0.33, 0.5, 0.56], (-75, 120), (-82, 80))
    ax.imshow(plt.imread(HERE / "module_top.jpg"), extent=MOD["image_extent"]["top"], zorder=1)
    ax.set(xlim=(-75, 120), ylim=(-82, 80))
    dim(ax, (78, -INNER), (78, OUTER), "② 全体の幅", (24, 0), RED, 13)
    note(ax, (74, 16), (-70, 58), "③ ねじ穴（この耳など、使えそうな穴）の直径と、穴どうしの間隔", RED, size=12)
    ax.text(-70, -48, "④ もう 1 個は、\n   鏡に写した形か", color=RED, fontsize=12.5, va="center")
    ax = axes(fig, [0.0, 0.0, 1.0, 0.31], (-420, 420), (-20, 220))
    p = DUCK["stand"]["parts"]
    for n in ("foot_l", "foot_r"):
        poly(ax, [(y, x) for x, y in p[n]["top"]], -200, 115, fc=C_DUCK, ec="#8a5a0c", alpha=0.55, lw=1.5)
    ax.text(-200, 125, "duck の足\n（上から）", ha="center", va="center")
    dim(ax, (-200 + p["foot_r"]["min"][1], 72), (-200 + p["foot_l"]["max"][1], 72), "⑤ 左右の足の外幅", (0, -30), RED, 13)
    ax.text(40, 150, "⑥ 重さ（はかりで）", color=RED, fontsize=13)
    ax.text(40, 85, "・車輪アッシー 1 個\n・duck 全体（電池や頭の部品も付けた状態）", fontsize=12, linespacing=1.7)
    ax.text(40, 40, "duck の電源を切るときは、必ず手で支える", fontsize=11, color=SUB)
    finish(fig, "measure.png")


# ---- 表 ---------------------------------------------------------------------
def report(cases):
    names = {"stand": "A 立ったまま", "legs_back": "B 脚を後ろに伸ばす"}
    L = ["<!-- scripts/carrier_base/layout.py が作る。手で直さない -->", "# 計算結果", "", "## 最小寸法", "",
         "| 載せ方 | キャスター | 幅 × 奥行き [mm] | 重心の高さ | 倒れるまでの距離 | 余裕（÷高さ） | 倒れる傾き |", "|---|---|---|---|---|---|---|"]  # fmt: skip
    for r in cases:
        extra = "" if "duck の足が全部載る" in r["width"] or r["pose"] != "stand" else "（足のはみ出しを許す）"
        L.append(f"| {names[r['pose']]}{extra} | {r['caster']} | **{r['W']} × {r['D']}** | {r['h']:.0f} | {r['margin']['全方向']:.0f} | {r['ratio']:.2f} | {r['angle']:.0f}° |")  # fmt: skip
    L += ["", "## 何が寸法を決めているか（それぞれの条件だけで要る寸法。太字がいちばん厳しい）", ""]
    L += ["| 載せ方・キャスター | 幅の条件 | 奥行きの条件 |", "|---|---|---|"]
    for r in cases:
        cell = lambda d: "<br>".join((f"**{k} {v:.0f}**" if v == max(d.values()) else f"{k} {v:.0f}") for k, v in d.items())  # noqa: E731  # fmt: skip
        L.append(f"| {names[r['pose']]}・{r['caster']} | {cell(r['width'])} | {cell(r['depth'])} |")
    r = cases[0]
    L += ["", f"## 仮定がずれたとき（案A・{r['caster']}、{r['W']} × {r['D']}）", "", "| 条件 | 重心の高さ | 余裕（÷高さ） | 倒れる傾き |", "|---|---|---|---|"]  # fmt: skip
    up = MOD["drop_extended"] - CASE_TOP
    for name, h, x in (
        ("基準", r["h"], r["c"]),
        (f"ばねが縮まず、天板が {up:.0f}mm 高い", total_com_height("stand", deck=DECK + up), r["c"]),
        ("duck が 1.0kg（置き場所は同じ）", total_com_height("stand", m_duck=1.0), total_com_x(r, m_duck=1.0)),
        ("頭の上（duck の重心の 250mm 上）に 0.3kg 追加", total_com_height("stand", extra=(0.3, 250)), total_com_x(r, extra=0.3)),
        ("duck を 10mm 後ろにずらして載せた", r["h"], total_com_x(r, shift=-10)),
    ):  # fmt: skip
        mm = edge_margin(r["poly"], (x, 0))
        L.append(f"| {name} | {h:.0f} | {mm / h:.2f} | {math.degrees(math.atan(mm / h)):.0f}° |")
    L += ["", "## duck を置く位置", "", "車輪の軸から、duck の重心までの前後の距離: " + "、".join(
        f"{names[q['pose']]}・{q['caster']} {q['xd']:.0f}mm（全体の重心は {q['c']:.0f}mm）" for q in cases if "ボール" not in q["caster"])]  # fmt: skip
    (OUT / "results.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))


if __name__ == "__main__":
    OUT.mkdir(parents=True, exist_ok=True)
    A, A_ball = solve("stand", "自在"), solve("stand", "ボール")
    B, B_ball = solve("legs_back", "自在"), solve("legs_back", "ボール")
    report([A, A_ball, solve("stand", "ボール", full_foot=False), B, B_ball])
    fig_top(A)
    fig_side(A)
    fig_compare(A, B)
    fig_wiring()
    fig_measure()
