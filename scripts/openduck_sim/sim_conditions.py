"""シミュレーション条件の定義（1 か所）。計算に使った数値を、出典の有無と一緒に、実行のたびに記録する。

結果の JSON（`conditions` キー）、Markdown の表、動画の画面表示、文書とテストは、すべてここから作る。
各値の確度は 2 種類だけ: 「出典あり（出典名）」か「仮定」。出典のない数字を、出典ありと書かない。
"""

from __future__ import annotations

import datetime as _dt
import subprocess
from dataclasses import dataclass, field
from pathlib import Path

from .model import G, CarriageParams, Duck, layout
from .servo import SERVO_SOURCES, Servo

# ---- 配置 D のバネの予荷重（1 か所） --------------------------------------------------------
D_PRELOAD_N = 5.0  # キャスター 1 個の静荷重 [N]（暫定。2026-12-12 に、10N から 5N に戻した。運用の加速度は 0.2 g 以下）
D_PRELOAD_N_COMPARE = 10.0  # 比較用（10N の結果を残す）。受け入れ試験の既定ではない

SRC_OWNER = "出典あり（オーナーの候補表 #22。ラベル照合は未了）"
SRC_UPSTREAM = "出典あり（上流 Open_Duck_Mini v2 robot.xml、Apache-2.0）"
SRC_OWNER_SPEC = "出典あり（オーナーの指定）"
SRC_WAVESHARE = (
    "出典あり（Waveshare ST3215 Servo 文書: https://docs.waveshare.com/ST3215_Servo）"
)
SRC_BOM = "出典あり（アスクル TRUSCO の製品ページ。BOM PR #43 の記載）"
SRC_DEF = "出典あり（MuJoCo の設定・本スクリプトの定義値）"
ASSUME = "仮定"

REPO = Path(__file__).resolve().parents[2]


@dataclass(frozen=True)
class Cond:
    group: str
    key: str
    value: object
    unit: str
    basis: str  # 「出典あり（…）」か「仮定」
    note: str = ""

    @property
    def sourced(self) -> bool:
        return self.basis.startswith("出典あり")


def _git_hash() -> str:
    try:
        h = subprocess.run(
            ["git", "rev-parse", "--short", "HEAD"],
            cwd=REPO,
            capture_output=True,
            text=True,
            timeout=10,
        ).stdout.strip()
        dirty = subprocess.run(
            ["git", "status", "--porcelain", "--", "scripts"],
            cwd=REPO,
            capture_output=True,
            text=True,
            timeout=10,
        ).stdout.strip()
        return (h or "不明") + ("（未コミットの変更あり）" if dirty else "")
    except Exception:
        return "不明"


def _inertia_diag(duck: Duck) -> tuple[float, float, float]:
    """機体全体の、重心まわりの慣性（対角成分）[kg·m²]。部品の慣性 + 平行軸の定理。"""
    cx, cy, cz = duck.com
    ixx = iyy = izz = 0.0
    for b in duck.bodies:
        m = b["mass"]
        dx, dy, dz = (b["com"][0] - cx, b["com"][1] - cy, b["com"][2] - cz)
        i = b["inertia_about_com"]
        ixx += i[0][0] + m * (dy * dy + dz * dz)
        iyy += i[1][1] + m * (dx * dx + dz * dz)
        izz += i[2][2] + m * (dx * dx + dy * dy)
    return ixx, iyy, izz


def _shape_desc(p: CarriageParams, duck: Duck) -> str:
    if p.duck_shape != "hull":
        return "外形箱（box）"
    import json as _json

    from .model import HULLS

    h = _json.loads(HULLS.read_text())
    return (
        f"凸包（hull）: 上流メッシュ 1 つ → 凸包 1 つ（{h['n_hulls']} 個）、1 つあたり頂点 {h['max_hull_vert']} 以下に簡略化"
        f"（頂点 {h['n_hull_vertices']} 個。元のメッシュとの最大の差 {h['max_simplification_error_m'] * 1000:.1f} mm）"
    )


def _static_load(p: CarriageParams) -> float:
    """キャスター 1 個の静荷重 [N]。予荷重つきの型は、その値。従来の型は k × 初期の伸び。"""
    if p.caster_static_load is not None:
        return p.caster_static_load
    return (p.caster_spring or 0.0) * p.caster_preload


def servo_conditions(s: Servo) -> list[Cond]:
    src = SERVO_SOURCES.get(s.name, {})
    return [
        Cond(
            "サーボ",
            "停動トルク",
            s.stall_kgcm,
            "kg·cm",
            src.get("torque", (ASSUME, ""))[0],
            src.get("torque", (ASSUME, ""))[1],
        ),
        Cond(
            "サーボ",
            "ギア比",
            f"1:{s.gear}",
            "",
            src.get("gear", (ASSUME, ""))[0],
            src.get("gear", (ASSUME, ""))[1],
        ),
        Cond(
            "サーボ",
            "無負荷回転数",
            s.noload_rpm,
            "rpm",
            src.get("rpm", (ASSUME, ""))[0],
            src.get("rpm", (ASSUME, ""))[1],
        ),
        Cond(
            "サーボ",
            "停動電流",
            s.stall_current_a,
            "A",
            src.get("current", (ASSUME, ""))[0],
            src.get("current", (ASSUME, ""))[1],
        ),
        Cond(
            "サーボ",
            "ロータ慣性（出力軸換算）",
            round(s.armature, 6),
            "kg·m²",
            ASSUME,
            "上流の joint armature 0.01 を 1:345 相当とみなし、ギア比の 2 乗で換算",
        ),
    ]


def conditions(
    p: CarriageParams, duck: Duck, servo: Servo, sweeps: dict | None = None
) -> list[Cond]:
    """この実行で使う条件の一覧。p・duck・servo から値を読むので、実際に計算した値と食い違わない。"""
    from . import poweroff as po  # 循環 import を避ける

    lay = layout(p, duck)
    ixx, iyy, izz = _inertia_diag(duck)
    f0 = _static_load(p)
    out = [
        Cond(
            "配置", "車輪の直径", 2 * p.wheel_r * 1000, "mm", ASSUME, "配置 D の設計値"
        ),
        Cond("配置", "キャスターの直径", 2 * p.caster_r * 1000, "mm", ASSUME),
        Cond(
            "配置",
            "車輪軸からキャスターまで（前後）",
            [round(x * 1000) for x in p.caster_xs],
            "mm",
            ASSUME,
        ),
        Cond("配置", "トレッド（左右の車輪の中心間）", p.track * 1000, "mm", ASSUME),
        Cond("配置", "バネ定数", p.caster_spring, "N/m", ASSUME),
        Cond(
            "配置",
            "バネの予荷重（キャスター 1 個の静荷重）",
            round(f0, 3),
            "N",
            ASSUME,
            f"暫定 5N（運用の加速度は 0.2 g 以下）。10N は比較用（{D_PRELOAD_N_COMPARE:g}N）。履歴は conditions-log.md",
        ),
        Cond(
            "配置",
            "バネの可動量（ストローク）",
            p.caster_travel * 1000,
            "mm",
            ASSUME,
            "予荷重つきの型では、下端から上端までの全可動量（静止時は、下端から「突き出し」だけ上）。上端は硬いストッパ（底付き）。BOM の短いバネでは 10〜15mm（設計の計算。出典なし）",
        ),
        Cond(
            "配置",
            "バネのダンパ",
            p.caster_damping,
            "N·s/m",
            ASSUME,
            "ダンパなしの設計は 0",
        ),
        Cond(
            "配置",
            "バネの型",
            (
                "予荷重つき（下端に静止。上へストローク）"
                if p.caster_static_load is not None
                else "従来（自由長が q=0。静荷重 = k × 初期の伸び、下へ余裕あり）"
            ),
            "",
            ASSUME,
            "予荷重つきの型は、BOM（PR #43）の組み付け方（スペーサーで予荷重、可動板は下端）に合わせた。従来の型は受け入れ試験（PR #42）で使った",
        ),
        *(
            [
                Cond(
                    "配置",
                    "下端でのキャスターの突き出し（下向きの余裕）",
                    p.caster_protrusion * 1000,
                    "mm",
                    ASSUME,
                    "静荷重 = 予荷重 P' + k × 突き出し。これだけ下へ追従できる",
                ),
                Cond(
                    "配置",
                    "ブッシュのクーロン摩擦",
                    p.caster_friction,
                    "N",
                    ASSUME,
                    "ダンパなしの設計の減衰（出典なし）。0.5・1・2N を振る",
                ),
                Cond(
                    "配置",
                    "底付きのストッパ",
                    "硬い（拘束の時定数 0.004 s）",
                    "",
                    ASSUME,
                    "MuJoCo の関節範囲（solreflimit）。ストッパの実際の硬さは未確認",
                ),
            ]
            if p.caster_static_load is not None
            else []
        ),
        *(
            [
                Cond(
                    "バネ（部品）",
                    "型番と k",
                    (
                        "TRUSCO TSS-55200（k 1.000 N/mm、自由長 36mm）"
                        if p.caster_spring >= 900
                        else "TRUSCO TSS-55180（k 0.530 N/mm、自由長 35mm）"
                    ),
                    "",
                    SRC_BOM,
                    "BOM（PR #43 docs/bom.md）の候補。k はシミュレーションでは仮定の値として与える（実機は実測）",
                ),
                Cond(
                    "バネ（部品）",
                    "許容荷重",
                    21.97 if p.caster_spring >= 900 else 11.4,
                    "N",
                    SRC_BOM,
                    "超えない設計にする（実際は、上限の 85〜90% 以内）",
                ),
            ]
            if p.caster_static_load is not None and p.caster_spring
            else []
        ),
        Cond(
            "形状",
            "機体の衝突形状",
            _shape_desc(p, duck),
            "",
            SRC_UPSTREAM if p.duck_shape == "hull" else ASSUME,
            "hull: 上流 STL から作った凸包（形状は出典あり、凸包の分割・簡略化は本ツールの方法）。box: 外形箱（従来。実形状より大きめ）",
        ),
        Cond("質量", "機体の質量", round(duck.mass, 4), "kg", SRC_UPSTREAM),
        Cond(
            "質量",
            "機体の重心（機体座標 x,y,z）",
            [round(x, 4) for x in duck.com],
            "m",
            SRC_UPSTREAM,
            "脚を後ろへ水平に伸ばした姿勢（オーナーの指定）",
        ),
        Cond(
            "質量",
            "機体の慣性（重心まわり Ixx,Iyy,Izz）",
            [round(x, 5) for x in (ixx, iyy, izz)],
            "kg·m²",
            SRC_UPSTREAM,
            "部品の慣性 + 平行軸の定理",
        ),
        Cond(
            "質量",
            "台車の質量",
            round(lay["other_mass"], 4),
            "kg",
            ASSUME,
            f"デッキ {p.deck_mass}・サーボ {p.servo_mass}×2・車輪 {p.wheel_mass}×2・キャスター {p.caster_mass}×{len(p.caster_xs)}（各 kg）",
        ),
        Cond(
            "質量",
            "全体の質量",
            round(lay["total_mass"], 4),
            "kg",
            ASSUME,
            "機体は出典あり、台車は仮定",
        ),
        Cond(
            "質量",
            "全体の重心の位置（車輪軸から、+ が前）",
            round(p.com_offset * 1000, 1),
            "mm",
            ASSUME,
            "配置の設計値（機体の取り付け位置で合わせる）",
        ),
        Cond(
            "摩擦",
            "車輪と床の摩擦係数 μ",
            p.mu_wheel,
            "",
            ASSUME,
            "試験によっては 0.6〜1.2 を振る",
        ),
        Cond("摩擦", "キャスターと床の摩擦係数", p.mu_caster, "", ASSUME),
        Cond(
            "摩擦",
            "車輪の転がり抵抗係数 C_RR",
            po.C_RR,
            "",
            ASSUME,
            "硬いゴムのタイヤと室内の床の一般的な桁。出典なし",
        ),
        Cond(
            "摩擦",
            "車輪 2 個が支える重量の割合",
            po.WHEEL_LOAD_SHARE,
            "",
            ASSUME,
            "転がり抵抗の計算用",
        ),
        Cond(
            "摩擦",
            "逆駆動の抵抗（トルクオフ時、車輪軸）",
            dict(po.BACKDRIVE),
            "N·m",
            ASSUME,
            "弱 / 強（ロック。車輪が滑るまで効く値）",
        ),
        Cond(
            "摩擦",
            "脚の関節の受動摩擦",
            dict(po.LEG_FRICTION),
            "N·m",
            ASSUME,
        ),
        Cond(
            "摩擦",
            "股関節ピッチ軸の位置（機体座標 x,z）",
            [-0.020, 0.0],
            "m",
            ASSUME,
            "上流の roll_to_pitch 部品の重心に置く",
        ),
    ]
    out += servo_conditions(servo)
    out += [
        Cond("制御", "車輪の速度ループのゲイン kv", p.kv, "N·m·s/rad", ASSUME),
        Cond(
            "計算",
            "タイムステップ",
            0.0005,
            "s",
            SRC_DEF,
            "model.py の <option timestep>",
        ),
        Cond(
            "計算",
            "転倒の定義（傾き）",
            po.TIP_DEG,
            "°",
            SRC_OWNER_SPEC,
            "または静止時に重心が支持多角形の外",
        ),
        Cond(
            "計算",
            "浮きの定義",
            "支持荷重 < 体重の 1%（10 ms 平均）",
            "",
            SRC_OWNER_SPEC,
        ),
    ]
    for k, v in (sweeps or {}).items():
        out.append(Cond("振った値", k, v, "", ASSUME, "試験で振る値（基準ではない）"))
    return out


def run_meta() -> dict:
    import mujoco

    return {
        "実行日時": _dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "MuJoCo": mujoco.__version__,
        "スクリプトの git ハッシュ": _git_hash(),
    }


def to_json(conds: list[Cond], meta: dict | None = None) -> dict:
    return {
        "meta": meta or run_meta(),
        "items": [
            {
                "group": c.group,
                "key": c.key,
                "value": c.value,
                "unit": c.unit,
                "basis": c.basis,
                "note": c.note,
            }
            for c in conds
        ],
    }


def _fmt(v) -> str:
    if isinstance(v, dict):
        return "、".join(f"{k}={x:g}" for k, x in v.items())
    if isinstance(v, (list, tuple)):
        return (
            "("
            + ", ".join(f"{x:g}" if isinstance(x, (int, float)) else str(x) for x in v)
            + ")"
        )
    if isinstance(v, float):
        return f"{v:g}"
    return str(v)


def to_markdown(conds: list[Cond], meta: dict | None = None) -> str:
    meta = meta or run_meta()
    lines = ["| 項目 | 値 | 確度 | 備考 |", "|---|---|---|---|"]
    group = None
    for c in conds:
        if c.group != group:
            group = c.group
            lines.append(f"| **{group}** | | | |")
        unit = f" {c.unit}" if c.unit else ""
        lines.append(f"| {c.key} | {_fmt(c.value)}{unit} | {c.basis} | {c.note} |")
    head = "実行: " + " / ".join(f"{k} {v}" for k, v in meta.items()) + "\n"
    return head + "\n" + "\n".join(lines) + "\n"


def overlay_lines(
    p: CarriageParams, servo: Servo, mu: float | None = None
) -> list[str]:
    """動画の画面に出す 2 行（主要な条件。確度つき）。値は p・servo から読む。"""
    from . import poweroff as po

    f0 = _static_load(p)
    return [
        f"条件: 輪径{2 * p.wheel_r * 1000:.0f} キャスター径{2 * p.caster_r * 1000:.0f} "
        f"±{p.caster_xs[1] * 1000:.0f}mm k{p.caster_spring:g}N/m 予荷重{f0:g}N（仮定）",
        f"μ{(mu or p.mu_wheel):g}（仮定） 転がり抵抗{po.C_RR:g}（仮定） "
        f"{servo.stall_kgcm:g}kg·cm 1:{servo.gear} {servo.noload_rpm:g}rpm（回転数は仮定）",
    ]


def write_sidecar(
    result_path: str | Path,
    p: CarriageParams,
    duck: Duck,
    servo: Servo,
    sweeps: dict | None = None,
    note: str = "",
) -> None:
    """結果ファイルの隣に、条件を書く（<名前>.conditions.json と .conditions.md）。
    結果が配列の JSON など、条件のキーを足せないファイルに使う。"""
    result_path = Path(result_path)
    conds = conditions(p, duck, servo, sweeps)
    meta = run_meta()
    if note:
        meta = {**meta, "注記": note}
    base = result_path.with_suffix("")
    Path(f"{base}.conditions.json").write_text(
        __import__("json").dumps(to_json(conds, meta), indent=1, ensure_ascii=False)
        + "\n"
    )
    Path(f"{base}.conditions.md").write_text(to_markdown(conds, meta))
