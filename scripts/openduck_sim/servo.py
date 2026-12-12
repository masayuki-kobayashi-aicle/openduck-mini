"""駆動サーボ（Feetech STS3215）の候補と、直流モータの近似モデル。

数字の確度（このファイルの値は、すべてどちらかに分けて書く）:
  出典あり  : オーナーが Issue #22 に挙げた候補表のトルク（kg·cm）とギア比。実物のラベルとの照合は未了。
  出典あり  : 1:345（7.4V）の停動電流 2.5 A（Waveshare ST3215 Servo 文書）。2026-12-12 に 2.7 → 2.5 へ修正。
  仮定      : 無負荷回転数（rpm）、1:191・1:147 の停動電流（A）、ロータ慣性。出典は未確認。
              rpm は、別の AI の整理（#22）にある C001=約45、C044=約86、C046=約112 を仮置きしたもので、
              公式の表を確認していない。手持ちのサーボは、ラベルと、無負荷回転数の実測で確定する。
モデル: 直流モータの直線近似  τ_max(ω) = τ_stall · (1 - ω/ω_0)。電流は I = I_stall · τ/τ_stall（トルクに比例）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass

KGCM_TO_NM = 0.0980665  # 1 kg·cm = 0.0980665 N·m（定義値）


@dataclass(frozen=True)
class Servo:
    name: str
    stall_kgcm: float  # 出典あり（オーナーの候補表。ラベル照合は未了）
    gear: int  # 出典あり（同上）
    noload_rpm: float  # 仮定
    stall_current_a: float = (
        2.7  # 仮定（出典未確認。電流は、トルクに比例すると近似する）
    )
    rotor_armature_at_345: float = (
        0.01  # 仮定: 上流 robot.xml の joint armature 0.01 kg·m²（出力軸換算）を 1:345 相当とみなす
    )
    armature_fixed: float | None = None  # 理想モータ用: ギア比によらず固定

    @property
    def stall_nm(self) -> float:
        return self.stall_kgcm * KGCM_TO_NM

    @property
    def noload_rad_s(self) -> float:
        return self.noload_rpm * 2 * math.pi / 60

    @property
    def armature(self) -> float:
        """出力軸換算のロータ慣性。ギア比の 2 乗に比例（仮定: ロータが同じ）。"""
        if self.armature_fixed is not None:
            return self.armature_fixed
        return self.rotor_armature_at_345 * (self.gear / 345) ** 2

    def torque_limits(self, omega: float) -> tuple[float, float]:
        """角速度 omega（rad/s）で出せるトルクの (下限, 上限)。上限は ω の向きへ押す側。"""
        w0 = self.noload_rad_s
        hi = min(self.stall_nm, self.stall_nm * (1 - omega / w0))
        lo = max(-self.stall_nm, -self.stall_nm * (1 + omega / w0))
        return lo, hi

    def current(self, torque_nm: float) -> float:
        return self.stall_current_a * abs(torque_nm) / self.stall_nm

    def top_speed(self, wheel_radius: float) -> float:
        return self.noload_rad_s * wheel_radius


# 7.4V 系の候補（#22）。12V 版（30 kg·cm）は、電源が 7.4V 系（NP-F550、#8・#13）のため対象外。
CANDIDATES = (
    Servo("19kgcm_1:345", 19.0, 345, 45.0, stall_current_a=2.5),
    Servo("16kgcm_1:191", 16.0, 191, 86.0),
    Servo("14.4kgcm_1:147", 14.4, 147, 112.0),
)


_OWN = ("出典あり（オーナーの候補表 #22。ラベル照合は未了）", "")
_RPM = (
    "仮定",
    "別の AI の整理（#22）の値を仮置き。公式表は未確認。実機の無負荷回転数で確定する",
)
_CUR = ("仮定", "出典未確認。同系のモータなので 2.5A 前後のはずだが、確認していない")

# 各値の出典（条件の記録に使う。値そのものは上の Servo にある）
SERVO_SOURCES = {
    "19kgcm_1:345": {
        "torque": _OWN,
        "gear": _OWN,
        "rpm": _RPM,
        "current": (
            "出典あり（Waveshare ST3215 Servo 文書: https://docs.waveshare.com/ST3215_Servo、7.4V の停動電流）",
            "2026-12-12 に 2.7（仮定）→ 2.5 へ修正",
        ),
    },
    "16kgcm_1:191": {
        "torque": (
            "出典あり（オーナーの候補表 #22）。ただし食い違いあり",
            "オーナーの 16 kg·cm を使用。販売ページ（秋月 C044）は 27.4 kg·cm で食い違う。"
            "実物のラベルと仕様書 https://akizukidenshi.com/goodsaffix/ST-3215-C044%20SEPC.pdf で要確認",
        ),
        "gear": _OWN,
        "rpm": _RPM,
        "current": _CUR,
    },
    "14.4kgcm_1:147": {
        "torque": (
            "仮定",
            "1:147 の出典は見つからなかった。オーナーの候補表の値を使うが、確認できていない",
        ),
        "gear": ("仮定", "出典未確認（上と同じ）"),
        "rpm": _RPM,
        "current": _CUR,
    },
}


def ideal_servo() -> Servo:
    """トルク・速度の制限がほぼない理想モータ（転倒の幾何だけを見る試験用）。"""
    return Servo("ideal", 1000.0 / KGCM_TO_NM, 1, 1e6, armature_fixed=0.002)
