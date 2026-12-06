#!/usr/bin/env python3
"""歩行確認のログ（walk-records/runs/<run_id>/）を要約する。人の操作の時系列（human-events.jsonl）と並べて読む。

使い方: python3 -I scripts/analyze_walk_run.py <run_dir> [--human <human-events.jsonl>]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

JOINTS = ["left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
          "neck_pitch", "head_pitch", "head_yaw", "head_roll",
          "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle"]
CMD_NAMES = ["x", "y", "yaw", "head_pitch", "head_yaw", "head_roll", "fast"]
OVER_BUDGET_MS = 25.0


def read_jsonl(path: Path) -> list[dict]:
    if not path.exists():
        return []
    rows = []
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            rows.append(json.loads(line))
        except json.JSONDecodeError:
            continue
    return rows


def load_series(run_dir: Path) -> dict[str, np.ndarray]:
    chunks = [np.load(p) for p in sorted(run_dir.glob("series_*.npz"))]
    if not chunks:
        return {}
    return {k: np.concatenate([c[k] for c in chunks]) for k in chunks[0].files}


def stats(a: np.ndarray) -> str:
    return f"p50={np.percentile(a, 50):.1f} p99={np.percentile(a, 99):.1f} max={a.max():.1f}"


def segments(t: np.ndarray, active: np.ndarray, min_len: float = 0.2) -> list[tuple[float, float]]:
    out, start = [], None
    for ti, on in zip(t, active):
        if on and start is None:
            start = ti
        elif not on and start is not None:
            if ti - start >= min_len:
                out.append((start, ti))
            start = None
    if start is not None:
        out.append((start, t[-1]))
    return out


def report(run_dir: Path, human: Path | None = None) -> str:
    run_dir = Path(run_dir)
    lines = [f"# 歩行ログ {run_dir.name}"]
    events = read_jsonl(run_dir / "events.jsonl")
    summary = run_dir / "summary.json"
    if summary.exists():
        lines.append(f"summary: {json.dumps(json.loads(summary.read_text(encoding='utf-8')), ensure_ascii=False)}")
    s = load_series(run_dir)
    if not s:
        lines.append("series: なし（周期データがありません）")
    else:
        t, dt = s["t"], s["dt_ms"][1:]
        lines.append(f"series: {len(t)} 周期 / {t[-1] - t[0]:.1f} 秒")
        lines.append(f"ループ周期 [ms]: {stats(dt)} / {OVER_BUDGET_MS:.0f}ms 超 {int((dt > OVER_BUDGET_MS).sum())} 周期")
        lines.append(f"IMU 異常（保持）周期: {int((~s['imu_ok'].astype(bool)).sum())} / hold 周期: {int(s['hold'].astype(bool).sum())}")
        err = np.degrees(s["target"] - s["present"])
        lines.append("関節の追従誤差（目標−実測）[deg]  mean|e| / max|e| / 目標の範囲 / 実測の範囲:")
        for i, name in enumerate(JOINTS):
            tg, pr = np.degrees(s["target"][:, i]), np.degrees(s["present"][:, i])
            lines.append(f"  {name:16s} {np.abs(err[:, i]).mean():5.1f} / {np.abs(err[:, i]).max():5.1f}"
                         f" / [{tg.min():6.1f},{tg.max():6.1f}] / [{pr.min():6.1f},{pr.max():6.1f}]")
        cmd = s["cmd"]
        for j, cname in enumerate(CMD_NAMES[:3]):
            segs = segments(t, np.abs(cmd[:, j]) > 0.05)
            if segs:
                spans = ", ".join(f"{a:.1f}-{b:.1f}s(max {np.abs(cmd[(t >= a) & (t <= b), j]).max():+.2f})" for a, b in segs[:12])
                lines.append(f"入力 {cname}: {spans}")
        acc = s["acc"]
        ref = next((np.array(e["acc"]) for e in events if e.get("kind") == "tilt_reference"), None)
        if ref is not None:
            cos = np.clip(acc @ ref / (np.linalg.norm(acc, axis=1) * np.linalg.norm(ref) + 1e-9), -1, 1)
            tilt = np.degrees(np.arccos(cos))
            lines.append(f"傾き（開始直後の加速度の向きから）[deg]: mean={tilt.mean():.1f} max={tilt.max():.1f}")
        lines.append(f"角速度 gyro |max| [rad/s]: {np.abs(s['gyro']).max(axis=0).round(2).tolist()}")
    notable = [e for e in events if e.get("kind") not in ("input", "tilt_reference")]
    lines.append("イベント（入力以外）:")
    lines += [f"  {e.get('t'):>7}s {e.get('wall')} {e.get('kind')} " + json.dumps({k: v for k, v in e.items() if k not in ('t', 'wall', 'kind')}, ensure_ascii=False)
              for e in notable[:60]]
    if human is not None:
        lines.append("人の操作（human-events.jsonl の抜粋）:")
        lines += [f"  {e.get('at')} {e.get('kind')} {json.dumps({k: v for k, v in e.items() if k not in ('at', 'epoch', 'kind')}, ensure_ascii=False)}"
                  for e in read_jsonl(human)[-40:]]
    return "\n".join(lines) + "\n"


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--human", default=None)
    a = ap.parse_args()
    print(report(Path(a.run_dir), Path(a.human) if a.human else None))
