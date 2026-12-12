"""実形状（上流 STL の凸包）で、脚・胴体・頭と、車輪・デッキ・キャスター・床・敷居の隙間と、当たりを測り直す。

使い方: cd scripts && ../.venv/bin/python -m openduck_sim.run_hull_check [--out ../docs/wheel-sim]
結果: hull-clearance.json（条件つき）、hull-clearance.md。箱（外形箱）の値は desk.clearances（従来）。
隙間 = 2 つの形の最短距離 [mm]（負なら食い込み）。MuJoCo の mj_geomDistance。実機は動かさない。
"""

from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np

from . import poweroff as po
from .desk import clearances
from .model import load_duck
from .scenarios import Sim, cross_sill
from .sim_conditions import conditions, run_meta, to_json, to_markdown

TARGETS = ("wheel_l", "wheel_r", "caster0", "caster1", "deck", "floor")


def _groups(m: mujoco.MjModel) -> dict[str, list[int]]:
    g: dict[str, list[int]] = {"脚": [], "胴体": [], "頭・首": []}
    head_ids = {f"hs_head_{i}_" for i in (6, 7, 8, 9, 10, 11)}
    for i in range(m.ngeom):
        n = m.geom(i).name
        if n.startswith(("hs_leg_", "hl_")):
            g["脚"].append(i)
        elif n.startswith("hs_trunk_"):
            g["胴体"].append(i)
        elif n.startswith("hs_head_"):
            g["頭・首"].append(i)
    return g


def min_dist(sim: Sim, ids: list[int], targets: list[int], dmax: float = 0.05):
    """ids と targets の最短距離 [m] と、その組の名前（dmax より遠いものは dmax）。"""
    m, d = sim.m, sim.d
    best, who = dmax, ""
    fromto = np.zeros(6)
    for a in ids:
        for b in targets:
            x = mujoco.mj_geomDistance(m, d, a, b, dmax, fromto)
            if x < best:
                best, who = x, f"{m.geom(a).name}↔{m.geom(b).name}"
    return best, who


def _targets(sim: Sim) -> dict[str, list[int]]:
    m = sim.m
    out = {
        k: [m.geom(k).id] for k in ("wheel_l", "caster0", "caster1", "deck", "floor")
    }
    out["wheel_r"] = [m.geom("wheel_r").id]
    out["steps"] = [g for g in range(m.ngeom) if m.geom(g).name.startswith("step")]
    return out


def static_table(p, duck) -> list[dict]:
    """静止（脚固定の姿勢。車輪・キャスターで立つ）での、各部と各対象の最短距離 [mm]。"""
    ph = replace(p, duck_shape="hull")
    sim = Sim(ph, duck, po.SERVO)
    sim.settle(0.8)
    g, t = _groups(sim.m), _targets(sim)
    rows = []
    for part, ids in g.items():
        for tn, tid in t.items():
            if tn == "steps":
                continue
            dist, who = min_dist(sim, ids, tid, 0.2)
            rows.append(
                {
                    "part": part,
                    "target": tn,
                    "gap_mm": round(dist * 1000, 1),
                    "pair": who,
                }
            )
    return rows


def monitor_run(sim: Sim, drive, t_end: float, every: float = 0.02) -> dict:
    """走らせながら、脚と各対象の最短距離と、脚の当たり（接触した相手）を集める。"""
    m, d = sim.m, sim.d
    g, t = _groups(sim.m), _targets(sim)
    leg = g["脚"]
    body_ids = g["胴体"] + g["頭・首"]
    mins = {k: 1e9 for k in ("floor", "steps", "wheel", "caster", "deck")}
    touched: set[str] = set()
    dt = m.opt.timestep
    n_every = int(every / dt)
    legset, bodyset = set(leg), set(body_ids)
    for k in range(int(t_end / dt)):
        drive((k + 1) * dt, sim)
        for c in range(d.ncon):
            a, b = d.contact[c].geom1, d.contact[c].geom2
            for x, y in ((a, b), (b, a)):
                if x in legset or x in bodyset:
                    touched.add(
                        ("脚" if x in legset else "胴体・頭") + "↔" + m.geom(y).name
                    )
        if k % n_every == 0:
            for key, tid in (
                ("floor", t["floor"]),
                ("steps", t["steps"]),
                ("wheel", t["wheel_l"] + t["wheel_r"]),
                ("caster", t["caster0"] + t["caster1"]),
                ("deck", t["deck"]),
            ):
                if tid:
                    mins[key] = min(mins[key], min_dist(sim, leg, tid, 0.2)[0])
    return {
        "min_gap_mm": {
            k: (None if v > 1e8 else round(v * 1000, 1)) for k, v in mins.items()
        },
        "touched": sorted(x for x in touched if "caster" not in x or True),
    }


def tilt_to_touch(p, duck) -> float:
    """後ろの支え（後キャスターの接地点）を軸に、機首を上げていくとき、脚の凸包の頂点が床に着く角度 [°]。"""
    ph = replace(p, duck_shape="hull")
    sim = Sim(ph, duck, po.SERVO)
    sim.settle(0.8)
    m, d = sim.m, sim.d
    pts = []
    for g in _groups(m)["脚"]:
        a = m.geom_dataid[g]
        v = m.mesh_vert[m.mesh_vertadr[a] : m.mesh_vertadr[a] + m.mesh_vertnum[a]]
        pts.append(v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    P = np.vstack(pts)
    cx = d.geom_xpos[m.geom("caster0").id]  # 後ろのキャスター（x が小さい側）
    rear = (cx[0], cx[2] - ph.caster_r)
    for k in range(0, 900):
        th = np.radians(k * 0.1)
        z = (
            rear[1] * 0
            + (P[:, 2] - rear[1]) * np.cos(th)
            + (P[:, 0] - rear[0]) * np.sin(th)
        )
        if z.min() <= 0:
            return k * 0.1
    return float("nan")


def sill_runs(p, duck, heights=(0.010, 0.015, 0.020)) -> list[dict]:
    """敷居を前進・後退で越える（0.10 m/s、μ 0.8）間の、脚の最小隙間と当たり。"""
    ph = replace(p, duck_shape="hull")
    rows = []
    for h in heights:
        for d_, nm in ((1, "前進"), (-1, "後退")):
            lead = (
                max(ph.caster_xs + (ph.wheel_r,))
                if d_ > 0
                else max(-x for x in ph.caster_xs + (-ph.wheel_r,))
            )
            sx = d_ * (lead + 0.25 + 0.03)
            sim = Sim(ph, duck, po.SERVO, steps=((sx, 0.06, h),))
            sim.settle(0.6)
            w = d_ * 0.10 / ph.wheel_r
            r = monitor_run(
                sim, lambda t, s: s.step_straight(w * min(1.0, t / 0.5)), 7.0
            )
            r.update(height_mm=h * 1000, direction=nm, x_end_cm=round(sim.x * 100, 1))
            rows.append(r)
    return rows


def droop_runs(p, duck) -> list[dict]:
    """A3（静止で脚が垂れる）と D6（0.3 m/s で走行中に脚と車輪が切れる）の、脚の当たり。"""
    ph = replace(p, duck_shape="hull")
    out = []
    with po.use(ph, duck):
        for nm, v in (
            ("A3: 静止で脚が垂れる", 0.0),
            ("D6: 0.3 m/s で走行中に切れる", 0.3),
        ):
            c = po.legs_droop(0.0, v=v)
            sim = c.sim
            g, t = _groups(sim.m), _targets(sim)
            touched: set[str] = set()
            mins = {"wheel": 1e9, "caster": 1e9, "deck": 1e9}
            dt = sim.m.opt.timestep
            legset = set(g["脚"])
            for k in range(int(c.t_end / dt)):
                c.control((k + 1) * dt, sim)
                for i in range(sim.d.ncon):
                    a, b = sim.d.contact[i].geom1, sim.d.contact[i].geom2
                    for x, y in ((a, b), (b, a)):
                        if x in legset:
                            touched.add("脚↔" + sim.m.geom(y).name)
                if k % 40 == 0 and c.t_cut is not None:
                    for key, tid in (
                        ("wheel", t["wheel_l"] + t["wheel_r"]),
                        ("caster", t["caster0"] + t["caster1"]),
                        ("deck", t["deck"]),
                    ):
                        mins[key] = min(mins[key], min_dist(sim, g["脚"], tid, 0.05)[0])
            o = c.outcome()
            out.append(
                {
                    "case": nm,
                    "touched": sorted(touched),
                    "min_gap_mm": {
                        k: (None if v > 1e8 else round(v * 1000, 1))
                        for k, v in mins.items()
                    },
                    "tipped": o["tipped"],
                    "z_rise_mm": round(o["z_rise_mm"], 1),
                }
            )
    return out


def tables(static, box, sills, droops) -> str:
    L = [
        "#### 静止時の最小隙間（実形状 vs 箱）\n",
        "| 部分 | 対象 | 実形状 [mm] | 箱 [mm] |",
        "|---|---|---|---|",
    ]
    boxmap = {
        ("脚", "wheel"): box["wheel_to_leg_y_gap_m"],
        ("脚", "deck"): box["deck_edge_to_leg_y_gap_m"],
    }
    for r in static:
        key = (r["part"], "wheel" if r["target"].startswith("wheel") else r["target"])
        b = boxmap.get(key)
        L.append(
            f"| {r['part']} | {r['target']} | {r['gap_mm']} | {'' if b is None else f'{b * 1000:.1f}'} |"
        )
    tb = box["tilt_to_leg_touch_deg"]
    L += [
        "",
        f"後ろへ倒れて（後キャスターを軸に機首上げ）脚が床に着く角度: 実形状 {box['tilt_hull_deg']:.1f}°、"
        f"箱 {'60° 以内に着かない（探索の上限）' if tb is None else f'{tb:.1f}°'}",
    ]
    L += [
        "",
        "箱の値は desk.clearances（外形箱の y 方向の間隔。車輪は左右の最小）。実形状は 3 次元の最短距離。",
        "",
    ]
    L += [
        "#### 敷居を越える間の脚（0.10 m/s、μ 0.8）\n",
        "| 高さ | 向き | 脚と床・敷居の最小隙間 [mm] | 脚と車輪 | 脚とキャスター | 脚とデッキ | 当たった相手（脚・胴体） |",
        "|---|---|---|---|---|---|---|",
    ]
    for r in sills:
        g = r["min_gap_mm"]
        fs = min(x for x in (g["floor"], g["steps"]) if x is not None)
        L.append(
            f"| {r['height_mm']:.0f}mm | {r['direction']} | {fs} | {g['wheel']} | {g['caster']} | {g['deck']} | {'、'.join(r['touched']) or 'なし'} |"
        )
    L += [
        "",
        "#### 脚が垂れる場合（A3・D6）\n",
        "| ケース | 脚が当たった相手 | 脚との最小隙間（切断後）車輪／キャスター／デッキ [mm] | 転倒 | 持ち上がり [mm] |",
        "|---|---|---|---|---|",
    ]
    for r in droops:
        g = r["min_gap_mm"]
        L.append(
            f"| {r['case']} | {'、'.join(r['touched']) or 'なし'} | {g['wheel']} / {g['caster']} / {g['deck']} | {'あり' if r['tipped'] else 'なし'} | {r['z_rise_mm']} |"
        )
    return "\n".join(L)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="../docs/wheel-sim")
    a = ap.parse_args()
    duck = load_duck()
    p = po.layout_d()
    static = static_table(p, duck)
    box = clearances(p, duck)
    box["tilt_hull_deg"] = tilt_to_touch(p, duck)
    sills = sill_runs(p, duck)
    droops = droop_runs(p, duck)
    ph = replace(p, duck_shape="hull")
    conds = conditions(
        ph,
        duck,
        po.SERVO,
        {
            "敷居への接近速度 [m/s]": 0.10,
            "敷居の高さ [mm]": [10, 15, 20],
            "脚の関節摩擦 [N·m]": 0.0,
        },
    )
    meta = run_meta()
    md = tables(static, box, sills, droops)
    out = Path(a.out)
    (out / "hull-clearance.json").write_text(
        json.dumps(
            {
                "conditions": to_json(conds, meta),
                "static": static,
                "box": box,
                "sills": sills,
                "droops": droops,
            },
            indent=1,
            ensure_ascii=False,
            default=float,
        )
        + "\n"
    )
    (out / "hull-clearance.md").write_text(
        md + "\n\n#### シミュレーション条件\n\n" + to_markdown(conds, meta)
    )
    print(md)


if __name__ == "__main__":
    main()
