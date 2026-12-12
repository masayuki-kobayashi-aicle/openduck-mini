"""上流 STL（Open_Duck_Mini v2、Apache-2.0）から、機体（胴体・頭・首・脚）の衝突用の凸包を取り出して JSON にする（1 回だけ走らせるツール）。

出典: apirrone/Open_Duck_Mini（branch v2）の `mini_bdx/robots/open_duck_mini_v2/robot.xml` と、同じ場所の STL。
extract_duck_inertials.py と同じ出典・同じ姿勢（両脚を後ろへ水平に伸ばす）・同じ座標（上流の base 座標）。
STL そのものは、リポジトリにコピーしない。コピーするのは、凸包の頂点（数値）だけ: `data/duck_v2_hulls.json`。

方法（凸包の分割と、簡略化の程度。この値は条件として記録する）:
  - 上流の 1 つのメッシュ（robot.xml の geom 1 つ）を、凸包 1 つにする（131 メッシュ → 凸包 131 個）。
    部品ごとに分けるので、L 字の脚の凹みを、1 つの大きな凸包で埋めない。
  - 各凸包は、MuJoCo の qhull で、頂点数を MAX_HULL_VERT（24）以下に簡略化する（`maxhullvert`）。
    簡略化しても、凸包は、元のメッシュを含む方向に近い（MuJoCo の簡略化は、元の頂点の部分集合を使うので、
    元の形状より小さくなりうる。最大の差は、docs に記録した「簡略化の差」）。
  - 質量・慣性は変えない（duck_v2_legs_back.json の値のまま。形状だけを差し替える）。

使い方: python -m openduck_sim.extract_duck_hulls <上流のディレクトリ（robot.xml と STL）> [出力先 JSON]
"""

from __future__ import annotations

import json
import re
import sys
import tempfile
from pathlib import Path

import mujoco
import numpy as np

from .extract_duck_inertials import _pose, solve_pose

MAX_HULL_VERT = 24
OUT = Path(__file__).parent / "data" / "duck_v2_hulls.json"


def _hull_vertices(m: mujoco.MjModel, mesh_id: int) -> np.ndarray:
    """MuJoCo が作った凸包（簡略化後）の頂点（メッシュの座標）。"""
    adr = m.mesh_graphadr[mesh_id]
    g = m.mesh_graph[adr:]
    nv = g[0]
    ids = g[2 + nv : 2 + 2 * nv]
    v0 = m.mesh_vertadr[mesh_id]
    return m.mesh_vert[v0 : v0 + m.mesh_vertnum[mesh_id]][ids]


def main(src: Path, out: Path = OUT) -> None:
    xml = (src / "robot.xml").read_text()
    xml = re.sub(r"<mesh ", f'<mesh maxhullvert="{MAX_HULL_VERT}" ', xml)
    with tempfile.TemporaryDirectory() as td:
        # STL は参照だけ（コピーしない）。簡略化指定つきの robot.xml を一時ディレクトリに置く
        txt = xml.replace('file="', f'file="{src}/')
        tmp = Path(td) / "robot_hull.xml"
        tmp.write_text(txt)
        m = mujoco.MjModel.from_xml_path(str(tmp))
    d = mujoco.MjData(m)
    q, _ = solve_pose(m, d)
    _pose(m, d, q)
    base = m.body("base").id
    R0, p0 = d.xmat[base].reshape(3, 3), d.xpos[base]
    bodies: dict[str, list] = {}
    worst = 0.0
    nfull = nhull = 0
    for g in range(m.ngeom):
        a = m.geom_dataid[g]
        if a < 0:
            continue
        name = m.body(m.geom_bodyid[g]).name
        R = d.geom_xmat[g].reshape(3, 3)
        to_base = lambda v: ((v @ R.T + d.geom_xpos[g]) - p0) @ R0
        hv = to_base(_hull_vertices(m, a))
        full = to_base(
            m.mesh_vert[m.mesh_vertadr[a] : m.mesh_vertadr[a] + m.mesh_vertnum[a]]
        )
        nfull += len(full)
        nhull += len(hv)
        # 簡略化の差: 元の頂点のうち、簡略化した凸包の外にあるものの、最大の距離（半空間で近似）
        c = hv.mean(0)
        worst = max(worst, float(_outside(full, hv, c)))
        bodies.setdefault(name, []).append(hv.round(4).tolist())
    data = {
        "source": "apirrone/Open_Duck_Mini branch v2 mini_bdx/robots/open_duck_mini_v2 の STL（Apache-2.0）から、本ツールで作った凸包の頂点",
        "frame": "x 前, y 左, z 上。原点は上流の base 座標（胴体）。単位 m。duck_v2_legs_back.json と同じ姿勢・座標",
        "pose": {k: round(float(v), 5) for k, v in q.items()},
        "max_hull_vert": MAX_HULL_VERT,
        "n_hulls": sum(len(v) for v in bodies.values()),
        "n_mesh_vertices": int(nfull),
        "n_hull_vertices": int(nhull),
        "max_simplification_error_m": round(worst, 5),
        "bodies": bodies,
    }
    out.write_text(json.dumps(data, ensure_ascii=False, separators=(",", ":")) + "\n")
    print({k: v for k, v in data.items() if k != "bodies"})


def _outside(full: np.ndarray, hull: np.ndarray, c: np.ndarray) -> float:
    """簡略化した凸包の外へ出ている、元の頂点の最大距離 [m]（凸包の面の半空間で測る。外れた分だけ）。"""
    from itertools import combinations

    if len(hull) < 4:
        return 0.0
    best = 0.0
    # 凸包の面は、頂点の 3 つ組のうち、全頂点が片側にあるもの（頂点数 ≤ 24 なので総当たりで足りる）
    idx = range(len(hull))
    for i, j, k in combinations(idx, 3):
        n = np.cross(hull[j] - hull[i], hull[k] - hull[i])
        ln = np.linalg.norm(n)
        if ln < 1e-12:
            continue
        n /= ln
        s = (hull - hull[i]) @ n
        if (s <= 1e-9).all() or (s >= -1e-9).all():
            sign = 1.0 if (s <= 1e-9).all() else -1.0
            best = max(best, float((sign * (full - hull[i]) @ n).max()))
    return max(best, 0.0)


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]) if len(sys.argv) > 2 else OUT)
