# SPDX-License-Identifier: MIT OR Apache-2.0
"""探针（dev-only）：OpenSees 3.8 `ShellMITC4` / `ElasticMembranePlateSection` /
`rigidDiaphragm` 行为与刚度对拍（M4-03 证据）。

用法（需要 oracle venv + node；`fea.js` 需先 `pnpm build:js`）：
    oracle/.venv/Scripts/python.exe oracle/probes/probe_shell_mitc4.py
    oracle/.venv/Scripts/python.exe oracle/probes/probe_shell_mitc4.py --no-js

实测结论（OpenSees 3.8.0.0，2026-12-21）：
  1. 逐列刚度提取：单元素模型每次只留 1 个 dof 自由（其余 `fix`），施加单位 `load`，
     `analyze(1)` 后 `u_j = 1/K_jj`；先调 `ops.reactions()`，固定 dof 反力 / u_j = K_ij。
     同一进程反复 `wipe()` 会残留约束导致后续 `fix` 失败，故每列用独立子进程。
     几何：unit（1×1）、rect2x1（2×1）、tilt（2×1 倾斜）、vertical（yz 竖墙）、
     distorted（畸变平面）、warped（翘曲非平面）、shear_para（剪切平行四边形）；
     E=1000, nu=0.3, h=0.1。
     实测：K 对称 <1e-12；平面几何 6 刚体模态零能；warped 仅 3 平动模态零能
     （平均平面投影的翘曲伪应变，与 OpenSees 一致：绕轴刚体转动有非零能量）。
     `fea.js` `Model.systemMatrix()` 与提取 K 逐元比较：24×24 全元相对差 ≤1e-10
     （实际见运行时打印；最大约 5e-14 量级）。
  2. `eleResponse('forces')` 返回 24 元；`eleResponse('stress'|'strain')` 返回空（3.8
     未实现）→ fea.js 的 stress()/strain() 自定 4 GP × 6 广义量，由 Rust/JS 单测锁定。
  3. 单位正方形钻转：K[5][5] = 4.273504273504273 = G·h·A/9（G=E/(2(1+nu))）；
     剪切因子 5/6 是匹配关键（用 1.0 时规则几何误差 ~4.27）。
  4. `rigidDiaphragm(perpDirn, master, *slaves)`：dir 1=x（yz 平面）、2=y（xz 平面）、
     3=z（xy 平面）；`Transformation` 与 `Lagrange` 约束处理器结果一致（本例 <1e-12），
     `Plain` 忽略约束（警告）。dir=2 主从运动学符号：
     ux_s = ux_m + (z_s−z_m)·ry_m，uz_s = uz_m − (x_s−x_m)·ry_m，ry_s = ry_m。
"""
import json
import os
import pathlib
import shutil
import subprocess
import sys

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[2]
DIST = ROOT / "packages" / "fea.js" / "dist" / "index.js"
E, NU, H = 1000.0, 0.3, 0.1
GEOMS = {
    "unit": [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, 1.0, 0.0), (0.0, 1.0, 0.0)],
    "rect2x1": [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (2.0, 1.0, 0.0), (0.0, 1.0, 0.0)],
    "tilt": [(0.0, 0.0, 0.0), (2.0, 0.0, 0.5), (2.0, 1.0, 0.5), (0.0, 1.0, 0.0)],
    "vertical": [(0.0, 0.0, 0.0), (0.0, 0.0, 2.0), (1.0, 0.0, 2.0), (1.0, 0.0, 0.0)],
    "distorted": [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (1.5, 1.0, 0.0), (0.2, 0.8, 0.0)],
    "warped": [(0.0, 0.0, 0.0), (2.0, 0.0, 0.15), (1.5, 1.0, 0.1), (0.2, 0.8, -0.12)],
    "shear_para": [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0), (3.0, 1.0, 0.0), (1.0, 1.0, 0.0)],
}


def _col(geom: str, j: int) -> list[float]:
    """子进程入口：提取单列 K[:, j]（OpenSees 3.8）。"""
    import openseespy.opensees as ops  # noqa: PLC0415

    pts = GEOMS[geom]
    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 3, "-ndf", 6)
    for i, p in enumerate(pts, 1):
        ops.node(i, *p)
    ops.section("ElasticMembranePlateSection", 1, E, NU, H)
    ops.element("ShellMITC4", 1, 1, 2, 3, 4, 1)
    for k in range(4):
        flags = [1] * 6
        if k == j // 6:
            flags[j % 6] = 0
        ops.fix(k + 1, *flags)
    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    f = [0.0] * 6
    f[j % 6] = 1.0
    ops.load(j // 6 + 1, *f)
    ops.system("FullGeneral")
    ops.numberer("Plain")
    ops.constraints("Plain")
    ops.test("NormDispIncr", 1e-14, 10)
    ops.algorithm("Linear")
    ops.integrator("LoadControl", 1.0)
    ops.analysis("Static")
    rc = ops.analyze(1)
    assert rc == 0, f"analyze rc={rc}"
    ops.reactions()
    uj = float(ops.nodeDisp(j // 6 + 1)[j % 6])
    col = []
    for k in range(4):
        r = ops.nodeReaction(k + 1)
        for d in range(6):
            if k * 6 + d == j:
                col.append(1.0 / uj)
            else:
                col.append(float(r[d]) / uj)
    return col


def extract_K(geom: str) -> np.ndarray:
    cols = []
    for j in range(24):
        res = subprocess.run(
            [sys.executable, __file__, "--col", geom, str(j)],
            capture_output=True,
            text=True,
            check=True,
        )
        cols.append(json.loads(res.stdout.strip().splitlines()[-1]))
    return np.array([[cols[j][i] for j in range(24)] for i in range(24)])


def rigid_modes_ok(K: np.ndarray, geom: str) -> None:
    pts = GEOMS[geom]
    for axis in range(3):
        v = np.zeros(24)
        for a in range(4):
            v[a * 6 + axis] = 1.0
        assert np.max(np.abs(K @ v)) < 1e-8, (geom, "translation", axis)
    if geom == "warped":
        r = np.zeros(24)
        for a in range(4):
            r[a * 6 + 3] = 1.0
        assert np.max(np.abs(K @ r)) > 1e-3, "warped rotation should have warping stiffness"
        return
    for axis in range(3):
        v = np.zeros(24)
        for a, p in enumerate(pts):
            u = {
                0: (0.0, -p[2], p[1]),
                1: (p[2], 0.0, -p[0]),
                2: (-p[1], p[0], 0.0),
            }[axis]
            v[a * 6 : a * 6 + 3] = u
            v[a * 6 + 3 + axis] = 1.0
        assert np.max(np.abs(K @ v)) < 1e-8, (geom, "rotation", axis)


def js_K(geom: str) -> np.ndarray:
    script = """
import { readFileSync } from "node:fs";
const input = JSON.parse(readFileSync(0, "utf8"));
const mod = await import(process.env.FEA_JS_URL);
const { Model, ElasticMembranePlateSection, ShellMITC4 } = mod;
const m = new Model({ ndm: 3, ndf: 6 });
const nodes = input.nodes.map((c, i) => m.addNode(i + 1, ...c));
const sec = new ElasticMembranePlateSection({ E: input.E, nu: input.nu, h: input.h });
m.addElement(new ShellMITC4({ nodes, section: sec }));
const sm = m.systemMatrix();
const K = Array.from({ length: 24 }, () => new Array(24).fill(0));
for (let k = 0; k < sm.values.length; k++) K[sm.rowIndices[k]][sm.colIndices[k]] += sm.values[k];
process.stdout.write(JSON.stringify(K));
"""
    payload = {"nodes": GEOMS[geom], "E": E, "nu": NU, "h": H}
    env = dict(os.environ)
    env["FEA_JS_URL"] = DIST.resolve().as_uri()
    res = subprocess.run(
        ["node", "--input-type=module", "-e", script],
        input=json.dumps(payload),
        capture_output=True,
        text=True,
        check=True,
        env=env,
    )
    return np.array(json.loads(res.stdout))


def probe_responses() -> None:
    """eleResponse('forces'|'stress'|'strain') 长度（OpenSees 3.8）。"""
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 3, "-ndf", 6)
    for i, p in enumerate(GEOMS["unit"], 1):
        ops.node(i, *p)
    ops.section("ElasticMembranePlateSection", 1, E, NU, H)
    ops.element("ShellMITC4", 1, 1, 2, 3, 4, 1)
    for k in range(4):
        flags = [1] * 6
        if k == 0:
            flags = [0] * 6
        ops.fix(k + 1, *flags)
    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(3, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0)
    ops.system("FullGeneral")
    ops.numberer("Plain")
    ops.constraints("Plain")
    ops.test("NormDispIncr", 1e-14, 10)
    ops.algorithm("Linear")
    ops.integrator("LoadControl", 1.0)
    ops.analysis("Static")
    assert ops.analyze(1) == 0
    out = {
        "forces": len(ops.eleResponse(1, "forces")),
        "stress": len(ops.eleResponse(1, "stress")),
        "strain": len(ops.eleResponse(1, "strain")),
    }
    print("eleResponse lengths:", out)
    assert out == {"forces": 24, "stress": 0, "strain": 0}


def _wall_probe(handler: str) -> dict:
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 3, "-ndf", 6)
    nodes = []
    for j in range(3):
        for i in range(3):
            nodes.append((float(i), 0.0, float(j)))
    for k, c in enumerate(nodes, 1):
        ops.node(k, *c)
    ops.section("ElasticMembranePlateSection", 1, 2000.0, 0.25, 0.1)
    e = 1
    for j in range(2):
        for i in range(2):
            a = 1 + j * 3 + i
            ops.element("ShellMITC4", e, a, a + 1, a + 4, a + 3, 1)
            e += 1
    for tag in (1, 2, 3):
        ops.fix(tag, 1, 1, 1, 1, 1, 1)
    ops.rigidDiaphragm(2, 8, 7, 9)
    ops.timeSeries("Constant", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(9, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    ops.load(7, 0.0, -0.3, 0.0, 0.0, 0.0, 0.0)
    ops.system("FullGeneral")
    ops.numberer("Plain")
    ops.constraints(handler)
    ops.test("NormDispIncr", 1e-13, 20)
    ops.algorithm("Linear")
    ops.integrator("LoadControl", 1.0)
    ops.analysis("Static")
    assert ops.analyze(1) == 0
    ops.reactions()
    u = [list(map(float, ops.nodeDisp(k))) for k in range(1, 10)]
    r = [list(map(float, ops.nodeReaction(k))) for k in range(1, 10)]
    return {"u": np.array(u), "r": np.array(r)}


def probe_diaphragm() -> None:
    a = _wall_probe("Transformation")
    b = _wall_probe("Lagrange")
    du = float(np.max(np.abs(a["u"] - b["u"])))
    dr = float(np.max(np.abs(a["r"] - b["r"])))
    print(f"rigidDiaphragm Transformation vs Lagrange: max|du|={du:.2e} max|dR|={dr:.2e}")
    assert du < 1e-9 and dr < 1e-8
    um = a["u"][7]
    for s, x in [(6, 0.0), (8, 2.0)]:
        us = a["u"][s]
        dz = 0.0
        dx = x - 1.0
        assert abs(us[0] - (um[0] + dz * um[4])) < 1e-10
        assert abs(us[2] - (um[2] - dx * um[4])) < 1e-10
        assert abs(us[4] - um[4]) < 1e-10
    print(
        "dir=2 kinematics ok: master ux,uz,ry =",
        np.round(um[[0, 2, 4]], 8).tolist(),
        "sumR =",
        np.round(a["r"].sum(axis=0), 8).tolist(),
    )


def main() -> None:
    if len(sys.argv) > 3 and sys.argv[1] == "--col":
        print(json.dumps(_col(sys.argv[2], int(sys.argv[3]))))
        return
    compare_js = "--no-js" not in sys.argv
    if compare_js and not DIST.exists():
        print(f"JS compare skipped: {DIST} not found (run pnpm build:js)")
        compare_js = False
    if compare_js and shutil.which("node") is None:
        print("JS compare skipped: node not found")
        compare_js = False
    probe_responses()
    probe_diaphragm()
    max_rel_js = 0.0
    for geom in GEOMS:
        K = extract_K(geom)
        sym = float(np.max(np.abs(K - K.T)))
        assert sym < 1e-8, (geom, sym)
        rigid_modes_ok(K, geom)
        line = (
            f"{geom}: sym={sym:.1e} K00={K[0, 0]:.14g} K22={K[2, 2]:.14g} "
            f"K55={K[5, 5]:.14g} trace={np.trace(K):.14g}"
        )
        if compare_js:
            KJ = js_K(geom)
            rel = np.abs(KJ - K) / np.maximum(1.0, np.abs(K))
            r = float(np.max(rel))
            max_rel_js = max(max_rel_js, r)
            assert r <= 1e-10, (geom, r)
            line += f" JS_max_rel={r:.3e}"
        print(line)
    if compare_js:
        print(f"fea.js systemMatrix vs OpenSees extracted K: max relative diff = {max_rel_js:.3e}")
        assert max_rel_js <= 1e-10
    print("probe_shell_mitc4: OK")


if __name__ == "__main__":
    main()
