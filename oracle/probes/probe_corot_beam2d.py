# SPDX-License-Identifier: MIT OR Apache-2.0
"""探针（dev-only）：OpenSees 3.8 `elasticBeamColumn` + `geomTransf Corotational`（2D）
黑盒行为 + 独立共旋公式求解对比 + golden 复现（M7-14 证据）。

用法：
    oracle/.venv/Scripts/python.exe oracle/probes/probe_corot_beam2d.py

实测结论（OpenSeesPy 3.8.0，2026-12-22）：
  1. 运动学：`v = [δ, θ̃1, θ̃2]`，`δ = L_n − L_0`、`θ̃1 = θ1 − φ`、`θ̃2 = θ2 − φ`，
     `φ = atan2(Δ0x·Δy − Δ0y·Δx, Δ0x·Δx + Δ0y·Δy)`（相对弦转角主值，归一化到 `(−π, π]`；
     初始弦靠近 ±π 的小转动不会产生 2π 伪变形；相对弦转角跨度达到 π 的跨半周卷曲仍不支持）；`θ` 为全局转角；
     仅验证 OpenSeesPy 3.8.0（协议 BandGeneral + Newton + NormDispIncr 1e-13；其他版本/平台有数值漂移风险）；
  2. 基本刚度 `k_b` 的 L 取 **初始长度 L_0**（不是当前弦长 `L_n`）：轴向拉伸 10% 时
     `N = EA·δ/L_0 = 30000`（若用 `L_n` 则为 `27272.7`）；弯曲 `4EI/L_0`/`2EI/L_0`；
  3. `basicForce = [N, M1, M2]`（N 受拉为正）；`eleForce = Bᵀ q`（`[f1x,f1y,M1,f2x,f2y,M2]`），
     与 fea.js `force()` 符号一致；
  4. 质量：基于**初始构型**（参考构型）——未变形时与线性梁一致质量特征值
     `3.744057646126131` 一致；变形后（Fy=−50，`NormDispIncr 1e-13`）OpenSees `eigen(1)`
     与「初始构型一致质量 + 精确切线」相对差 `7.2e-15`（当前弦向变换质量则相差 ~4e-4）；
     注：OpenSees 默认收敛容差（NormDispIncr 1e-8）下结果有 ~1e-8 级残差，协议显式收紧到 1e-13；
  5. 独立公式（Crisfield 共旋梁，精确切线）Newton 求解与 OpenSees 全协议逐值一致：
     悬臂端力 2 级（4/8 步）、端弯矩 90°（20 步）、斜梁组合荷载（8 步）、加卸载（16 步）、
     两单元链（8 步）、小变形极限（1 步）；golden `tests/golden/M7_corot_beam2d.json` 由
     `oracle/cases/M7_corot_beam2d.py` 生成。
"""
import importlib.util
import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
GOLDEN = ROOT / "tests" / "golden" / "M7_corot_beam2d.json"
CASE = ROOT / "oracle" / "cases" / "M7_corot_beam2d.py"


def ops_mod():
    import openseespy.opensees as ops  # noqa: PLC0415

    return ops


# ---------------------------------------------------------------------------
# 独立共旋梁公式（clean-room；精确切线 K = ∂f/∂u）
# ---------------------------------------------------------------------------

def elem(x0, y0, x1, y1, u, A, E, I):
    """返回 (f6, K6x6, bd3, bf3)；u = [u1x,u1y,θ1,u2x,u2y,θ2]。"""
    ea, ei = E * A, E * I
    dx0, dy0 = x1 - x0, y1 - y0
    l0 = math.hypot(dx0, dy0)
    dx = dx0 + u[3] - u[0]
    dy = dy0 + u[4] - u[1]
    ln = math.hypot(dx, dy)
    c, s = dx / ln, dy / ln
    # 相对弦转角主值（叉积/点积 atan2，归一化到 (−π, π]）
    phi = math.atan2(dx0 * dy - dy0 * dx, dx0 * dx + dy0 * dy)
    v = [ln - l0, u[2] - phi, u[5] - phi]
    k4, k2 = 4.0 * ei / l0, 2.0 * ei / l0
    q = [ea / l0 * v[0], k4 * v[1] + k2 * v[2], k2 * v[1] + k4 * v[2]]
    sl, cl = s / ln, c / ln
    B = [[-c, -s, 0.0, c, s, 0.0],
         [-sl, cl, 1.0, sl, -cl, 0.0],
         [-sl, cl, 0.0, sl, -cl, 1.0]]
    f = [sum(B[p][r] * q[p] for p in range(3)) for r in range(6)]
    kb = [[ea / l0, 0.0, 0.0], [0.0, k4, k2], [0.0, k2, k4]]
    K = [[sum(B[p][r] * kb[p][t] * B[t][cc] for p in range(3) for t in range(3))
          for cc in range(6)] for r in range(6)]
    n, msum = q[0], q[1] + q[2]
    g00 = n * s * s / ln - msum * 2.0 * c * s / (ln * ln)
    g01 = n * (-s * c) / ln - msum * (s * s - c * c) / (ln * ln)
    g11 = n * c * c / ln - msum * (-2.0 * c * s) / (ln * ln)
    for a in range(2):
        for b in range(2):
            g = ((g00, g01), (g01, g11))[a][b]
            K[a][b] += g
            K[a][3 + b] -= g
            K[3 + a][b] -= g
            K[3 + a][3 + b] += g
    return f, K, v, q


def _solve(a, b):
    n = len(b)
    m = [row[:] + [b[i]] for i, row in enumerate(a)]
    for i in range(n):
        p = max(range(i, n), key=lambda r: abs(m[r][i]))
        m[i], m[p] = m[p], m[i]
        piv = m[i][i]
        for r in range(i + 1, n):
            fac = m[r][i] / piv
            for c in range(i, n + 1):
                m[r][c] -= fac * m[i][c]
    x = [0.0] * n
    for i in range(n - 1, -1, -1):
        x[i] = (m[i][n] - sum(m[i][c] * x[c] for c in range(i + 1, n))) / m[i][i]
    return x


def solve_protocol(proto):
    """用独立公式 + Newton（LoadControl 增量）复现协议，返回与 `_run` 同构的 steps。"""
    coords = proto["coords"]
    elems = proto["elements"]
    ndof = 3 * len(coords)
    fixed = []
    for k, f in enumerate(proto["fix"]):
        for d in range(3):
            if f[d]:
                fixed.append(3 * k + d)
    free = [d for d in range(ndof) if d not in fixed]
    x = [0.0] * len(free)
    load = [0.0] * ndof
    ln = proto["loadNode"] - 1
    for d in range(3):
        load[3 * ln + d] = proto["load"][d]
    lam = 0.0
    out = []
    for dl in proto["increments"]:
        lam += dl
        for _ in range(80):
            u = [0.0] * ndof
            for k, d in enumerate(free):
                u[d] = x[k]
            fint = [0.0] * ndof
            K = [[0.0] * ndof for _ in range(ndof)]
            for el in elems:
                i, j = el["i"] - 1, el["j"] - 1
                ui = u[3 * i:3 * i + 3] + u[3 * j:3 * j + 3]
                f, ke, _, _ = elem(*coords[i], *coords[j], ui, el["A"], el["E"], el["I"])
                for r in range(6):
                    fint[3 * i + r] += f[r] if r < 3 else 0.0
                    fint[3 * j + r - 3] += f[r] if r >= 3 else 0.0
                    for c in range(6):
                        rr = 3 * i + r if r < 3 else 3 * j + (r - 3)
                        cc = 3 * i + c if c < 3 else 3 * j + (c - 3)
                        K[rr][cc] += ke[r][c]
            res = [lam * load[d] - fint[d] for d in free]
            if max(abs(r) for r in res) < 1e-12:
                break
            Kf = [[K[free[a]][free[b]] for b in range(len(free))] for a in range(len(free))]
            dx = _solve(Kf, res)
            x = [x[k] + dx[k] for k in range(len(free))]
        u = [0.0] * ndof
        for k, d in enumerate(free):
            u[d] = x[k]
        steps_el = []
        for el in elems:
            i, j = el["i"] - 1, el["j"] - 1
            ui = u[3 * i:3 * i + 3] + u[3 * j:3 * j + 3]
            f, _, bd, bf = elem(*coords[i], *coords[j], ui, el["A"], el["E"], el["I"])
            steps_el.append({"eleForce": f, "basicDeformation": bd, "basicForce": bf})
        out.append({
            "nodeDisp": [u[3 * k:3 * k + 3] for k in range(len(coords))],
            "elements": steps_el,
        })
    return out


def max_diff(a, b, path="values"):
    if isinstance(a, dict):
        assert set(a) == set(b), f"{path}: keys {set(a) ^ set(b)}"
        return max([max_diff(a[k], b[k], f"{path}.{k}") for k in a] or [0.0])
    if isinstance(a, list):
        assert len(a) == len(b), f"{path}: len {len(a)} vs {len(b)}"
        return max([max_diff(x, y, f"{path}[{i}]") for i, (x, y) in enumerate(zip(a, b))] or [0.0])
    if isinstance(a, bool) or isinstance(a, str) or a is None:
        assert a == b, f"{path}: {a} vs {b}"
        return 0.0
    return abs(float(a) - float(b))


def close(a, b, tol=1e-10):
    return abs(a - b) <= tol * max(abs(b), 1.0)


def main() -> int:
    ops = ops_mod()
    print("openseespy", ops.version())

    # 1) 轴向拉伸 10%：k_b 的 L 取 L0（EA·δ/L0），不是 Ln
    ops.wipe()
    ops.model("basic", "-ndm", 2, "-ndf", 3)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 100.0, 0.0)
    ops.fix(1, 1, 1, 1)
    ops.geomTransf("Corotational", 1)
    ops.element("elasticBeamColumn", 1, 1, 2, 10.0, 30000.0, 100.0, 1)
    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, 30000.0, 0.0, 0.0)
    ops.system("BandGeneral")
    ops.numberer("Plain")
    ops.constraints("Transformation")
    ops.integrator("LoadControl", 1.0)
    ops.algorithm("Newton")
    ops.analysis("Static")
    assert ops.analyze(1) == 0
    u = ops.nodeDisp(2)
    bd = ops.eleResponse(1, "basicDeformation")
    bf = ops.eleResponse(1, "basicForce")
    assert close(u[0], 10.0) and close(bd[0], 10.0) and close(bf[0], 30000.0)
    n_ln = 10.0 * 30000.0 * 10.0 / 110.0
    print(f"1) axial stretch 10%: N = EA*δ/L0 = {bf[0]:.1f} (L_n would give {n_ln:.1f}): k_b uses L0: OK")
    ops.wipe()

    # 2) 小变形极限：Corotational vs Linear 变换（同荷载 Fy=-0.01）
    def one(transf, load):
        ops.wipe()
        ops.model("basic", "-ndm", 2, "-ndf", 3)
        ops.node(1, 0.0, 0.0)
        ops.node(2, 100.0, 0.0)
        ops.fix(1, 1, 1, 1)
        ops.geomTransf(transf, 1)
        ops.element("elasticBeamColumn", 1, 1, 2, 10.0, 30000.0, 100.0, 1)
        ops.timeSeries("Linear", 1)
        ops.pattern("Plain", 1, 1)
        ops.load(2, *load)
        ops.system("BandGeneral")
        ops.numberer("Plain")
        ops.constraints("Transformation")
        ops.integrator("LoadControl", 1.0)
        ops.algorithm("Newton")
        ops.analysis("Static")
        assert ops.analyze(1) == 0
        out = (list(ops.nodeDisp(2)), list(ops.eleForce(1)))
        ops.wipe()
        return out
    uc, fc = one("Corotational", [0.0, -0.01, 0.0])
    ul, fl = one("Linear", [0.0, -0.01, 0.0])
    lin_uy = -0.01 * 100.0 ** 3 / (3.0 * 30000.0 * 100.0)
    assert close(uc[1], lin_uy, 1e-8) and close(uc[1], ul[1], 1e-8)
    print(f"2) small-deflection limit: corot uy={uc[1]:.12e} linear={ul[1]:.12e} analytic={lin_uy:.12e}: OK")

    # 3) 独立共旋公式（精确切线）复现全部 7 个协议，对比 OpenSees
    spec = importlib.util.spec_from_file_location("m7_corot_case", CASE)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    fresh = mod.run()
    worst = 0.0
    for proto in fresh["protocols"]:
        mine = solve_protocol(proto)
        md = max_diff(mine, proto["steps"])
        worst = max(worst, md)
        print(f"3) protocol {proto['name']}: steps={len(mine)} max|formula-OpenSees| = {md:.3e}")
        assert md <= 1e-8, (proto["name"], md)
    print(f"   independent formula vs OpenSees: {len(fresh['protocols'])} protocols, max|diff| = {worst:.3e}: OK")

    # 4) 大变形位移量级 / 90° 弯卷 / 加卸载可逆
    p = {x["name"]: x for x in fresh["protocols"]}
    u_large = p["cantilever_tip_force_large"]["steps"][-1]["nodeDisp"][1]
    assert 0.35 < abs(u_large[1]) / 100.0 < 0.45
    u90 = p["cantilever_end_moment_90"]["steps"][-1]["nodeDisp"][1]
    assert close(u90[2], math.pi / 2, 1e-9)
    uend = p["cantilever_load_unload"]["steps"][-1]["nodeDisp"][1]
    assert max(abs(v) for v in uend) < 1e-10
    print(f"4) tip-force large: u_tip/L = {abs(u_large[1]) / 100.0:.4f}; end-moment θ = {u90[2]:.9f}; "
          f"load->unload residual = {max(abs(v) for v in uend):.3e}: OK")

    # 5) 一致质量悬臂 eigen：未变形 = 线性梁一致质量特征值（3.744057646126131）
    ev = fresh["mass_eigen"][0]
    assert close(ev["lambda"], 3.744057646126131, 1e-12)
    # 变形后 eigen：初始构型质量比当前弦向质量更接近 OpenSees（差异来自其切线近似）
    ops.wipe()
    ops.model("basic", "-ndm", 2, "-ndf", 3)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 100.0, 0.0)
    ops.fix(1, 1, 1, 1)
    ops.geomTransf("Corotational", 1)
    ops.element("elasticBeamColumn", 1, 1, 2, 10.0, 30000.0, 100.0, 1, "-mass", 0.1, "-cMass")
    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, 0.0, -50.0, 0.0)
    ops.system("BandGeneral")
    ops.numberer("Plain")
    ops.constraints("Transformation")
    ops.integrator("LoadControl", 0.25)
    ops.algorithm("Newton")
    ops.analysis("Static")
    for _ in range(4):
        assert ops.analyze(1) == 0
    lam_op = float(ops.eigen(1)[0])
    u = ops.nodeDisp(2)
    ops.wipe()
    f, K, bd, bf = elem(0.0, 0.0, 100.0, 0.0, [0.0, 0.0, 0.0] + u, 10.0, 30000.0, 100.0)
    try:
        import numpy as np  # noqa: PLC0415

        m = 0.01 * 10.0 * 100.0
        ml = np.zeros((6, 6))
        ml[0, 0] = ml[3, 3] = m / 3.0
        ml[0, 3] = ml[3, 0] = m / 6.0
        coef = np.array([[156, 22 * 100, 54, -13 * 100],
                         [22 * 100, 4 * 100 * 100, 13 * 100, -3 * 100 * 100],
                         [54, 13 * 100, 156, -22 * 100],
                         [-13 * 100, -3 * 100 * 100, -22 * 100, 4 * 100 * 100]]) * m / 420.0
        for a, ia in enumerate([1, 2, 4, 5]):
            for b, ib in enumerate([1, 2, 4, 5]):
                ml[ia, ib] = coef[a, b]
        K6 = np.array(K)
        Kf, Mf = K6[np.ix_([3, 4, 5], [3, 4, 5])], ml[np.ix_([3, 4, 5], [3, 4, 5])]
        lam_init = float(np.sort(np.abs(np.linalg.eigvals(
            np.linalg.solve(Mf, Kf))))[0])
        assert abs(lam_init - lam_op) / lam_op < 1e-4
        print(f"5) mass (initial config): undeformed λ={ev['lambda']:.12f}; deformed OpenSees λ={lam_op:.9f}, "
              f"initial-config mass λ={lam_init:.9f} (rel {abs(lam_init - lam_op) / lam_op:.2e}); OK")
    except ImportError:  # pragma: no cover
        print(f"5) mass: undeformed λ={ev['lambda']:.12f} (numpy unavailable: deformed check skipped)")

    # 6) golden 复现
    golden = json.loads(GOLDEN.read_text(encoding="utf-8"))
    md = max_diff(fresh, golden["values"])
    print(f"6) golden reproduction: {len(fresh['protocols'])} protocols + mass_eigen, max|diff| = {md:.3e}")
    assert md <= 1e-12, md
    print("probe_corot_beam2d: ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
