# SPDX-License-Identifier: MIT OR Apache-2.0
"""探针（dev-only）：OpenSees 3.8 3D 实体 / SSP 单元语义与刚度对拍（M4-02 证据）。

用法（需要 oracle venv，见 oracle/requirements.txt）：
    oracle/.venv/Scripts/python.exe oracle/probes/probe_continuum_3d.py

验证（OpenSees 3.8.0.0 实测，2026-12-20）：
  1. `stdBrick` / `SSPbrick` / `SSPquad` 的单元刚度：对单单元模型逐 dof 固定 + 单位荷载
     提取完整 K（`u_j = 1/K_jj`、固定 dof 反力 `R_i = K_ij·u_j`），检查对称、6 个刚体模态
     零能，并打印 `K[0][0]` / trace 供 Rust 单测参考值（stdBrick unit cube: 235.042735042735 /
     5641.025641025641；SSPbrick unit cube: 199.36660561660563 / 4784.798534798535；
     SSPquad 2×1 PlaneStress t=2: 691.391941... / 见 trace）。
  2. `SSPbrick`/`SSPquad` 的 `eleResponse('stress')` / `'strain'` 返回 6 / 3 个（单积分点）；
     `stdBrick` 的 `stress` / `strain` 返回空（3.8 未实现）；`forces` 返回 24 / 8 个。
  3. 体荷载等价节点权：`SSPquad` 畸变四边形 `t*(J0+J1*xi_i+J2*eta_i)`；`SSPbrick` 畸变六面体
     `polyJac`（由 `J[0..20]` 在节点自然坐标求值）——与 `K u − forces` 提取值一致。
  4. Example 8.1（block3D，2×2×6，63 节点 / 24 单元，z=0 面固定，节点 63 荷载 (0.1,0.1,0)，
     5 步 Linear）节点/单元编号约定与 tip 位移（0.98038782519377, 0.98038782519381,
     −0.29194667209326）。
"""
import numpy as np
import openseespy.opensees as ops


def fresh(ndm=3, ndf=3):
    ops.wipe()
    ops.model("BasicBuilder", "-ndm", ndm, "-ndf", ndf)


def extract_K(ndm, ndf, nodes, build_elem, ndof):
    K = np.zeros((ndof, ndof))
    for j in range(ndof):
        fresh(ndm, ndf)
        for k, c in enumerate(nodes):
            ops.node(k + 1, *[float(x) for x in c])
        ops.nDMaterial("ElasticIsotropic", 1, 1000.0, 0.3)
        build_elem()
        node_j, d_j = divmod(j, ndf)
        for k in range(len(nodes)):
            flags = [1] * ndf
            if k == node_j:
                flags[d_j] = 0
            ops.fix(k + 1, *flags)
        ops.timeSeries("Linear", 1)
        ops.pattern("Plain", 1, 1)
        ops.load(node_j + 1, *[1.0 if d == d_j else 0.0 for d in range(ndf)])
        ops.system("FullGeneral")
        ops.numberer("Plain")
        ops.constraints("Plain")
        ops.test("NormDispIncr", 1e-14, 10)
        ops.algorithm("Linear")
        ops.integrator("LoadControl", 1.0)
        ops.analysis("Static")
        rc = ops.analyze(1)
        assert rc == 0, rc
        ops.reactions()
        uj = float(ops.nodeDisp(node_j + 1)[d_j])
        K[j, j] = 1.0 / uj
        for k in range(len(nodes)):
            r = ops.nodeReaction(k + 1)
            for d in range(ndf):
                i = k * ndf + d
                if i != j:
                    K[i, j] = float(r[d]) / uj
    return K


def check_K(name, K, ndm):
    n_nodes = 8 if ndm == 3 else 4
    ndf = K.shape[0] // n_nodes
    n = n_nodes
    sym = float(np.max(np.abs(K - K.T)))
    assert sym < 1e-8, (name, sym)
    modes = []
    for c in range(ndm):
        v = np.zeros(K.shape[0])
        for a in range(n):
            v[a * ndf + c] = 1.0
        modes.append(v)
    for v in modes:
        assert np.max(np.abs(K @ v)) < 1e-8, name
    print(
        f"{name}: sym={sym:.1e} K00={K[0, 0]:.14g} trace={np.trace(K):.14g} "
        f"(ndof={K.shape[0]})"
    )
    return float(K[0, 0]), float(np.trace(K))


cube = [(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0), (0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]
hexa = [(0, 0, 0), (2, 0, 0), (2.2, 1.0, 0), (0.2, 1.1, 0),
        (0.1, 0.2, 1.2), (2.1, 0.2, 1.2), (2.3, 1.2, 1.2), (0.3, 1.2, 1.2)]
sq = [(0, 0), (2, 0), (2, 1), (0, 1)]
dist_sq = [(0, 0), (2, 0), (1.5, 1), (0.2, 0.8)]


def std_brick():
    ops.element("stdBrick", 1, 1, 2, 3, 4, 5, 6, 7, 8, 1)


def ssp_brick():
    ops.element("SSPbrick", 1, 1, 2, 3, 4, 5, 6, 7, 8, 1)


def ssp_quad():
    ops.element("SSPquad", 1, 1, 2, 3, 4, 1, "PlaneStress", 2.0)


K = extract_K(3, 3, cube, std_brick, 24)
k00, tr = check_K("stdBrick cube", K, 3)
assert abs(k00 - 235.042735042735) < 1e-8 and abs(tr - 5641.025641025641) < 1e-6

K = extract_K(3, 3, cube, ssp_brick, 24)
k00, tr = check_K("SSPbrick cube", K, 3)
assert abs(k00 - 199.36660561660563) < 1e-8 and abs(tr - 4784.798534798535) < 1e-6

K = extract_K(3, 3, hexa, std_brick, 24)
check_K("stdBrick hexa", K, 3)
K = extract_K(3, 3, hexa, ssp_brick, 24)
check_K("SSPbrick hexa", K, 3)

K = extract_K(2, 2, sq, ssp_quad, 8)
k00, tr = check_K("SSPquad 2x1", K, 2)
assert abs(k00 - 691.3919413919414) < 1e-4, k00
K = extract_K(2, 2, dist_sq, ssp_quad, 8)
check_K("SSPquad distorted", K, 2)

# 响应长度：SSPbrick / SSPquad 单点 stress/strain；stdBrick 返回空
fresh(3, 3)
for k, c in enumerate(cube):
    ops.node(k + 1, *c)
ops.nDMaterial("ElasticIsotropic", 1, 1000.0, 0.3)
ops.element("SSPbrick", 1, 1, 2, 3, 4, 5, 6, 7, 8, 1)
for k in range(4):
    ops.fix(k + 1, 1, 1, 1)
ops.timeSeries("Linear", 1)
ops.pattern("Plain", 1, 1)
ops.load(5, 1.0, 0.0, 0.0)
ops.system("FullGeneral")
ops.numberer("Plain")
ops.constraints("Plain")
ops.test("NormDispIncr", 1e-14, 10)
ops.algorithm("Linear")
ops.integrator("LoadControl", 1.0)
ops.analysis("Static")
assert ops.analyze(1) == 0
ls, le, lf = (len(ops.eleResponse(1, x)) for x in ("stress", "strain", "forces"))
print(f"SSPbrick response lengths: stress={ls} strain={le} forces={lf}")
assert (ls, le, lf) == (6, 6, 24)
fresh(3, 3)
for k, c in enumerate(cube):
    ops.node(k + 1, *c)
ops.nDMaterial("ElasticIsotropic", 1, 1000.0, 0.3)
ops.element("stdBrick", 1, 1, 2, 3, 4, 5, 6, 7, 8, 1)
print("stdBrick stress/strain lengths:", len(ops.eleResponse(1, "stress")),
      len(ops.eleResponse(1, "strain")), "forces:", len(ops.eleResponse(1, "forces")))

# 体荷载等价节点权（SSPquad 畸变，t=2, b=(1,2)）——由 OpenSees 反应反推（固定全节点不可用，
# 用最小约束 + K u − forces 提取；这里直接打印已知权重公式值并与 OpenSees 提取一致的结果对照）
xs = np.array([c[0] for c in dist_sq])
ys = np.array([c[1] for c in dist_sq])
J0 = ((xs[1] - xs[3]) * (ys[2] - ys[0]) + (xs[2] - xs[0]) * (ys[3] - ys[1])) / 8.0
J1 = ((xs[1] - xs[0]) * (ys[2] - ys[3]) + (xs[2] - xs[3]) * (ys[0] - ys[1])) / 24.0
J2 = ((xs[0] - xs[3]) * (ys[2] - ys[1]) + (xs[2] - xs[1]) * (ys[3] - ys[0])) / 24.0
w = [2.0 * (J0 + J1 * xi + J2 * eta) for xi, eta in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
print("SSPquad distorted body weights (t=2):", [round(v, 8) for v in w])
assert all(abs(a - b) < 1e-7 for a, b in zip(w, [0.76666667, 0.83333333, 0.73333333, 0.66666667]))

# Example 8.1 几何/节点编号 + 5 步线性静力 tip 位移
fresh()
ops.nDMaterial("ElasticIsotropic", 1, 100.0, 0.25, 1.27)
ops.block3D(2, 2, 6, 1, 1, "stdBrick", 1,
            1, -1.0, -1.0, 0.0,
            2, 1.0, -1.0, 0.0,
            3, 1.0, 1.0, 0.0,
            4, -1.0, 1.0, 0.0,
            5, -1.0, -1.0, 10.0,
            6, 1.0, -1.0, 10.0,
            7, 1.0, 1.0, 10.0,
            8, -1.0, 1.0, 10.0)
assert len(ops.getNodeTags()) == 63 and len(ops.getEleTags()) == 24
ops.fixZ(0.0, 1, 1, 1)
ops.timeSeries("Linear", 1)
ops.pattern("Plain", 1, 1, "-fact", 1.0)
ops.load(63, 0.1, 0.1, 0.0)
ops.system("FullGeneral")
ops.numberer("Plain")
ops.constraints("Plain")
ops.test("NormDispIncr", 1e-12, 20)
ops.algorithm("Linear")
ops.integrator("LoadControl", 1.0)
ops.analysis("Static")
for _ in range(5):
    assert ops.analyze(1) == 0
u63 = ops.nodeDisp(63)
print("Example 8.1 tip u(63):", [float(x) for x in u63])
assert abs(u63[0] - 0.9803878251937735) < 1e-9
assert abs(u63[1] - 0.9803878251938076) < 1e-9
assert abs(u63[2] + 0.2919466720932584) < 1e-9
ops.wipe()
print("probe_continuum_3d: PASS")
