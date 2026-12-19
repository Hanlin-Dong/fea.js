# SPDX-License-Identifier: MIT OR Apache-2.0
"""L2 · Concrete02 — Yassin (1994) 混凝土：线性受拉软化 + 循环卸载/再加载退化.

Oracle: OpenSeesPy (dev-only; never shipped).
Params: fpc=−4, epsc0=−0.002, fpcu=−0.5, epsU=−0.02, lambda=0.1, ft=0.4, Ets=200
        （E0 = 2·fpc/epsc0 = 4000, eps_cr = ft/E0 = 0.0001, eps_tu = eps_cr + ft/Ets = 0.0021）。

values:
  material_path — 单位材料逐点应变路径（setStrain → getStress/getTangent），77 点：受拉上升/软化/卸载、
                  受压包络（上升抛物线段/下降段）、卸载（两段：E0 → 割线/2 到残余应变 εp）、再加载（割线）、
                  受拉残余应变平移、完全开裂后受拉归零、crushing 平台卸载。
  truss_cycle   — 单杆桁架（竖向 truss + 弹性竖撑，同 L2_materials 约定）+ Concrete02，DisplacementControl 分段：
                  +0.0005 → −0.002 → −0.005 → +0.001 → −0.005 → −0.003 → −0.005 → +0.005；每步记 u/N/t。
"""
TOLERANCE = {"rtol": 1e-6, "atol": 1e-9}

C02 = (-4.0, -0.002, -0.5, -0.02, 0.1, 0.4, 200.0)

MATERIAL_PATH = [
    0.00005, 0.0001, 0.0002, 0.0005, 0.001, 0.0008, 0.0004, 0.0001, 0.0,
    -0.0001, -0.0002, -0.0005, -0.001, -0.002, -0.003, -0.005,
    -0.004, -0.003, -0.002, -0.001, 0.0, 0.00005, 0.0001, 0.0002, 0.0005, 0.001, 0.0022,
    0.0005, 0.0, -0.0005, -0.001, -0.002, -0.0025, -0.004, -0.006,
    -0.004, -0.002, 0.0, 0.00005, 0.0001, 0.0002,
]

TRUSS_SEGMENTS = [
    (0.0001, 5),     # 0 → +0.0005 受拉上升→软化
    (-0.0001, 15),   # +0.0005 → −0.001 卸载过零进受压
    (-0.00025, 4),   # −0.001 → −0.002 受压到峰值
    (-0.0005, 6),    # −0.002 → −0.005 下降段
    (0.0006, 10),    # −0.005 → +0.001 卸载过零到受拉（材料已完全开裂？εp=−0.00294 → ε′=0.0039>ε_tu）
    (-0.0006, 10),   # +0.001 → −0.005 反向再加载（受拉零段 → 再加载割线 → 回到 εc）
    (0.0004, 5),     # −0.005 → −0.003 卸载（E2 段）
    (-0.0004, 5),    # −0.003 → −0.005 折返
    (0.0005, 16),    # −0.005 → +0.003 卸载到受拉 → 拉死
]


def _material_path():
    from openseespy.opensees import (  # noqa: PLC0415
        getStress,
        getTangent,
        setStrain,
        testUniaxialMaterial,
        uniaxialMaterial,
        wipe,
    )

    wipe()
    uniaxialMaterial("Concrete02", 1, *C02)
    testUniaxialMaterial(1)
    out = []
    for e in MATERIAL_PATH:
        setStrain(e, 0.0)
        out.append([e, getStress(), getTangent()])
    return out


def _truss_cycle():
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        eleResponse,
        getTime,
        integrator,
        load,
        model,
        node,
        fix,
        numberer,
        pattern,
        system,
        test,
        timeSeries,
        uniaxialMaterial,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 2, "-ndf", 2)
    node(1, 0.0, 0.0)
    node(2, 1.0, 0.0)
    node(3, 1.0, 1.0)
    fix(1, 1, 1)
    fix(3, 1, 1)
    uniaxialMaterial("Concrete02", 1, *C02)
    uniaxialMaterial("Elastic", 2, 1000.0)
    from openseespy.opensees import element  # noqa: PLC0415

    element("truss", 1, 1, 2, 1.0, 1)  # 测试杆：A=1, L=1 → N = σ
    element("truss", 2, 2, 3, 1.0, 2)  # 竖向弹性撑（给 uy 刚度）
    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    test("NormUnbalance", 1e-9, 30)
    algorithm("Newton")
    analysis("Static")
    timeSeries("Linear", 1)
    pattern("Plain", 1, 1)
    load(2, 1.0, 0.0)

    steps = []
    for du, count in TRUSS_SEGMENTS:
        integrator("DisplacementControl", 2, 1, du)
        for _ in range(count):
            rc = analyze(1)
            assert rc == 0, f"DC step failed rc={rc}"
            u = float(node_disp_x(2))
            bf = eleResponse(1, "basicForce")
            steps.append({"u": u, "N": float(bf[0]), "t": getTime()})
    return steps


def node_disp_x(tag):
    from openseespy.opensees import nodeDisp  # noqa: PLC0415

    return nodeDisp(tag, 1)


def run():
    out = {"material_path": _material_path(), "truss_cycle": _truss_cycle()}
    from openseespy.opensees import wipe  # noqa: PLC0415

    wipe()
    return out
