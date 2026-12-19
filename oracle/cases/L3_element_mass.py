# SPDX-License-Identifier: MIT OR Apache-2.0
"""L3 · 单元质量（M3-02）— Truss / ElasticBeamColumn2D 的集中 / 一致质量矩阵 对拍.

Oracle: OpenSeesPy (dev-only; never shipped).
Probe 结论（`probe_m3_mass*.py` / `probe_m3_02_rho.py`，OpenSees 3.8.0.0）：
  - `element('Truss', tag, i, j, A, mat, '-rho', rho_os)`（默认）→ **集中**：每节点每个平动 dof `m/2`
    （各向同性，含横向 dof）；`-rho rho_os -cMass 1` → **一致**：各向同性
    `m/6·[[2I, I],[I, 2I]]`（每节点平动 dof 对角 `m/3`，i↔j 同 dof 耦合 `m/6`）。
  - `element('elasticBeamColumn', tag, i, j, A, E, Iz, tr, '-mass', rho_os)`（默认）→ **集中**：每节点平动
    `m/2`、转动 `0`；`-mass rho_os -cMass`（**无参 flag**，带 0/1 也算一致）→ **一致**：Euler–Bernoulli
    `m/420·[…]`（无转动惯量项），局部坐标下再 `Tᵀ m T` 变到全局。
  - **语义**：OpenSees 的 `-rho` / `-mass` 是**单位长度质量** `rho_os`（`m_os = rho_os·L`，与 A 无关：A=2 探针
    Truss `Meff22` 仍 `rho_os·L/2`，梁 A=2 质量不变）。fea.js 的 `rho` 是**质量密度**（`m = rho·A·L`）→
    换算 `rho_os = rho·A`；A=1 时两者重合（`*_a2` case 用 A=2、`rho_os = 2·RHO = 0.04` ≡ fea.js `A=2, rho=0.02`）。
Cases（全部 Constant 序列、单点荷载 F=1、dt=0.05、10 步、无 Rayleigh、Newmark(0.5, 0.25)）：
  truss_lumped / truss_consistent       — 2D 桁架 (0,0)-(1,0)，A=1,E=100,rho_os=0.02（≡ fea.js rho=0.02），节点 1 固支、
                                          节点 2 固定 uy、Fx=1；每步记录节点 2 `[ux, uy, vx, vy, ax, ay]`。
  truss_consistent_a2                   — 同上但 A=2、rho_os=0.04（≡ fea.js A=2, rho=0.02），一致质量（锁定 密度·A 语义）。
  beam2d_lumped / beam2d_consistent     — 悬臂梁 (0,0)-(1,0)，A=1,E=100,I=0.01,rho_os=0.02，节点 1 固支、节点 2 自由、Fy=1；
                                          每步记录节点 2 `[ux, uy, rz, vx, vy, vrz, ax, ay, arz]`。
  beam2d_lumped_a2                      — 同上但 A=2、rho_os=0.04（≡ fea.js A=2, rho=0.02），集中质量。
  beam2d_consistent_inclined            — 同上但 (0,0)-(3,4)（L=5，斜梁，检验 Tᵀ m T）；一致质量。
"""
TOLERANCE = {"rtol": 1e-9, "atol": 1e-12}

DT = 0.05
STEPS = 10
RHO = 0.02

NDOF2 = 2


def _truss_case(consistent, a=1.0, rho_os=RHO):
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        element,
        fix,
        getTime,
        integrator,
        load,
        model,
        node,
        nodeAccel,
        nodeDisp,
        nodeVel,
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
    fix(1, 1, 1)
    fix(2, 0, 1)
    uniaxialMaterial("Elastic", 1, 100.0)
    element("Truss", 1, 1, 2, a, 1, "-rho", rho_os, "-cMass", 1 if consistent else 0)
    timeSeries("Constant", 1)
    pattern("Plain", 1, 1)
    load(2, 1.0, 0.0)
    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    test("NormDispIncr", 1e-12, 10)
    algorithm("Linear")
    integrator("Newmark", 0.5, 0.25)
    analysis("Transient")
    out = {"dt": DT, "t": [], "r": []}
    for _ in range(STEPS):
        rc = analyze(1, DT)
        assert rc == 0, f"analyze failed rc={rc}"
        out["t"].append(float(getTime()))
        rec = []
        for d in (1, 2):
            rec += [
                float(nodeDisp(2, d)),
                float(nodeVel(2, d)),
                float(nodeAccel(2, d)),
            ]
        out["r"].append(rec)
    return out


def _beam_case(consistent, xj, yj, a=1.0, rho_os=RHO):
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        element,
        fix,
        geomTransf,
        getTime,
        integrator,
        load,
        model,
        node,
        nodeAccel,
        nodeDisp,
        nodeVel,
        numberer,
        pattern,
        system,
        test,
        timeSeries,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 2, "-ndf", 3)
    node(1, 0.0, 0.0)
    node(2, xj, yj)
    fix(1, 1, 1, 1)
    geomTransf("Linear", 1)
    # 注意：elasticBeamColumn 的 `-cMass` 是**无参 flag**（probe：`-cMass 0` 也算一致）；
    # 集中质量 = 只给 `-mass RHO`（不带 `-cMass`）。
    extra = ["-cMass"] if consistent else []
    element(
        "elasticBeamColumn",
        1,
        1,
        2,
        a,
        100.0,
        0.01,
        1,
        "-mass",
        rho_os,
        *extra,
    )
    timeSeries("Constant", 1)
    pattern("Plain", 1, 1)
    load(2, 0.0, 1.0, 0.0)
    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    test("NormDispIncr", 1e-12, 10)
    algorithm("Linear")
    integrator("Newmark", 0.5, 0.25)
    analysis("Transient")
    out = {"dt": DT, "t": [], "r": []}
    for _ in range(STEPS):
        rc = analyze(1, DT)
        assert rc == 0, f"analyze failed rc={rc}"
        out["t"].append(float(getTime()))
        rec = []
        for d in (1, 2, 3):
            rec += [
                float(nodeDisp(2, d)),
                float(nodeVel(2, d)),
                float(nodeAccel(2, d)),
            ]
        out["r"].append(rec)
    return out


def run():
    out = {
        "truss_lumped": _truss_case(False),
        "truss_consistent": _truss_case(True),
        "truss_consistent_a2": _truss_case(True, a=2.0, rho_os=2.0 * RHO),
        "beam2d_lumped": _beam_case(False, 1.0, 0.0),
        "beam2d_lumped_a2": _beam_case(False, 1.0, 0.0, a=2.0, rho_os=2.0 * RHO),
        "beam2d_consistent": _beam_case(True, 1.0, 0.0),
        "beam2d_consistent_inclined": _beam_case(True, 3.0, 4.0),
    }
    from openseespy.opensees import wipe  # noqa: PLC0415

    wipe()
    return out
