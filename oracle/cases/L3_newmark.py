# SPDX-License-Identifier: MIT OR Apache-2.0
"""L3 · 时程分析核心 — Newmark(0.5, 0.25) + 对角节点质量 + Rayleigh 阻尼 对拍.

Oracle: OpenSeesPy (dev-only; never shipped).
Cases:
  point_mass        — ndm=1, ndf=1：节点 1 固定、节点 2 质量 2；Constant 序列荷载 F=10（无单元 → K=0）；
  point_mass_linear — 同上但 Linear 序列（荷载 = 10·t，t = k·dt）；
  sdof_undamped     — ndm=2, ndf=2：1(0,0) 固支、2(1,0) 固定 uy、mx=1.0；Truss 1–2 A=1 E=100（k=100）；Constant F=1；无阻尼；
  sdof_rayleigh     — 同上 + rayleigh(alphaM=0.2) → C = 0.2·M。
                      （OpenSees 3.8 实测：Truss 单元对 betaK / betaKinit / betaKcomm 均不产生阻尼——effective C 只含 αM；
                      feajs 的 betaK 项用闭式单步解单独校验。）
每步记录节点 2 dof 1 的 {t, u, v, a}。
"""
TOLERANCE = {"rtol": 1e-9, "atol": 1e-12}

DT = 0.1
STEPS = 10
SDOF_DT = 0.05
SDOF_STEPS = 200


def _case_point_mass(series, dt, steps):
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        fix,
        getTime,
        integrator,
        load,
        mass,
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
    model("BasicBuilder", "-ndm", 1, "-ndf", 1)
    node(1, 0.0)
    node(2, 0.0)
    fix(1, 1)
    mass(2, 2.0)
    if series == "Linear":
        timeSeries("Linear", 1)
    else:
        timeSeries("Constant", 1)
    pattern("Plain", 1, 1)
    load(2, 10.0)
    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    test("NormDispIncr", 1e-12, 10)
    algorithm("Linear")
    integrator("Newmark", 0.5, 0.25)
    analysis("Transient")
    out = {"dt": dt, "t": [], "u": [], "v": [], "a": []}
    for _ in range(steps):
        rc = analyze(1, dt)
        assert rc == 0, f"analyze failed rc={rc}"
        out["t"].append(float(getTime()))
        out["u"].append(float(nodeDisp(2, 1)))
        out["v"].append(float(nodeVel(2, 1)))
        out["a"].append(float(nodeAccel(2, 1)))
    return out


def _case_sdof(dt, steps, rayleigh_args=None):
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
        mass,
        model,
        node,
        nodeAccel,
        nodeDisp,
        nodeVel,
        numberer,
        pattern,
        rayleigh,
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
    mass(2, 1.0, 0.0)
    uniaxialMaterial("Elastic", 1, 100.0)
    element("Truss", 1, 1, 2, 1.0, 1)
    timeSeries("Constant", 1)
    pattern("Plain", 1, 1)
    load(2, 1.0, 0.0)
    if rayleigh_args is not None:
        rayleigh(*rayleigh_args)
    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    test("NormDispIncr", 1e-12, 10)
    algorithm("Linear")
    integrator("Newmark", 0.5, 0.25)
    analysis("Transient")
    out = {"dt": dt, "t": [], "u": [], "v": [], "a": []}
    for _ in range(steps):
        rc = analyze(1, dt)
        assert rc == 0, f"analyze failed rc={rc}"
        out["t"].append(float(getTime()))
        out["u"].append(float(nodeDisp(2, 1)))
        out["v"].append(float(nodeVel(2, 1)))
        out["a"].append(float(nodeAccel(2, 1)))
    return out


def run():
    out = {
        "point_mass": _case_point_mass("Constant", DT, STEPS),
        "point_mass_linear": _case_point_mass("Linear", DT, STEPS),
        "sdof_undamped": _case_sdof(SDOF_DT, SDOF_STEPS),
        "sdof_rayleigh": _case_sdof(SDOF_DT, SDOF_STEPS, (0.2, 0.0, 0.0, 0.0)),
    }
    from openseespy.opensees import wipe  # noqa: PLC0415

    wipe()
    return out
