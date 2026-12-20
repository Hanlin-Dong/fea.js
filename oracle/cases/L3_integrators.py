# SPDX-License-Identifier: MIT OR Apache-2.0
"""L3 · 时程积分器补全 — HHT-α / TRBDF2 + Rayleigh 4 项（M3-05）对拍.

Oracle: OpenSeesPy (dev-only; never shipped).
Probe 结论（`probe_legacy_integrators*.py`，OpenSees 3.8.0.0）：
  - `integrator('HHT', alpha)`：alpha ∈ [0, 1] 为 OpenSees 约定（γ = 1.5 − alpha，β = (2 − alpha)²/4）；
    alpha = 1 退化为平均加速度法（Newmark 0.5/0.25）。
  - `integrator('TRBDF2')` 无参数：OpenSees 3.8 不做子步，交替**整步**「梯形（第 1 步）」与「BDF2」。
  - Truss 单元对 betaK / betaKinit / betaKcomm 无阻尼（M3-01 已记），故 Rayleigh 项用 elasticBeamColumn
    与 dispBeamColumn（Steel01 纤维截面）验证；`betaKinit`（初始切线）与 `betaKcomm`（上一收敛步切线）
    在非线性梁上有明显差异（probe：F=0.1/Fy=1 时 bK 与 bKi 末尾位移 0.408 vs 0.051）。
Cases：
  hht_a05_const / hht_a09_linear / hht_a00_const / hht_a10_linear — 弹性 SDOF（Truss k=100, m=1）+ HHT；
  trbdf2_linear / trbdf2_const                               — 同上 + TRBDF2（交替梯形 / BDF2）；
  ray4_beam / ray4_hht                                       — 悬臂 elasticBeamColumn + Rayleigh 4 项（线性）；
  steel_bK / steel_bKi / steel_bKc / steel_aM_bKi / steel_aM_bKc — 悬臂 dispBeamColumn（Steel01 屈服）+
                                                                 单/双 Rayleigh 项（非线性 K0 / Kc 语义）。
"""
TOLERANCE = {"rtol": 1e-8, "atol": 1e-10}

DT = 0.05
STEPS = 12
BEAM_DT = 0.05
BEAM_STEPS = 12
STEEL_DT = 0.05
STEEL_STEPS = 20


def _setup(integrator, dt, tol=1e-12, max_iter=10, alg="Linear"):
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        constraints,
        integrator as set_integrator,
        numberer,
        system,
        test,
    )

    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    test("NormDispIncr", tol, max_iter)
    algorithm(alg)
    set_integrator(*integrator)
    analysis("Transient")


def _record(node, ndf, steps, dt):
    from openseespy.opensees import (  # noqa: PLC0415
        analyze,
        getTime,
        nodeAccel,
        nodeDisp,
        nodeVel,
    )

    out = {"dt": dt, "t": [], "r": []}
    for _ in range(steps):
        rc = analyze(1, dt)
        assert rc == 0, f"analyze failed rc={rc}"
        out["t"].append(float(getTime()))
        row = []
        for d in range(1, ndf + 1):
            row += [
                float(nodeDisp(node, d)),
                float(nodeVel(node, d)),
                float(nodeAccel(node, d)),
            ]
        out["r"].append(row)
    return out


def _sdof(series, integrator, steps=STEPS):
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 2, "-ndf", 2)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 1.0, 0.0)
    ops.fix(1, 1, 1)
    ops.fix(2, 0, 1)
    ops.mass(2, 1.0, 0.0)
    ops.uniaxialMaterial("Elastic", 1, 100.0)
    ops.element("Truss", 1, 1, 2, 1.0, 1)
    ops.timeSeries(series, 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, 1.0, 0.0)
    _setup(integrator, DT)
    return _record(2, 2, steps, DT)


def _beam(integrator, ray, steps=BEAM_STEPS):
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 2, "-ndf", 3)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 1.0, 0.0)
    ops.fix(1, 1, 1, 1)
    ops.mass(2, 0.5, 0.5, 0.01)
    ops.geomTransf("Linear", 1)
    ops.element("elasticBeamColumn", 1, 1, 2, 0.1, 100.0, 0.01, 1)
    ops.timeSeries("Constant", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, 0.0, 0.2, 0.0)
    ops.rayleigh(*ray)
    _setup(integrator, BEAM_DT)
    return _record(2, 3, steps, BEAM_DT)


def _steel(ray, steps=STEEL_STEPS):
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 2, "-ndf", 3)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 1.0, 0.0)
    ops.fix(1, 1, 1, 1)
    ops.fix(2, 0, 1, 0)
    ops.mass(2, 0.002, 0.0, 0.0)
    ops.geomTransf("Linear", 1)
    ops.uniaxialMaterial("Steel01", 1, 1.0, 100.0, 0.01)
    ops.section("Fiber", 1)
    ops.patch("rect", 1, 4, 1, -0.2, -0.1, 0.2, 0.1)
    ops.beamIntegration("Lobatto", 2, 1, 5)
    ops.element("dispBeamColumn", 1, 1, 2, 1, 2)
    ops.timeSeries("Constant", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, 0.1, 0.0, 0.0)
    ops.rayleigh(*ray)
    _setup(("Newmark", 0.5, 0.25), STEEL_DT, tol=1e-12, max_iter=50, alg="Newton")
    return _record(2, 3, steps, STEEL_DT)


def run():
    return {
        "hht_a05_const": _sdof("Constant", ("HHT", 0.5)),
        "hht_a09_linear": _sdof("Linear", ("HHT", 0.9)),
        "hht_a00_const": _sdof("Constant", ("HHT", 0.0)),
        "hht_a10_linear": _sdof("Linear", ("HHT", 1.0)),
        "trbdf2_linear": _sdof("Linear", ("TRBDF2",)),
        "trbdf2_const": _sdof("Constant", ("TRBDF2",)),
        "ray4_beam": _beam(("Newmark", 0.5, 0.25), (0.05, 0.02, 0.01, 0.03)),
        "ray4_hht": _beam(("HHT", 0.8), (0.05, 0.02, 0.01, 0.03)),
        "steel_bK": _steel((0.0, 0.05, 0.0, 0.0)),
        "steel_bKi": _steel((0.0, 0.0, 0.05, 0.0)),
        "steel_bKc": _steel((0.0, 0.0, 0.0, 0.05)),
        "steel_aM_bKi": _steel((0.05, 0.0, 0.05, 0.0)),
        "steel_aM_bKc": _steel((0.05, 0.0, 0.0, 0.05)),
    }
