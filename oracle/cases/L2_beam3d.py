# SPDX-License-Identifier: MIT OR Apache-2.0
"""L2 · ElasticBeamColumn3D — 3D 线弹性梁柱单元（Linear3D / vecxz）+ 线性静力.

Oracle: OpenSeesPy (dev-only; never shipped).
Cases (ndm=3, ndf=6; dof = [ux, uy, uz, rx, ry, rz]):
  cantilever — 悬臂 (0,0,0)-(100,0,0)，vecxz=[0,0,1]，A=10 E=30000 G=12000 J=50 Iy=60 Iz=100；
               端荷载 Fx=2 Fy=5 Fz=−3 Mx=7 My=11 Mz=−13；记录 disp2 / R1 / force / localForce。
  inclined   — 斜杆 (0,0,0)-(30,40,50)，vecxz=[1,2,3]，同截面同荷载；记录 disp2 / R1 / force / localForce。
  frame3d    — 3 杆 3D 刚架：1(0,0,0) 固定 — 柱 1–2 到 2(0,0,100)（vecxz=[1,0,0]）；
               梁 2–3 到 3(120,0,100)（vecxz=[0,0,1]）；梁 2–4 到 4(0,−80,100)（vecxz=[0,0,1]）；
               节点 3 荷载 Fy=5 Fz=−2 Mx=3，节点 4 荷载 Fx=4 My=−6；记录 disp2/3/4、R1。
"""
TOLERANCE = {"rtol": 1e-9, "atol": 1e-9}

PROPS = (10.0, 30000.0, 12000.0, 50.0, 60.0, 100.0)  # A, E, G, J, Iy, Iz
LOADS = (2.0, 5.0, -3.0, 7.0, 11.0, -13.0)


def _run_linear():
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        integrator,
        load,
        numberer,
        system,
        test,
        timeSeries,
        pattern,
    )

    timeSeries("Linear", 1)
    pattern("Plain", 1, 1)
    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    test("NormUnbalance", 1e-10, 30)
    algorithm("Linear")
    integrator("LoadControl", 1.0)
    analysis("Static")


def _disp(tag, n):
    from openseespy.opensees import nodeDisp  # noqa: PLC0415

    return [nodeDisp(tag, i) for i in range(1, n + 1)]


def _react(tag, n):
    from openseespy.opensees import nodeReaction  # noqa: PLC0415

    return [nodeReaction(tag, i) for i in range(1, n + 1)]


def _case_single(vecxz, p2):
    from openseespy.opensees import (  # noqa: PLC0415
        analyze,
        eleResponse,
        element,
        fix,
        geomTransf,
        load,
        model,
        node,
        reactions,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 3, "-ndf", 6)
    node(1, 0.0, 0.0, 0.0)
    node(2, *p2)
    fix(1, 1, 1, 1, 1, 1, 1)
    geomTransf("Linear", 1, *vecxz)
    a, e, g, j, iy, iz = PROPS
    element("elasticBeamColumn", 1, 1, 2, a, e, g, j, iy, iz, 1)
    _run_linear()
    load(2, *LOADS)
    rc = analyze(1)
    assert rc == 0, f"analyze failed rc={rc}"
    reactions()
    return {
        "disp2": _disp(2, 6),
        "R1": _react(1, 6),
        "force": [float(v) for v in eleResponse(1, "force")],
        "localForce": [float(v) for v in eleResponse(1, "localForce")],
    }


def _case_frame3d():
    from openseespy.opensees import (  # noqa: PLC0415
        analyze,
        eleResponse,
        element,
        fix,
        geomTransf,
        load,
        model,
        node,
        reactions,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 3, "-ndf", 6)
    node(1, 0.0, 0.0, 0.0)
    node(2, 0.0, 0.0, 100.0)
    node(3, 120.0, 0.0, 100.0)
    node(4, 0.0, -80.0, 100.0)
    fix(1, 1, 1, 1, 1, 1, 1)
    geomTransf("Linear", 1, 1.0, 0.0, 0.0)  # 柱（沿 z）
    geomTransf("Linear", 2, 0.0, 0.0, 1.0)  # 梁（水平，vecxz = +z）
    a, e, g, j, iy, iz = PROPS
    element("elasticBeamColumn", 1, 1, 2, a, e, g, j, iy, iz, 1)
    element("elasticBeamColumn", 2, 2, 3, a, e, g, j, iy, iz, 2)
    element("elasticBeamColumn", 3, 2, 4, a, e, g, j, iy, iz, 2)
    _run_linear()
    load(3, 0.0, 5.0, -2.0, 3.0, 0.0, 0.0)
    load(4, 4.0, 0.0, 0.0, 0.0, -6.0, 0.0)
    rc = analyze(1)
    assert rc == 0, f"analyze failed rc={rc}"
    reactions()
    return {
        "disp2": _disp(2, 6),
        "disp3": _disp(3, 6),
        "disp4": _disp(4, 6),
        "R1": _react(1, 6),
        "localForce1": [float(v) for v in eleResponse(1, "localForce")],
        "localForce2": [float(v) for v in eleResponse(2, "localForce")],
        "localForce3": [float(v) for v in eleResponse(3, "localForce")],
    }


def run():
    out = {
        "cantilever": _case_single((0.0, 0.0, 1.0), (100.0, 0.0, 0.0)),
        "inclined": _case_single((1.0, 2.0, 3.0), (30.0, 40.0, 50.0)),
        "frame3d": _case_frame3d(),
    }
    from openseespy.opensees import wipe  # noqa: PLC0415

    wipe()
    return out
