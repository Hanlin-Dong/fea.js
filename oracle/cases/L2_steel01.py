# SPDX-License-Identifier: MIT OR Apache-2.0
"""L2 · Steel01 truss bar — bilinear kinematic hardening, Newton-Raphson (LoadControl).

Oracle: OpenSeesPy (dev-only; never shipped).
Model:
  nodes 1 (0,0) fix ux,uy · 2 (10,0) fix uy
  material Steel01: Fy=10, E0=1000, b=0.05  (post-yield tangent = b·E0 = 50)
  element truss 1: 1–2, A=1.0
  load: Fx = 5 at node 2, timeSeries Linear (factor(t)=t) → step k: P = 5k
  analysis: LoadControl 1.0 · Newton · NormDispIncr 1e-10 30 · Static → analyze(1) × 5

Dumps per step (1..5): time, nodeDisp(2,1) (ux), eleResponse(1,"axialForce")[0], testIter() (iterations).
"""
TOLERANCE = {"rtol": 1e-10, "atol": 1e-12}


def run():
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        eleResponse,
        element,
        fix,
        getTime,
        integrator,
        load,
        model,
        node,
        nodeDisp,
        numberer,
        pattern,
        system,
        test,
        testIter,
        timeSeries,
        uniaxialMaterial,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 2, "-ndf", 2)
    node(1, 0.0, 0.0)
    node(2, 10.0, 0.0)
    fix(1, 1, 1)
    fix(2, 0, 1)
    uniaxialMaterial("Steel01", 1, 10.0, 1000.0, 0.05)
    element("truss", 1, 1, 2, 1.0, 1)

    timeSeries("Linear", 1)
    pattern("Plain", 1, 1, "-fact", 1.0)
    load(2, 5.0, 0.0)

    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    integrator("LoadControl", 1.0)
    algorithm("Newton")
    test("NormDispIncr", 1e-10, 30, 0)
    analysis("Static")

    steps = []
    for _ in range(5):
        ok = analyze(1)
        assert ok == 0, f"analyze failed: {ok}"
        steps.append(
            {
                "time": getTime(),
                "ux": nodeDisp(2, 1),
                "axial": float(eleResponse(1, "axialForce")[0]),
                "iterations": int(testIter()),
            }
        )
    wipe()
    return {
        "params": {"fy": 10.0, "E": 1000.0, "b": 0.05, "A": 1.0, "L": 10.0, "p": 5.0},
        "steps": steps,
    }
