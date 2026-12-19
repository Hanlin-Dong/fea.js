# SPDX-License-Identifier: MIT OR Apache-2.0
"""L1 · multi-step LoadControl — how does the load scale with pseudo-time t?

Oracle: OpenSeesPy 3.8.0 (dev-only).
Model: single bar 1(0,0)–2(2,0); node 1 fixed (ux,uy); node 2 uy fixed (ux free);
       Elastic E=100; A=1; load node 2: Fx=50;
       LoadControl 1.0 · Linear algorithm · Static; analyze(1) × 3 → record nodeDisp(2,1)
       after each step. Series under test: Linear (factor(t)=t) and Constant (factor(t)=1).
Measured: Linear → [1, 2, 3] ; Constant → [1, 1, 1].
"""

TOLERANCE = {"rtol": 1e-10, "atol": 1e-12}


def _run(series: str):
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        element,
        fix,
        integrator,
        load,
        model,
        node,
        nodeDisp,
        numberer,
        pattern,
        system,
        timeSeries,
        uniaxialMaterial,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 2, "-ndf", 2)
    node(1, 0.0, 0.0)
    node(2, 2.0, 0.0)
    fix(1, 1, 1)  # node 1: ux = uy = 0
    fix(2, 0, 1)  # node 2: uy = 0, ux free
    uniaxialMaterial("Elastic", 1, 100.0)
    element("truss", 1, 1, 2, 1.0, 1)
    timeSeries(series, 1)
    pattern("Plain", 1, 1, "-fact", 1.0)
    load(2, 50.0, 0.0)
    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    algorithm("Linear")
    integrator("LoadControl", 1.0)
    analysis("Static")

    out = []
    for _ in range(3):
        analyze(1)
        out.append(nodeDisp(2, 1))
    wipe()
    return {"dispByStep": out}


def run():
    return {
        "linear": _run("Linear"),
        "constant": _run("Constant"),
    }
