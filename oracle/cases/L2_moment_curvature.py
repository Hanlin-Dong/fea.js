# SPDX-License-Identifier: MIT OR Apache-2.0
"""L2 · Moment–curvature — FiberSection (Concrete01 + Steel01) + ZeroLengthSection + DisplacementControl.

Oracle: OpenSeesPy (dev-only; never shipped).
Section: 24×24 rectangle (y ∈ [−12,12], z ∈ [−12,12]) concrete patch (10×1) + 2 steel layers
  top/bottom: 3 bars × A=0.6 at y=±9 (z = −9,0,9).
Materials: Concrete01(fpc=−4, epsc0=−0.002, fpcu=−0.5, epsU=−0.02) ·
           Steel01(Fy=60, E=29000, b=0.01).
Model: 2 coincident nodes (0,0); node 1 fixed all; node 2 fixed uy; zeroLengthSection 1–2.
Step 0: Constant axial load Fx = −100 (LoadControl 0.0 → analyze 1).
Steps 1..30: Linear unit moment Mz=1 at node 2; DisplacementControl node 2 dof 3 (rz), dK = 2e-5;
             Newton + NormUnbalance 1e-9.

Dumps: axial step (ux, N); per step κ = nodeDisp(2,3), M = eleResponse(1,"basicForce")[1], ux.
"""
TOLERANCE = {"rtol": 1e-6, "atol": 1e-9}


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
        layer,
        load,
        model,
        node,
        nodeDisp,
        numberer,
        patch,
        pattern,
        section,
        system,
        test,
        timeSeries,
        uniaxialMaterial,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 2, "-ndf", 3)
    node(1, 0.0, 0.0)
    node(2, 0.0, 0.0)
    fix(1, 1, 1, 1)
    fix(2, 0, 1, 0)

    uniaxialMaterial("Concrete01", 1, -4.0, -0.002, -0.5, -0.02)
    uniaxialMaterial("Steel01", 2, 60.0, 29000.0, 0.01)

    section("Fiber", 1)
    patch("rect", 1, 10, 1, -12.0, -12.0, 12.0, 12.0)
    layer("straight", 2, 3, 0.6, 9.0, -9.0, 9.0, 9.0)
    layer("straight", 2, 3, 0.6, -9.0, -9.0, -9.0, 9.0)
    element("zeroLengthSection", 1, 1, 2, 1)

    # step 0: constant axial load
    timeSeries("Constant", 1)
    pattern("Plain", 1, 1)
    load(2, -100.0, 0.0, 0.0)
    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    test("NormUnbalance", 1e-9, 20)
    algorithm("Newton")
    integrator("LoadControl", 0.0)
    analysis("Static")
    rc = analyze(1)
    assert rc == 0, f"axial step failed rc={rc}"
    out = {
        "axial": {
            "ux": nodeDisp(2, 1),
            "N": float(eleResponse(1, "basicForce")[0]),
            "time": getTime(),
        },
        "steps": [],
    }

    # steps 1..30: unit moment reference + displacement control in rz
    timeSeries("Linear", 2)
    pattern("Plain", 2, 2)
    load(2, 0.0, 0.0, 1.0)
    d_k = 2e-5
    integrator("DisplacementControl", 2, 3, d_k)
    for _ in range(30):
        rc = analyze(1)
        assert rc == 0, f"DC step failed rc={rc}"
        out["steps"].append(
            {
                "kappa": nodeDisp(2, 3),
                "M": float(eleResponse(1, "basicForce")[1]),
                "ux": nodeDisp(2, 1),
            }
        )
    wipe()
    return out
