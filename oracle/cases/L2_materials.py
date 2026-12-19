# SPDX-License-Identifier: MIT OR Apache-2.0
"""L2 · Materials ElasticPP / Steel02 — single truss (A=1, L=1, ndm=2, ndf=2) displacement-controlled cycles.

Oracle: OpenSeesPy (dev-only; never shipped).
Truss: nodes 1 (0,0) fixed, 2 (1,0) free; element truss 1 1 2 A=1 material;
       unit reference load fx=1 at node 2 (Linear series) + DisplacementControl node 2 dof 1.
ElasticPP(E=1000, epsyP=0.01, epsyN=-0.02, eps0=0): +0.004×4, −0.004×12, +0.004×12 (u to +0.016).
Steel02(Fy=60, E=29000, b=0.01 default R0/cR1/cR2): +0.001×8, −0.001×16, +0.001×18, −0.001×22.
Newton + NormUnbalance 1e-9 / 30. Dumps per step: u (=strain), N (=stress), t, it.
"""
TOLERANCE = {"rtol": 1e-6, "atol": 1e-9}


def _model(mat_kind, mat_args):
    from openseespy.opensees import (  # noqa: PLC0415
        element,
        fix,
        model,
        node,
        timeSeries,
        pattern,
        load,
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
    uniaxialMaterial(mat_kind, 1, *mat_args)
    # vertical brace bar (elastic) so the free uy dof has stiffness for DisplacementControl
    uniaxialMaterial("Elastic", 2, 1000.0)
    element("truss", 1, 1, 2, 1.0, 1)
    element("truss", 2, 2, 3, 1.0, 2)
    timeSeries("Linear", 1)
    pattern("Plain", 1, 1)
    load(2, 1.0, 0.0)


def _run(mat_kind, mat_args, segments):
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        eleResponse,
        getTime,
        integrator,
        nodeDisp,
        numberer,
        system,
        test,
        testIter,
        wipe,
    )

    _model(mat_kind, mat_args)
    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    test("NormUnbalance", 1e-9, 30)
    algorithm("Newton")
    analysis("Static")
    steps = []
    for du, count in segments:
        integrator("DisplacementControl", 2, 1, du)
        for _ in range(count):
            rc = analyze(1)
            assert rc == 0, f"{mat_kind}: DC step failed rc={rc}"
            steps.append(
                {
                    "u": nodeDisp(2, 1),
                    "N": float(eleResponse(1, "axialForce")[0]),
                    "t": getTime(),
                    "it": int(testIter()),
                }
            )
    wipe()
    return steps


def run():
    return {
        "elastic_pp": {
            "segments": [[0.004, 4], [-0.004, 12], [0.004, 12]],
            "steps": _run("ElasticPP", (1000.0, 0.01, -0.02, 0.0), [(0.004, 4), (-0.004, 12), (0.004, 12)]),
        },
        "steel02": {
            "segments": [[0.001, 8], [-0.001, 16], [0.001, 18], [-0.001, 22]],
            "steps": _run(
                "Steel02",
                (60.0, 29000.0, 0.01),
                [(0.001, 8), (-0.001, 16), (0.001, 18), (-0.001, 22)],
            ),
        },
    }
