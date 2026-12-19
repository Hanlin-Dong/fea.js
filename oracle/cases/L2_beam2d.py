# SPDX-License-Identifier: MIT OR Apache-2.0
"""L2 · elastic beam-column 2D (ndm=2, ndf=3) — Linear transform, single static step.

Oracle: OpenSeesPy (dev-only; never shipped).
Two cantilevers (node 1 fixed in ux, uy, rz):

  horizontal: 1 (0, 0) — 2 (120, 0)   A=10  E=30000  I=100   load at 2: Fy = −10
              → closed form uy = −PL³/3EI, rz = −PL²/2EI
  inclined:   1 (0, 0) — 2 (3, 4)     A=2   E=1000   I=0.5   load at 2: Fx=5, Fy=−10, Mz=20
              → non-axis-aligned: discriminates global vs local transformation

Dumps per model: nodeDisp(2) [3], reactions(1,2) [3+3], eleForce [6] (global end forces),
basicForce [3] = [N, M_i, M_j], basicDeformation [3] = [δ, θ_i', θ_j'].
"""

TOLERANCE = {"rtol": 1e-10, "atol": 1e-12}


def _model(x2, y2, a, e, i, load):
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        eleResponse,
        element,
        fix,
        geomTransf,
        integrator,
        load as ops_load,
        model,
        node,
        nodeDisp,
        nodeReaction,
        numberer,
        pattern,
        reactions,
        system,
        timeSeries,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 2, "-ndf", 3)
    node(1, 0.0, 0.0)
    node(2, float(x2), float(y2))
    fix(1, 1, 1, 1)
    geomTransf("Linear", 1)
    element("elasticBeamColumn", 1, 1, 2, float(a), float(e), float(i), 1)

    timeSeries("Linear", 1)
    pattern("Plain", 1, 1, "-fact", 1.0)
    ops_load(2, float(load[0]), float(load[1]), float(load[2]))

    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    integrator("LoadControl", 1.0)
    algorithm("Linear")
    analysis("Static")
    analyze(1)

    # OpenSeesPy quirk: reactions() must be called once before nodeReaction() works.
    reactions()

    out = {
        "nodeDisp": {"2": [nodeDisp(2, d) for d in (1, 2, 3)]},
        "reactions": {
            str(n): [nodeReaction(n, d) for d in (1, 2, 3)] for n in (1, 2)
        },
        "eleForce": [float(v) for v in eleResponse(1, "force")],
        "basicForce": [float(v) for v in eleResponse(1, "basicForce")],
        "basicDeformation": [float(v) for v in eleResponse(1, "basicDeformation")],
    }
    wipe()
    return out


def run():
    return {
        # horizontal cantilever, tip shear only
        "horizontal": _model(120.0, 0.0, 10.0, 30000.0, 100.0, (0.0, -10.0, 0.0)),
        # inclined cantilever (c = 0.6, s = 0.8), combined load incl. tip moment
        "inclined": _model(3.0, 4.0, 2.0, 1000.0, 0.5, (5.0, -10.0, 20.0)),
    }
