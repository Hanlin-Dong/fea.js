# SPDX-License-Identifier: MIT OR Apache-2.0
"""L1 · Example 1.1 — 2D 3-element elastic truss, single static step.

Oracle: OpenSeesPy (dev-only; never shipped).
Model (units: kip, in):
  nodes 1 (0,0) · 2 (144,0) · 3 (168,0) · 4 (72,96)
  fix   1, 2, 3 → ux = uy = 0
  mat   Elastic, E = 3000
  elems truss: 1: 1–4 A=10 · 2: 2–4 A=5 · 3: 3–4 A=5 (all mat 1)
  load  node 4: Fx = 100, Fy = −50 (Plain pattern · Linear time series · factor 1.0)
  analysis: BandSPD · RCM · Plain · Linear · LoadControl 1.0 · Static → analyze 1

Dumps: nodeDisp(node 4), reactions(nodes 1–3), truss axialForce(1–3).
"""

TOLERANCE = {"rtol": 1e-10, "atol": 1e-12}


def run():
    from openseespy.opensees import (  # noqa: PLC0415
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
        nodeReaction,
        numberer,
        pattern,
        reactions,
        system,
        timeSeries,
        uniaxialMaterial,
        algorithm,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 2, "-ndf", 2)

    node(1, 0.0, 0.0)
    node(2, 144.0, 0.0)
    node(3, 168.0, 0.0)
    node(4, 72.0, 96.0)

    fix(1, 1, 1)
    fix(2, 1, 1)
    fix(3, 1, 1)

    uniaxialMaterial("Elastic", 1, 3000.0)

    element("truss", 1, 1, 4, 10.0, 1)
    element("truss", 2, 2, 4, 5.0, 1)
    element("truss", 3, 3, 4, 5.0, 1)

    timeSeries("Linear", 1)
    pattern("Plain", 1, 1, "-fact", 1.0)
    load(4, 100.0, -50.0)

    system("BandSPD")
    numberer("RCM")
    constraints("Plain")
    algorithm("Linear")
    integrator("LoadControl", 1.0)
    analysis("Static")

    analyze(1)

    # OpenSeesPy quirk: reactions() must be called once before nodeReaction() works.
    reactions()

    out = {
        "nodeDisp": {"4": [nodeDisp(4, 1), nodeDisp(4, 2)]},
        "reactions": {
            str(n): [nodeReaction(n, 1), nodeReaction(n, 2)] for n in (1, 2, 3)
        },
        "eleAxialForce": {
            str(e): ele_axial(e) for e in (1, 2, 3)
        },
    }
    wipe()
    return out


def ele_axial(tag: int) -> float:
    from openseespy.opensees import eleResponse  # noqa: PLC0415

    return float(eleResponse(tag, "axialForce")[0])
