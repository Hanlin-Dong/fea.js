# SPDX-License-Identifier: MIT OR Apache-2.0
"""L1 · 3D truss — 3-bar space truss (ndm=3, ndf=3), single static step.

Oracle: OpenSeesPy (dev-only; never shipped).
Model:
  nodes 1 (0,0,0) · 2 (4,0,0) · 3 (0,4,0) · 4 (1.5,1.5,3)
  fix   1,2,3 → ux = uy = uz = 0
  mat   Elastic, E = 29000
  elems truss: 1: 1–4 A=2.0 · 2: 2–4 A=1.5 · 3: 3–4 A=1.5 (all mat 1)
  load  node 4: Fx = 10, Fy = −5, Fz = −20 (Plain pattern, Linear series, factor 1.0)
  analysis: BandGeneral · RCM · Plain · Linear · LoadControl 1.0 · Static → analyze 1

Dumps: nodeDisp(node 4, 3 dofs), reactions(nodes 1–3, 3 dofs), truss axialForce(1–3).
"""

TOLERANCE = {"rtol": 1e-10, "atol": 1e-12}


def run():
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
        nodeReaction,
        numberer,
        pattern,
        reactions,
        system,
        timeSeries,
        uniaxialMaterial,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 3, "-ndf", 3)

    node(1, 0.0, 0.0, 0.0)
    node(2, 4.0, 0.0, 0.0)
    node(3, 0.0, 4.0, 0.0)
    node(4, 1.5, 1.5, 3.0)

    fix(1, 1, 1, 1)
    fix(2, 1, 1, 1)
    fix(3, 1, 1, 1)

    uniaxialMaterial("Elastic", 1, 29000.0)

    element("truss", 1, 1, 4, 2.0, 1)
    element("truss", 2, 2, 4, 1.5, 1)
    element("truss", 3, 3, 4, 1.5, 1)

    timeSeries("Linear", 1)
    pattern("Plain", 1, 1, "-fact", 1.0)
    load(4, 10.0, -5.0, -20.0)

    system("BandGeneral")
    numberer("RCM")
    constraints("Plain")
    algorithm("Linear")
    integrator("LoadControl", 1.0)
    analysis("Static")

    analyze(1)

    # OpenSeesPy quirk: reactions() must be called once before nodeReaction() works.
    reactions()

    out = {
        "nodeDisp": {"4": [nodeDisp(4, d) for d in (1, 2, 3)]},
        "reactions": {
            str(n): [nodeReaction(n, d) for d in (1, 2, 3)] for n in (1, 2, 3)
        },
        "eleAxialForce": {str(e): ele_axial(e) for e in (1, 2, 3)},
    }
    wipe()
    return out


def ele_axial(tag: int) -> float:
    from openseespy.opensees import eleResponse  # noqa: PLC0415

    return float(eleResponse(tag, "axialForce")[0])
