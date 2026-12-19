# SPDX-License-Identifier: MIT OR Apache-2.0
"""L2 · Pushover — DispBeamColumn2D（纤维截面 Concrete01+Steel01，Lobatto/Legendre 5 点）+ DisplacementControl.

Oracle: OpenSeesPy (dev-only; never shipped).
Column: vertical cantilever (0,0)-(0,100), base fixed, tip free (ndm=2, ndf=3).
Section (20×20): Concrete01(−4, −0.002, −0.5, −0.02) RectPatch 10×1 [−10,10]²;
  Steel01(60, 29000, 0.01) 2 StraightLayers × 3 bars × A=0.8 @ y=±8, z=[−8, 0, 8].
Element: dispBeamColumn, geomTransf Linear, beamIntegration {Lobatto|Legendre} 5 pts on the fiber section.
Load: axial Fy = −80 (Constant series, LoadControl 0.0 → analyze 1);
      lateral reference Fx = 1 (Linear series) + DisplacementControl node 2 dof 1 step 0.05 × 80 steps;
      Newton + NormUnbalance 1e-9, max 30 iter.
Dumps: axial (ux, uy, R1/2 y), per-step ux/uy/rz/R1x/R1y/R1z/t/basicForce/iterations.
"""
TOLERANCE = {"rtol": 1e-6, "atol": 1e-9}

L = 100.0


def _model(rule):
    from openseespy.opensees import (  # noqa: PLC0415
        geomTransf,
        layer,
        model,
        node,
        patch,
        section,
        uniaxialMaterial,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", 2, "-ndf", 3)
    node(1, 0.0, 0.0)
    node(2, 0.0, L)
    from openseespy.opensees import fix  # noqa: PLC0415

    fix(1, 1, 1, 1)
    geomTransf("Linear", 1)
    uniaxialMaterial("Concrete01", 1, -4.0, -0.002, -0.5, -0.02)
    uniaxialMaterial("Steel01", 2, 60.0, 29000.0, 0.01)
    section("Fiber", 1)
    patch("rect", 1, 10, 1, -10.0, -10.0, 10.0, 10.0)
    layer("straight", 2, 3, 0.8, 8.0, -8.0, 8.0, 8.0)
    layer("straight", 2, 3, 0.8, -8.0, -8.0, -8.0, 8.0)
    from openseespy.opensees import beamIntegration, element  # noqa: PLC0415

    beamIntegration(rule, 2, 1, 5)
    element("dispBeamColumn", 1, 1, 2, 1, 2)


def run():
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        eleResponse,
        getTime,
        integrator,
        load,
        nodeDisp,
        nodeReaction,
        numberer,
        pattern,
        reactions,
        system,
        test,
        testIter,
        timeSeries,
        wipe,
    )

    out = {}
    for rule in ("Lobatto", "Legendre"):
        _model(rule)
        system("BandGeneral")
        numberer("Plain")
        constraints("Plain")
        test("NormUnbalance", 1e-9, 30)
        algorithm("Newton")
        analysis("Static")

        # axial −80 (Constant series)
        timeSeries("Constant", 1)
        pattern("Plain", 1, 1)
        load(2, 0.0, -80.0, 0.0)
        integrator("LoadControl", 0.0)
        rc = analyze(1)
        assert rc == 0, f"{rule}: axial failed rc={rc}"
        reactions()
        axial = {
            "ux": nodeDisp(2, 1),
            "uy": nodeDisp(2, 2),
            "rz": nodeDisp(2, 3),
            "R1x": nodeReaction(1, 1),
            "R1y": nodeReaction(1, 2),
            "R1z": nodeReaction(1, 3),
            "R2x": nodeReaction(2, 1),
            "R2y": nodeReaction(2, 2),
            "R2z": nodeReaction(2, 3),
        }

        # lateral reference Fx=1 (Linear) + DisplacementControl ux(2) step 0.05
        timeSeries("Linear", 2)
        pattern("Plain", 2, 2)
        load(2, 1.0, 0.0, 0.0)
        integrator("DisplacementControl", 2, 1, 0.05)
        steps = []
        for _ in range(80):
            rc = analyze(1)
            assert rc == 0, f"{rule}: DC step failed rc={rc}"
            it = testIter()
            reactions()
            bf = eleResponse(1, "basicForce")
            bd = eleResponse(1, "basicDeformation")
            steps.append(
                {
                    "ux": nodeDisp(2, 1),
                    "uy": nodeDisp(2, 2),
                    "rz": nodeDisp(2, 3),
                    "R1x": nodeReaction(1, 1),
                    "R1y": nodeReaction(1, 2),
                    "R1z": nodeReaction(1, 3),
                    "t": getTime(),
                    "N": float(bf[0]),
                    "Mi": float(bf[1]),
                    "Mj": float(bf[2]),
                    "delta": float(bd[0]),
                    "ti": float(bd[1]),
                    "tj": float(bd[2]),
                    "it": int(it),
                }
            )
        out[rule.lower()] = {"axial": axial, "steps": steps}
    wipe()
    return out
