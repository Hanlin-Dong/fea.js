# SPDX-License-Identifier: MIT OR Apache-2.0
"""L2 · PDelta2D 几何变换 — 三种 2D 梁柱单元 × {Linear, PDelta} 的对照.

Oracle: OpenSeesPy (dev-only; never shipped).
Model: vertical cantilever (0,0)-(0,100), base fixed (ndm=2, ndf=3).
Section: Elastic 30000 RectPatch 10×1 [−10,10]²（disp/force 单元用；elastic 单元用 A=10, E=30000, I=100）。
Load: axial Fy = −80 (Constant series, LoadControl 1.0 → t = 1); lateral reference Fx = 1 (Linear series)
      + LoadControl 0.25 × 8 steps (t = 1.25 … 3.0); Newton + NormUnbalance 1e-9, max 30 iter.
Dumps: axial + per-step t/ux/uy/rz/reactions（每元素类型每变换）。
"""
TOLERANCE = {"rtol": 1e-6, "atol": 1e-9}

L = 100.0


def _model(kind, transf):
    from openseespy.opensees import (  # noqa: PLC0415
        beamIntegration,
        element,
        fix,
        geomTransf,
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
    fix(1, 1, 1, 1)
    geomTransf(transf, 1)
    if kind == "elastic":
        element("elasticBeamColumn", 1, 1, 2, 10.0, 30000.0, 100.0, 1)
    elif kind == "disp":
        uniaxialMaterial("Elastic", 1, 30000.0)
        section("Fiber", 1)
        patch("rect", 1, 10, 1, -10.0, -10.0, 10.0, 10.0)
        beamIntegration("Lobatto", 2, 1, 5)
        element("dispBeamColumn", 1, 1, 2, 1, 2)
    else:
        uniaxialMaterial("Elastic", 1, 30000.0)
        section("Fiber", 1)
        patch("rect", 1, 10, 1, -10.0, -10.0, 10.0, 10.0)
        beamIntegration("Lobatto", 2, 1, 5)
        element("forceBeamColumn", 1, 1, 2, 1, 2)


def run():
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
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
        timeSeries,
        wipe,
    )

    out = {}
    for kind in ("elastic", "disp", "force"):
        for transf in ("Linear", "PDelta"):
            _model(kind, transf)
            system("BandGeneral")
            numberer("Plain")
            constraints("Plain")
            test("NormUnbalance", 1e-9, 30)
            algorithm("Newton")
            analysis("Static")
            timeSeries("Constant", 1)
            pattern("Plain", 1, 1)
            load(2, 0.0, -80.0, 0.0)
            integrator("LoadControl", 1.0)
            rc = analyze(1)
            assert rc == 0, f"{kind}/{transf}: axial failed rc={rc}"
            reactions()
            axial = {
                "ux": nodeDisp(2, 1),
                "uy": nodeDisp(2, 2),
                "rz": nodeDisp(2, 3),
                "R1x": nodeReaction(1, 1),
                "R1y": nodeReaction(1, 2),
                "R1z": nodeReaction(1, 3),
            }
            timeSeries("Linear", 2)
            pattern("Plain", 2, 2)
            load(2, 1.0, 0.0, 0.0)
            integrator("LoadControl", 0.25)
            steps = []
            for _ in range(8):
                rc = analyze(1)
                assert rc == 0, f"{kind}/{transf}: lateral step failed rc={rc}"
                reactions()
                steps.append(
                    {
                        "t": getTime(),
                        "ux": nodeDisp(2, 1),
                        "uy": nodeDisp(2, 2),
                        "rz": nodeDisp(2, 3),
                        "R1x": nodeReaction(1, 1),
                        "R1y": nodeReaction(1, 2),
                        "R1z": nodeReaction(1, 3),
                    }
                )
            out[f"{kind}_{transf.lower()}"] = {"axial": axial, "steps": steps}
    wipe()
    return out
