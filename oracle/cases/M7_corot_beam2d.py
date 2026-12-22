# SPDX-License-Identifier: MIT OR Apache-2.0
"""M7-14 · `CorotationalBeam2D` 共旋弹性梁（2D 有限转动几何非线性）黑盒参考协议。

Oracle: OpenSeesPy 3.8.0（dev-only；不随包发布）。OpenSees 2D 用法：
`ops.geomTransf("Corotational", 1)` + `ops.element("elasticBeamColumn", tag, i, j, A, E, Iz, 1)`
（质量：`-mass m`（单位长度质量 = rho·A）与 `-cMass`（一致质量））。

协议统一记录每个荷载步的所有节点位移（`nodeDisp`）与各单元 `eleForce` /
`basicDeformation` / `basicForce`（OpenSees 约定：`basicForce = [N, M1, M2]`，`eleForce = Bᵀq`）。
质量协议记录一致质量悬臂的 OpenSees `eigen(1)` 特征值（λ = ω²）。
"""
import math

TOLERANCE = {"rtol": 1e-9, "atol": 1e-11}


def _ops():
    import openseespy.opensees as ops  # noqa: PLC0415

    return ops


def _run(name, coords, elems, fix, load_node, load, increments, mass=None):
    """通用 2D 静力协议：`mass = (rho_per_length, consistent)`；返回协议字典。"""
    ops = _ops()
    ops.wipe()
    ops.model("basic", "-ndm", 2, "-ndf", 3)
    for k, (x, y) in enumerate(coords, 1):
        ops.node(k, float(x), float(y))
    for k, f in enumerate(fix, 1):
        ops.fix(k, *f)
    ops.geomTransf("Corotational", 1)
    for tag, (i, j, A, E, I) in enumerate(elems, 1):
        args = ["elasticBeamColumn", tag, i, j, A, E, I, 1]
        if mass is not None:
            rho_l, consistent = mass
            args += ["-mass", rho_l]
            if consistent:
                args.append("-cMass")
        ops.element(*args)
    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(load_node, *load)
    ops.system("BandGeneral")
    ops.numberer("Plain")
    ops.constraints("Transformation")
    ops.test("NormDispIncr", 1e-13, 50)
    ops.algorithm("Newton")
    ops.integrator("LoadControl", 1.0)
    ops.analysis("Static")
    steps = []
    for dl in increments:
        ops.integrator("LoadControl", float(dl))
        rc = ops.analyze(1)
        assert rc == 0, f"{name}: analyze failed rc={rc} (dl={dl})"
        steps.append(
            {
                "nodeDisp": [list(ops.nodeDisp(k)) for k in range(1, len(coords) + 1)],
                "elements": [
                    {
                        "eleForce": list(ops.eleForce(t)),
                        "basicDeformation": list(ops.eleResponse(t, "basicDeformation")),
                        "basicForce": list(ops.eleResponse(t, "basicForce")),
                    }
                    for t in range(1, len(elems) + 1)
                ],
            }
        )
    ops.wipe()
    return {
        "name": name,
        "coords": [list(map(float, c)) for c in coords],
        "elements": [
            {"i": i, "j": j, "A": A, "E": E, "I": I} for (i, j, A, E, I) in elems
        ],
        "fix": [list(f) for f in fix],
        "loadNode": load_node,
        "load": [float(v) for v in load],
        "increments": [float(v) for v in increments],
        "steps": steps,
    }


def _eigen(name, L, A, E, I, rho_density, consistent):
    """一致/集中质量悬臂的 OpenSees `eigen(1)` 特征值（`-mass` 单位长度质量 = rho·A）。"""
    ops = _ops()
    ops.wipe()
    ops.model("basic", "-ndm", 2, "-ndf", 3)
    ops.node(1, 0.0, 0.0)
    ops.node(2, float(L), 0.0)
    ops.fix(1, 1, 1, 1)
    ops.geomTransf("Corotational", 1)
    args = ["elasticBeamColumn", 1, 1, 2, A, E, I, 1, "-mass", rho_density * A]
    if consistent:
        args.append("-cMass")
    ops.element(*args)
    ev = ops.eigen(1)
    ops.wipe()
    return {
        "name": name,
        "L": L,
        "A": A,
        "E": E,
        "I": I,
        "rho": rho_density,
        "consistent": consistent,
        "lambda": float(ev[0]),
    }


def run():
    A, E, I = 10.0, 30000.0, 100.0
    L = 100.0
    cant = [(0.0, 0.0), (L, 0.0)]
    fix2 = [[1, 1, 1], [0, 0, 0]]
    el = [(1, 2, A, E, I)]
    protocols = [
        # 端部横向力小荷载级（4 步到 Fy=-50；u_tip/L ≈ 0.055）
        _run(
            "cantilever_tip_force_low",
            cant,
            el,
            fix2,
            2,
            [0.0, -50.0, 0.0],
            [0.25, 0.25, 0.25, 0.25],
        ),
        # 端部横向力大荷载级（8 步到 Fy=-400；u_tip/L ≈ 0.40）
        _run(
            "cantilever_tip_force_large",
            cant,
            el,
            fix2,
            2,
            [0.0, -400.0, 0.0],
            [0.125] * 8,
        ),
        # 端弯矩 90° 弯卷：M = (π/2)·EI/L（20 步）
        _run(
            "cantilever_end_moment_90",
            cant,
            el,
            fix2,
            2,
            [0.0, 0.0, 0.5 * math.pi * E * I / L],
            [0.05] * 20,
        ),
        # 斜向力 + 端弯矩（斜梁 (0,0)-(60,80)，L=100；8 步）
        _run(
            "inclined_cantilever_combined",
            [(0.0, 0.0), (60.0, 80.0)],
            el,
            fix2,
            2,
            [80.0, -120.0, 2000.0],
            [0.125] * 8,
        ),
        # 加载→卸载可逆（8 步到 Fy=-200 再 8 步回零；16 步）
        _run(
            "cantilever_load_unload",
            cant,
            el,
            fix2,
            2,
            [0.0, -200.0, 0.0],
            [0.25] * 8 + [-0.25] * 8,
        ),
        # 两单元链（节点 1-2-3，L=100 均分；节点 2 自由；端部 Fy=-200；8 步）
        _run(
            "two_element_chain",
            [(0.0, 0.0), (50.0, 0.0), (100.0, 0.0)],
            [(1, 2, A, E, I), (2, 3, A, E, I)],
            [[1, 1, 1], [0, 0, 0], [0, 0, 0]],
            3,
            [0.0, -200.0, 0.0],
            [0.125] * 8,
        ),
        # 小变形极限：Fy=-0.01（1 步；与线性解 uy = -P L³/(3EI) 一致）
        _run(
            "small_deflection_limit",
            cant,
            el,
            fix2,
            2,
            [0.0, -0.01, 0.0],
            [1.0],
        ),
    ]
    return {
        "protocols": protocols,
        "mass_eigen": [
            _eigen("cantilever_consistent_eigen", L, A, E, I, 0.01, True),
        ],
    }
