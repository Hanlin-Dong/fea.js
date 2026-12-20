# SPDX-License-Identifier: MIT OR Apache-2.0
"""探针（dev-only）：OpenSees 3.8 的 `forceBeamColumn -cMass` 是否生效（M3-07 审查证据）。

用法（需要 oracle venv，见 oracle/requirements.txt）：
    oracle/.venv/Scripts/python.exe oracle/probes/probe_force_beam_cmass.py

模型与 `oracle/cases/L3_element_mass_completion.py` 的 `_fiber2d` 相同：
2D 悬臂 (0,0)-(5,0)，纤维截面 2 根纤维 y=±1, A=1, E=1000（ΣA=2，EA=2000，EI=2000），
`-mass 0.04`（OpenSees 单位长度质量，≡ fea.js rho=0.02），Constant 序列 Fy=1，dt=0.05，10 步，线弹性。

预期（OpenSees 3.8.0.0 实测，2026-12-20 输出）：
  - `dispBeamColumn -mass 0.04 -cMass` 与不加 `-cMass` 的结果**不同**（一致质量生效）：
    lumped[0] ux=0.001785714285714  -cMass[0] ux=0.001973684210526  max|diff|=1.697e-03
  - `forceBeamColumn -mass 0.04 -cMass` 与不加 `-cMass` 的结果**逐位相同**（OpenSees 忽略 `-cMass`）：
    lumped[0] ux=0.001785714285714  -cMass[0] ux=0.001785714285714  max|diff|=0.000e+00
fea.js `ForceBeamColumn2D` 按统一约定支持一致质量（不跟随 OpenSees 的忽略行为）。
"""
import sys

DT = 0.05
STEPS = 10
RHO_OS = 0.04
TOL = 1e-12


def _run(kind, consistent):
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 2, "-ndf", 3)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 5.0, 0.0)
    ops.fix(1, 1, 1, 1)
    ops.fix(2, 0, 1, 0)
    ops.geomTransf("Linear", 1)
    ops.uniaxialMaterial("Elastic", 1, 1000.0)
    ops.section("Fiber", 1)
    ops.fiber(1.0, 0.0, 1.0, 1)
    ops.fiber(-1.0, 0.0, 1.0, 1)  # ΣA = 2
    ops.beamIntegration("Lobatto", 2, 1, 3)
    extra = ["-cMass"] if consistent else []
    ops.element(kind, 1, 1, 2, 1, 2, "-mass", RHO_OS, *extra)
    ops.timeSeries("Constant", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, 1.0, 0.0, 0.0)
    ops.system("BandGeneral")
    ops.numberer("Plain")
    ops.constraints("Plain")
    ops.test("NormDispIncr", 1e-12, 10)
    ops.algorithm("Linear")
    ops.integrator("Newmark", 0.5, 0.25)
    ops.analysis("Transient")
    out = []
    for _ in range(STEPS):
        rc = ops.analyze(1, DT)
        assert rc == 0, f"analyze failed rc={rc}"
        out.append(
            [
                float(ops.nodeDisp(2, 1)),
                float(ops.nodeDisp(2, 2)),
                float(ops.nodeDisp(2, 3)),
            ]
        )
    return out


def main():
    rows = {}
    for kind in ("dispBeamColumn", "forceBeamColumn"):
        lumped = _run(kind, False)
        cmass = _run(kind, True)
        max_diff = max(
            abs(a - b) for rl, rc in zip(lumped, cmass) for a, b in zip(rl, rc)
        )
        same = max_diff <= TOL
        rows[kind] = same
        print(f"{kind:17s} lumped[0] ux={lumped[0][0]:.15f}  -cMass[0] ux={cmass[0][0]:.15f}  max|diff|={max_diff:.3e}  -cMass_ignored={same}")
    assert rows["dispBeamColumn"] is False, "expected dispBeamColumn -cMass to take effect"
    assert rows["forceBeamColumn"] is True, "expected forceBeamColumn -cMass to be ignored"
    print("OK: OpenSees 3.8 ignores forceBeamColumn -cMass (dispBeamColumn honors it)")


if __name__ == "__main__":
    sys.exit(main())
