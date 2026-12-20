# SPDX-License-Identifier: MIT OR Apache-2.0
"""L3 · 单元质量补全（M3-07）— ElasticBeamColumn3D / DispBeamColumn2D / ForceBeamColumn2D 的集中 / 一致质量 对拍.

Oracle: OpenSeesPy (dev-only; never shipped).
Probe 结论（`oracle/probes/probe_force_beam_cmass.py` 可复核 `-cMass` 行为，OpenSees 3.8.0.0；其余一次性探针 `scratch/probe_m3_07_*.py`）：
  - `element('elasticBeamColumn', tag, i, j, A, E, G, J, Iy, Iz, tr, '-mass', rho_os)`（默认）→ 集中：
    每节点平动 `(u,v,w)` 各 `m/2`、转动 `(θx,θy,θz)` 0；`-cMass`（无参 flag）→ Euler–Bernoulli 一致质量
    （轴向 + xy / xz 两平面弯曲，无扭转/转动惯量项，`Tᵀ M_l T` 到全局；xz 平面 `w↔θy` 耦合项与 xy 的 `v↔θz` 反号）。
  - `element('dispBeamColumn', tag, i, j, tr, integ, '-mass', rho_os)` → 集中：每节点平动 `m/2`、转动 0；
    `-cMass` → Euler–Bernoulli 一致质量（与 2D 弹性梁 `m/420·[…]` 相同）。
  - `element('forceBeamColumn', tag, i, j, tr, integ, '-mass', rho_os)` → 集中：每节点平动 `m/2`、转动 0；
    OpenSees 3.8 的 forceBeamColumn **忽略** `-cMass`（仍给集中）→ fea.js 按统一约定支持一致质量（不跟随，测试用闭式锁定）。
  - **语义**：OpenSees 的 `-mass` 是**单位长度质量** `rho_os`（`m_os = rho_os·L`，与截面积无关）。
    纤维截面面积 `ΣA = 2`（两根 `A=1` 纤维）→ fea.js `rho = rho_os / A = 0.02`（`m = rho·A·L = rho_os·L = 0.2`）。

Cases（全部 Constant 序列、单点荷载 F=1、dt=0.05、10 步、无 Rayleigh、Newmark(0.5, 0.25)）：
  beam3d_lumped / beam3d_consistent          — 3D 悬臂 (0,0,0)-(5,0,0)，A=2,E=100,G=50,J=1,Iy=2,Iz=3,
                                               vecxz=[0,0,1]，rho_os=0.04（≡ fea.js rho=0.02），Fy=1；
                                               记录节点 2 全部 6 dof `[ux,uy,uz,rx,ry,rz, vx,… , ax,…]`（18 元）。
  beam3d_consistent_fz                       — 同上但 Fz=1（锁定 xz 平面 `w↔θy` 耦合符号）。
  beam3d_consistent_inclined                 — 同上但 (0,0,0)-(3,4,5)、vecxz=[1,2,3]，Fy=1（检验 `Tᵀ M_l T`）。
  disp_beam2d_lumped / disp_beam2d_consistent — 2D 悬臂 (0,0)-(5,0)，纤维截面 2 根纤维 y=±1, A=1, E=1000
                                               （ΣA=2 → EA=2000、EI=2000），Legendre 3，rho_os=0.04（≡ fea.js rho=0.02），
                                               Fy=1；记录节点 2 `[ux,uy,rz, vx,vy,vrz, ax,ay,arz]`（9 元）。
  force_beam2d_lumped                        — 同上但 forceBeamColumn + Lobatto 3，集中质量（OpenSees 不支持一致）。
"""
TOLERANCE = {"rtol": 1e-9, "atol": 1e-12}

DT = 0.05
STEPS = 10
RHO_OS = 0.04  # OpenSees 单位长度质量；≡ fea.js rho = 0.02（A=2）


def _run(ndm, ndf, build_elems, loads):
    from openseespy.opensees import (  # noqa: PLC0415
        algorithm,
        analysis,
        analyze,
        constraints,
        fix,
        getTime,
        integrator,
        load,
        model,
        node,
        nodeAccel,
        nodeDisp,
        nodeVel,
        numberer,
        pattern,
        system,
        test,
        timeSeries,
        wipe,
    )

    wipe()
    model("BasicBuilder", "-ndm", ndm, "-ndf", ndf)
    node(1, *([0.0] * ndm))
    fix(1, *([1] * ndf))
    build_elems()
    timeSeries("Constant", 1)
    pattern("Plain", 1, 1)
    load(2, *loads)
    system("BandGeneral")
    numberer("Plain")
    constraints("Plain")
    test("NormDispIncr", 1e-12, 10)
    algorithm("Linear")
    integrator("Newmark", 0.5, 0.25)
    analysis("Transient")
    out = {"dt": DT, "t": [], "r": []}
    for _ in range(STEPS):
        rc = analyze(1, DT)
        assert rc == 0, f"analyze failed rc={rc}"
        out["t"].append(float(getTime()))
        rec = []
        for d in range(1, ndf + 1):
            rec += [
                float(nodeDisp(2, d)),
                float(nodeVel(2, d)),
                float(nodeAccel(2, d)),
            ]
        out["r"].append(rec)
    return out


def _beam3d(consistent, j2=(5.0, 0.0, 0.0), vecxz=(0.0, 0.0, 1.0), load=(0.0, 1.0, 0.0, 0.0, 0.0, 0.0)):
    from openseespy.opensees import element, geomTransf, node  # noqa: PLC0415

    def build():
        node(2, *j2)
        geomTransf("Linear", 1, *vecxz)
        extra = ["-cMass"] if consistent else []
        element(
            "elasticBeamColumn",
            1,
            1,
            2,
            2.0,
            100.0,
            50.0,
            1.0,
            2.0,
            3.0,
            1,
            "-mass",
            RHO_OS,
            *extra,
        )

    return _run(3, 6, build, load)


def _fiber2d(kind, consistent, rule, npts=3, load=(0.0, 1.0, 0.0)):
    from openseespy.opensees import (  # noqa: PLC0415
        beamIntegration,
        element,
        fiber,
        geomTransf,
        node,
        section,
        uniaxialMaterial,
    )

    def build():
        node(2, 5.0, 0.0)
        geomTransf("Linear", 1)
        uniaxialMaterial("Elastic", 1, 1000.0)
        section("Fiber", 1)
        fiber(1.0, 0.0, 1.0, 1)
        fiber(-1.0, 0.0, 1.0, 1)  # 面积 ΣA = 2
        beamIntegration(rule, 2, 1, npts)
        extra = ["-cMass"] if consistent else []
        element(kind, 1, 1, 2, 1, 2, "-mass", RHO_OS, *extra)

    return _run(2, 3, build, load)


def run():
    out = {
        "beam3d_lumped": _beam3d(False),
        "beam3d_consistent": _beam3d(True),
        "beam3d_consistent_fz": _beam3d(True, load=(0.0, 0.0, 1.0, 0.0, 0.0, 0.0)),
        "beam3d_consistent_inclined": _beam3d(True, j2=(3.0, 4.0, 5.0), vecxz=(1.0, 2.0, 3.0)),
        "disp_beam2d_lumped": _fiber2d("dispBeamColumn", False, "Legendre"),
        "disp_beam2d_consistent": _fiber2d("dispBeamColumn", True, "Legendre"),
        "force_beam2d_lumped": _fiber2d("forceBeamColumn", False, "Lobatto"),
    }
    from openseespy.opensees import wipe  # noqa: PLC0415

    wipe()
    return out
