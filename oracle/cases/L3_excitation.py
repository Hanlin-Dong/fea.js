# SPDX-License-Identifier: MIT OR Apache-2.0
"""L3 · 地震动激励与时程序列 / loadConst / setTime（M3-03）— 对拍.

Oracle: OpenSeesPy (dev-only; never shipped).
Probe 结论（`probe_m3_03_*.py`，OpenSees 3.8.0.0）：
  - `timeSeries Path`: 线性插值；`t < startTime` → 0；`t ≥ t_last = startTime+(n−1)·dt` → 0（端点也是 0），
    `-useLast` 时端点及以后取 `values[n−1]`；乘 `-factor`。
  - `timeSeries Trig`: `tStart ≤ t ≤ tEnd` → `zeroShift + factor·sin(2π(t−tStart)/period + φ)`，
    `φ = shift − (period/2π)·arcsin(zeroShift/factor)`；窗口外 → 0。
  - `pattern UniformExcitation tag dir -accel tsTag`：等效力 `P_eff = −a_g(t)·M_node·r_dir`（节点质量，factor 1）。
    注意：OpenSees 3.8 对 **梁单元质量** 的 UniformExcitation 惯性力是 `−2·M_el·r`（探针实测，倍率 2），
    Truss 单元质量是 `−1·M_el·r`；fea.js 统一取物理一致的 `−(M_node+M_el)·r`，故 golden 的单元质量 case 用 Truss，
    梁 case 只用节点质量（两边一致）。
  - `loadConst('-time', t)`：把荷载冻结在**调用前**的荷载因子，`time` 设为 `t`（`loadConst()` 保持 `time` 不变）；
    之后时间推进但荷载不变。`setTime(t)` 只改 `time`（不改变已冻结荷载）。
Cases（transient：Newmark(0.5,0.25) Linear dt=0.05；static：LoadControl + Linear）：
  sdof_path          — SDOF Truss k=100（E=100,A=1）+ 节点质量 m=1；UniformExcitation dir 1（ux），
                       Path(dt=0.05, values=[0,1,2,1,0,−1], factor=2)；12 步；记录节点 2 `[ux,uy,vx,vy,ax,ay]`。
  sdof_trig          — 同上；Trig(tStart=0, tEnd=0.5, period=0.4, factor=2, shift=0.3, zeroShift=0.5)；12 步。
  beam_nodal_dir2    — 悬臂梁（A=1,E=100,I=0.01，无单元质量）；节点 2 质量 uy=0.1；UniformExcitation dir 2（uy），
                       Path(dt=0.05, values=[1]*50)；10 步；记录节点 2 `[ux,uy,rz, vx,vy,vrz, ax,ay,arz]`。
  truss_elem_dir1    — Truss A=2,E=100,`-rho 0.04`（OpenSees 单位长度质量 → m_os=0.04 ≡ fea.js A=2, rho=0.02 → m=0.04）；
                       UniformExcitation dir 1，Path(dt=0.05, values=[1]*50)；10 步；记录节点 2 6 元。
  static_loadconst   — SDOF 静力 Linear 序列 F=1、LoadControl 0.5：2 步 → loadConst('-time',0) → 2 步；
                       记 4 步的 `{t, f}`（f = 100·u）。
  static_settime     — 1 步 → setTime(2.0) → 1 步；记 `{t, f}`。
"""
TOLERANCE = {"rtol": 1e-9, "atol": 1e-12}

DT = 0.05
STEPS = 12
BEAM_STEPS = 10

CONST_VALS = [1.0] * 50
PATH_VALS = [0.0, 1.0, 2.0, 1.0, 0.0, -1.0]


def _new_sdof():
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 2, "-ndf", 2)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 1.0, 0.0)
    ops.fix(1, 1, 1)
    ops.fix(2, 0, 1)
    ops.uniaxialMaterial("Elastic", 1, 100.0)
    ops.element("Truss", 1, 1, 2, 1.0, 1)


def _transient_setup(dt):
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.system("BandGeneral")
    ops.numberer("Plain")
    ops.constraints("Plain")
    ops.test("NormDispIncr", 1e-12, 10)
    ops.algorithm("Linear")
    ops.integrator("Newmark", 0.5, 0.25)
    ops.analysis("Transient")


def _record(ndf, steps, dt):
    import openseespy.opensees as ops  # noqa: PLC0415

    out = {"dt": dt, "t": [], "r": []}
    for _ in range(steps):
        rc = ops.analyze(1, dt)
        assert rc == 0, f"analyze failed rc={rc}"
        out["t"].append(float(ops.getTime()))
        rec = []
        for d in range(1, ndf + 1):
            rec += [
                float(ops.nodeDisp(2, d)),
                float(ops.nodeVel(2, d)),
                float(ops.nodeAccel(2, d)),
            ]
        out["r"].append(rec)
    return out


def case_sdof_uniform(series):
    import openseespy.opensees as ops  # noqa: PLC0415

    _new_sdof()
    ops.mass(2, 1.0, 0.0)
    if series == "path":
        ops.timeSeries("Path", 1, "-dt", DT, "-values", *PATH_VALS, "-factor", 2.0)
    else:
        ops.timeSeries(
            "Trig",
            1,
            0.0,
            0.5,
            0.4,
            "-factor",
            2.0,
            "-shift",
            0.3,
            "-zeroShift",
            0.5,
        )
    ops.pattern("UniformExcitation", 1, 1, "-accel", 1)
    _transient_setup(DT)
    return _record(2, STEPS, DT)


def case_beam_nodal():
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 2, "-ndf", 3)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 1.0, 0.0)
    ops.fix(1, 1, 1, 1)
    ops.mass(2, 0.0, 0.1, 0.0)
    ops.geomTransf("Linear", 1)
    ops.element("elasticBeamColumn", 1, 1, 2, 1.0, 100.0, 0.01, 1)
    ops.timeSeries("Path", 1, "-dt", DT, "-values", *CONST_VALS)
    ops.pattern("UniformExcitation", 1, 2, "-accel", 1)
    _transient_setup(DT)
    return _record(3, BEAM_STEPS, DT)


def case_truss_elem():
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 2, "-ndf", 2)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 1.0, 0.0)
    ops.fix(1, 1, 1)
    ops.fix(2, 0, 1)
    ops.uniaxialMaterial("Elastic", 1, 100.0)
    ops.element("Truss", 1, 1, 2, 2.0, 1, "-rho", 0.04)
    ops.timeSeries("Path", 1, "-dt", DT, "-values", *CONST_VALS)
    ops.pattern("UniformExcitation", 1, 1, "-accel", 1)
    _transient_setup(DT)
    return _record(2, BEAM_STEPS, DT)


def _static_sdof():
    import openseespy.opensees as ops  # noqa: PLC0415

    _new_sdof()
    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, 1.0, 0.0)
    ops.system("BandGeneral")
    ops.numberer("Plain")
    ops.constraints("Plain")
    ops.test("NormDispIncr", 1e-12, 10)
    ops.algorithm("Linear")
    ops.integrator("LoadControl", 0.5)
    ops.analysis("Static")


def case_static_loadconst():
    import openseespy.opensees as ops  # noqa: PLC0415

    _static_sdof()
    ts, fs = [], []
    for _ in range(2):
        ops.analyze(1)
        ts.append(float(ops.getTime()))
        fs.append(float(100.0 * ops.nodeDisp(2, 1)))
    ops.loadConst("-time", 0.0)
    for _ in range(2):
        ops.analyze(1)
        ts.append(float(ops.getTime()))
        fs.append(float(100.0 * ops.nodeDisp(2, 1)))
    return {"t": ts, "f": fs}


def case_static_settime():
    import openseespy.opensees as ops  # noqa: PLC0415

    _static_sdof()
    ts, fs = [], []
    ops.analyze(1)
    ts.append(float(ops.getTime()))
    fs.append(float(100.0 * ops.nodeDisp(2, 1)))
    ops.setTime(2.0)
    ops.analyze(1)
    ts.append(float(ops.getTime()))
    fs.append(float(100.0 * ops.nodeDisp(2, 1)))
    return {"t": ts, "f": fs}


def run():
    out = {
        "sdof_path": case_sdof_uniform("path"),
        "sdof_trig": case_sdof_uniform("trig"),
        "beam_nodal_dir2": case_beam_nodal(),
        "truss_elem_dir1": case_truss_elem(),
        "static_loadconst": case_static_loadconst(),
        "static_settime": case_static_settime(),
    }
    from openseespy.opensees import wipe  # noqa: PLC0415

    wipe()
    return out
