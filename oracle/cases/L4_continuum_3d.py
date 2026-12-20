# SPDX-License-Identifier: MIT OR Apache-2.0
"""L4 · 3D 实体（M4-02）— Brick / SSPbrick / SSPquad + 3D eleLoad 对拍.

Oracle: OpenSeesPy 3.8.0.0 (dev-only; never shipped).

Probe 结论（本机 OpenSees 3.8 实测；见 `oracle/probes/probe_continuum_3d.py` 与
`docs/specs/M4-02-3d-solid-ssp.md` §4）：
  - `element('stdBrick', tag, *nodes8, matTag [, b1,b2,b3])`：8 节点三线性六面体，2×2×2 Gauss；
    `eleResponse('forces')` 返回 24 个；`eleResponse('stress')` / `'strain'` 在 OpenSees 3.8 返回空
    （未实现）→ Brick golden 不含 stress/strain（fea.js 的 stress()/strain() 由解析 patch test 与
    单元级测试锁定）。
  - `element('SSPbrick', tag, *nodes8, matTag [, b1,b2,b3])`：单点积分 + 增强假定应变稳定化；
    `eleResponse('stress')` / `'strain'` 各 6 个（单积分点），`'forces'` 24 个。
  - `element('SSPquad', tag, i,j,k,l, matTag, 'PlaneStress'|'PlaneStrain', thick [, b1,b2])`：
    4 节点单点积分 + 沙漏稳定化；`stress` / `strain` 各 3 个（单积分点），`forces` 8 个。
  - 节点顺序：quad CCW；brick 底面 1-2-3-4 从 +z 看 CCW，顶面 5-6-7-8 在 1-2-3-4 正上方。
  - 刚度对拍（探针 `oracle/probes/probe_continuum_3d.py`）：对单单元逐 dof 固定 + 单位荷载提取
    完整 K，与 fea.js 实现（Rust 单测）相对差 ≤ 1e-14（立方体/畸变体/矩形/畸变 quad 均验证）。
  - 体荷载：`stdBrick`/`SSPbrick` 构造参数 `b1,b2,b3`、`SSPquad` 构造参数 `b1,b2` 均有效；
    `SSPquad` 的节点体积权为 `t*(J0+J1*xi_i+J2*eta_i)`（OpenSees 约定，矩形上 = t*A/4），
    `SSPbrick` 为 `polyJac`（OpenSees `SSPbrick` 约定）；fea.js 的 `eleLoad bodyForce` 与之一致。
    体荷载计入 OpenSees 单元抗力（`forces = K u − P_elem`）而 fea.js 把 `eleLoad` 换算为 Plain 节点
    荷载（`force() = K u`）→ 体荷载 case 不比较 `forces`（同 M4-01 约定）。
  - 面荷载：OpenSees 3.8 没有 3D 面荷载命令行；golden 的 `surfaceLoad` case 选取**平行四边形面**
    （或 2D 直边），其等价节点力有闭式 `A/4 · t̄`（2D 边 `t·L/2·t̄`），由 oracle 直接作为节点荷载
    施加（与 fea.js 的 2×2 Gauss/闭式实现独立），因此面荷载 case 的 `u`/`reactions`/`forces`/
    `stress`/`strain` 对拍是「闭式等效节点力 + OpenSees 求解」的验证；独立性另由总力/总矩守恒与
    patch test（解析解 ≤1e-12）保证。

Cases（golden 自带节点/单元/约束/荷载元数据，测试可直接重建）：
  example8_1                 — Example 8.1 3D 砖悬臂：2×2×6 网格（63 节点 / 24 单元），
                               范围 [-1,1]×[-1,1]×[0,10]，E=100, nu=0.25；z=0 面节点 1..9 全固定；
                               节点 63 荷载 (0.1,0.1,0)（LinearSeries，5 步 LoadControl）；
                               Brick（stdBrick）→ 对拍 u / reactions / forces（24×24）。
  brick_body_distorted       — 单畸变 Brick（8 节点），E=2000, nu=0.3，底面 4 节点全固定，
                               bodyForce (1, −0.5, 0.25)。
  brick_face_load            — 畸变 Brick（顶面平行四边形，面积 2），E=1500, nu=0.25，
                               底面全固定，face 2 surfaceLoad (0.3, −0.4, 0.5)（A/4·t̄ 闭式等效）。
  sspbrick_cube_body         — 2×1×1 长方体 SSPbrick，E=1000, nu=0.3，底面全固定，
                               bodyForce (1, 2, −3) → 对拍 u / reactions / stress / strain（6）。
  sspbrick_distorted_face    — 畸变 SSPbrick（同 brick_face_load 几何），E=1800, nu=0.28，
                               底面全固定，face 2 surfaceLoad (−0.4, 0.3, 0.6) → 对拍 u / reactions /
                               stress / strain / forces。
  sspbrick_nodal_cube        — 单位立方体 SSPbrick，E=1000, nu=0.3，底面全固定，顶部 3 节点荷载 →
                               对拍 u / reactions / stress / strain / forces。
  sspquad_square_body        — 2×1 矩形 SSPquad，PlaneStress，E=1200, nu=0.25, t=1.5，
                               bodyForce (1, −2) → 对拍 u / reactions / stress / strain（3）。
  sspquad_distorted_face     — 畸变 SSPquad，PlaneStrain，E=2000, nu=0.2, t=1.2，
                               edge 2 surfaceLoad (0.8, −0.6)（t·L/2·t̄ 闭式等效）→ 对拍 u / reactions /
                               stress / strain / forces。
  sspquad_nodal_square       — 单位正方形 SSPquad，PlaneStress，E=1000, nu=0.3, t=1，
                               节点荷载 → 对拍 u / reactions / stress / strain / forces。
"""
TOLERANCE = {"rtol": 1e-9, "atol": 1e-12}

# 与 fea.js `hex8` 模块一致的 6 面局部节点索引（0-based）。
_FACE_NODES = [
    [0, 1, 2, 3],
    [4, 5, 6, 7],
    [0, 1, 5, 4],
    [1, 2, 6, 5],
    [2, 3, 7, 6],
    [3, 0, 4, 7],
]


def _distorted_hex():
    """顶面（面 2）为平行四边形（面积 2）的畸变六面体。"""
    return [
        [0.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [2.2, 1.0, 0.0],
        [0.2, 1.1, 0.0],
        [0.1, 0.2, 1.2],
        [2.1, 0.2, 1.2],
        [2.3, 1.2, 1.2],
        [0.3, 1.2, 1.2],
    ]


def _example8_1():
    nx, ny, nz = 2, 2, 6
    nodes = []
    for k in range(nz + 1):
        z = 10.0 * k / nz
        for j in range(ny + 1):
            y = -1.0 + 2.0 * j / ny
            for i in range(nx + 1):
                x = -1.0 + 2.0 * i / nx
                nodes.append([x, y, z])
    elems = []
    for k in range(nz):
        for j in range(ny):
            for i in range(nx):
                b = 1 + k * (nx + 1) * (ny + 1) + j * (nx + 1) + i
                elems.append([b, b + 1, b + 4, b + 3, b + 9, b + 10, b + 13, b + 12])
    fix = [[t, [0, 1, 2]] for t in range(1, 10)]
    last = len(nodes)
    assert last == 63 and len(elems) == 24
    return {
        "ndm": 3,
        "ndf": 3,
        "E": 100.0,
        "nu": 0.25,
        "element_type": "Brick",
        "nodes": nodes,
        "elements": elems,
        "fix": fix,
        "nodal_loads": [[last, 0.1, 0.1, 0.0]],
        "ele_loads": [],
        "include_forces": True,
        "series": "Linear",
        "steps": 5,
    }


def _brick_body_distorted():
    nodes = [
        [0.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [2.2, 1.0, 0.0],
        [0.1, 1.1, 0.0],
        [0.2, -0.1, 1.0],
        [2.1, 0.1, 1.2],
        [1.9, 1.2, 0.9],
        [0.0, 0.9, 1.1],
    ]
    fix = [[t, [0, 1, 2]] for t in range(1, 5)]
    return {
        "ndm": 3,
        "ndf": 3,
        "E": 2000.0,
        "nu": 0.3,
        "element_type": "Brick",
        "nodes": nodes,
        "elements": [[1, 2, 3, 4, 5, 6, 7, 8]],
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": [{"element": 1, "type": "bodyForce", "values": [1.0, -0.5, 0.25]}],
        "include_forces": False,
        "series": "Constant",
        "steps": 1,
    }


def _brick_face_load():
    nodes = _distorted_hex()
    fix = [[t, [0, 1, 2]] for t in range(1, 5)]
    return {
        "ndm": 3,
        "ndf": 3,
        "E": 1500.0,
        "nu": 0.25,
        "element_type": "Brick",
        "nodes": nodes,
        "elements": [[1, 2, 3, 4, 5, 6, 7, 8]],
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": [
            {"element": 1, "type": "surfaceLoad", "face": 2, "values": [0.3, -0.4, 0.5]}
        ],
        "include_forces": True,
        "series": "Constant",
        "steps": 1,
    }


def _sspbrick_cube_body():
    nodes = [
        [0.0, 0.0, 0.0],
        [2.0, 0.0, 0.0],
        [2.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [2.0, 0.0, 1.0],
        [2.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ]
    fix = [[t, [0, 1, 2]] for t in range(1, 5)]
    return {
        "ndm": 3,
        "ndf": 3,
        "E": 1000.0,
        "nu": 0.3,
        "element_type": "SSPbrick",
        "nodes": nodes,
        "elements": [[1, 2, 3, 4, 5, 6, 7, 8]],
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": [{"element": 1, "type": "bodyForce", "values": [1.0, 2.0, -3.0]}],
        "include_forces": False,
        "series": "Constant",
        "steps": 1,
    }


def _sspbrick_distorted_face():
    nodes = _distorted_hex()
    fix = [[t, [0, 1, 2]] for t in range(1, 5)]
    return {
        "ndm": 3,
        "ndf": 3,
        "E": 1800.0,
        "nu": 0.28,
        "element_type": "SSPbrick",
        "nodes": nodes,
        "elements": [[1, 2, 3, 4, 5, 6, 7, 8]],
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": [
            {"element": 1, "type": "surfaceLoad", "face": 2, "values": [-0.4, 0.3, 0.6]}
        ],
        "include_forces": True,
        "series": "Constant",
        "steps": 1,
    }


def _sspbrick_nodal_cube():
    nodes = [
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [1.0, 1.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
        [1.0, 0.0, 1.0],
        [1.0, 1.0, 1.0],
        [0.0, 1.0, 1.0],
    ]
    fix = [[t, [0, 1, 2]] for t in range(1, 5)]
    return {
        "ndm": 3,
        "ndf": 3,
        "E": 1000.0,
        "nu": 0.3,
        "element_type": "SSPbrick",
        "nodes": nodes,
        "elements": [[1, 2, 3, 4, 5, 6, 7, 8]],
        "fix": fix,
        "nodal_loads": [
            [5, 0.1, -0.05, 0.2],
            [6, 0.05, 0.06, -0.1],
            [7, -0.08, 0.12, 0.15],
        ],
        "ele_loads": [],
        "include_forces": True,
        "series": "Constant",
        "steps": 1,
    }


def _sspquad_square_body():
    nodes = [[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]]
    fix = [[1, [0, 1]], [2, [1]], [4, [0]]]
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 1200.0,
        "nu": 0.25,
        "type": "PlaneStress",
        "thickness": 1.5,
        "element_type": "SSPquad",
        "nodes": nodes,
        "elements": [[1, 2, 3, 4]],
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": [{"element": 1, "type": "bodyForce", "values": [1.0, -2.0]}],
        "include_forces": False,
        "series": "Constant",
        "steps": 1,
    }


def _sspquad_distorted_face():
    nodes = [[0.0, 0.0], [2.0, 0.0], [1.5, 1.0], [0.2, 0.8]]
    fix = [[1, [0, 1]], [2, [1]], [4, [0]]]
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 2000.0,
        "nu": 0.2,
        "type": "PlaneStrain",
        "thickness": 1.2,
        "element_type": "SSPquad",
        "nodes": nodes,
        "elements": [[1, 2, 3, 4]],
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": [
            {"element": 1, "type": "surfaceLoad", "edge": 2, "values": [0.8, -0.6]}
        ],
        "include_forces": True,
        "series": "Constant",
        "steps": 1,
    }


def _sspquad_nodal_square():
    nodes = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
    fix = [[1, [0, 1]], [2, [1]], [4, [0]]]
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 1000.0,
        "nu": 0.3,
        "type": "PlaneStress",
        "thickness": 1.0,
        "element_type": "SSPquad",
        "nodes": nodes,
        "elements": [[1, 2, 3, 4]],
        "fix": fix,
        "nodal_loads": [[2, 0.2, 0.0], [3, 0.6, -0.3], [4, 0.0, 0.1]],
        "ele_loads": [],
        "include_forces": True,
        "series": "Constant",
        "steps": 1,
    }


def _surface_equiv_loads(spec):
    """面荷载 → 等价节点荷载（闭式：2D 直边 t·L/2·t̄；3D 平行四边形面 A/4·t̄）。"""
    nodes = spec["nodes"]
    elems = spec["elements"]
    extra = []
    for ld in spec["ele_loads"]:
        if ld["type"] != "surfaceLoad":
            continue
        el = elems[ld["element"] - 1]
        vals = ld["values"]
        if spec["element_type"] == "SSPquad":
            k = ld["edge"]
            a = el[k - 1]
            b = el[k % len(el)]
            xa, ya = nodes[a - 1]
            xb, yb = nodes[b - 1]
            length = ((xb - xa) ** 2 + (yb - ya) ** 2) ** 0.5
            factor = spec["thickness"] * length / 2.0
            for nt in (a, b):
                extra.append([nt] + [factor * v for v in vals])
        else:
            fk = ld["face"]
            face = [el[i] for i in _FACE_NODES[fk - 1]]
            p = [nodes[t - 1] for t in face]
            # 平行四边形校验：p2 - p1 == p3 - p0（0-based 面节点环序）
            d1 = [p[1][i] - p[0][i] for i in range(3)]
            d2 = [p[3][i] - p[0][i] for i in range(3)]
            d3 = [p[2][i] - p[3][i] for i in range(3)]
            assert all(abs(d1[i] - d3[i]) < 1e-9 for i in range(3)), (
                "3D surfaceLoad golden requires parallelogram face for closed-form equiv loads"
            )
            cx = d1[1] * d2[2] - d1[2] * d2[1]
            cy = d1[2] * d2[0] - d1[0] * d2[2]
            cz = d1[0] * d2[1] - d1[1] * d2[0]
            area = (cx * cx + cy * cy + cz * cz) ** 0.5
            factor = area / 4.0
            for nt in face:
                extra.append([nt] + [factor * v for v in vals])
    return extra


def _run_spec(spec):
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", spec["ndm"], "-ndf", spec["ndf"])
    ndm = spec["ndm"]
    ndf = spec["ndf"]
    for k, node in enumerate(spec["nodes"]):
        ops.node(k + 1, *[float(x) for x in node])
    for node_tag, dofs in spec["fix"]:
        flags = [1 if d in dofs else 0 for d in range(ndf)]
        ops.fix(int(node_tag), *flags)
    ops.nDMaterial("ElasticIsotropic", 1, spec["E"], spec["nu"])

    body_by_el = {}
    for ld in spec["ele_loads"]:
        if ld["type"] == "bodyForce":
            body_by_el[ld["element"]] = ld["values"]

    kind = spec["element_type"]
    for k, el in enumerate(spec["elements"]):
        tag = k + 1
        b = body_by_el.get(tag, [0.0] * ndm)
        nodes = [int(n) for n in el]
        if kind == "Brick":
            ops.element("stdBrick", tag, *nodes, 1, float(b[0]), float(b[1]), float(b[2]))
        elif kind == "SSPbrick":
            ops.element("SSPbrick", tag, *nodes, 1, float(b[0]), float(b[1]), float(b[2]))
        elif kind == "SSPquad":
            ops.element(
                "SSPquad",
                tag,
                *nodes,
                1,
                spec["type"],
                float(spec["thickness"]),
                float(b[0]),
                float(b[1]),
            )
        else:
            raise ValueError(f"unknown element_type {kind}")

    nodal = list(spec["nodal_loads"])
    nodal += _surface_equiv_loads(spec)
    if nodal:
        series_kind = spec.get("series", "Constant")
        ops.timeSeries(series_kind, 1)
        ops.pattern("Plain", 1, 1)
        for row in nodal:
            node_tag = int(row[0])
            vals = [float(x) for x in row[1:]]
            assert len(vals) == ndf, "nodal load values length must equal ndf"
            ops.load(node_tag, *vals)

    ops.system("FullGeneral")
    ops.numberer("Plain")
    ops.constraints("Plain")
    ops.test("NormDispIncr", 1e-12, 20)
    ops.algorithm("Linear")
    ops.integrator("LoadControl", 1.0)
    ops.analysis("Static")
    steps = int(spec.get("steps", 1))
    for step in range(steps):
        rc = ops.analyze(1)
        assert rc == 0, f"analyze failed at step {step} rc={rc}"
    ops.reactions()

    u = []
    reactions = []
    for k in range(len(spec["nodes"])):
        d = ops.nodeDisp(k + 1)
        u.append([float(d[dof]) for dof in range(ndf)])
        r = ops.nodeReaction(k + 1)
        reactions.append([float(r[dof]) for dof in range(ndf)])

    stress = []
    strain = []
    forces = []
    want_forces = spec.get("include_forces", False)
    for k in range(len(spec["elements"])):
        tag = k + 1
        s = [float(v) for v in ops.eleResponse(tag, "stress")]
        e = [float(v) for v in ops.eleResponse(tag, "strain")]
        stress.append(s)
        strain.append(e)
        if want_forces:
            f = [float(v) for v in ops.eleResponse(tag, "forces")]
            forces.append(f)

    out = {
        "ndm": ndm,
        "ndf": ndf,
        "E": spec["E"],
        "nu": spec["nu"],
        "element_type": kind,
        "nodes": spec["nodes"],
        "elements": spec["elements"],
        "fix": spec["fix"],
        "nodal_loads": spec["nodal_loads"],
        "ele_loads": spec["ele_loads"],
        "series": spec.get("series", "Constant"),
        "steps": steps,
        "u": u,
        "reactions": reactions,
    }
    if kind == "SSPquad":
        out["type"] = spec["type"]
        out["thickness"] = spec["thickness"]
    # 仅在 OpenSees 返回非空时写入（stdBrick 的 stress/strain 在 3.8 未实现）
    if all(len(s) > 0 for s in stress):
        out["stress"] = stress
    if all(len(e) > 0 for e in strain):
        out["strain"] = strain
    if want_forces:
        out["forces"] = forces
    return out


def run():
    specs = {
        "example8_1": _example8_1(),
        "brick_body_distorted": _brick_body_distorted(),
        "brick_face_load": _brick_face_load(),
        "sspbrick_cube_body": _sspbrick_cube_body(),
        "sspbrick_distorted_face": _sspbrick_distorted_face(),
        "sspbrick_nodal_cube": _sspbrick_nodal_cube(),
        "sspquad_square_body": _sspquad_square_body(),
        "sspquad_distorted_face": _sspquad_distorted_face(),
        "sspquad_nodal_square": _sspquad_nodal_square(),
    }
    out = {}
    for name, spec in specs.items():
        out[name] = _run_spec(spec)
    from openseespy.opensees import wipe  # noqa: PLC0415

    wipe()
    return out
