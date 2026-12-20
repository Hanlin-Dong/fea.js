# SPDX-License-Identifier: MIT OR Apache-2.0
"""L4 · 2D 连续体（M4-01）— ElasticIsotropic + FourNodeQuad / Tri31 + 2D eleLoad 对拍.

Oracle: OpenSeesPy 3.8.0.0 (dev-only; never shipped).

Probe 结论（本机 OpenSees 3.8 实测；见 scratch/probe_m4_01*.py 与
`docs/specs/M4-01-ndmaterial-2d-continuum.md` §4）：
  - `element('quad', tag, i, j, k, l, thickness, 'PlaneStress'|'PlaneStrain', matTag,
    <pressure, rho, b1, b2>)`：2×2 Gauss；`eleResponse('stress')` / `'strain'` 返回 12 个数
    （GP 顺序 (−,−), (+,−), (+,+), (−,+)；每点 `[σ11, σ22, τ12]` / `[ε11, ε22, γ12]`，工程剪应变）。
    节点 CCW（逆时针；顺时针 → 非正 Jacobian，OpenSees 给出发散结果，fea.js 直接 `badArgs`）。
  - `element('tri31', tag, i, j, k, thickness, type, matTag, <pressure, rho, b1, b2>)`：
    3 节点常应变三角形；`stress` 返回 3 个分量 `[σ11, σ22, τ12]`；`strain` 在 OpenSees 3.8 返回
    空列表（fea.js 的 `strain()` 仍实现并由单元级/解析测试锁定，不与此处对拍）；`forces` 6 个。
  - body force：`quad`/`tri31` 构造参数 `b1, b2` 有效（opensees 的 `eleLoad -bodyForce` 命令行
    对 quad 实测无效，不用它）。OpenSees 把单元荷载计入单元抗力（`eleResponse('forces')` 会
    减去等价节点荷载），而 fea.js 把 `eleLoad` 换算为 Plain 模式的等价节点荷载；因此 bodyForce /
    surfaceLoad 的 golden 只对比位移、反力、应力、应变（不对比 `forces`）。
  - surfaceLoad：OpenSees `quad` 的构造参数 `pressure` 是「四条边同时施加、且不乘厚度」的
    均布压力（与 fea.js 的逐边表面荷载语义不同），故 golden 用**等价节点荷载**在 OpenSees 中施加
    （公式：`t·(L/2)·t̄` 分给边两端节点；与 fea.js `surfaceLoad` 的等价节点荷载独立计算）。
  - OpenSees `quad` 的 `pressure` 偏心率：本次未实现构造参数 `pressure`（fea.js 用 `eleLoad`
    surfaceLoad 表达面力/边力）。

Cases（全部 ndm=2, ndf=2；golden 自带节点/单元/约束/荷载元数据，可直接由测试重建）：
  example6_1                 — Example 6.1 2D 实体简支梁：40×10，8×2 四边形，PlaneStrain，
                               E=1000, nu=0.25；节点 1 固定、节点 9 竖向约束；节点 5（底中）
                               与节点 23（顶中）各 fy=−1；单静力步。
  quad_body_plane_stress     — 2×2 四边形 [0,2]×[0,1]，PlaneStress，E=1500, nu=0.25, t=1.5，
                               每单元 bodyForce (1, −0.5)。
  quad_body_distorted        — 单畸变四边形 [(0,0),(2,0),(1.5,1),(0.2,0.8)]，PlaneStress，
                               E=1000, nu=0.3, t=1.0，bodyForce (1, 0.5)。
  quad_edge_load             — 同上畸变四边形，t=1.2，edge 2（节点 2→3）surfaceLoad [1, −0.5]。
  quad_edge_load_wrap        — 单位正方形，t=2，edge 4（节点 4→1，环绕）surfaceLoad [0.3, −0.8]。
  quad_nodal_distorted       — 畸变四边形，节点荷载（纯节点荷载 → 对比 forces = K_e d）。
  tri31_body_plane_stress    — 2×2 网格切 8 个三角形，PlaneStress，E=1000, nu=0.3, t=2，
                               每单元 bodyForce (0.5, −1.0)。
  tri31_nodal_plane_strain   — 单格切 2 个三角形 [0,2]×[0,1]，PlaneStrain，E=2000, nu=0.2,
                               t=0.5，节点荷载（对比 forces）。
  tri31_edge_load            — 单三角形 [(0,0),(2,0),(0,1)]，PlaneStress，t=1.5，
                               edge 2 与 edge 3 的 surfaceLoad（对比 forces）。
"""
TOLERANCE = {"rtol": 1e-9, "atol": 1e-12}


def _quad_grid_2x2():
    # 3×3 nodes over [0,2]×[0,1]; tag = 1 + j*3 + i
    nodes = []
    for j in range(3):
        for i in range(3):
            nodes.append([float(i), 0.5 * j])
    elems = []
    for j in range(2):
        for i in range(2):
            a = 1 + j * 3 + i
            elems.append([a, a + 1, a + 4, a + 3])
    fix = [[1, [0, 1]], [4, [0]], [7, [0]]]
    return nodes, elems, fix


def _tri_grid_2x2():
    nodes, quads, fix = _quad_grid_2x2()
    tris = []
    for q in quads:
        a, b, c, d = q
        tris.append([a, b, c])
        tris.append([a, c, d])
    return nodes, tris, fix


def _example6_1():
    nx, ny = 8, 2
    L, H = 40.0, 10.0
    nodes = []
    for j in range(ny + 1):
        for i in range(nx + 1):
            nodes.append([L * i / nx, H * j / ny])
    elems = []
    for j in range(ny):
        for i in range(nx):
            a = 1 + j * (nx + 1) + i
            elems.append([a, a + 1, a + 1 + (nx + 1), a + (nx + 1)])
    bn = nx + 1  # node 9 (bottom right)
    l1 = nx // 2 + 1  # node 5 (bottom center)
    l2 = l1 + ny * (nx + 1)  # node 23 (top center)
    fix = [[1, [0, 1]], [bn, [1]]]
    nodal_loads = [[l1, 0.0, -1.0], [l2, 0.0, -1.0]]
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 1000.0,
        "nu": 0.25,
        "type": "PlaneStrain",
        "thickness": 1.0,
        "element_type": "FourNodeQuad",
        "nodes": nodes,
        "elements": elems,
        "fix": fix,
        "nodal_loads": nodal_loads,
        "ele_loads": [],
    }


def _case_quad_body_plane_stress():
    nodes, elems, fix = _quad_grid_2x2()
    ele_loads = [{"element": k + 1, "type": "bodyForce", "values": [1.0, -0.5]} for k in range(len(elems))]
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 1500.0,
        "nu": 0.25,
        "type": "PlaneStress",
        "thickness": 1.5,
        "element_type": "FourNodeQuad",
        "nodes": nodes,
        "elements": elems,
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": ele_loads,
    }


def _irregular_quad():
    nodes = [[0.0, 0.0], [2.0, 0.0], [1.5, 1.0], [0.2, 0.8]]
    elems = [[1, 2, 3, 4]]
    fix = [[1, [0, 1]], [2, [1]], [4, [0]]]
    return nodes, elems, fix


def _case_quad_body_distorted():
    nodes, elems, fix = _irregular_quad()
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 1000.0,
        "nu": 0.3,
        "type": "PlaneStress",
        "thickness": 1.0,
        "element_type": "FourNodeQuad",
        "nodes": nodes,
        "elements": elems,
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": [{"element": 1, "type": "bodyForce", "values": [1.0, 0.5]}],
    }


def _case_quad_edge_load():
    nodes, elems, fix = _irregular_quad()
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 1000.0,
        "nu": 0.3,
        "type": "PlaneStress",
        "thickness": 1.2,
        "element_type": "FourNodeQuad",
        "nodes": nodes,
        "elements": elems,
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": [
            {"element": 1, "type": "surfaceLoad", "edge": 2, "values": [1.0, -0.5]}
        ],
    }


def _case_quad_edge_load_wrap():
    nodes = [[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]]
    elems = [[1, 2, 3, 4]]
    fix = [[1, [0, 1]], [2, [1]], [4, [0]]]
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 1000.0,
        "nu": 0.3,
        "type": "PlaneStress",
        "thickness": 2.0,
        "element_type": "FourNodeQuad",
        "nodes": nodes,
        "elements": elems,
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": [
            {"element": 1, "type": "surfaceLoad", "edge": 4, "values": [0.3, -0.8]}
        ],
    }


def _case_quad_nodal_distorted():
    nodes, elems, fix = _irregular_quad()
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 1000.0,
        "nu": 0.3,
        "type": "PlaneStress",
        "thickness": 1.5,
        "element_type": "FourNodeQuad",
        "nodes": nodes,
        "elements": elems,
        "fix": fix,
        "nodal_loads": [[2, 1.0, 0.25], [3, -0.4, -0.2], [4, 0.15, 0.3]],
        "ele_loads": [],
        "include_forces": True,
    }


def _case_tri31_body_plane_stress():
    nodes, tris, fix = _tri_grid_2x2()
    ele_loads = [{"element": k + 1, "type": "bodyForce", "values": [0.5, -1.0]} for k in range(len(tris))]
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 1000.0,
        "nu": 0.3,
        "type": "PlaneStress",
        "thickness": 2.0,
        "element_type": "Tri31",
        "nodes": nodes,
        "elements": tris,
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": ele_loads,
    }


def _case_tri31_nodal_plane_strain():
    nodes = [[0.0, 0.0], [2.0, 0.0], [2.0, 1.0], [0.0, 1.0]]
    tris = [[1, 2, 3], [1, 3, 4]]
    fix = [[1, [0, 1]], [2, [1]]]
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 2000.0,
        "nu": 0.2,
        "type": "PlaneStrain",
        "thickness": 0.5,
        "element_type": "Tri31",
        "nodes": nodes,
        "elements": tris,
        "fix": fix,
        "nodal_loads": [[2, 0.4, 0.0], [3, 1.0, -0.5], [4, -0.2, 0.3]],
        "ele_loads": [],
        "include_forces": True,
    }


def _case_tri31_edge_load():
    nodes = [[0.0, 0.0], [2.0, 0.0], [0.0, 1.0]]
    tris = [[1, 2, 3]]
    fix = [[1, [0, 1]], [2, [1]]]
    return {
        "ndm": 2,
        "ndf": 2,
        "E": 1000.0,
        "nu": 0.3,
        "type": "PlaneStress",
        "thickness": 1.5,
        "element_type": "Tri31",
        "nodes": nodes,
        "elements": tris,
        "fix": fix,
        "nodal_loads": [],
        "ele_loads": [
            {"element": 1, "type": "surfaceLoad", "edge": 2, "values": [-0.3, 0.4]},
            {"element": 1, "type": "surfaceLoad", "edge": 3, "values": [0.5, -0.25]},
        ],
        "include_forces": True,
    }


def _surface_equiv_loads(spec):
    """掩码：把 surfaceLoad 换算为等价节点荷载（OpenSees 侧无 eleLoad 命令行）。"""
    nodes = spec["nodes"]
    elems = spec["elements"]
    t = spec["thickness"]
    extra = []
    for ld in spec["ele_loads"]:
        if ld["type"] != "surfaceLoad":
            continue
        el = elems[ld["element"] - 1]
        edge = ld["edge"]
        a = el[edge - 1]
        b = el[edge % len(el)]
        xa, ya = nodes[a - 1]
        xb, yb = nodes[b - 1]
        length = ((xb - xa) ** 2 + (yb - ya) ** 2) ** 0.5
        factor = t * length / 2.0
        for node_tag in (a, b):
            extra.append((node_tag, factor * ld["values"][0], factor * ld["values"][1]))
    return extra


def _run_spec(spec):
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", spec["ndm"], "-ndf", spec["ndf"])
    for k, (x, y) in enumerate(spec["nodes"]):
        ops.node(k + 1, float(x), float(y))
    for node_tag, dofs in spec["fix"]:
        flags = [1 if d in dofs else 0 for d in range(spec["ndf"])]
        ops.fix(int(node_tag), *flags)
    ops.nDMaterial("ElasticIsotropic", 1, spec["E"], spec["nu"])

    # body force 按单元构造参数 b1,b2；其余荷载作为节点荷载
    body_by_el = {}
    for ld in spec["ele_loads"]:
        if ld["type"] == "bodyForce":
            body_by_el[ld["element"]] = ld["values"]
    for k, el in enumerate(spec["elements"]):
        tag = k + 1
        b = body_by_el.get(tag, [0.0, 0.0])
        args = [tag] + [int(n) for n in el] + [spec["thickness"], spec["type"], 1]
        args += [0.0, 0.0, float(b[0]), float(b[1])]  # pressure, rho, b1, b2
        kind = "quad" if spec["element_type"] == "FourNodeQuad" else "tri31"
        ops.element(kind, *args)

    nodal = list(spec["nodal_loads"])
    nodal += [list(x) for x in _surface_equiv_loads(spec)]
    if nodal:
        ops.timeSeries("Constant", 1)
        ops.pattern("Plain", 1, 1)
        for node_tag, fx, fy in nodal:
            ops.load(int(node_tag), float(fx), float(fy))

    ops.system("BandGeneral")
    ops.numberer("Plain")
    ops.constraints("Plain")
    ops.test("NormDispIncr", 1e-12, 20)
    ops.algorithm("Linear")
    ops.integrator("LoadControl", 1.0)
    ops.analysis("Static")
    rc = ops.analyze(1)
    assert rc == 0, f"analyze failed rc={rc}"
    ops.reactions()

    u = []
    reactions = []
    for k in range(len(spec["nodes"])):
        d = ops.nodeDisp(k + 1)
        u.append([float(d[0]), float(d[1])])
        r = ops.nodeReaction(k + 1)
        reactions.append([float(r[0]), float(r[1])])

    stress = []
    strain = []
    forces = []
    want_forces = spec.get("include_forces", False)
    for k in range(len(spec["elements"])):
        tag = k + 1
        s = [float(v) for v in ops.eleResponse(tag, "stress")]
        stress.append(s)
        if spec["element_type"] == "FourNodeQuad":
            e = [float(v) for v in ops.eleResponse(tag, "strain")]
            strain.append(e)
        if want_forces:
            f = [float(v) for v in ops.eleResponse(tag, "forces")]
            forces.append(f)

    out = {
        "ndm": spec["ndm"],
        "ndf": spec["ndf"],
        "E": spec["E"],
        "nu": spec["nu"],
        "type": spec["type"],
        "thickness": spec["thickness"],
        "element_type": spec["element_type"],
        "nodes": spec["nodes"],
        "elements": spec["elements"],
        "fix": spec["fix"],
        "nodal_loads": spec["nodal_loads"],
        "ele_loads": spec["ele_loads"],
        "u": u,
        "reactions": reactions,
        "stress": stress,
    }
    if spec["element_type"] == "FourNodeQuad":
        out["strain"] = strain
    if want_forces:
        out["forces"] = forces
    return out


def run():
    specs = {
        "example6_1": _example6_1(),
        "quad_body_plane_stress": _case_quad_body_plane_stress(),
        "quad_body_distorted": _case_quad_body_distorted(),
        "quad_edge_load": _case_quad_edge_load(),
        "quad_edge_load_wrap": _case_quad_edge_load_wrap(),
        "quad_nodal_distorted": _case_quad_nodal_distorted(),
        "tri31_body_plane_stress": _case_tri31_body_plane_stress(),
        "tri31_nodal_plane_strain": _case_tri31_nodal_plane_strain(),
        "tri31_edge_load": _case_tri31_edge_load(),
    }
    out = {}
    for name, spec in specs.items():
        out[name] = _run_spec(spec)
    from openseespy.opensees import wipe  # noqa: PLC0415

    wipe()
    return out
