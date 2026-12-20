# SPDX-License-Identifier: MIT OR Apache-2.0
"""L4 · 壳（M4-03）— ElasticMembranePlateSection + ShellMITC4 + rigidDiaphragm 对拍.

Oracle: OpenSeesPy 3.8.0.0 (dev-only; never shipped).

探针结论（OpenSees 3.8 实测；见 oracle/probes/probe_shell_mitc4.py 与
docs/specs/M4-03-shell-mitc4-rigid-diaphragm.md §4/§6）：
  - ShellMITC4 单元刚度逐列提取（单元素逐 dof 固定 + 单位荷载，u_j=1/K_jj，
    固定 dof 反力 K_ij·u_j）与 fea.js 公式一致（对称；6 刚体模态零能）；
    单位正方形（E=1000, nu=0.3, h=0.1）K00=52.65567765567765、K55=4.273504273504273
    （钻转 = G·h·A/9）；矩形 / 倾斜 / 竖直 / 畸变 / 翘曲几何均逐元对拍 ≤1e-10。
  - eleResponse('stress'|'strain') 对 ShellMITC4 返回空（OpenSees 3.8 未实现）
    → golden 不含 stress/strain；fea.js 的 stress()/strain() 按自有定义由 Rust/JS 单测锁定。
  - eleResponse('forces') 返回 24 个（全局节点力）。
  - 3D 壳无体荷载/面荷载构造参数；golden 中 bodyForce/surfaceLoad 由闭式等价节点力
    （矩形/平行四边形：h·A/4·b 与 A/4·t̄ 分给每节点）在 OpenSees 侧施加；fea.js 侧走
    eleLoad 换算，两者在纯节点/等价节点荷载下 forces = K u 可对拍。
  - rigidDiaphragm(perpDirn, master, *slaves)：dir 1=x(yz 平面)、2=y(xz 平面)、
    3=z(xy 平面)；需 Transformation 约束处理器；从节点约束反力在 nodeReaction 中非零。

Cases（ndm=3, ndf=6；每 case 自带 nodes/elements/fix/nodal_loads/ele_loads/diaphragms/
series/steps 元数据，可由测试重建）：
  example7_1                  — Example 7.1（block2D 8×2 曲面壳屋顶，27 节点/16 单元，
                                E=3000, nu=0.25, h=1.175；z=0/40 边 {1,1,1,0,1,1}；节点 5/14/23
                                荷载 fy=-0.25/-0.5/-0.25；LinearSeries 5 步）
  shell_plate_bending         — 2×1 网格 [0,2]×[0,1] 悬臂板，左边界固支，端部 z 向节点荷载
  shell_membrane_patch        — 2×2 网格 [0,2]×[0,1] 平面膜拉伸 patch（右边界一致节点力 σ0=5），
                                均匀单轴应力/线性位移场精确
  shell_inclined_or_vertical  — 竖直 2×2 壳墙（xz 平面），底边固定，顶部面内+面外节点荷载
  shell_surface_or_body_load  — 单位正方形单壳，左边固支，bodyForce (0,0,-1) + 整面
                                surfaceLoad (1,0,0)
  shell_wall_diaphragm        — 竖直 2×2 壳剪力墙 + rigidDiaphragm(dir=2, master=8,
                                nodes=[7,9])，顶部节点 9 面内荷载 + 节点 7 面外荷载
  shell_distorted             — 单畸变四边形（平面）节点荷载（6 分量）
  shell_warped                — 单翘曲四边形（非平面投影）节点荷载（6 分量）
"""
TOLERANCE = {"rtol": 1e-9, "atol": 1e-12}


def _example7_1():
    # Example 7.1 block2D 8×2 网格（27 节点 / 16 单元；控制点 1..4 + 边中点 5,7,9）
    nodes = [
        [-20.0, 0.0, 0.0],
        [-15.625, 4.375, 5.0],
        [-12.5, 7.5, 10.0],
        [-10.625, 9.375, 15.0],
        [-10.0, 10.0, 20.0],
        [-10.625, 9.375, 25.0],
        [-12.5, 7.5, 30.0],
        [-15.625, 4.375, 35.0],
        [-20.0, 0.0, 40.0],
        [0.0, 0.0, 0.0],
        [0.0, 4.375, 5.0],
        [0.0, 7.5, 10.0],
        [0.0, 9.375, 15.0],
        [0.0, 10.0, 20.0],
        [0.0, 9.375, 25.0],
        [0.0, 7.5, 30.0],
        [0.0, 4.375, 35.0],
        [0.0, 0.0, 40.0],
        [20.0, 0.0, 0.0],
        [15.625, 4.375, 5.0],
        [12.5, 7.5, 10.0],
        [10.625, 9.375, 15.0],
        [10.0, 10.0, 20.0],
        [10.625, 9.375, 25.0],
        [12.5, 7.5, 30.0],
        [15.625, 4.375, 35.0],
        [20.0, 0.0, 40.0],
    ]
    elements = [[1, 2, 11, 10], [2, 3, 12, 11], [3, 4, 13, 12], [4, 5, 14, 13],
                [5, 6, 15, 14], [6, 7, 16, 15], [7, 8, 17, 16], [8, 9, 18, 17],
                [10, 11, 20, 19], [11, 12, 21, 20], [12, 13, 22, 21],
                [13, 14, 23, 22], [14, 15, 24, 23], [15, 16, 25, 24],
                [16, 17, 26, 25], [17, 18, 27, 26]]
    fix = []
    for tag, coord in enumerate(nodes, 1):
        if abs(coord[2]) < 1e-9 or abs(coord[2] - 40.0) < 1e-9:
            fix.append([tag, [0, 1, 2, 4, 5]])
    nodal_loads = [
        [5, 0.0, -0.25, 0.0, 0.0, 0.0, 0.0],
        [14, 0.0, -0.5, 0.0, 0.0, 0.0, 0.0],
        [23, 0.0, -0.25, 0.0, 0.0, 0.0, 0.0],
    ]
    return {
        "ndm": 3, "ndf": 6,
        "E": 3000.0, "nu": 0.25, "h": 1.175,
        "element_type": "ShellMITC4",
        "nodes": nodes, "elements": elements, "fix": fix,
        "nodal_loads": nodal_loads, "ele_loads": [], "diaphragms": [],
        "series": "Linear", "steps": 5,
    }


def _shell_plate_bending():
    nodes = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [2.0, 0.0, 0.0],
             [0.0, 1.0, 0.0], [1.0, 1.0, 0.0], [2.0, 1.0, 0.0]]
    elements = [[1, 2, 5, 4], [2, 3, 6, 5]]
    fix = [[1, [0, 1, 2, 3, 4, 5]], [4, [0, 1, 2, 3, 4, 5]]]
    nodal_loads = [
        [3, 0.0, 0.0, -0.5, 0.0, 0.0, 0.0],
        [6, 0.0, 0.0, -0.5, 0.0, 0.0, 0.0],
    ]
    return {
        "ndm": 3, "ndf": 6,
        "E": 1000.0, "nu": 0.3, "h": 0.1,
        "element_type": "ShellMITC4",
        "nodes": nodes, "elements": elements, "fix": fix,
        "nodal_loads": nodal_loads, "ele_loads": [], "diaphragms": [],
        "series": "Linear", "steps": 1,
    }


def _shell_membrane_patch():
    nodes = []
    for j in range(3):
        for i in range(3):
            nodes.append([float(i), 0.5 * j, 0.0])
    elements = []
    for j in range(2):
        for i in range(2):
            a = 1 + j * 3 + i
            elements.append([a, a + 1, a + 4, a + 3])
    fix = []
    for j in range(3):
        tag = 1 + j * 3
        fix.append([tag, [0]] if j > 0 else [tag, [0, 1]])
    # 右边界 x=2：3 节点一致节点力（σ0=5, h=0.1, 边高 1）→ fx = σ0*h*[1/4, 1/2, 1/4]
    nodal_loads = [
        [3, 0.125, 0.0, 0.0, 0.0, 0.0, 0.0],
        [6, 0.25, 0.0, 0.0, 0.0, 0.0, 0.0],
        [9, 0.125, 0.0, 0.0, 0.0, 0.0, 0.0],
    ]
    return {
        "ndm": 3, "ndf": 6,
        "E": 1000.0, "nu": 0.3, "h": 0.1,
        "element_type": "ShellMITC4",
        "nodes": nodes, "elements": elements, "fix": fix,
        "nodal_loads": nodal_loads, "ele_loads": [], "diaphragms": [],
        "series": "Constant", "steps": 1,
    }


def _shell_inclined_or_vertical():
    nodes = []
    for j in range(3):
        for i in range(3):
            nodes.append([float(i), 0.0, float(j)])
    elements = []
    for j in range(2):
        for i in range(2):
            a = 1 + j * 3 + i
            elements.append([a, a + 1, a + 4, a + 3])
    fix = [[1, [0, 1, 2, 3, 4, 5]], [2, [0, 1, 2, 3, 4, 5]], [3, [0, 1, 2, 3, 4, 5]]]
    nodal_loads = [
        [8, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [9, 0.0, -0.5, 0.0, 0.0, 0.0, 0.0],
    ]
    return {
        "ndm": 3, "ndf": 6,
        "E": 1500.0, "nu": 0.25, "h": 0.1,
        "element_type": "ShellMITC4",
        "nodes": nodes, "elements": elements, "fix": fix,
        "nodal_loads": nodal_loads, "ele_loads": [], "diaphragms": [],
        "series": "Linear", "steps": 1,
    }


def _shell_surface_or_body_load():
    nodes = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]]
    elements = [[1, 2, 3, 4]]
    fix = [[1, [0, 1, 2, 3, 4, 5]], [4, [0, 1, 2, 3, 4, 5]]]
    ele_loads = [
        {"element": 1, "type": "bodyForce", "values": [0.0, 0.0, -1.0]},
        {"element": 1, "type": "surfaceLoad", "face": 1, "values": [1.0, 0.0, 0.0]},
    ]
    return {
        "ndm": 3, "ndf": 6,
        "E": 1000.0, "nu": 0.3, "h": 0.2,
        "element_type": "ShellMITC4",
        "nodes": nodes, "elements": elements, "fix": fix,
        "nodal_loads": [], "ele_loads": ele_loads, "diaphragms": [],
        "series": "Linear", "steps": 1,
    }


def _shell_wall_diaphragm():
    nodes = []
    for j in range(3):
        for i in range(3):
            nodes.append([float(i), 0.0, float(j)])
    elements = []
    for j in range(2):
        for i in range(2):
            a = 1 + j * 3 + i
            elements.append([a, a + 1, a + 4, a + 3])
    fix = [[1, [0, 1, 2, 3, 4, 5]], [2, [0, 1, 2, 3, 4, 5]], [3, [0, 1, 2, 3, 4, 5]]]
    nodal_loads = [
        [9, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        [7, 0.0, -0.3, 0.0, 0.0, 0.0, 0.0],
    ]
    diaphragms = [{"direction": 2, "master": 8, "nodes": [7, 9]}]
    return {
        "ndm": 3, "ndf": 6,
        "E": 2000.0, "nu": 0.25, "h": 0.1,
        "element_type": "ShellMITC4",
        "nodes": nodes, "elements": elements, "fix": fix,
        "nodal_loads": nodal_loads, "ele_loads": [], "diaphragms": diaphragms,
        "series": "Constant", "steps": 1,
    }


def _shell_distorted():
    nodes = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [1.5, 1.0, 0.0], [0.2, 0.8, 0.0]]
    elements = [[1, 2, 3, 4]]
    fix = [[1, [0, 1, 2, 3, 4, 5]]]
    nodal_loads = [
        [2, -0.1, 0.15, 0.2, -0.03, 0.04, -0.06],
        [3, 0.3, -0.2, 0.5, 0.05, -0.08, 0.12],
        [4, 0.05, -0.07, 0.1, 0.02, -0.01, 0.03],
    ]
    return {
        "ndm": 3, "ndf": 6,
        "E": 1200.0, "nu": 0.3, "h": 0.15,
        "element_type": "ShellMITC4",
        "nodes": nodes, "elements": elements, "fix": fix,
        "nodal_loads": nodal_loads, "ele_loads": [], "diaphragms": [],
        "series": "Constant", "steps": 1,
    }


def _shell_warped():
    nodes = [[0.0, 0.0, 0.0], [2.0, 0.0, 0.15], [1.5, 1.0, 0.1], [0.2, 0.8, -0.12]]
    elements = [[1, 2, 3, 4]]
    fix = [[1, [0, 1, 2, 3, 4, 5]]]
    nodal_loads = [
        [2, -0.05, 0.12, 0.15, -0.02, 0.03, -0.04],
        [3, 0.2, -0.1, 0.4, 0.04, -0.06, 0.09],
    ]
    return {
        "ndm": 3, "ndf": 6,
        "E": 1000.0, "nu": 0.28, "h": 0.12,
        "element_type": "ShellMITC4",
        "nodes": nodes, "elements": elements, "fix": fix,
        "nodal_loads": nodal_loads, "ele_loads": [], "diaphragms": [],
        "series": "Linear", "steps": 1,
    }


def _shell_equiv_nodal_loads(spec):
    """把壳 eleLoad 换算为闭式等价节点力（仅用于矩形/平行四边形；OpenSees 侧无 3D 壳 eleLoad）。"""
    nodes = spec["nodes"]
    extra = []
    for ld in spec["ele_loads"]:
        el = spec["elements"][ld["element"] - 1]
        p = [nodes[t - 1] for t in el]
        d13 = [p[2][k] - p[0][k] for k in range(3)]
        d24 = [p[3][k] - p[1][k] for k in range(3)]
        cross = [d13[1] * d24[2] - d13[2] * d24[1],
                 d13[2] * d24[0] - d13[0] * d24[2],
                 d13[0] * d24[1] - d13[1] * d24[0]]
        area = 0.5 * (cross[0] ** 2 + cross[1] ** 2 + cross[2] ** 2) ** 0.5
        if ld["type"] == "bodyForce":
            factor = spec["h"] * area / 4.0
        else:
            factor = area / 4.0
        vals = ld["values"]
        for tag in el:
            extra.append([tag] + [factor * vals[k] for k in range(3)] + [0.0, 0.0, 0.0])
    return extra


def _run_spec(spec):
    import openseespy.opensees as ops  # noqa: PLC0415

    ops.wipe()
    ops.model("BasicBuilder", "-ndm", spec["ndm"], "-ndf", spec["ndf"])
    for k, c in enumerate(spec["nodes"]):
        ops.node(k + 1, float(c[0]), float(c[1]), float(c[2]))
    ops.section("ElasticMembranePlateSection", 1, spec["E"], spec["nu"], spec["h"])
    for k, el in enumerate(spec["elements"]):
        ops.element("ShellMITC4", k + 1, int(el[0]), int(el[1]), int(el[2]), int(el[3]), 1)
    for fix in spec["fix"]:
        tag, dofs = fix[0], fix[1]
        flags = [1 if d in dofs else 0 for d in range(spec["ndf"])]
        ops.fix(int(tag), *flags)
    for dia in spec["diaphragms"]:
        ops.rigidDiaphragm(int(dia["direction"]), int(dia["master"]), *[int(x) for x in dia["nodes"]])

    series = spec["series"]
    if series == "Linear":
        ops.timeSeries("Linear", 1)
    else:
        ops.timeSeries("Constant", 1)
    ops.pattern("Plain", 1, 1)
    nodal = list(spec["nodal_loads"])
    nodal += _shell_equiv_nodal_loads(spec)
    for row in nodal:
        tag = int(row[0])
        vals = [float(x) for x in row[1:]]
        ops.load(tag, *vals)

    ops.system("FullGeneral")
    ops.numberer("Plain")
    ops.constraints("Transformation" if spec["diaphragms"] else "Plain")
    ops.test("NormDispIncr", 1e-13, 20)
    ops.algorithm("Linear")
    ops.integrator("LoadControl", 1.0)
    ops.analysis("Static")
    for _ in range(spec["steps"]):
        rc = ops.analyze(1)
        assert rc == 0, f"analyze failed rc={rc}"
    ops.reactions()

    u = []
    reactions = []
    for k in range(len(spec["nodes"])):
        d = ops.nodeDisp(k + 1)
        u.append([float(x) for x in d])
        r = ops.nodeReaction(k + 1)
        reactions.append([float(x) for x in r])
    forces = []
    for k in range(len(spec["elements"])):
        forces.append([float(x) for x in ops.eleResponse(k + 1, "forces")])

    out = {
        "ndm": spec["ndm"],
        "ndf": spec["ndf"],
        "E": spec["E"],
        "nu": spec["nu"],
        "h": spec["h"],
        "element_type": spec["element_type"],
        "nodes": spec["nodes"],
        "elements": spec["elements"],
        "fix": spec["fix"],
        "nodal_loads": spec["nodal_loads"],
        "ele_loads": spec["ele_loads"],
        "diaphragms": spec["diaphragms"],
        "series": spec["series"],
        "steps": spec["steps"],
        "u": u,
        "reactions": reactions,
        "forces": forces,
    }
    return out


def run():
    specs = {
        "example7_1": _example7_1(),
        "shell_plate_bending": _shell_plate_bending(),
        "shell_membrane_patch": _shell_membrane_patch(),
        "shell_inclined_or_vertical": _shell_inclined_or_vertical(),
        "shell_surface_or_body_load": _shell_surface_or_body_load(),
        "shell_wall_diaphragm": _shell_wall_diaphragm(),
        "shell_distorted": _shell_distorted(),
        "shell_warped": _shell_warped(),
    }
    out = {}
    for name, spec in specs.items():
        out[name] = _run_spec(spec)
    from openseespy.opensees import wipe  # noqa: PLC0415

    wipe()
    return out
