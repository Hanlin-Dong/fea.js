# SPDX-License-Identifier: MIT OR Apache-2.0
"""M7-11 · TwoNodeLink 两节点连接单元（2D / 3D，按局部方向配单轴材料）黑盒参考协议。

Oracle: OpenSeesPy 3.8.0（dev-only；不随包发布）。OpenSees `twoNodeLink` 语法：
`element twoNodeLink tag iNode jNode -mat matTags... -dir dirs... <-orient x1 x2 x3 y1 y2 y3>
<-shearDist sDratios...>`；2D 的 orient 仅用 x（y 由 x 逆时针转 90°）；3D `-orient` 给 x 与 y
（y 对 x 正交化后归一）；未给 orient 且节点不重合时 local x = (p_j − p_i)/|p_j − p_i|。

语义映射：fea.js `TwoNodeLink` 是零长度弹簧（不引入刚体臂/长度修正），等价于 OpenSees
`twoNodeLink -shearDist 1.0`（2D）/ `-shearDist 1.0 1.0`（3D）；与 OpenSees 默认
`shearDist = 0.5` 的转动-平动耦合不同。3D 的 `vecxz` 是 z 参考向量，OpenSees `-orient` 的
第二向量是 y 参考，映射 `y_ops = normalize(vecxz × x)`（与 fea.js 的
`z = normalize(vecxz − (vecxz·x)x)`、`y = z × x` 一致）。非重合节点协议显式给出
`-shearDist` 与上述 `-orient` 映射（见 `2d_ndf3_noncoincident` / `3d_6slot_noncoincident`）。

每个协议输出：输入（ndm/ndf/coords/orientation/vecxz/materials/load/increments）与
OpenSees 的 node 2 位移、eleForce（全局节点力 2×ndf）、basicDeformation/basicForce。
"""
TOLERANCE = {"rtol": 1e-10, "atol": 1e-12}


def _quad(ndm):
    if ndm == 2:
        return ops_model_dispatch()


def ops_model_dispatch():
    import openseespy.opensees as ops  # noqa: PLC0415

    return ops


def _make(ndm, ndf, coords, material_specs, dirs, orient6=None, shear_dist=None):
    ops = ops_model_dispatch()
    ops.wipe()
    ops.model("basic", "-ndm", ndm, "-ndf", ndf)
    ops.node(1, *coords[0])
    ops.node(2, *coords[1])
    # 按 (material tag, dir) 成对构造：槽位 k 对应 `dirs[k − 1]`；跳过 null 槽位时保持对齐
    assert len(material_specs) == len(dirs), "-mat 槽位数与 -dir 数不一致"
    mat_tags = []
    dir_tags = []
    for k, spec in enumerate(material_specs, 1):
        if spec is None:
            continue
        ops.uniaxialMaterial(spec["type"], k, *spec["args"])
        mat_tags.append(k)
        dir_tags.append(dirs[k - 1])
    assert len(mat_tags) == len(dir_tags)
    args = ["-mat", *mat_tags, "-dir", *dir_tags]
    if orient6 is not None:
        args += ["-orient", *orient6]
    if shear_dist is not None:
        args += ["-shearDist", *shear_dist]
    ops.element("twoNodeLink", 1, 1, 2, *args)


def _linear_case(name, ndm, ndf, coords, material_specs, dirs, orient6, orientation,
                 vecxz, load, fix2=None, shear_dist=None):
    ops = ops_model_dispatch()
    _make(ndm, ndf, coords, material_specs, dirs, orient6, shear_dist)
    ops.fix(1, *([1] * ndf))
    if fix2 is None:
        fix2 = [0] * ndf
    ops.fix(2, *fix2)
    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, *load)
    ops.system("FullGeneral")
    ops.numberer("Plain")
    ops.constraints("Transformation")
    ops.integrator("LoadControl", 1.0)
    ops.algorithm("Linear")
    ops.analysis("Static")
    rc = ops.analyze(1)
    assert rc == 0, f"{name}: analyze failed rc={rc}"
    out = {
        "name": name,
        "ndm": ndm,
        "ndf": ndf,
        "coords": [list(c) for c in coords],
        "orientation": orientation,
        "vecxz": vecxz,
        "materials": [None if m is None else {"type": m["type"], "params": m["params"]}
                      for m in material_specs],
        "load": list(load),
        "fix2": list(fix2),
        "disp": list(ops.nodeDisp(2)),
        "eleForce": list(ops.eleForce(1)),
        "basicDeformation": list(ops.eleResponse(1, "basicDeformation")),
        "basicForce": list(ops.eleResponse(1, "basicForce")),
    }
    if shear_dist is not None:
        out["shearDist"] = list(shear_dist)
        out["orient"] = list(orient6)
    ops.wipe()
    return out


def _steel_cycle():
    ops = ops_model_dispatch()
    ndm, ndf = 2, 2
    ops.wipe()
    ops.model("basic", "-ndm", ndm, "-ndf", ndf)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 0.0, 0.0)
    ops.uniaxialMaterial("Steel01", 1, 2.0, 100.0, 0.05)
    ops.element("twoNodeLink", 1, 1, 2, "-mat", 1, "-dir", 1,
                "-orient", 1.0, 0.0, 0.0, 0.0, 1.0, 0.0)
    ops.fix(1, 1, 1)
    ops.fix(2, 0, 1)  # uy fixed; ux free (controlled)
    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, 1.0, 0.0)  # reference load for DisplacementControl
    ops.system("BandGeneral")
    ops.numberer("Plain")
    ops.constraints("Transformation")
    ops.algorithm("Newton")
    ops.analysis("Static")
    increments = [0.01, 0.01, 0.01, -0.01, -0.02, -0.01,
                  0.01, 0.02, 0.03, -0.01, -0.03, 0.02]
    steps = []
    for du in increments:
        ops.integrator("DisplacementControl", 2, 1, du)
        rc = ops.analyze(1)
        assert rc == 0, f"Steel01 DC failed rc={rc}"
        steps.append({
            "u": list(ops.nodeDisp(2)),
            "eleForce": list(ops.eleForce(1)),
            "basicDeformation": list(ops.eleResponse(1, "basicDeformation")),
            "basicForce": list(ops.eleResponse(1, "basicForce")),
        })
    ops.wipe()
    return {
        "name": "2d_steel01_cycle",
        "ndm": ndm,
        "ndf": ndf,
        "coords": [[0.0, 0.0], [0.0, 0.0]],
        "orientation": [1.0, 0.0],
        "vecxz": None,
        "materials": [
            {"type": "Steel01", "params": {"Fy": 2.0, "E": 100.0, "b": 0.05}},
            None,
        ],
        "fix2": [0, 1],
        "increments": increments,
        "steps": steps,
    }


def run():
    elastic = lambda e: {"type": "Elastic", "args": (float(e),), "params": {"E": float(e)}}
    protocols = [
        _linear_case(
            "2d_elastic_2slot",
            2, 2, [(0.0, 0.0), (0.0, 0.0)],
            [elastic(100.0), elastic(200.0)], (1, 2),
            (0.6, 0.8, 0.0, -0.8, 0.6, 0.0), [0.6, 0.8], None,
            [1.0, 2.0],
        ),
        _linear_case(
            "2d_elastic_default_orient",
            2, 2, [(3.0, 4.0), (0.0, 0.0)],
            [elastic(100.0), elastic(200.0)], (1, 2),
            None, None, None,
            [1.0, 2.0],
        ),
        _linear_case(
            "2d_elastic_3slot",
            2, 3, [(0.0, 0.0), (0.0, 0.0)],
            [elastic(100.0), elastic(200.0), elastic(300.0)], (1, 2, 3),
            (0.6, 0.8, 0.0, -0.8, 0.6, 0.0), [0.6, 0.8], None,
            [1.0, 2.0, 0.5],
        ),
        _steel_cycle(),
        _linear_case(
            "3d_elastic_6slot",
            3, 6, [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)],
            [elastic(e) for e in (100, 200, 300, 400, 500, 600)],
            (1, 2, 3, 4, 5, 6),
            (1.0, 0.0, 0.0, 0.0, 1.0, 0.0), [1.0, 0.0, 0.0], [0.0, 0.0, 1.0],
            [1.0, 2.0, 3.0, 0.4, 0.5, 0.6],
        ),
        _linear_case(
            "3d_elastic_rotated",
            3, 6, [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)],
            [elastic(e) for e in (100, 200, 300, 400, 500, 600)],
            (1, 2, 3, 4, 5, 6),
            (0.0, 0.0, 1.0, 0.0, 1.0, 0.0), [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0],
            [1.0, 2.0, 3.0, 0.4, 0.5, 0.6],
        ),
        # 非重合节点 + 显式 -shearDist 1.0（2D ndf=3）/ -shearDist 1.0 1.0（3D ndf=6）：
        # fea.js 零长度弹簧语义（无刚体臂）；-orient 按 y_ops = normalize(vecxz × x) 映射
        _linear_case(
            "2d_ndf3_noncoincident",
            2, 3, [(0.0, 0.0), (1.0, 0.0)],
            [elastic(100.0), elastic(200.0), elastic(300.0)], (1, 2, 3),
            (0.6, 0.8, 0.0, -0.8, 0.6, 0.0), [0.6, 0.8], None,
            [1.0, 2.0, 0.5],
            shear_dist=(1.0,),
        ),
        _linear_case(
            "3d_6slot_noncoincident",
            3, 6, [(0.0, 0.0, 0.0), (0.0, 0.0, 2.0)],
            [elastic(e) for e in (100, 200, 300, 400, 500, 600)],
            (1, 2, 3, 4, 5, 6),
            (0.0, 0.0, 1.0, 0.0, 1.0, 0.0), [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0],
            [1.0, 2.0, 3.0, 0.4, 0.5, 0.6],
            shear_dist=(1.0, 1.0),
        ),
    ]
    return {"protocols": protocols}
