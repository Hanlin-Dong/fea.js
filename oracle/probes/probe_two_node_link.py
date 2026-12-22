# SPDX-License-Identifier: MIT OR Apache-2.0
"""探针（dev-only）：OpenSees 3.8 `twoNodeLink` 黑盒行为 + golden 复现（M7-11 证据）。

用法：
    oracle/.venv/Scripts/python.exe oracle/probes/probe_two_node_link.py

实测结论（OpenSeesPy 3.8.0，2026-12-22）：
  1. 语法要求 `-mat matTags` 与 `-dir dirs` 显式给出（缺任一 → 参数不足/告警）；`-orient`
     需 6 个数 `<x1 x2 x3 y1 y2 y3>`（2D 只取 x；y 由 x 逆时针旋转 90°；3D 用 x 与 y，
     y 对 x 正交化并各自归一，`z = x × y`）。
  2. 零长度连接语义（fea.js 一致）：`d_k = t_k · (u_j − u_i)`（平动槽）/ `t_k · (θ_j − θ_i)`
     （3D 转动槽）/ `rz_j − rz_i`（2D 转动槽）；`q_k = σ_k(d_k)`；i 侧节点力 `−q_k t_k`、j 侧
     `+q_k t_k`（`eleForce` = `[−Σ q_k t_k; +Σ q_k t_k]`）。节点不重合时 OpenSees 默认
     `shearDist = 0.5` 有转动-平动刚体臂耦合；显式 `-shearDist 1.0`（2D）/ `-shearDist 1.0 1.0`
     （3D）退化为零长度弹簧，与 fea.js 等价（spec §7）。示例（2D ndf=3、节点 (0,0)-(1,0)、
     x=(1,0)、Elastic [100,200,300]、Fy=1）：默认 `bd=[0,0.005,0.001666666667]`，
     `-shearDist 1.0` `bd=[0,0.005,0]`；3D 同理默认 `bf=[0,1,0,0,0,0.5]`、
     `-shearDist 1.0 1.0` `bf=[0,1,0,0,0,0]`。
  3. 缺省方向：节点不重合时局部 x = `(p_j − p_i)/|p_j − p_i|`（2D/3D 相同）；节点重合且
     未给 `-orient` → x=0 → 刚度/力为 NaN（fea.js 回退 `[1,0]` / `[1,0,0]`，见 spec §6）。
     3D 缺省 y = normalize(globalY − (globalY·x)x)、z = x × y（fea.js 按 beam3d 的 `vecxz`
     缺省 `[0,0,1]` 取 z 投影，固定 x 时两者可能相差绕 x 的 90°；OpenSees `-orient` 第二向量
     是 y 参考，golden 映射 `y_ops = normalize(vecxz × x)`，显式给出即可复现）。
  4. `basicDeformation`/`basicForce` 在 `-dir` 列出的方向上返回（按 `-dir` 顺序）；fea.js 按槽位
     数组返回：空槽 `basicForce = 0`，`basicDeformation` 保留几何投影（见 spec §3）。
  5. 2D `basicForce` 与 `eleResponse(1, "basicDeformation")` 可用于对拍；golden
     `tests/golden/M7_two_node_link.json` 由 `oracle/cases/M7_two_node_link.py` 生成。
"""
import importlib.util
import json
import math
import pathlib
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
GOLDEN = ROOT / "tests" / "golden" / "M7_two_node_link.json"
CASE = ROOT / "oracle" / "cases" / "M7_two_node_link.py"


def ops_mod():
    import openseespy.opensees as ops  # noqa: PLC0415

    return ops


def lin_2d(coords, mats, dirs, orient, load, fix2=None, ndf=2, shear_dist=None):
    ops = ops_mod()
    ops.wipe()
    ops.model("basic", "-ndm", 2, "-ndf", ndf)
    ops.node(1, *coords[0])
    ops.node(2, *coords[1])
    for k, e in enumerate(mats, 1):
        ops.uniaxialMaterial("Elastic", k, float(e))
    args = ["-mat"] + list(range(1, len(mats) + 1)) + ["-dir"] + list(dirs)
    if orient is not None:
        args += ["-orient"] + list(orient)
    if shear_dist is not None:
        args += ["-shearDist"] + list(shear_dist)
    ops.element("twoNodeLink", 1, 1, 2, *args)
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
    assert rc == 0, f"analyze rc={rc}"
    out = (
        list(ops.nodeDisp(2)),
        list(ops.eleForce(1)),
        list(ops.eleResponse(1, "basicDeformation")),
        list(ops.eleResponse(1, "basicForce")),
    )
    ops.wipe()
    return out


def lin_3d(mats, dirs, orient, load, fix2=None, coords=None, shear_dist=None):
    ops = ops_mod()
    ops.wipe()
    ops.model("basic", "-ndm", 3, "-ndf", 6)
    if coords is None:
        coords = [(0.0, 0.0, 0.0), (0.0, 0.0, 0.0)]
    ops.node(1, *coords[0])
    ops.node(2, *coords[1])
    for k, e in enumerate(mats, 1):
        ops.uniaxialMaterial("Elastic", k, float(e))
    args = ["-mat"] + list(range(1, len(mats) + 1)) + ["-dir"] + list(dirs)
    if orient is not None:
        args += ["-orient"] + list(orient)
    if shear_dist is not None:
        args += ["-shearDist"] + list(shear_dist)
    ops.element("twoNodeLink", 1, 1, 2, *args)
    ops.fix(1, *([1] * 6))
    if fix2 is None:
        fix2 = [0] * 6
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
    assert rc == 0, f"analyze rc={rc}"
    out = (
        list(ops.nodeDisp(2)),
        list(ops.eleForce(1)),
        list(ops.eleResponse(1, "basicDeformation")),
        list(ops.eleResponse(1, "basicForce")),
    )
    ops.wipe()
    return out


def close(a, b, tol=1e-10):
    return abs(a - b) <= tol * max(abs(b), 1.0)


def max_diff(a, b, path="values"):
    if isinstance(a, dict):
        assert set(a) == set(b), f"{path}: keys"
        return max([max_diff(a[k], b[k], f"{path}.{k}") for k in a] or [0.0])
    if isinstance(a, list):
        assert len(a) == len(b), f"{path}: len"
        return max([max_diff(x, y, f"{path}[{i}]") for i, (x, y) in enumerate(zip(a, b))] or [0.0])
    if isinstance(a, bool) or isinstance(a, str) or a is None:
        assert a == b, f"{path}: {a} vs {b}"
        return 0.0
    if isinstance(a, (int, float)):
        return abs(float(a) - float(b))
    assert a == b, f"{path}: {a} vs {b}"
    return 0.0


def main() -> int:
    ops = ops_mod()
    print("openseespy", ops.version())

    # 1) 2D orientation: y ignored (rotated +90° from x)
    a = lin_2d([(0, 0), (0, 0)], (100, 200), (1, 2), (0.6, 0.8, 0, -0.8, 0.6, 0), (1, 2))
    b = lin_2d([(0, 0), (0, 0)], (100, 200), (1, 2), (0.6, 0.8, 0, 1, 0, 0), (1, 2))
    assert all(close(x, y) for x, y in zip(a[0], b[0])) and all(close(x, y) for x, y in zip(a[2], b[2]))
    print("1) 2D orient: y input ignored / y = rot90(x): OK (bd =", [round(v, 12) for v in a[2]], ")")

    # 2) sign convention and zero-length semantics (coincident nodes + explicit orient)
    u, ef, bd, bf = a
    assert close(bd[0], 0.022) and close(bd[1], 0.002)
    assert close(bf[0], 2.2) and close(bf[1], 0.4)
    assert close(ef[0], -1.0) and close(ef[1], -2.0) and close(ef[2], 1.0) and close(ef[3], 2.0)
    print("2) zero-length & sign: d=x·(u_j−u_i), q=σ(d), f_i=−q t, f_j=+q t: OK")

    # 3) non-coincident nodes default orientation = (p_j − p_i)/L
    u, ef, bd, bf = lin_2d([(3, 4), (0, 0)], (100, 200), (1, 2), None, (1, 2))
    assert close(bd[0], -0.022) and close(bd[1], -0.002) and close(bf[0], -2.2)
    print("3) non-coincident default x = (p_j−p_i)/L: OK (bd =", [round(v, 12) for v in bd], ")")

    # 4) coincident nodes without orient -> NaN (OpenSees quirk)
    u, ef, bd, bf = lin_2d([(0, 0), (0, 0)], (100, 200), (1, 2), None, (1, 2))
    assert any(math.isnan(v) for v in ef)
    print("4) coincident nodes + no orient -> NaN in OpenSees (fea.js falls back to [1,0]): OK")

    # 5) 2D rotation slot dir 3 (ndf=3)
    ops.wipe()
    ops.model("basic", "-ndm", 2, "-ndf", 3)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 0.0, 0.0)
    ops.uniaxialMaterial("Elastic", 1, 300.0)
    ops.element("twoNodeLink", 1, 1, 2, "-mat", 1, "-dir", 3,
                "-orient", 1.0, 0.0, 0.0, 0.0, 1.0, 0.0)
    ops.fix(1, 1, 1, 1)
    ops.fix(2, 1, 1, 0)
    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, 0.0, 0.0, 0.6)
    ops.system("FullGeneral")
    ops.numberer("Plain")
    ops.constraints("Transformation")
    ops.integrator("LoadControl", 1.0)
    ops.algorithm("Linear")
    ops.analysis("Static")
    assert ops.analyze(1) == 0
    assert close(ops.nodeDisp(2)[2], 0.002) and close(ops.eleForce(1)[2], -0.6)
    assert close(ops.eleResponse(1, "basicForce")[0], 0.6)
    print("5) 2D rotation slot (dir 3): d = rz_j − rz_i, f_i=−q, f_j=+q: OK")
    ops.wipe()

    # 6) 3D orientation: y orthogonalized to x, z = x × y
    u, ef, bd, bf = lin_3d(
        (100, 200, 300), (1, 2, 3), (1, 2, 3, 0, 0, 1), (1, 2, 3, 0, 0, 0),
        fix2=[0, 0, 0, 1, 1, 1],
    )
    xn = [1 / math.sqrt(14), 2 / math.sqrt(14), 3 / math.sqrt(14)]
    assert close(bd[0], math.sqrt(14) / 100)
    assert bd[1] < 1e-12 and bd[2] < 1e-12
    print("6) 3D orient orthogonalize y & z = x × y: OK (bd =", [round(v, 12) for v in bd], ")")

    # 7) 3D rotations dirs 4..6 about local axes
    u, ef, bd, bf = lin_3d(
        (400, 500, 600), (4, 5, 6), (0, 0, 1, 0, 1, 0), (0, 0, 0, 0.4, 0.5, 0.6),
        fix2=[1, 1, 1, 0, 0, 0],
    )
    # x = (0,0,1), y = (0,1,0), z = x × y = (-1,0,0)
    assert close(u[3], 0.4 / 600) and close(u[4], 0.5 / 500) and close(u[5], 0.6 / 400)
    assert close(bd[0], 0.6 / 400) and close(bd[1], 0.5 / 500) and close(bd[2], -0.4 / 600)
    print("7) 3D rotational slots 4..6 = local axes · (θ_j−θ_i): OK")

    # 8) 3D non-coincident default orientation: y = normalize(globalY − proj_x)
    ops.wipe()
    ops.model("basic", "-ndm", 3, "-ndf", 6)
    ops.node(1, 0.0, 0.0, 0.0)
    ops.node(2, 0.0, 3.0, 4.0)
    for k, e in enumerate((100, 200, 300), 1):
        ops.uniaxialMaterial("Elastic", k, float(e))
    ops.element("twoNodeLink", 1, 1, 2, "-mat", 1, 2, 3, "-dir", 1, 2, 3)
    ops.fix(1, *([1] * 6))
    ops.fix(2, *([0, 0, 0, 1, 1, 1]))
    ops.timeSeries("Linear", 1)
    ops.pattern("Plain", 1, 1)
    ops.load(2, 1.0, 2.0, 3.0, 0.0, 0.0, 0.0)
    ops.system("FullGeneral")
    ops.numberer("Plain")
    ops.constraints("Transformation")
    ops.integrator("LoadControl", 1.0)
    ops.algorithm("Linear")
    ops.analysis("Static")
    ops.analyze(1)
    x = [0.0, 0.6, 0.8]
    y = [0.0, 0.8, -0.6]
    z = [-1.0, 0.0, 0.0]
    F = [1.0, 2.0, 3.0]
    axes = [x, y, z]
    u_exp = [
        sum(sum(a * b for a, b in zip(axes[k], F)) / (100.0 * (k + 1)) * axes[k][i]
            for k in range(3))
        for i in range(3)
    ]
    got = list(ops.nodeDisp(2))[:3]
    assert all(close(g, e, 1e-9) for g, e in zip(got, u_exp)), (got, u_exp)
    print("8) 3D non-coincident default x=(p_j−p_i)/L, y=proj(global Y), z=x×y: OK")
    print("   (fea.js 默认 vecxz=[0,0,1] 按 beam3d 约定；固定 x 时局部 y/z 可能与 OpenSees 缺省差 90°)")
    ops.wipe()

    # 9) -mat / -dir required
    ops.model("basic", "-ndm", 2, "-ndf", 2)
    ops.node(1, 0.0, 0.0)
    ops.node(2, 0.0, 0.0)
    ops.uniaxialMaterial("Elastic", 1, 100.0)
    errs = 0
    for bad_args in ((), ("-mat", 1), ("-dir", 1)):
        ops.wipe()
        ops.model("basic", "-ndm", 2, "-ndf", 2)
        ops.node(1, 0.0, 0.0)
        ops.node(2, 0.0, 0.0)
        ops.uniaxialMaterial("Elastic", 1, 100.0)
        try:
            ops.element("twoNodeLink", 1, 1, 2, *bad_args)
        except Exception:
            errs += 1
    assert errs == 3, errs
    print("9) -mat & -dir are required by OpenSees 3.8: OK (3/3 rejected)")
    ops.wipe()

    # 10) non-coincident nodes: default shearDist=0.5 has rigid-arm coupling; -shearDist 1.0
    #     degenerates to zero-length spring semantics (matches fea.js)
    u, ef, bd, bf = lin_2d([(0.0, 0.0), (1.0, 0.0)], (100, 200, 300), (1, 2, 3),
                          (1, 0, 0, 0, 1, 0), (0, 1, 0), ndf=3)
    assert close(u[1], 0.005833333333) and close(bd[1], 0.005) and close(bd[2], 0.001666666667)
    assert close(bf[1], 1.0) and close(bf[2], 0.5)
    u_sd, ef_sd, bd_sd, bf_sd = lin_2d(
        [(0.0, 0.0), (1.0, 0.0)], (100, 200, 300), (1, 2, 3),
        (1, 0, 0, 0, 1, 0), (0, 1, 0), ndf=3, shear_dist=(1.0,))
    assert close(u_sd[1], 0.005) and close(bd_sd[1], 0.005) and close(bd_sd[2], 0.0)
    assert close(bf_sd[1], 1.0) and close(bf_sd[2], 0.0)
    print("10) 2D non-coincident: default shearDist=0.5 bd =",
          [round(v, 12) for v in bd], "vs -shearDist 1.0 bd =",
          [round(v, 12) for v in bd_sd], ": OK")

    # 11) 3D non-coincident: default bf=[0,1,0,0,0,0.5] vs -shearDist 1.0 1.0 bf=[0,1,0,0,0,0]
    u3, ef3, bd3, bf3 = lin_3d(
        (100, 200, 300, 400, 500, 600), (1, 2, 3, 4, 5, 6), (1, 0, 0, 0, 1, 0),
        (0, 1, 0, 0, 0, 0), coords=[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)])
    assert close(bf3[1], 1.0) and close(bf3[5], 0.5)
    u3s, ef3s, bd3s, bf3s = lin_3d(
        (100, 200, 300, 400, 500, 600), (1, 2, 3, 4, 5, 6), (1, 0, 0, 0, 1, 0),
        (0, 1, 0, 0, 0, 0), coords=[(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)],
        shear_dist=(1.0, 1.0))
    assert close(bf3s[1], 1.0) and close(bf3s[5], 0.0) and close(bd3s[1], 0.005)
    bf3r = [round(v, 12) for v in bf3]
    bf3sr = [round(v, 12) for v in bf3s]
    print("11) 3D non-coincident: default bf =", bf3r, "vs -shearDist 1.0 1.0 bf =", bf3sr, ": OK")

    # golden reproduction
    spec = importlib.util.spec_from_file_location("m7_tnl_case", CASE)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    fresh = mod.run()
    golden = json.loads(GOLDEN.read_text(encoding="utf-8"))
    md = max_diff(fresh, golden["values"])
    print(f"golden reproduction: {len(fresh['protocols'])} protocols, max|diff| = {md:.3e}")
    assert md <= 1e-12, md
    print("probe_two_node_link: ALL OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
