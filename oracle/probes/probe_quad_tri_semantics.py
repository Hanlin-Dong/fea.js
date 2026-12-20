# SPDX-License-Identifier: MIT OR Apache-2.0
"""探针（dev-only）：OpenSees 3.8 `quad` / `tri31` 语义（M4-01 审查/对拍证据）。

用法（需要 oracle venv，见 oracle/requirements.txt）：
    oracle/.venv/Scripts/python.exe oracle/probes/probe_quad_tri_semantics.py

验证（OpenSees 3.8.0.0 实测，2026-12-20）：
  1. `quad` 体荷载构造参数 `b1,b2` = `∫Nᵀ b t dV`（方形 t=2, b=(1,0) 与每节点 (0.5,0) 节点荷载
     位移逐位一致）。
  2. `quad` 构造参数 `pressure` 作用在**全部四条边**、向外、**不乘厚度**：方形 p=1 时与
     「每节点 (±0.5, ±0.5) 对角节点荷载」等价，且 t=1 与 t=2 下荷载相同（位移 ∝ 1/t）。
  3. `quad` 2×2 Gauss 的 `eleResponse('stress')` / `'strain'` 为 12 元，GP 顺序
     `(−,−), (+,−), (+,+), (−,+)`，分量 `[σ11,σ22,τ12]` / `[ε11,ε22,γ12]`（工程剪应变），
     与等参 B / 平面应力 D 参考计算一致。
  4. `tri31`：`stress` 3 元 `[σ11,σ22,τ12]`；`strain` 返回空列表；体荷载 `b1,b2` 等价于
     每节点 `t·A/3·b` 节点荷载。
"""
import numpy as np
import openseespy.opensees as ops


def _fresh():
    ops.wipe()
    ops.model("BasicBuilder", "-ndm", 2, "-ndf", 2)


def _solve():
    ops.system("BandGeneral")
    ops.numberer("Plain")
    ops.constraints("Plain")
    ops.test("NormDispIncr", 1e-12, 10)
    ops.algorithm("Linear")
    ops.integrator("LoadControl", 1.0)
    ops.analysis("Static")
    rc = ops.analyze(1)
    assert rc == 0, f"analyze failed rc={rc}"
    ops.reactions()


def _disp(nodes):
    out = []
    for n in nodes:
        d = ops.nodeDisp(n)
        out.append([float(d[0]), float(d[1])])
    return np.array(out)


def _quad_square(t=2.0, body=(0.0, 0.0), pressure=0.0):
    _fresh()
    ops.node(1, 0.0, 0.0)
    ops.node(2, 1.0, 0.0)
    ops.node(3, 1.0, 1.0)
    ops.node(4, 0.0, 1.0)
    ops.fix(1, 1, 1)
    ops.fix(2, 0, 1)
    ops.fix(4, 1, 0)
    ops.nDMaterial("ElasticIsotropic", 1, 1000.0, 0.3)
    ops.element("quad", 1, 1, 2, 3, 4, t, "PlaneStress", 1, pressure, 0.0, body[0], body[1])


def _quad_nodal_loads(t, loads):
    _fresh()
    ops.node(1, 0.0, 0.0)
    ops.node(2, 1.0, 0.0)
    ops.node(3, 1.0, 1.0)
    ops.node(4, 0.0, 1.0)
    ops.fix(1, 1, 1)
    ops.fix(2, 0, 1)
    ops.fix(4, 1, 0)
    ops.nDMaterial("ElasticIsotropic", 1, 1000.0, 0.3)
    ops.element("quad", 1, 1, 2, 3, 4, t, "PlaneStress", 1)
    ops.timeSeries("Constant", 1)
    ops.pattern("Plain", 1, 1)
    for n, (fx, fy) in enumerate(loads, start=1):
        ops.load(n, float(fx), float(fy))


def _tri(body=(0.0, 0.0), t=2.0):
    _fresh()
    ops.node(1, 0.0, 0.0)
    ops.node(2, 1.0, 0.0)
    ops.node(3, 0.0, 1.0)
    ops.fix(1, 1, 1)
    ops.fix(2, 0, 1)
    ops.nDMaterial("ElasticIsotropic", 1, 1000.0, 0.3)
    ops.element("tri31", 1, 1, 2, 3, t, "PlaneStress", 1, 0.0, 0.0, body[0], body[1])


def _tri_nodal(t, loads):
    _fresh()
    ops.node(1, 0.0, 0.0)
    ops.node(2, 1.0, 0.0)
    ops.node(3, 0.0, 1.0)
    ops.fix(1, 1, 1)
    ops.fix(2, 0, 1)
    ops.nDMaterial("ElasticIsotropic", 1, 1000.0, 0.3)
    ops.element("tri31", 1, 1, 2, 3, t, "PlaneStress", 1)
    ops.timeSeries("Constant", 1)
    ops.pattern("Plain", 1, 1)
    for n, (fx, fy) in enumerate(loads, start=1):
        ops.load(n, float(fx), float(fy))


def check_body_force():
    _quad_square(t=2.0, body=(1.0, 0.0))
    _solve()
    u_body = _disp([2, 3, 4])
    _quad_nodal_loads(2.0, [(0.5, 0.0)] * 4)
    _solve()
    u_nodal = _disp([2, 3, 4])
    diff = float(np.max(np.abs(u_body - u_nodal)))
    print(f"quad body force b=(1,0),t=2 vs nodal (0.5,0)x4: max|du|={diff:.3e}")
    assert diff < 1e-12


def check_pressure():
    _quad_square(t=1.0, pressure=1.0)
    _solve()
    u1 = _disp([2, 3, 4])
    _quad_square(t=2.0, pressure=1.0)
    _solve()
    u2 = _disp([2, 3, 4])
    # 压力不乘厚度：t=2 刚度 ×2 → 位移 = 0.5·u(t=1)
    diff_t = float(np.max(np.abs(u2 - 0.5 * u1)))
    # 等价节点荷载：四边均布向外 p=1，每条边 L=1，每端 p·L/2 = 0.5（对角）
    _quad_nodal_loads(
        2.0,
        [(-0.5, -0.5), (0.5, -0.5), (0.5, 0.5), (-0.5, 0.5)],
    )
    _solve()
    u_nodal = _disp([2, 3, 4])
    diff_nodal = float(np.max(np.abs(u2 - u_nodal)))
    print(
        f"quad pressure=1 all edges, no thickness: t=2 vs 0.5*t=1 disc: max|du|={diff_t:.3e}; "
        f"vs diagonal nodal ±0.5: max|du|={diff_nodal:.3e}"
    )
    assert diff_t < 1e-12 and diff_nodal < 1e-12


def _quad_ref_gp_stresses(u):
    coords = np.array([[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]])
    E, nu = 1000.0, 0.3
    D = E / (1 - nu * nu) * np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1 - nu) / 2]])
    uu = np.zeros(8)
    for i in range(4):
        uu[2 * i] = u[i][0]
        uu[2 * i + 1] = u[i][1]
    g = 1 / np.sqrt(3)
    stresses = []
    for xi, eta in [(-g, -g), (g, -g), (g, g), (-g, g)]:
        dxi = 0.25 * np.array([-(1 - eta), (1 - eta), (1 + eta), -(1 + eta)])
        deta = 0.25 * np.array([-(1 - xi), -(1 + xi), (1 + xi), (1 - xi)])
        J = np.array([[dxi @ coords[:, 0], dxi @ coords[:, 1]],
                      [deta @ coords[:, 0], deta @ coords[:, 1]]])
        invJ = np.linalg.inv(J)
        dN = invJ @ np.vstack([dxi, deta])
        B = np.zeros((3, 8))
        for i in range(4):
            B[0, 2 * i] = dN[0, i]
            B[1, 2 * i + 1] = dN[1, i]
            B[2, 2 * i] = dN[1, i]
            B[2, 2 * i + 1] = dN[0, i]
        stresses.append(D @ (B @ uu))
    return np.array(stresses)


def check_quad_gp_order():
    _quad_nodal_loads(1.0, [(0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (0.0, 0.0)])
    _solve()
    u = _disp([1, 2, 3, 4])
    stress_resp = np.array(ops.eleResponse(1, "stress")).reshape(4, 3)
    strain_resp = np.array(ops.eleResponse(1, "strain")).reshape(4, 3)
    assert stress_resp.shape == (4, 3) and strain_resp.shape == (4, 3)
    stress_ref = _quad_ref_gp_stresses(u)
    diff_s = float(np.max(np.abs(stress_resp - stress_ref)))
    print(f"quad GP order (-,-),(+,-),(+,+),(-,+): max|stress diff vs ref|={diff_s:.3e}")
    print("  first GP stress:", stress_resp[0].round(8).tolist(),
          " strain:", strain_resp[0].round(8).tolist())
    assert diff_s < 1e-9


def check_tri31():
    _tri(body=(1.0, 0.5), t=2.0)
    _solve()
    u_body = _disp([2, 3])
    stress = np.array([float(v) for v in ops.eleResponse(1, "stress")])
    strain = list(ops.eleResponse(1, "strain"))
    assert len(stress) == 3, f"tri31 stress len={len(stress)}"
    assert len(strain) == 0, f"tri31 strain len={len(strain)} (expected empty in OpenSees 3.8)"
    # 体荷载：体积 A·t=0.5·2=1 → 总力 b=(1,0.5) → 每节点 (1/3, 1/6)
    _tri_nodal(2.0, [(1.0 / 3.0, 1.0 / 6.0)] * 3)
    _solve()
    u_nodal = _disp([2, 3])
    diff = float(np.max(np.abs(u_body - u_nodal)))
    print(f"tri31: stress len=3, strain len=0; body vs nodal split max|du|={diff:.3e}; stress={stress.round(8).tolist()}")
    assert diff < 1e-12


def main():
    check_body_force()
    check_pressure()
    check_quad_gp_order()
    check_tri31()
    ops.wipe()
    print("OK: quad/tri31 semantics probe passed")


if __name__ == "__main__":
    main()
