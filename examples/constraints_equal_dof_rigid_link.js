// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-09 · equalDOF 与 rigidLink("bar"|"beam") 约束示例。
//
//   node examples/constraints_equal_dof_rigid_link.js
//
// 1) equalDOF 1D：两根串联杆顶节点某 dof 绑定（u2 = u3）；主节点固定 → 从 dof 约束为 0；链 A←B←C。
// 2) equalDOF 2D：全 dof [1,2,3] vs 部分 dof [1] 解析对照（u 与 rz 均不同）；3D 双柱轴向并联。
// 3) rigidLink("bar")：从节点平动 = 主节点、转动自由（上下两柱各自转动）；从节点荷载传递 + 反力平衡。
// 4) rigidLink("beam")：2D 偏心刚臂杠杆项（ux_s = ux_m − Δy·rz_m、uy_s = uy_m + Δx·rz_m、rz_s = rz_m）；
//    3D 刚体运动学 u_s = u_m + θ_m × Δx、θ_s = θ_m。
// 5) P-Delta 几何刚度下的约束（K_r = TᵀKT）：ux = 3.0/(3EI/H³ + N/H) = 3/8.2。
// 6) 校验错误（1-based dofs / NaN → nonFinite / 越界 / 冲突）、不支持路径（transient / eigen / DC → unimplemented）。
// 7) 快照：toJSON/fromJSON 逐字节、saveBinary/loadBinary 往返、多步中途恢复续算一致、旧快照（无新字段）兼容。
import {
  Model,
  Elastic,
  Truss,
  ElasticBeamColumn2D,
  ElasticBeamColumn3D,
  Linear2D,
  PDelta2D,
  Linear3D,
  Linear,
  NewtonRaphson,
  LoadControl,
  DisplacementControl,
  ConstantSeries,
  Newmark,
} from "fea.js";

let checks = 0;
let passed = 0;
function check(name, ok, detail) {
  checks++;
  if (!ok) throw new Error(`CHECK FAILED: ${name} — ${detail}`);
  passed++;
  console.log(`  [ok] ${name}${detail ? " — " + detail : ""}`);
}
const near = (a, b, tol = 1e-10) => Math.abs(a - b) <= tol * Math.max(Math.abs(b), 1);
function expectCode(fn, code, part) {
  try {
    fn();
  } catch (e) {
    if (e.name !== "FeaError") throw new Error(`expected FeaError, got ${e.name}: ${e.message}`);
    if (e.code !== code) throw new Error(`expected ${code}, got ${e.code}: ${e.message}`);
    if (part !== undefined && !String(e.message).includes(part)) {
      throw new Error(`message ${e.message} should contain ${part}`);
    }
    return e;
  }
  throw new Error(`expected FeaError(${code}) but call succeeded`);
}
const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });

// ---------------------------------------------------------------------------
// 模型构造器
// ---------------------------------------------------------------------------

/** 1D 杆链（ndm=1, ndf=1）：n 节点 x = 0, 4, 8…；节点 1 固定；A=2, E=1000 → 单杆刚度 k = 500。 */
function barChain(n) {
  const m = new Model({ ndm: 1, ndf: 1 });
  const nodes = [];
  for (let k = 1; k <= n; k++) nodes.push(m.addNode(k, (k - 1) * 4));
  nodes[0].fix("ux");
  const mat = new Elastic({ E: 1000 });
  const elems = [];
  for (let k = 1; k < n; k++) elems.push(m.addElement(new Truss({ i: nodes[k - 1], j: nodes[k], A: 2, material: mat })));
  return { m, nodes, elems };
}

/** 2D 竖柱两层 1(0,0)–2(0,10)–3(0,20)；A=4, E=2000, I=100 → EA = 8000, EI = 200000。 */
function column2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 10);
  const n3 = m.addNode(3, 0, 20);
  n1.fix("ux", "uy", "rz");
  const mk = (i, j) =>
    m.addElement(new ElasticBeamColumn2D({ i, j, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
  mk(n1, n2);
  mk(n2, n3);
  return { m, n1, n2, n3 };
}

function col3d(m, i, j) {
  return m.addElement(
    new ElasticBeamColumn3D({
      i,
      j,
      A: 2,
      E: 1000,
      G: 500,
      J: 1,
      Iy: 1,
      Iz: 1,
      transform: new Linear3D({ vecxz: [0, 1, 0] }),
    }),
  );
}

// ---------------------------------------------------------------------------
// 1) equalDOF 1D
// ---------------------------------------------------------------------------
console.log("1) equalDOF 1D：串联 / 主节点固定 / 链");
{
  const { m, nodes, elems } = barChain(3);
  m.equalDOF(nodes[1], nodes[2], [1]); // dof 1（1-based）= ux
  m.plainPattern().nodalLoad(nodes[2], { fx: 30 });
  m.analysis("static", {}).run(1);
  check("equalDOF u2 = u3 = P/k = 0.06", near(nodes[1].disp()[0], 0.06) && near(nodes[2].disp()[0], 0.06), "u2 = u3 = 0.06");
  check("单元 2–3 零轴力、单元 1–2 = P", near(elems[0].axialForce(), 30) && near(elems[1].axialForce(), 0));
  const r = Array.from(m.reactions());
  check("reactions()：R = [−30, +30(master), −30(slave)]", near(r[0], -30) && near(r[1], 30) && near(r[2], -30));
  check("主从约束力平衡：ΣR = −ΣP = −30", near(r[0] + r[1] + r[2], -30));
}
{
  const { m, nodes } = barChain(3);
  m.equalDOF(nodes[0], nodes[1], [1]); // 主节点 1 固定 → 从 dof 约束为 0
  m.plainPattern().nodalLoad(nodes[2], { fx: 30 });
  m.analysis("static", {}).run(1);
  check("主节点固定 → u2 = 0、u3 = PL/EA = 0.06", nodes[1].disp()[0] === 0 && near(nodes[2].disp()[0], 0.06));
}
{
  const { m, nodes } = barChain(4);
  m.equalDOF(nodes[1], nodes[2], [1]);
  m.equalDOF(nodes[2], nodes[3], [1]); // 链 A←B←C 递归展开
  m.plainPattern().nodalLoad(nodes[3], { fx: 30 });
  m.analysis("static", {}).run(1);
  const ok = [1, 2, 3].every((k) => near(nodes[k].disp()[0], 0.06));
  check("链 2←3←4：u2 = u3 = u4 = 0.06", ok);
}

// ---------------------------------------------------------------------------
// 2) equalDOF 2D（全 dof vs 部分 dof）/ 3D 轴向并联
// ---------------------------------------------------------------------------
console.log("2) equalDOF 2D 全 dof vs 部分 dof；3D 双柱");
{
  const full = column2d();
  full.m.equalDOF(full.n2, full.n3, [1, 2, 3]);
  full.m.plainPattern().nodalLoad(full.n3, { fx: 12 });
  full.m.analysis("static", {}).run(1);
  const uFull = (4 * 12 * 1000) / (39 * 200000); // 0.0061538…
  check(
    "2D 全 dof [1,2,3]：ux2 = ux3 = 4PH³/(39EI) = 0.0061538、rz2 = rz3 = −0.00023077",
    near(full.n2.disp()[0], uFull) &&
      near(full.n3.disp()[0], uFull) &&
      near(full.n2.disp()[2], (-(6 / 16) * uFull) / 10) &&
      full.n2.disp()[2] === full.n3.disp()[2],
  );
  const part = column2d();
  part.m.equalDOF(part.n2, part.n3, [1]); // 仅 ux
  part.m.plainPattern().nodalLoad(part.n3, { fx: 12 });
  part.m.analysis("static", {}).run(1);
  check(
    "2D 部分 dof [1]：ux = 7PH³/(48EI) = 0.00875、rz2 = −0.00075、rz3 = +0.000375",
    near(part.n2.disp()[0], 0.00875) &&
      near(part.n2.disp()[2], -0.00075) &&
      near(part.n3.disp()[2], 0.000375),
  );
  check("全 dof 绑定更刚（0.00615 < 0.00875）", full.n2.disp()[0] < part.n2.disp()[0]);
}
{
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, 0, 0, 4);
  const n3 = m.addNode(3, 3, 0, 0);
  const n4 = m.addNode(4, 3, 0, 4);
  n1.fix("all");
  n3.fix("all");
  col3d(m, n1, n2);
  col3d(m, n3, n4);
  m.equalDOF(n2, n4, [3]); // dof 3（1-based）= uz
  m.plainPattern().nodalLoad(n4, { fz: -10 });
  m.analysis("static", {}).run(1);
  const r = Array.from(m.reactions());
  check(
    "3D 轴向并联：uz2 = uz4 = −VH/(2EA) = −0.01",
    near(n2.disp()[2], -0.01) && near(n4.disp()[2], -0.01) && n2.disp()[2] === n4.disp()[2],
  );
  check(
    "3D 反力：R1z = R3z = +5、R2z = −5、R4z = +5，ΣRz = +10 = −ΣPz",
    near(r[2], 5) && near(r[8], -5) && near(r[14], 5) && near(r[20], 5) && near(r[2] + r[8] + r[14] + r[20], 10),
  );
}

// ---------------------------------------------------------------------------
// 3) rigidLink("bar")
// ---------------------------------------------------------------------------
console.log("3) rigidLink('bar')：平动相等、转动自由、荷载传递");
{
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 10);
  const n3 = m.addNode(3, 0, 10);
  const n4 = m.addNode(4, 0, 15);
  n1.fix("all");
  n4.fix("all");
  const mk = (i, j) =>
    m.addElement(new ElasticBeamColumn2D({ i, j, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
  mk(n1, n2);
  mk(n3, n4);
  m.rigidLink("bar", n2, n3);
  m.plainPattern().nodalLoad(n2, { fx: 27 });
  m.analysis("static", {}).run(1);
  check(
    "bar：ux3 = ux2 = 27/5400 = 0.005、uy 相等",
    near(n2.disp()[0], 0.005) && near(n3.disp()[0], 0.005) && n2.disp()[1] === n3.disp()[1],
  );
  check(
    "bar：转动不约束 → rz2 = −0.00075、rz3 = +0.0015（各自独立）",
    near(n2.disp()[2], -0.00075) && near(n3.disp()[2], 0.0015) && Math.abs(n3.disp()[2] - n2.disp()[2]) > 1e-4,
  );
}
{
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 10);
  const n3 = m.addNode(3, 5, 10);
  n1.fix("all");
  n3.fix("rz");
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
  m.rigidLink("bar", n2, n3);
  m.plainPattern().nodalLoad(n3, { fx: 15, fy: -6 });
  m.analysis("static", {}).run(1);
  const r = Array.from(m.reactions());
  check(
    "从节点荷载传到主节点：ux = 0.025、uy = −0.0075、rz2 = −0.00375",
    near(n2.disp()[0], 0.025) && near(n3.disp()[0], 0.025) && near(n2.disp()[1], -0.0075) && near(n2.disp()[2], -0.00375),
  );
  check(
    "从节点约束力 R3 = (−15, +6)、主节点 R2 = (+15, −6)、支座 R1 = (−15, +6)",
    near(r[6], -15) && near(r[7], 6) && near(r[3], 15) && near(r[4], -6) && near(r[0], -15) && near(r[1], 6),
  );
  check("ΣFx = −15、ΣFy = +6（总支座反力平衡外载）", near(r[0] + r[3] + r[6], -15) && near(r[1] + r[4] + r[7], 6));
}

// ---------------------------------------------------------------------------
// 4) rigidLink("beam")
// ---------------------------------------------------------------------------
console.log("4) rigidLink('beam')：2D 偏心杠杆项 / 3D 刚体运动学");
{
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 10);
  const n3 = m.addNode(3, 2, 11); // Δx = 2, Δy = 1
  n1.fix("all");
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
  m.rigidLink("beam", n2, n3);
  m.plainPattern().nodalLoad(n3, { fx: 10 });
  m.analysis("static", {}).run(1);
  const EI = 200000;
  const H = 10;
  const P = 10;
  const e = 2;
  const e2 = 1;
  const ux2 = (P * H ** 3) / (3 * EI) + (e2 * P * H ** 2) / (2 * EI);
  const rz2 = -(P * H ** 2) / (2 * EI) - (e2 * P * H) / EI;
  const d2 = Array.from(n2.disp());
  const d3 = Array.from(n3.disp());
  check("beam 2D：主节点 ux2 = 0.0191667、rz2 = −0.003（含等效端弯矩 −e2·P）", near(d2[0], ux2) && near(d2[2], rz2));
  check(
    "beam 2D 杠杆项：ux3 = ux2 − Δy·rz2 = 0.0221667、uy3 = uy2 + Δx·rz2 = −0.006、rz3 = rz2",
    near(d3[0], ux2 - e2 * rz2) && near(d3[1], e * rz2) && near(d3[2], rz2) && Math.abs(d3[1]) > 1e-3,
  );
  const r = Array.from(m.reactions());
  check("beam 2D 反力：R3x = −10、对原点 ΣMz = +110", near(r[6], -10) && near(
    r[2] + r[5] + r[8] + (0 * r[1] - 0 * r[0]) + (0 * r[4] - H * r[3]) + (2 * r[7] - (H + 1) * r[6]),
    110,
  ));
}
{
  const delta = [1.2, -0.8, 0.6];
  const load = { fx: 3, fy: -4, fz: 5, mx: 1.5, my: -2.5, mz: 0.75 };
  const cross = [delta[1] * load.fz - delta[2] * load.fy, delta[2] * load.fx - delta[0] * load.fz, delta[0] * load.fy - delta[1] * load.fx];
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, 0, 0, 4);
  const n3 = m.addNode(3, delta[0], delta[1], 4 + delta[2]);
  n1.fix("all");
  col3d(m, n1, n2);
  m.rigidLink("beam", n2, n3);
  m.plainPattern().nodalLoad(n3, load);
  m.analysis("static", {}).run(1);
  // 静力等效荷载作用于主节点（无约束模型）
  const f = new Model({ ndm: 3, ndf: 6 });
  const a1 = f.addNode(1, 0, 0, 0);
  const a2 = f.addNode(2, 0, 0, 4);
  a1.fix("all");
  col3d(f, a1, a2);
  f.plainPattern().nodalLoad(a2, {
    fx: load.fx,
    fy: load.fy,
    fz: load.fz,
    mx: load.mx + cross[0],
    my: load.my + cross[1],
    mz: load.mz + cross[2],
  });
  f.analysis("static", {}).run(1);
  const d2 = Array.from(n2.disp());
  const d3 = Array.from(n3.disp());
  const df = Array.from(a2.disp());
  const lever = [
    d2[4] * delta[2] - d2[5] * delta[1],
    d2[5] * delta[0] - d2[3] * delta[2],
    d2[3] * delta[1] - d2[4] * delta[0],
  ];
  let okU = true;
  let okT = true;
  let okEq = true;
  for (let k = 0; k < 3; k++) {
    if (!near(d3[k], d2[k] + lever[k], 1e-10)) okU = false;
    if (!near(d2[k], df[k], 1e-11)) okEq = false;
  }
  for (let k = 3; k < 6; k++) {
    if (!near(d3[k], d2[k], 1e-12)) okT = false;
    if (!near(d2[k], df[k], 1e-11)) okEq = false;
  }
  check("beam 3D：u_s = u_m + θ_m × Δx（三分量非零杠杆项）", okU && lever.every((v) => Math.abs(v) > 1e-6));
  check("beam 3D：θ_s = θ_m", okT);
  check("beam 3D：主节点位移 == 无约束模型施加静力等效荷载 (F, M + Δ×F)", okEq);
}

// ---------------------------------------------------------------------------
// 5) P-Delta 下的约束（K_r = TᵀKT）
// ---------------------------------------------------------------------------
console.log("5) P-Delta 几何刚度 + equalDOF");
{
  const build = (tied) => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 100);
    n1.fix("all");
    m.addElement(
      new ElasticBeamColumn2D({ i: n1, j: n2, A: 10, E: 30000, I: 100, transform: new PDelta2D() }),
    );
    let loadNode = n2;
    if (tied) {
      const n3 = m.addNode(3, 0, 100);
      m.equalDOF(n2, n3, [1, 2, 3]);
      loadNode = n3;
    }
    m.plainPattern(new ConstantSeries()).nodalLoad(loadNode, { fy: -80 });
    m.analysis("static", { algorithm: newton() }).run(1);
    m.plainPattern().nodalLoad(loadNode, { fx: 1 });
    m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(8);
    return { m, n2, loadNode };
  };
  const tied = build(true);
  const free = build(false);
  const dT = Array.from(tied.n2.disp());
  const dF = Array.from(free.n2.disp());
  check(
    "P-Delta + equalDOF：ux = 3.0/(3EI/H³ + N/H) = 3/8.2 = 0.36585…",
    near(dT[0], 3 / 8.2, 1e-9),
    `ux = ${dT[0].toFixed(9)}`,
  );
  check("P-Delta + equalDOF 与无约束同模型逐分量一致", dT.every((v, k) => near(v, dF[k], 1e-12)));
}

// ---------------------------------------------------------------------------
// 6) 校验错误 / 不支持路径
// ---------------------------------------------------------------------------
console.log("6) 校验错误（1-based dofs / NaN / 冲突）与不支持路径");
{
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 10);
  const n3 = m.addNode(3, 2, 10);
  check(
    "dofs 1-based：0 越界 → badArgs（消息含 1-based）",
    expectCode(() => m.equalDOF(n1, n2, [0]), "badArgs", "1-based").message.includes("1..=3"),
  );
  expectCode(() => m.equalDOF(n1, n2, [4]), "badArgs", "1-based");
  expectCode(() => m.equalDOF(n1, n2, [1.5]), "badArgs", "1-based");
  expectCode(() => m.equalDOF(n1, n2, ["1"]), "badArgs", "1-based");
  check("dofs NaN → nonFinite", expectCode(() => m.equalDOF(n1, n2, [Number.NaN]), "nonFinite").code === "nonFinite");
  expectCode(() => m.equalDOF(n1, n2, []), "badArgs", "at least one");
  expectCode(() => m.equalDOF(n1, n1, [1]), "badArgs", "self");
  expectCode(() => m.equalDOF(n1, n2, [1, 1]), "badArgs", "duplicate");
  expectCode(() => m.equalDOF({ tag: 1 }, n2, [1]), "badArgs", "Node handle");
  expectCode(() => m.rigidLink("truss", n1, n2), "badArgs", "unknown type");
  expectCode(() => m.rigidLink("bar", n1, { tag: 2 }), "badArgs", "Node handle");
  m.rigidLink("bar", n1, n2);
  const conflict = expectCode(() => m.equalDOF(n3, n2, [1]), "badArgs", "already constrained");
  check("同一从 dof 重复约束（equalDOF 撞 bar）→ badArgs", conflict.code === "badArgs");
  expectCode(() => m.rigidLink("beam", n3, n2), "badArgs", "already constrained");

  const m2 = new Model({ ndm: 2, ndf: 2 });
  const a1 = m2.addNode(1, 0, 0);
  const a2 = m2.addNode(2, 1, 0);
  check(
    "rigidLink('beam') 在 ndf=2（无转动）→ badArgs",
    expectCode(() => m2.rigidLink("beam", a1, a2), "badArgs", "rotational").code === "badArgs",
  );
  m2.rigidLink("bar", a1, a2); // bar 合法（仅平动）

  // 不支持路径（与 rigidDiaphragm 一致）：transient / eigen / DisplacementControl
  const t = new Model({ ndm: 2, ndf: 2 });
  const b1 = t.addNode(1, 0, 0);
  const b2 = t.addNode(2, 4, 0);
  b1.fix("all");
  t.addElement(new Truss({ i: b1, j: b2, A: 1, material: new Elastic({ E: 1000 }) }));
  b2.mass({ ux: 1, uy: 1 });
  t.rigidLink("bar", b1, b2);
  check(
    "transient run(0) → unimplemented（消息含 rigidDiaphragm/equalDOF/rigidLink）",
    expectCode(() => t.analysis("transient", { dt: 0.01, integrator: new Newmark() }).run(0), "unimplemented", "rigidDiaphragm")
      .message.includes("rigidLink"),
  );
  expectCode(() => t.eigen(1), "unimplemented", "equalDOF");
  expectCode(
    () => t.analysis("static", { integrator: new DisplacementControl({ node: b2, dof: "ux", step: 0.01 }) }).run(1),
    "unimplemented",
    "DisplacementControl",
  );
}

// ---------------------------------------------------------------------------
// 7) 快照（JSON / 二进制 / 续算 / 旧快照）
// ---------------------------------------------------------------------------
console.log("7) 快照：往返 / 续算 / 旧快照兼容");
{
  const build = () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 10);
    const n3 = m.addNode(3, 2, 11);
    const n4 = m.addNode(4, 0, 20);
    const n5 = m.addNode(5, 0, 21);
    n1.fix("all");
    n5.fix("rz");
    const mk = (i, j) =>
      m.addElement(new ElasticBeamColumn2D({ i, j, A: 4, E: 2000, I: 100, transform: new Linear2D() }));
    mk(n1, n2);
    mk(n2, n4);
    m.rigidLink("beam", n2, n3);
    m.rigidLink("bar", n4, n5);
    m.equalDOF(n2, n4, [1]);
    const pat = m.plainPattern();
    pat.nodalLoad(n3, { fx: 5, fy: -2, mz: 1 });
    pat.nodalLoad(n4, { fx: 2 });
    return m;
  };
  const lc = () => new LoadControl({ stepSize: 0.2 });
  const a = build();
  a.analysis("static", { integrator: lc(), algorithm: newton() }).run(5);
  const text = a.toJSON();
  const parsed = JSON.parse(text);
  check(
    "toJSON 保留 equalDofs / rigidLinks",
    JSON.stringify(parsed.equalDofs) === JSON.stringify([{ master: 2, slave: 4, dofs: [0] }]) &&
      JSON.stringify(parsed.rigidLinks) ===
        JSON.stringify([
          { type: "beam", master: 2, slave: 3 },
          { type: "bar", master: 4, slave: 5 },
        ]),
  );
  const back = Model.fromJSON(text);
  check("fromJSON(toJSON) 逐字节一致 + 反力一致", back.toJSON() === text && JSON.stringify(Array.from(back.reactions())) === JSON.stringify(Array.from(a.reactions())));
  const bytes = a.saveBinary();
  const backBin = Model.loadBinary(bytes);
  check("saveBinary/loadBinary 往返（字节与 JSON 均一致）", backBin.toJSON() === text && JSON.stringify(Array.from(backBin.saveBinary())) === JSON.stringify(Array.from(bytes)));
  // 中途快照（2 步）→ 恢复 → 续 3 步 == 连续 5 步
  const b = build();
  b.analysis("static", { integrator: lc(), algorithm: newton() }).run(2);
  const mid = Model.fromJSON(b.toJSON());
  mid.analysis("static", { integrator: lc(), algorithm: newton() }).run(3);
  const midBin = Model.loadBinary(b.saveBinary());
  midBin.analysis("static", { integrator: lc(), algorithm: newton() }).run(3);
  check("多步静力中途快照 → JSON/二进制恢复续算 == 连续运行", mid.toJSON() === text && midBin.toJSON() === text);
  // 旧快照：删去新字段仍可加载
  const old = JSON.parse(text);
  delete old.equalDofs;
  delete old.rigidLinks;
  const oldBack = Model.fromJSON(JSON.stringify(old));
  check(
    "旧快照（无 equalDofs/rigidLinks 字段）兼容 → 空约束列表",
    JSON.parse(oldBack.toJSON()).equalDofs.length === 0 && JSON.parse(oldBack.toJSON()).rigidLinks.length === 0,
  );
  // 畸形快照 → badArgs
  const bad = JSON.parse(text);
  bad.rigidLinks[0].type = "truss";
  check(
    "畸形快照（rigidLink 未知 type）→ badArgs",
    expectCode(() => Model.fromJSON(JSON.stringify(bad)), "badArgs", "unknown rigidLink type").code === "badArgs",
  );
}

console.log(`\nOK: M7-09 equalDOF / rigidLink example complete (${passed}/${checks} checks).`);
