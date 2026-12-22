// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-15 · Penalty 罚函数约束法示例（equalDOF / rigidLink 可选 method:"penalty" + alpha）。
//
//   node examples/penalty_constraints.js
//
// 1) equalDOF penalty 1D：与 transformation 对照（α=1e8）；α 扫描 1e4/1e6/1e8 误差 ~1/α；
//    约束力 α·g 与变换法约束反力一致；ΣR = −ΣP；缺省 alpha = 1e8。
// 2) 主节点固定 → 从 dof 趋近 0，反力含罚力；链 / 2D 柱 / 3D 双柱与 transformation 对照。
// 3) rigidLink bar 2D（平动约束、转动自由）；beam 2D 杠杆项；beam 3D 刚体运动学（6 dof）。
// 4) 静力路径：LoadControl（Linear / NewtonRaphson / Broyden）+ DisplacementControl + ArcLength；
//    失败步回滚（失败前后 toJSON 逐字节一致）。
// 5) 校验 / 混用 / 隔板冲突 / 从 dof 固定冲突 → badArgs；不支持路径 → unimplemented（消息含 penalty）。
// 6) 快照：penalty 条目 method/alpha 字段、JSON/二进制往返、续算一致、transform 字节不变、畸形 badArgs。
import {
  Model,
  Elastic,
  Truss,
  ElasticBeamColumn2D,
  ElasticBeamColumn3D,
  Linear2D,
  Linear3D,
  Linear,
  NewtonRaphson,
  Broyden,
  LoadControl,
  DisplacementControl,
  ArcLength,
  Newmark,
  GeneralizedAlpha,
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
const relErr = (a, b) => Math.abs(a - b) / Math.max(Math.abs(b), 1e-12);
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
const newtonLoose = () => new NewtonRaphson({ tol: 1e-7, maxIter: 100 });
const pen = (alpha = 1e8) => ({ method: "penalty", alpha });

// ---------------------------------------------------------------------------
// 模型构造器（刚度刻意取小，使 α = 1e8 时离散误差 ≪ 1e-6 相对）
// ---------------------------------------------------------------------------
function chainOf(n) {
  const m = new Model({ ndm: 1, ndf: 1 });
  const nodes = [];
  for (let k = 1; k <= n; k++) nodes.push(m.addNode(k, (k - 1) * 4));
  nodes[0].fix("ux");
  const mat = new Elastic({ E: 100 }); // A=1, E=100, L=4 → k = 25
  const elems = [];
  for (let k = 1; k < n; k++) elems.push(m.addElement(new Truss({ i: nodes[k - 1], j: nodes[k], A: 1, material: mat })));
  return { m, nodes, elems };
}
const H2 = 4;
function column2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, H2);
  const n3 = m.addNode(3, 0, 2 * H2);
  n1.fix("ux", "uy", "rz");
  const mk = (i, j) =>
    m.addElement(new ElasticBeamColumn2D({ i, j, A: 1, E: 10, I: 1, transform: new Linear2D() }));
  mk(n1, n2);
  mk(n2, n3);
  return { m, nodes: [n1, n2, n3] };
}
function twin2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, H2);
  const n3 = m.addNode(3, 1, 0);
  const n4 = m.addNode(4, 1, H2);
  n1.fix("ux", "uy", "rz");
  n3.fix("ux", "uy", "rz");
  const mk = (i, j) =>
    m.addElement(new ElasticBeamColumn2D({ i, j, A: 1, E: 10, I: 1, transform: new Linear2D() }));
  mk(n1, n2);
  mk(n3, n4);
  return { m, nodes: [n1, n2, n3, n4] };
}
function column3d() {
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, 0, 0, H2);
  n1.fix("ux", "uy", "uz", "rx", "ry", "rz");
  m.addElement(
    new ElasticBeamColumn3D({
      i: n1,
      j: n2,
      A: 1,
      E: 10,
      G: 5,
      J: 1,
      Iy: 1,
      Iz: 1,
      transform: new Linear3D({ vecxz: [0, 1, 0] }),
    }),
  );
  return { m, n1, n2 };
}

// ---------------------------------------------------------------------------
// 1) equalDOF penalty 1D：对照 transformation + α 扫描
// ---------------------------------------------------------------------------
console.log("1) equalDOF penalty 1D：transformation 对照 / α 扫描 1/α / 约束力 / 平衡");
{
  const mk = (opts) => {
    const c = chainOf(3);
    if (opts === undefined) c.m.equalDOF(c.nodes[1], c.nodes[2], [1]);
    else c.m.equalDOF(c.nodes[1], c.nodes[2], [1], opts);
    c.m.plainPattern().nodalLoad(c.nodes[2], { fx: 30 });
    return c;
  };
  const tr = mk(undefined);
  tr.m.analysis("static", {}).run(1);
  const rt = Array.from(tr.m.reactions());
  check("transformation：u2 = u3 = 1.2、R_slave = −30", near(tr.nodes[1].disp()[0], 1.2) && near(tr.nodes[2].disp()[0], 1.2) && near(rt[2], -30));
  const errs = [];
  let p08 = null;
  for (const alpha of [1e4, 1e6, 1e8]) {
    const c = mk(pen(alpha));
    c.m.analysis("static", {}).run(1);
    const u2 = c.nodes[1].disp()[0];
    const u3 = c.nodes[2].disp()[0];
    const g = u3 - u2;
    errs.push(Math.abs(u3 - 1.2));
    if (alpha === 1e8) p08 = { c, g, u2, u3 };
    check(`α=${alpha.toExponential(0)}：|g| = ${Math.abs(g).toExponential(3)}（O(1/α)）`, Math.abs(g) < 30 / alpha * 1.01);
  }
  const ratio1 = errs[0] / errs[1];
  const ratio2 = errs[1] / errs[2];
  check(`误差随 α 增大按 ~1/α：e(1e4)/e(1e6)=${ratio1.toFixed(2)}、e(1e6)/e(1e8)=${ratio2.toFixed(2)}`, ratio1 > 99 && ratio1 < 101 && ratio2 > 99 && ratio2 < 101);
  check("α=1e8：位移与 transformation 相对差 ≤ 1e-6", relErr(p08.u3, 1.2) <= 1e-6, `rel = ${relErr(p08.u3, 1.2).toExponential(2)}`);
  check("α·g 与变换法从 dof 约束反力一致", near(1e8 * p08.g, -rt[2], 1e-6));
  const r = Array.from(p08.c.m.reactions());
  check("平衡 ΣR = −ΣP = −30；自由 dof 反力 ≈ 0", near(r[0] + r[1] + r[2], -30, 1e-6) && Math.abs(r[1]) < 1e-6 && Math.abs(r[2]) < 1e-6);
  // 缺省 alpha = 1e8
  const def = mk({ method: "penalty" });
  def.m.analysis("static", {}).run(1);
  check("method:'penalty' 缺省 alpha = 1e8（与显式一致）", def.m.toJSON() === p08.c.m.toJSON());
  check("写出 alpha = 1e8 且 JSON 往返逐字节", JSON.parse(def.m.toJSON()).equalDofs[0].alpha === 1e8 && Model.fromJSON(def.m.toJSON()).toJSON() === def.m.toJSON());
}
{
  // 主节点固定 → 从 dof 趋近 0，反力含罚力；链与 transform 对照
  const c = chainOf(3);
  c.m.equalDOF(c.nodes[0], c.nodes[1], [1], pen(1e8));
  c.m.plainPattern().nodalLoad(c.nodes[2], { fx: 30 });
  c.m.analysis("static", {}).run(1);
  const u2 = c.nodes[1].disp()[0];
  const r = Array.from(c.m.reactions());
  check("主节点固定：u2 ≈ 0（|u2| ≤ 1e-6）、u3 ≈ 1.2", Math.abs(u2) <= 1e-6 && relErr(c.nodes[2].disp()[0], 1.2) <= 1e-6);
  check("反力含罚力：R1 ≈ −30、α·u2 ≈ 30、ΣR = −30", near(r[0], -30, 1e-6) && near(1e8 * u2, 30, 1e-6) && near(r[0] + r[1] + r[2], -30, 1e-6));
  const mk = (a) => {
    const ch = chainOf(4);
    if (a === undefined) {
      ch.m.equalDOF(ch.nodes[1], ch.nodes[2], [1]);
      ch.m.equalDOF(ch.nodes[2], ch.nodes[3], [1]);
    } else {
      ch.m.equalDOF(ch.nodes[1], ch.nodes[2], [1], pen(a));
      ch.m.equalDOF(ch.nodes[2], ch.nodes[3], [1], pen(a));
    }
    ch.m.plainPattern().nodalLoad(ch.nodes[3], { fx: 30 });
    ch.m.analysis("static", {}).run(1);
    return ch;
  };
  const tr = mk(undefined);
  const p = mk(1e8);
  const ok = [2, 3, 4].every((tag) => relErr(p.nodes[tag - 1].disp()[0], tr.nodes[tag - 1].disp()[0]) <= 1e-6);
  check("链 2←3←4（各行独立惩罚）与 transformation 一致（≤1e-6 相对）", ok);
}

// ---------------------------------------------------------------------------
// 2) equalDOF penalty 2D / 3D
// ---------------------------------------------------------------------------
console.log("2) equalDOF penalty 2D 柱 / 3D 双柱");
{
  const run2 = (opts) => {
    const { m, nodes } = column2d();
    if (opts === undefined) m.equalDOF(nodes[1], nodes[2], [1, 2, 3]);
    else m.equalDOF(nodes[1], nodes[2], [1, 2, 3], opts);
    m.plainPattern().nodalLoad(nodes[2], { fx: 5, fy: -2, mz: 3 });
    m.analysis("static", {}).run(1);
    return { m, nodes };
  };
  const t = run2(undefined);
  const p = run2(pen());
  let maxRel = 0;
  for (let i = 0; i < 3; i++) for (let k = 0; k < 3; k++) maxRel = Math.max(maxRel, relErr(p.nodes[i].disp()[k], t.nodes[i].disp()[k]));
  check(`2D 全 dof 绑定：与 transformation 一致（max rel = ${maxRel.toExponential(2)}）`, maxRel <= 1e-6);
  const d2 = Array.from(p.nodes[1].disp());
  const d3 = Array.from(p.nodes[2].disp());
  const gmax = Math.max(...[0, 1, 2].map((k) => Math.abs(d3[k] - d2[k])));
  const r = Array.from(p.m.reactions());
  const rt = Array.from(t.m.reactions());
  check("2D 约束误差 |g| ≤ 1e-6；固定端反力一致；ΣF = −ΣP", gmax <= 1e-6 && near(r[0], rt[0], 1e-5) && near(r[1], rt[1], 1e-5) && near(r[2], rt[2], 1e-5) && near(r[0] + r[3] + r[6], -5, 1e-5) && near(r[1] + r[4] + r[7], 2, 1e-5));
  // 3D 双柱轴向
  const run3 = (opts) => {
    const m = new Model({ ndm: 3, ndf: 6 });
    const nodes = [m.addNode(1, 0, 0, 0), m.addNode(2, 0, 0, H2), m.addNode(3, 2, 0, 0), m.addNode(4, 2, 0, H2)];
    nodes[0].fix("ux", "uy", "uz", "rx", "ry", "rz");
    nodes[2].fix("ux", "uy", "uz", "rx", "ry", "rz");
    const mk = (i, j) =>
      m.addElement(new ElasticBeamColumn3D({ i, j, A: 1, E: 10, G: 5, J: 1, Iy: 1, Iz: 1, transform: new Linear3D({ vecxz: [0, 1, 0] }) }));
    mk(nodes[0], nodes[1]);
    mk(nodes[2], nodes[3]);
    if (opts === undefined) m.equalDOF(nodes[1], nodes[3], [3]);
    else m.equalDOF(nodes[1], nodes[3], [3], opts);
    m.plainPattern().nodalLoad(nodes[3], { fx: 1, fy: 0.5, fz: 10, mx: 0.2, my: -0.1, mz: 0.3 });
    m.analysis("static", {}).run(1);
    return { m, nodes };
  };
  const t3 = run3(undefined);
  const p3 = run3(pen());
  let maxRel3 = 0;
  for (let i = 0; i < 4; i++) for (let k = 0; k < 6; k++) maxRel3 = Math.max(maxRel3, relErr(p3.nodes[i].disp()[k], t3.nodes[i].disp()[k]));
  const g3 = Math.abs(p3.nodes[3].disp()[2] - p3.nodes[1].disp()[2]);
  const r3 = Array.from(p3.m.reactions());
  check(`3D 双柱 uz 绑定：位移 max rel = ${maxRel3.toExponential(2)} ≤ 1e-6、|g| = ${g3.toExponential(2)}`, maxRel3 <= 1e-6 && g3 <= 1e-6);
  check("3D 固定端反力一致；ΣF = −ΣP", near(r3[2], Array.from(t3.m.reactions())[2], 1e-5) && near(r3[0] + r3[6] + r3[12] + r3[18], -1, 1e-5) && near(r3[1] + r3[7] + r3[13] + r3[19], -0.5, 1e-5) && near(r3[2] + r3[8] + r3[14] + r3[20], -10, 1e-5));
}

// ---------------------------------------------------------------------------
// 3) rigidLink bar / beam 2D / beam 3D penalty
// ---------------------------------------------------------------------------
console.log("3) rigidLink bar 2D / beam 2D 杠杆项 / beam 3D 刚体运动学");
{
  const mk = (opts) => {
    const { m, nodes } = twin2d();
    if (opts === undefined) m.rigidLink("bar", nodes[1], nodes[3]);
    else m.rigidLink("bar", nodes[1], nodes[3], opts);
    m.plainPattern().nodalLoad(nodes[3], { fx: 5, fy: -2, mz: 1.5 });
    m.analysis("static", {}).run(1);
    return { m, nodes };
  };
  const t = mk(undefined);
  const p = mk(pen());
  let maxRel = 0;
  for (let i = 0; i < 4; i++) for (let k = 0; k < 3; k++) maxRel = Math.max(maxRel, relErr(p.nodes[i].disp()[k], t.nodes[i].disp()[k]));
  const d2 = Array.from(p.nodes[1].disp());
  const d4 = Array.from(p.nodes[3].disp());
  const r = Array.from(p.m.reactions());
  const rt = Array.from(t.m.reactions());
  check(`bar 2D：位移 max rel = ${maxRel.toExponential(2)}；平动 |g| ≤ 1e-6`, maxRel <= 1e-6 && Math.abs(d4[0] - d2[0]) <= 1e-6 && Math.abs(d4[1] - d2[1]) <= 1e-6);
  check("bar 2D：转动自由（|rz2−rz4| > 1e-4）；固定端反力一致；ΣF = −ΣP", Math.abs(d4[2] - d2[2]) > 1e-4 && near(r[0], rt[0], 1e-5) && near(r[1], rt[1], 1e-5) && near(r[2], rt[2], 1e-5) && near(r[6], rt[6], 1e-5) && near(r[0] + r[3] + r[6] + r[9], -5, 1e-5) && near(r[1] + r[4] + r[7] + r[10], 2, 1e-5));
}
{
  // beam 2D：杠杆项
  const dx = 1;
  const dy = 0.5;
  const load = [5, -2, 1];
  const mk = (opts) => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, H2);
    const n3 = m.addNode(3, dx, H2 + dy);
    n1.fix("ux", "uy", "rz");
    m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 10, I: 1, transform: new Linear2D() }));
    if (opts === undefined) m.rigidLink("beam", n2, n3);
    else m.rigidLink("beam", n2, n3, opts);
    m.plainPattern().nodalLoad(n3, { fx: load[0], fy: load[1], mz: load[2] });
    m.analysis("static", {}).run(1);
    return { m, n2, n3 };
  };
  const t = mk(undefined);
  const p = mk(pen());
  let maxRel = 0;
  for (const tag of [1, 2, 3]) {
    const a = Array.from(p.m.node(tag).disp());
    const b = Array.from(t.m.node(tag).disp());
    for (let k = 0; k < 3; k++) maxRel = Math.max(maxRel, relErr(a[k], b[k]));
  }
  const d2 = Array.from(p.n2.disp());
  const d3 = Array.from(p.n3.disp());
  const g = [d3[0] - d2[0] + dy * d2[2], d3[1] - d2[1] - dx * d2[2], d3[2] - d2[2]];
  const r = Array.from(p.m.reactions());
  const coords = [
    [0, 0],
    [0, H2],
    [dx, H2 + dy],
  ];
  let mz = 0;
  coords.forEach(([x, y], i) => {
    mz += r[i * 3 + 2] + x * r[i * 3 + 1] - y * r[i * 3];
  });
  const pm = load[2] + dx * load[1] - (H2 + dy) * load[0];
  check(`beam 2D：位移 max rel = ${maxRel.toExponential(2)} ≤ 1e-6；约束 |g| ≤ 1e-6`, maxRel <= 1e-6 && Math.max(...g.map(Math.abs)) <= 1e-6);
  check("beam 2D：杠杆项可见 |uy3−uy2| > 1e-3；α·g_k = 从节点外载", Math.abs(d3[1] - d2[1]) > 1e-3 && g.every((gk, k) => near(1e8 * gk, load[k], 1e-6)));
  check("beam 2D：固定端反力一致；ΣF = −ΣP；ΣM(origin) = −ΣM_P", near(r[0], Array.from(t.m.reactions())[0], 1e-5) && near(r[1], Array.from(t.m.reactions())[1], 1e-5) && near(r[2], Array.from(t.m.reactions())[2], 1e-5) && near(r[0] + r[3] + r[6], -load[0], 1e-5) && near(r[1] + r[4] + r[7], -load[1], 1e-5) && near(mz, -pm, 1e-5));
}
{
  // beam 3D
  const offset = [1, -0.5, 0.75];
  const load = [3, -5, 8, 1.5, -2.5, 4];
  const mk = (opts) => {
    const { m, n2 } = column3d();
    const n3 = m.addNode(3, offset[0], offset[1], H2 + offset[2]);
    if (opts === undefined) m.rigidLink("beam", n2, n3);
    else m.rigidLink("beam", n2, n3, opts);
    m.plainPattern().nodalLoad(n3, { fx: load[0], fy: load[1], fz: load[2], mx: load[3], my: load[4], mz: load[5] });
    m.analysis("static", {}).run(1);
    return { m, n2, n3 };
  };
  const t = mk(undefined);
  const p = mk(pen());
  let maxRel = 0;
  for (const tag of [1, 2, 3]) {
    const a = Array.from(p.m.node(tag).disp());
    const b = Array.from(t.m.node(tag).disp());
    for (let k = 0; k < 6; k++) maxRel = Math.max(maxRel, relErr(a[k], b[k]));
  }
  const d2 = Array.from(p.n2.disp());
  const d3 = Array.from(p.n3.disp());
  const cross = [
    d2[4] * offset[2] - d2[5] * offset[1],
    d2[5] * offset[0] - d2[3] * offset[2],
    d2[3] * offset[1] - d2[4] * offset[0],
  ];
  const g = [0, 1, 2, 3, 4, 5].map((k) => (k < 3 ? d3[k] - d2[k] - cross[k] : d3[k] - d2[k]));
  const r = Array.from(p.m.reactions());
  const lever = Math.max(...[0, 1, 2].map((k) => Math.abs(d3[k] - d2[k])));
  check(`beam 3D：位移 max rel = ${maxRel.toExponential(2)} ≤ 1e-6；6 约束 |g| ≤ 1e-6`, maxRel <= 1e-6 && Math.max(...g.map(Math.abs)) <= 1e-6);
  check("beam 3D：杠杆项可见；α·g_k = 从节点外载", lever > 1e-3 && g.every((gk, k) => near(1e8 * gk, load[k], 1e-6)));
  const sf = [0, 0, 0];
  for (let i = 0; i < 3; i++) for (let k = 0; k < 3; k++) sf[k] += r[i * 6 + k];
  check("beam 3D：固定端反力一致；ΣF = −ΣP", near(r[0], Array.from(t.m.reactions())[0], 1e-5) && near(r[1], Array.from(t.m.reactions())[1], 1e-5) && near(r[2], Array.from(t.m.reactions())[2], 1e-5) && near(sf[0], -load[0], 1e-5) && near(sf[1], -load[1], 1e-5) && near(sf[2], -load[2], 1e-5));
}

// ---------------------------------------------------------------------------
// 4) 静力路径：LoadControl 算法 / DC / ArcLength / 回滚
// ---------------------------------------------------------------------------
console.log("4) 静力路径：LoadControl 算法 / DisplacementControl / ArcLength / 失败回滚");
{
  const mk = (opts) => {
    const c = chainOf(3);
    if (opts === undefined) c.m.equalDOF(c.nodes[1], c.nodes[2], [1]);
    else c.m.equalDOF(c.nodes[1], c.nodes[2], [1], opts);
    c.m.plainPattern().nodalLoad(c.nodes[2], { fx: 30 });
    return c;
  };
  for (const [label, alg] of [
    ["Linear", new Linear()],
    ["NewtonRaphson", newton()],
    ["Broyden", new Broyden()],
  ]) {
    const t = mk(undefined);
    const p = mk(pen());
    const st = t.m.analysis("static", { integrator: new LoadControl({ stepSize: 0.5 }), algorithm: alg }).run(2);
    const sp = p.m.analysis("static", { integrator: new LoadControl({ stepSize: 0.5 }), algorithm: alg }).run(2);
    const r = Array.from(p.m.reactions());
    check(`LoadControl ${label}：2 步 u 与 transformation 一致（≤1e-6）；ΣR = −30`, st.ok && sp.ok && sp.steps === 2 && relErr(p.nodes[2].disp()[0], t.nodes[2].disp()[0]) <= 1e-6 && near(r[0], -30, 1e-6) && Math.abs(r[1]) < 1e-6);
  }
  // DC
  const dc = mk(pen());
  const sdc = dc.m
    .analysis("static", { integrator: new DisplacementControl({ node: dc.nodes[1], dof: "ux", step: 0.2 }), algorithm: newtonLoose() })
    .run(2);
  check(
    `DisplacementControl：u2 = 0.4、t = 1/3、u3 = 0.4000001、ΣR = −10`,
    sdc.ok && near(dc.nodes[1].disp()[0], 0.4, 1e-7) && near(sdc.time, 1 / 3, 1e-6) && near(dc.nodes[2].disp()[0], 0.4 + 1e-7, 1e-7) && near(Array.from(dc.m.reactions()).reduce((a, b) => a + b, 0), -10, 1e-6),
  );
  // ArcLength
  const al = mk(pen());
  const sal = al.m.analysis("static", { integrator: new ArcLength({ step: 0.1 }), algorithm: newtonLoose() }).run(1);
  const u2a = al.nodes[1].disp()[0];
  const u3a = al.nodes[2].disp()[0];
  const gUnit = 30 / (25 + 1e8);
  const tWant = 0.1 / Math.hypot(1.2, 1.2 + gUnit);
  check(
    `ArcLength：t = ${sal.time.toExponential(6)}、‖Δu‖₂ = 0.1、u2 = 1.2t`,
    sal.ok && near(sal.time, tWant, 1e-7) && near(Math.hypot(u2a, u3a), 0.1, 1e-8) && near(u2a, 1.2 * tWant, 1e-7) && near(u3a, (1.2 + gUnit) * tWant, 1e-7),
  );
  // 失败回滚
  const fail = mk(pen());
  fail.m.analysis("static", {}).run(1);
  const before = fail.m.toJSON();
  const e = expectCode(
    () =>
      fail.m
        .analysis("static", { integrator: new LoadControl({ stepSize: 0.5 }), algorithm: new NewtonRaphson({ tol: 1e-15, maxIter: 1 }) })
        .run(1),
    "convergence",
  );
  check("失败步回滚：toJSON 逐字节恢复、time 不前进", e.code === "convergence" && fail.m.toJSON() === before);
}

// ---------------------------------------------------------------------------
// 5) 校验 / 混用 / 隔板冲突 / 不支持路径
// ---------------------------------------------------------------------------
console.log("5) 校验 / 混用 / 隔板冲突 / 不支持路径");
{
  const c = chainOf(3);
  const before = c.m.toJSON();
  expectCode(() => c.m.equalDOF(c.nodes[1], c.nodes[2], [1], { method: "lagrange" }), "badArgs", "unknown method");
  expectCode(() => c.m.equalDOF(c.nodes[1], c.nodes[2], [1], { method: "penalty", alpha: 0 }), "badArgs", "alpha");
  expectCode(() => c.m.equalDOF(c.nodes[1], c.nodes[2], [1], { method: "penalty", alpha: NaN }), "nonFinite", "alpha");
  expectCode(() => c.m.equalDOF(c.nodes[1], c.nodes[2], [1], { method: "penalty", alpha: Infinity }), "nonFinite", "alpha");
  expectCode(() => c.m.equalDOF(c.nodes[1], c.nodes[2], [1], { alpha: 1e8 }), "badArgs", "only allowed");
  expectCode(() => c.m.equalDOF(c.nodes[1], c.nodes[2], [1], []), "badArgs", "plain object");
  check("非法 opts 不改变状态（约束列表仍空、toJSON 逐字节一致）", JSON.parse(c.m.toJSON()).equalDofs.length === 0 && c.m.toJSON() === before);
  expectCode(() => c.m.equalDOF(c.nodes[1], c.nodes[2], [1], pen(), 123), "badArgs", "too many");
  check("多余实参（>4）→ badArgs 且不改变状态", c.m.toJSON() === before);
}
{
  const c = chainOf(3);
  c.m.equalDOF(c.nodes[1], c.nodes[2], [1], pen());
  expectCode(() => c.m.equalDOF(c.nodes[0], c.nodes[2], [1], pen()), "badArgs", "already constrained");
  expectCode(() => c.m.equalDOF(c.nodes[1], c.nodes[2], [2], pen()), "badArgs", "1-based");
  const t = twin2d();
  t.m.equalDOF(t.nodes[1], t.nodes[3], [1]);
  expectCode(() => t.m.equalDOF(t.nodes[0], t.nodes[1], [2], pen()), "badArgs", "cannot mix");
  expectCode(() => t.m.rigidLink("bar", t.nodes[0], t.nodes[2], pen()), "badArgs", "cannot mix");
  const p = twin2d();
  p.m.equalDOF(p.nodes[1], p.nodes[3], [1], pen());
  expectCode(() => p.m.rigidLink("bar", p.nodes[0], p.nodes[2]), "badArgs", "cannot mix");
  // 3D 隔板 ↔ penalty
  const build3 = () => {
    const m = new Model({ ndm: 3, ndf: 6 });
    const n1 = m.addNode(1, 0, 0, 0);
    const n2 = m.addNode(2, 1, 0, 0);
    const n3 = m.addNode(3, 1, 1, 0);
    return { m, n1, n2, n3 };
  };
  const d = build3();
  d.m.rigidDiaphragm({ direction: "z", master: d.n1, nodes: [d.n2, d.n3] });
  expectCode(() => d.m.equalDOF(d.n1, d.n2, [3], pen()), "badArgs", "cannot mix");
  const d2 = build3();
  d2.m.equalDOF(d2.n1, d2.n2, [4], pen());
  expectCode(() => d2.m.rigidDiaphragm({ direction: "z", master: d2.n1, nodes: [d2.n2, d2.n3] }), "badArgs", "cannot mix");
  // 从 dof 固定 → 求解期 badArgs
  const f = chainOf(3);
  f.nodes[2].fix("ux");
  f.m.equalDOF(f.nodes[1], f.nodes[2], [1], pen());
  f.m.plainPattern().nodalLoad(f.nodes[1], { fx: 30 });
  expectCode(() => f.m.analysis("static", {}).run(1), "badArgs", "fixed");
  check("失败求解不改状态（位移 0、time 0）", f.nodes[1].disp()[0] === 0 && f.nodes[2].disp()[0] === 0);
  // 不支持路径：transient（run(0)/run(1)）/ eigen / modalDamping / responseSpectrum → unimplemented 含 penalty
  const mk = () => {
    const c2 = chainOf(3);
    c2.m.equalDOF(c2.nodes[1], c2.nodes[2], [1], pen());
    c2.nodes[1].mass({ ux: 1 });
    c2.nodes[2].mass({ ux: 1 });
    return c2;
  };
  for (const [label, integ] of [
    ["Newmark", new Newmark()],
    ["GeneralizedAlpha", new GeneralizedAlpha({ rhoInf: 0.8 })],
  ]) {
    for (const steps of [0, 1]) {
      const c2 = mk();
      const e = expectCode(() => c2.m.analysis("transient", { dt: 0.01, integrator: integ }).run(steps), "unimplemented", "penalty");
      check(`transient ${label} run(${steps}) → unimplemented（含 penalty）`, e.code === "unimplemented");
    }
  }
  const m = mk().m;
  check("eigen → unimplemented（含 penalty）", expectCode(() => m.eigen(1), "unimplemented", "penalty").code === "unimplemented");
  check("modalDamping → unimplemented（含 penalty）", expectCode(() => m.modalDamping({ ratios: [[0, 0.05]] }), "unimplemented", "penalty").code === "unimplemented");
  check("responseSpectrum → unimplemented（含 penalty）", expectCode(() => m.responseSpectrum({ spectrum: [[0, 1], [1, 1]], direction: 0 }), "unimplemented", "penalty").code === "unimplemented");
}

// ---------------------------------------------------------------------------
// 6) 快照：往返 / 续算 / transform 字节不变 / 畸形
// ---------------------------------------------------------------------------
console.log("6) 快照：JSON/二进制往返、续算、transform 字节不变、畸形 badArgs");
{
  const build = () => {
    const m = new Model({ ndm: 3, ndf: 6 });
    const nodes = [m.addNode(1, 0, 0, 0), m.addNode(2, 0, 0, H2), m.addNode(3, 2, 0, 0), m.addNode(4, 2, 0, H2)];
    nodes[0].fix("ux", "uy", "uz", "rx", "ry", "rz");
    nodes[2].fix("ux", "uy", "uz", "rx", "ry", "rz");
    const mk = (i, j) =>
      m.addElement(new ElasticBeamColumn3D({ i, j, A: 1, E: 10, G: 5, J: 1, Iy: 1, Iz: 1, transform: new Linear3D({ vecxz: [0, 1, 0] }) }));
    mk(nodes[0], nodes[1]);
    mk(nodes[2], nodes[3]);
    m.equalDOF(nodes[1], nodes[3], [3], pen(1e8));
    m.rigidLink("bar", nodes[0], nodes[1], pen(1e6)); // 从节点 2 平动与固定主节点 1；与 equalDOF 从节点 4 不冲突
    const pat = m.plainPattern();
    pat.nodalLoad(nodes[3], { fx: 1, fy: 0.5, fz: 10, mx: 0.2, my: -0.1, mz: 0.3 });
    return m;
  };
  const run = (m, n) =>
    m.analysis("static", { integrator: new LoadControl({ stepSize: 0.2 }), algorithm: newton() }).run(n);
  const a = build();
  run(a, 5);
  const text = a.toJSON();
  const parsed = JSON.parse(text);
  check(
    "toJSON：equalDofs / rigidLinks 含 method:'penalty' + alpha",
    parsed.equalDofs[0].method === "penalty" &&
      parsed.equalDofs[0].alpha === 1e8 &&
      parsed.rigidLinks[0].method === "penalty" &&
      parsed.rigidLinks[0].alpha === 1e6,
  );
  const back = Model.fromJSON(text);
  check("fromJSON(toJSON) 逐字节一致；状态一致", back.toJSON() === text && JSON.stringify(Array.from(back.reactions())) === JSON.stringify(Array.from(a.reactions())));
  const bytes = a.saveBinary();
  const backBin = Model.loadBinary(bytes);
  check("saveBinary/loadBinary 往返（字节与 JSON 一致）", backBin.toJSON() === text && JSON.stringify(Array.from(backBin.saveBinary())) === JSON.stringify(Array.from(bytes)));
  const b = build();
  run(b, 2);
  const mid = Model.fromJSON(b.toJSON());
  run(mid, 3);
  const midBin = Model.loadBinary(b.saveBinary());
  run(midBin, 3);
  check("中途快照（2 步）→ JSON/二进制恢复 → 续 3 步 == 连续 5 步", mid.toJSON() === text && midBin.toJSON() === text);
  // transform 模型：条目形态与旧版一致（不写 method/alpha）
  const tm = new Model({ ndm: 2, ndf: 3 });
  const q1 = tm.addNode(1, 0, 0);
  const q2 = tm.addNode(2, 0, H2);
  const q3 = tm.addNode(3, 1, H2 + 0.5);
  q1.fix("ux", "uy", "rz");
  tm.addElement(new ElasticBeamColumn2D({ i: q1, j: q2, A: 1, E: 10, I: 1, transform: new Linear2D() }));
  tm.equalDOF(q2, q3, [3]);
  tm.rigidLink("bar", q2, q3);
  const tText = tm.toJSON();
  const tp = JSON.parse(tText);
  check(
    "transform 条目字节不变：无 method/alpha，结构与旧版一致",
    !tText.includes('"method"') &&
      !tText.includes('"alpha"') &&
      JSON.stringify(tp.equalDofs) === JSON.stringify([{ master: 2, slave: 3, dofs: [2] }]) &&
      JSON.stringify(tp.rigidLinks) === JSON.stringify([{ type: "bar", master: 2, slave: 3 }]) &&
      Model.fromJSON(tText).toJSON() === tText,
  );
  // 旧快照（无 equalDofs/rigidLinks）兼容
  const old = JSON.parse(tText);
  delete old.equalDofs;
  delete old.rigidLinks;
  const oldBack = Model.fromJSON(JSON.stringify(old));
  check("旧快照（无 equalDofs/rigidLinks 字段）→ 空约束兼容", JSON.parse(oldBack.toJSON()).equalDofs.length === 0);
  // 畸形快照 → badArgs
  const bad = (f, part) => {
    const v = JSON.parse(text);
    f(v);
    return expectCode(() => Model.fromJSON(JSON.stringify(v)), "badArgs", part);
  };
  check("畸形：alpha=0 → badArgs", bad((v) => (v.equalDofs[0].alpha = 0), "alpha").code === "badArgs");
  check("畸形：alpha=-1 → badArgs", bad((v) => (v.rigidLinks[0].alpha = -1), "alpha").code === "badArgs");
  check("畸形：alpha 字符串 → badArgs", bad((v) => (v.equalDofs[0].alpha = "1e8"), "alpha").code === "badArgs");
  check("畸形：未知 method → badArgs", bad((v) => (v.equalDofs[0].method = "lagrange"), "unknown constraint method").code === "badArgs");
  check("畸形：penalty 缺 alpha → badArgs", bad((v) => delete v.rigidLinks[0].alpha, "requires").code === "badArgs");
  check("畸形：transform 条目带 alpha → badArgs", bad((v) => (v.equalDofs[0].method = "transformation"), "only allowed").code === "badArgs");
  check(
    "畸形：同快照混用 transform/penalty → badArgs",
    bad(
      (v) => {
        delete v.equalDofs[0].method;
        delete v.equalDofs[0].alpha;
      },
      "cannot mix",
    ).code === "badArgs",
  );
}

console.log(`\nOK: M7-15 penalty constraints example complete (${passed}/${checks} checks).`);
