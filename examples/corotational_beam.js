// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-14 · CorotationalBeam2D 共旋弹性梁单元（2D 有限转动几何非线性）示例。
//
//   node examples/corotational_beam.js
//
// 1) 小变形极限 vs ElasticBeamColumn2D（水平/端弯矩/斜梁/轴向）与 Linear 一步语义。
// 2) 大变形悬臂端力（u_tip/L ≈ 0.055 / 0.397，对拍 OpenSees 3.8 golden）、端弯矩 90° 弯卷、
//    斜梁组合荷载、加卸载可逆、两单元链。
// 3) 刚体大平移 + 大转动（30°/90°/150°）零内力；精确切线 FD 与对称（≤1e-6 相对）。
// 4) 静力：LoadControl 7 算法 / DC 6 算法 / ArcLength / MinUnbalDispNorm。
// 5) 质量/eigen/时程 5 积分器、大变形 Newmark、modalDamping、responseSpectrum。
// 6) recorder basicForce/basicDeformation/axialForce + envelope；m.element(tag) 查询。
// 7) 校验错误（失败不改状态）与快照往返/大变形中途续算/旧快照/畸形。
import {
  Model,
  CorotationalBeam2D,
  ElasticBeamColumn2D,
  PDelta2D,
  Linear,
  NewtonRaphson,
  ModifiedNewton,
  NewtonLineSearch,
  Broyden,
  BFGS,
  KrylovNewton,
  LoadControl,
  DisplacementControl,
  ArcLength,
  MinUnbalDispNorm,
  Newmark,
  HHT,
  TRBDF2,
  GeneralizedAlpha,
  ExplicitDifference,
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
const nearVec = (a, b, tol = 1e-10) => a.length === b.length && a.every((x, i) => near(x, b[i], tol));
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
const algs = [
  ["Linear", () => new Linear()],
  ["NewtonRaphson", newton],
  ["ModifiedNewton", () => new ModifiedNewton({ tol: 1e-10, maxIter: 120 })],
  ["NewtonLineSearch", () => new NewtonLineSearch({ tol: 1e-10, maxIter: 30 })],
  ["Broyden", () => new Broyden({ tol: 1e-10, maxIter: 30 })],
  ["BFGS", () => new BFGS({ tol: 1e-10, maxIter: 30 })],
  ["KrylovNewton", () => new KrylovNewton({ tol: 1e-10, maxIter: 30, maxDim: 4 })],
];

function cantilever(rho = 0, consistent = false) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 100, 0);
  n1.fix("all");
  const opts = { i: n1, j: n2, A: 10, E: 30000, I: 100 };
  if (rho > 0) {
    opts.rho = rho;
    opts.consistent = consistent;
  }
  const el = m.addElement(new CorotationalBeam2D(opts));
  return { m, n1, n2, el };
}

function withNodeState(model, states) {
  const j = JSON.parse(model.toJSON());
  for (const n of j.nodes) {
    const s = states[n.tag];
    if (!s) continue;
    if (s.disp) n.disp = n.dispCommit = s.disp.slice();
    if (s.vel) n.vel = n.velCommit = s.vel.slice();
    if (s.accel) n.accel = n.accelCommit = s.accel.slice();
  }
  return Model.fromJSON(JSON.stringify(j));
}

// ---------------------------------------------------------------------------
// 1) 小变形极限 / Linear 语义
// ---------------------------------------------------------------------------
console.log("1) 小变形极限 vs ElasticBeamColumn2D + Linear 一步语义");
{
  const build = (corot, c2, load) => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, ...c2);
    n1.fix("all");
    if (corot) m.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
    else m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
    m.plainPattern().nodalLoad(n2, { fx: load[0], fy: load[1], mz: load[2] });
    m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() }).run(1);
    return { m, n2 };
  };
  let maxRel = 0;
  for (const [c2, load] of [
    [[100, 0], [0, -1e-5, 0]],
    [[100, 0], [0, 0, 1e-5]],
    [[60, 80], [1e-5, -2e-5, 1e-5]],
    [[100, 0], [1e-4, 0, 0]],
  ]) {
    const A = build(true, c2, load);
    const B = build(false, c2, load);
    const ua = Array.from(A.n2.disp());
    const ub = Array.from(B.n2.disp());
    for (let i = 0; i < 3; i++) maxRel = Math.max(maxRel, Math.abs(ua[i] - ub[i]) / Math.max(Math.abs(ub[i]), 1e-30));
  }
  check(`小变形 4 工况 vs ElasticBeamColumn2D：max rel = ${maxRel.toExponential(3)} ≤ 1e-9`, maxRel <= 1e-9);
  const c = cantilever();
  c.m.plainPattern().nodalLoad(c.n2, { fy: -10 });
  c.m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() }).run(1);
  check(
    "Linear = 一次切线步 = 线性梁解 uy = −P L³/(3EI) = −1.111110",
    near(c.n2.disp()[1], (-10 * 100 ** 3) / (3 * 30000 * 100), 1e-12),
    `uy = ${c.n2.disp()[1]}`,
  );
  // 直接 API：m.addCorotBeam2d(i, j, A, E, I, rho?, consistent?)
  const md = new Model({ ndm: 2, ndf: 3 });
  const a = md.addNode(1, 0, 0), b = md.addNode(2, 100, 0);
  a.fix("all");
  const e2 = md.addCorotBeam2d(a, b, 10, 30000, 100, 0.01, true);
  md.plainPattern().nodalLoad(b, { fy: -50 });
  for (let s = 0; s < 4; s++) md.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(1);
  check(
    "m.addCorotBeam2d(i,j,A,E,I,rho,consistent) 与 new CorotationalBeam2D + addElement 等价",
    e2.tag === 1 && nearVec(Array.from(b.disp()), [-0.1528874132561619, -5.5442687701137805, -0.0832059271556199], 1e-7) && md.toJSON().includes('"rho": 0.01'),
  );
  // 与 P-Δ / 线性梁对比（竖柱 L=100，轴压 P=−300，侧向 H=40，10 步）
  const col = (kind) => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 0, 100);
    n1.fix("all");
    const opts = { i: n1, j: n2, A: 10, E: 30000, I: 100 };
    if (kind === "corot") m.addElement(new CorotationalBeam2D(opts));
    else if (kind === "pdelta") m.addElement(new ElasticBeamColumn2D({ ...opts, transform: new PDelta2D() }));
    else m.addElement(new ElasticBeamColumn2D(opts));
    m.plainPattern().nodalLoad(n2, { fx: 40, fy: -300 });
    for (let s = 0; s < 10; s++) m.analysis("static", { integrator: new LoadControl({ stepSize: 0.1 }), algorithm: newton() }).run(1);
    return Array.from(n2.disp());
  };
  const uLin = col("linear"), uPd = col("pdelta"), uCo = col("corot");
  check(
    `竖柱大转动（P=−300, H=40）：Corot ux=${uCo[0].toFixed(4)} vs PΔ ${uPd[0].toFixed(4)}（${(((uCo[0] - uPd[0]) / uPd[0]) * 100).toFixed(2)}%）/ Linear ${uLin[0].toFixed(4)}`,
    near(uCo[0], 6.628240047378193, 1e-6) && near(uPd[0], 6.666666666666662, 1e-6) && near(uLin[0], 4.444444444444445, 1e-9) && Math.abs(uPd[0] - uCo[0]) > 0.01,
  );
}

// ---------------------------------------------------------------------------
// 2) 大变形 golden 对拍 / 弯卷 / 加卸载 / 链
// ---------------------------------------------------------------------------
console.log("2) 大变形（OpenSees 3.8 golden 值）/ 90° 弯卷 / 加卸载 / 两单元链");
{
  const c = cantilever();
  c.m.plainPattern().nodalLoad(c.n2, { fy: -50 });
  for (let s = 0; s < 4; s++) c.m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(1);
  check(
    "端力 Fy=−50（4 步）：u2 = [−0.15288741, −5.54426877, −0.08320593]",
    nearVec(Array.from(c.n2.disp()), [-0.1528874132561619, -5.5442687701137805, -0.0832059271556199], 1e-7),
    `u2 = ${Array.from(c.n2.disp()).map((v) => v.toFixed(6))}`,
  );
  check(
    "basicForce = [N, M1, M2] = [2.77210877, 4992.35562934, 0]",
    nearVec(Array.from(c.el.basicForce()), [2.772108769732995, 4992.355629337195, 0], 1e-8),
  );
}
{
  const c = cantilever();
  c.m.plainPattern().nodalLoad(c.n2, { fy: -400 });
  for (let s = 0; s < 8; s++) c.m.analysis("static", { integrator: new LoadControl({ stepSize: 0.125 }), algorithm: newton() }).run(1);
  const u = Array.from(c.n2.disp());
  check(
    `端力 Fy=−400（8 步）：u_tip/L = ${(Math.abs(u[1]) / 100).toFixed(4)}、θ = ${u[2].toFixed(6)} rad`,
    nearVec(u, [-8.16583123818012, -39.712373555196955, -0.6122277917459947], 1e-7) && Math.abs(Math.abs(u[1]) / 100 - 0.3971) < 1e-3,
  );
  check(
    "大变形轴力（几何拉伸）N = 158.76547（线性 0）",
    near(c.el.axialForce(), 158.76547264, 1e-6) && c.el.axialForce() > 1,
    `N = ${c.el.axialForce().toFixed(6)}`,
  );
}
{
  // 端弯矩 90° 弯卷：M = (π/2)·EI/L，20 步
  const c = cantilever();
  c.m.plainPattern().nodalLoad(c.n2, { mz: 0.5 * Math.PI * 30000 * 100 / 100 });
  for (let s = 0; s < 20; s++) c.m.analysis("static", { integrator: new LoadControl({ stepSize: 0.05 }), algorithm: newton() }).run(1);
  const u = Array.from(c.n2.disp());
  check(
    "端弯矩 90° 弯卷（20 步）：θ = π/2、u2 = [−29.28932188, 70.71067812]",
    near(u[2], Math.PI / 2, 1e-8) && nearVec(u.slice(0, 2), [-29.28932188134526, 70.71067811865474], 1e-7),
    `θ = ${u[2].toFixed(9)}`,
  );
}
{
  // 斜梁组合荷载（0,0）-(60,80)，8 步
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 60, 80);
  n1.fix("all");
  m.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
  m.plainPattern().nodalLoad(n2, { fx: 80, fy: -120, mz: 2000 });
  for (let s = 0; s < 8; s++) m.analysis("static", { integrator: new LoadControl({ stepSize: 0.125 }), algorithm: newton() }).run(1);
  check(
    "斜梁组合荷载（8 步）u2 = [9.36695114, −7.98497135, −0.16808727]",
    nearVec(Array.from(n2.disp()), [9.36695114, -7.98497135, -0.16808727], 1e-6),
  );
}
{
  // 加载→卸载可逆
  const c = cantilever();
  c.m.plainPattern().nodalLoad(c.n2, { fy: -200 });
  for (let s = 0; s < 8; s++) c.m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(1);
  const loaded = c.n2.disp()[1];
  for (let s = 0; s < 8; s++) c.m.analysis("static", { integrator: new LoadControl({ stepSize: -0.25 }), algorithm: newton() }).run(1);
  check(
    `加载→卸载可逆：loaded uy = ${loaded.toFixed(4)}，回零残差 = ${Math.max(...Array.from(c.n2.disp()).map(Math.abs)).toExponential(2)}`,
    Math.max(...Array.from(c.n2.disp()).map(Math.abs)) < 1e-10,
  );
}
{
  // 两单元链（1-2-3，端部 Fy=-200，8 步）
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 50, 0), n3 = m.addNode(3, 100, 0);
  n1.fix("all");
  m.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: 10, E: 30000, I: 100 }));
  m.addElement(new CorotationalBeam2D({ i: n2, j: n3, A: 10, E: 30000, I: 100 }));
  m.plainPattern().nodalLoad(n3, { fy: -200 });
  for (let s = 0; s < 8; s++) m.analysis("static", { integrator: new LoadControl({ stepSize: 0.125 }), algorithm: newton() }).run(1);
  check(
    "两单元链（8 步）：u3 = [−2.60315900, −21.27118865, −0.32181470]",
    nearVec(Array.from(n3.disp()), [-2.603159, -21.27118865, -0.3218147], 1e-6),
  );
}

// ---------------------------------------------------------------------------
// 3) 刚体检验 / 切线 FD
// ---------------------------------------------------------------------------
console.log("3) 刚体大转动/大平移零内力 + 切线 FD");
{
  let worst = 0;
  for (const deg of [30, 90, 150]) {
    const th = (deg * Math.PI) / 180;
    const c = Math.cos(th), s = Math.sin(th);
    const b = cantilever();
    const moved = withNodeState(b.m, {
      1: { disp: [3.5, -7.25, th] },
      2: { disp: [100 * (c - 1) + 3.5, 100 * s - 7.25, th] },
    });
    moved.systemMatrix();
    const el = moved.element(1);
    for (const v of [...el.basicForce(), ...el.force(), el.axialForce()]) worst = Math.max(worst, Math.abs(v));
    for (const v of el.basicDeformation()) worst = Math.max(worst, Math.abs(v));
  }
  check(`刚体 30°/90°/150° + 大平移：max |basicDeformation/force| = ${worst.toExponential(2)}`, worst < 1e-8);
}
{
  const st = { d: [1.2, -0.8, 0.9, 3.5, 2.0, -1.3], A: 10, E: 30000, I: 100 };
  const mk = (d) => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 3, 4);
    m.addElement(new CorotationalBeam2D({ i: n1, j: n2, A: st.A, E: st.E, I: st.I }));
    return withNodeState(m, { 1: { disp: d.slice(0, 3) }, 2: { disp: d.slice(3) } });
  };
  const base = mk(st.d);
  const coo = base.systemMatrix();
  const K = Array.from({ length: 6 }, () => new Array(6).fill(0));
  for (let i = 0; i < coo.values.length; i++) K[coo.rowIndices[i]][coo.colIndices[i]] += coo.values[i];
  let sym = 0;
  for (let r = 0; r < 6; r++) for (let c = 0; c < 6; c++) sym = Math.max(sym, Math.abs(K[r][c] - K[c][r]));
  const h = 1e-6;
  let maxRel = 0;
  for (let col = 0; col < 6; col++) {
    const dp = st.d.slice(), dm = st.d.slice();
    dp[col] += h;
    dm[col] -= h;
    const mp = mk(dp);
    mp.systemMatrix();
    const mm = mk(dm);
    mm.systemMatrix();
    const fp = mp.element(1).force();
    const fm = mm.element(1).force();
    for (let row = 0; row < 6; row++) {
      const fd = (fp[row] - fm[row]) / (2 * h);
      maxRel = Math.max(maxRel, Math.abs(fd - K[row][col]) / Math.max(Math.abs(K[row][col]), 1));
    }
  }
  check(`切线 FD 相对误差 = ${maxRel.toExponential(2)} ≤ 1e-6、对称性 |Δ| = ${sym.toExponential(2)}`, maxRel <= 1e-6 && sym < 1e-8);
}

// ---------------------------------------------------------------------------
// 4) 静力支持矩阵
// ---------------------------------------------------------------------------
console.log("4) 静力：LoadControl 7 算法 / DC 6 算法 / ArcLength / MinUnbal");
{
  const ref = cantilever();
  ref.m.plainPattern().nodalLoad(ref.n2, { fy: -10 });
  for (let s = 0; s < 4; s++) ref.m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(1);
  const uRef = Array.from(ref.n2.disp());
  let ok = true;
  for (const [name, mkAlg] of algs) {
    const b = cantilever();
    b.m.plainPattern().nodalLoad(b.n2, { fy: -10 });
    b.m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: mkAlg() }).run(1);
    if (name === "Linear") {
      // 一次切线步 = 线性解（与非线性解不同）
      ok = ok && near(b.n2.disp()[1], (-10 * 100 ** 3) / (3 * 30000 * 100), 1e-12);
    } else {
      ok = ok && nearVec(Array.from(b.n2.disp()), uRef, 1e-8);
    }
    if (!ok) throw new Error(`LoadControl/${name} failed`);
  }
  check("LoadControl 7 算法：6 非线性算法收敛同一解、Linear 为线性一步", ok);
  ok = true;
  for (const [name, mkAlg] of algs.slice(1)) {
    const b = cantilever();
    b.m.plainPattern().nodalLoad(b.n2, { fy: -10 });
    for (let s = 0; s < 3; s++)
      b.m.analysis("static", { integrator: new DisplacementControl({ node: b.n2, dof: "uy", step: -0.5 }), algorithm: mkAlg() }).run(1);
    ok = ok && near(b.n2.disp()[1], -1.5, 1e-9);
    if (!ok) throw new Error(`DC/${name} failed`);
  }
  check("DisplacementControl 6 非线性算法：uy = −1.5", ok);
  const arc = cantilever();
  arc.m.plainPattern().nodalLoad(arc.n2, { fy: -50 });
  let arcOk = true;
  for (let s = 0; s < 3; s++) {
    const ar = arc.m.analysis("static", { integrator: new ArcLength({ step: 1 }), algorithm: newton() });
    ar.run(1);
    arcOk = arcOk && near(arc.el.force()[4], -50 * ar.time, 1e-7);
  }
  check("ArcLength 3 步：平衡 f_int = λ·P", arcOk);
  const mu = cantilever();
  mu.m.plainPattern().nodalLoad(mu.n2, { fy: -50 });
  const muA = mu.m.analysis("static", {
    integrator: new MinUnbalDispNorm({ dlambda1: 0.05, Jd: 1, minLambda: 1e-5, maxLambda: 0.2 }),
    algorithm: newton(),
  });
  for (let s = 0; s < 3; s++) muA.run(1);
  check("MinUnbalDispNorm 3 步：λ = t > 0、平衡成立", muA.time > 0 && near(mu.el.force()[4], -50 * muA.time, 1e-7), `t = ${muA.time.toFixed(6)}`);
}

// ---------------------------------------------------------------------------
// 5) 质量 / eigen / 时程 / modalDamping / responseSpectrum
// ---------------------------------------------------------------------------
console.log("5) 质量/eigen/时程 5 积分器/大变形 Newmark/modalDamping/responseSpectrum");
{
  const c = cantilever(0.01, true);
  const eig = c.m.eigen(1);
  check("一致质量 eigen：λ = 3.744057646126（与 OpenSees 3.8 一致）", near(eig.eigenvalues[0], 3.744057646126131, 1e-11), `λ = ${eig.eigenvalues[0].toFixed(12)}`);

  // 轴向 SDOF：一致质量 ω = 30
  const m0 = new Model({ ndm: 2, ndf: 3 });
  const a = m0.addNode(1, 0, 0), b = m0.addNode(2, 100, 0);
  a.fix("all");
  b.fix("uy", "rz");
  m0.addElement(new CorotationalBeam2D({ i: a, j: b, A: 10, E: 30000, I: 100, rho: 0.01, consistent: true }));
  const ints = [
    ["Newmark", () => new Newmark(), 2e-3],
    ["HHT", () => new HHT({ alpha: 0.9 }), 5e-3],
    ["TRBDF2", () => new TRBDF2(), 5e-3],
    ["GeneralizedAlpha", () => new GeneralizedAlpha({ rhoInf: 1 }), 2e-3],
  ];
  let ok = true;
  let worst = 0;
  for (const [name, mkInteg, tol] of ints) {
    const mv = withNodeState(m0, { 2: { disp: [1, 0, 0], vel: [0, 0, 0], accel: [-900, 0, 0] } });
    const nv = mv.node(2);
    const an = mv.analysis("transient", { dt: 0.001, integrator: mkInteg(), algorithm: newton() });
    let err = 0;
    for (let k = 1; k <= 600; k++) {
      an.run(1);
      err = Math.max(err, Math.abs(nv.disp()[0] - Math.cos(30 * k * 0.001)));
    }
    worst = Math.max(worst, err);
    ok = ok && err <= tol;
    if (!ok) throw new Error(`${name} err = ${err}`);
  }
  // ExplicitDifference（集中质量，ω = √600）
  const m0l = new Model({ ndm: 2, ndf: 3 });
  const al = m0l.addNode(1, 0, 0), bl = m0l.addNode(2, 100, 0);
  al.fix("all");
  bl.fix("uy", "rz");
  m0l.addElement(new CorotationalBeam2D({ i: al, j: bl, A: 10, E: 30000, I: 100, rho: 0.01, consistent: false }));
  const ml = withNodeState(m0l, { 2: { disp: [1, 0, 0], vel: [0, 0, 0], accel: [-600, 0, 0] } });
  const nl = ml.node(2);
  const anl = ml.analysis("transient", { dt: 0.001, integrator: new ExplicitDifference(), algorithm: newton() });
  let errE = 0;
  for (let k = 1; k <= 440; k++) {
    anl.run(1);
    errE = Math.max(errE, Math.abs(nl.disp()[0] - Math.cos(Math.sqrt(600) * k * 0.001)));
  }
  ok = ok && errE <= 2e-3;
  check(`时程 5 积分器（一致/集中质量轴向 SDOF）：max err = ${Math.max(worst, errE).toExponential(3)}`, ok);

  // 大变形 Newmark：u0 = −20 释放振动（非线性 vs 线性差异显著）
  const big = (corot) => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0);
    n1.fix("all");
    const opts = { i: n1, j: n2, A: 10, E: 30000, I: 100, rho: 0.01, consistent: true };
    m.addElement(corot ? new CorotationalBeam2D(opts) : new ElasticBeamColumn2D(opts));
    return withNodeState(m, { 2: { disp: [0, -20, 0] } });
  };
  const bc = big(true), blin = big(false);
  const ac = bc.analysis("transient", { dt: 0.02, integrator: new Newmark(), algorithm: newton() });
  const al2 = blin.analysis("transient", { dt: 0.02, integrator: new Newmark(), algorithm: newton() });
  let maxDiff = 0;
  for (let k = 0; k < 60; k++) {
    ac.run(1);
    al2.run(1);
    maxDiff = Math.max(maxDiff, Math.abs(bc.node(2).disp()[1] - blin.node(2).disp()[1]));
  }
  check(`大变形 Newmark（u0=−20）：非线性 vs 线性 max |Δuy| = ${maxDiff.toFixed(3)}`, maxDiff > 0.05 && Math.abs(bc.node(2).disp()[1]) < 30);

  // modalDamping + responseSpectrum
  const mk = (damped) => {
    const b = cantilever(0.01, true);
    const mv = withNodeState(b.m, { 2: { disp: [0, -1e-3, 0] } });
    if (damped) mv.modalDamping({ ratios: [[0, 0.2]] });
    return mv;
  };
  const envOf = (damped) => {
    const mv = mk(damped);
    const n2 = mv.node(2);
    const an = mv.analysis("transient", { dt: 0.02, integrator: new Newmark(), algorithm: newton() });
    let e = 0;
    for (let k = 0; k < 240; k++) {
      an.run(1);
      if (an.time >= 3.5) e = Math.max(e, Math.abs(n2.disp()[1]));
    }
    return e;
  };
  const free = envOf(false), damp = envOf(true);
  check(`modalDamping ζ=0.2：包络 ${damp.toExponential(2)} < 0.5 × 无阻尼 ${free.toExponential(2)}`, damp < 0.5 * free);
  const rs = cantilever(0.01, true).m.responseSpectrum({ spectrum: [[0.01, 1], [10, 1]], direction: 1, numModes: 2, combine: "SRSS" });
  check("responseSpectrum（direction=1、2 模态 SRSS）：tip uy 非零、基底剪力 > 0", rs.numModes === 2 && rs.combined.displacements[4] !== 0 && rs.combined.baseShear > 0);
}

// ---------------------------------------------------------------------------
// 6) recorder / element 查询
// ---------------------------------------------------------------------------
console.log("6) recorder basicForce/basicDeformation/axialForce + envelope；m.element(tag) 查询");
{
  const c = cantilever();
  c.m.plainPattern().nodalLoad(c.n2, { fy: -50 });
  const rb = c.m.recorder({ element: c.el, field: "basicForce", component: 1 });
  const rd = c.m.recorder({ element: c.el, field: "basicDeformation", component: 1 });
  const ra = c.m.recorder({ element: c.el, field: "axialForce" });
  const env = c.m.envelopeRecorder({ element: c.el, field: "axialForce" });
  let ok = true;
  for (let s = 1; s <= 4; s++) {
    c.m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() }).run(1);
    ok = ok && rb.values()[s - 1] === c.el.basicForce()[1] && rd.values()[s - 1] === c.el.basicDeformation()[1] && ra.values()[s - 1] === c.el.axialForce();
  }
  check("recorder：basicForce[1]/basicDeformation[1]/axialForce 4 步逐位等于单元查询", ok);
  const elq = c.m.element(1);
  check(
    `m.element(1) 查询：force 6 元、basicForce = [N, M1, M2]、envelope absMax = ${env.absMax().toFixed(6)}`,
    elq.force().length === 6 && elq.basicForce().length === 3 && near(env.absMax(), c.el.axialForce(), 1e-12),
  );
}

// ---------------------------------------------------------------------------
// 7) 校验错误 / 快照
// ---------------------------------------------------------------------------
console.log("7) 校验错误（失败不改状态）+ 快照往返/续算/旧快照/畸形");
{
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0), n3 = m.addNode(3, 0, 0);
  expectCode(() => new CorotationalBeam2D({ i: n1, j: n2, A: 1, E: 1, I: 1, bogus: 1 }), "badArgs", "unknown");
  expectCode(() => new CorotationalBeam2D({ i: n1, j: n2, A: 0, E: 1, I: 1 }), "badArgs");
  expectCode(() => new CorotationalBeam2D({ i: n1, j: n2, A: 1, E: NaN, I: 1 }), "nonFinite");
  const before = m.toJSON();
  expectCode(() => m.addElement(new CorotationalBeam2D({ i: n1, j: n1, A: 1, E: 1, I: 1 })), "badArgs", "i and j");
  expectCode(() => m.addCorotBeam2d(n1, n3, 1, 1, 1), "badArgs", "zero length");
  expectCode(() => m.addCorotBeam2d(n1, n2, 1, 1, 1, -1), "badArgs");
  check("校验错误：未知键 / A=0 / NaN / i==j / 重合节点 / rho<0 且失败不改状态", m.toJSON() === before);
  const m3 = new Model({ ndm: 3, ndf: 6 });
  const a3 = m3.addNode(1, 0, 0, 0), b3 = m3.addNode(2, 100, 0, 0);
  expectCode(() => m3.addCorotBeam2d(a3, b3, 1, 1, 1), "badArgs");
  check("ndm=3/ndf=6 模型 → badArgs", true);
}
{
  const build = () => {
    const c = cantilever(0.01, true);
    c.m.plainPattern().nodalLoad(c.n2, { fy: -400 });
    return c.m;
  };
  const step = (m) => m.analysis("static", { integrator: new LoadControl({ stepSize: 0.125 }), algorithm: newton() }).run(1);
  const cont = build();
  for (let s = 0; s < 8; s++) step(cont);
  const m = build();
  for (let s = 0; s < 4; s++) step(m);
  const text = m.toJSON();
  const rj = Model.fromJSON(text);
  const bytes = m.saveBinary();
  const rb = Model.loadBinary(bytes);
  const roundtrip = rj.toJSON() === text && rb.toJSON() === text && nearVec(Array.from(rb.saveBinary()), Array.from(bytes), 0);
  check("快照：JSON/binary 往返逐字节一致", roundtrip && text.includes('"type": "CorotationalBeam2D"'));
  for (let s = 0; s < 4; s++) {
    step(m);
    step(rj);
    step(rb);
  }
  check(
    "大变形第 4 步快照 → 恢复续算 4 步 == 连续 8 步（JSON/binary 逐字节）",
    m.toJSON() === cont.toJSON() && rj.toJSON() === cont.toJSON() && rb.toJSON() === cont.toJSON(),
  );
  // 旧快照（无该单元类型）：线性梁模型往返不变
  const old = new Model({ ndm: 2, ndf: 3 });
  const o1 = old.addNode(1, 0, 0), o2 = old.addNode(2, 100, 0);
  o1.fix("all");
  old.addElement(new ElasticBeamColumn2D({ i: o1, j: o2, A: 10, E: 30000, I: 100 }));
  old.plainPattern().nodalLoad(o2, { fy: -1 });
  old.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() }).run(1);
  const oj = old.toJSON();
  check("旧快照兼容（无 CorotationalBeam2D 记录，往返不变）", !oj.includes("CorotationalBeam2D") && Model.fromJSON(oj).toJSON() === oj);
  // 畸形
  const bad = (mut) => {
    const v = JSON.parse(text);
    mut(v);
    expectCode(() => Model.fromJSON(JSON.stringify(v)), "badArgs");
  };
  bad((v) => (v.elements[0].type = "CorotationalBeam2DX"));
  bad((v) => (v.elements[0].A = 0));
  bad((v) => delete v.elements[0].rho);
  bad((v) => (v.elements[0].i = 99));
  bad((v) => (v.elements[0].state.basicForce = [0, 0]));
  bad((v) => (v.elements[0].state.extra = 1));
  check("畸形快照（未知 type / A=0 / 缺 rho / 缺节点 / 短 state / 未知键）→ badArgs", true);
}

console.log(`\nOK: M7-14 CorotationalBeam2D example complete (${passed}/${checks} checks).`);
