// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-08 · modalDamping（按振型指定阻尼比）示例：C = M Φ diag(2 ζ_i ω_i) Φᵀ M。
//
//   node examples/modal_damping.js
//
// 1) 2-DOF 串联弹簧-质量链（k=100, m=1）解析：ω1/ω2、模态隔离（只激励单模态）、衰减包络、O(dt²) 收敛。
// 2) 与 Rayleigh 2 参数（αM, βK 使 ζ_i 相同）等价：Newmark / HHT / TRBDF2 / GeneralizedAlpha(ρ∞=0.8/1)。
// 3) 四隐式积分器衰减率对照解析 + iterations/norms；run(1) 循环 vs run(n)。
// 4) GA 首步 a0 含 C·v0（v0≠0）与反力含 C·v（自由 dof 平衡残差、固定端反力）。
// 5) 互斥（modalDamping ↔ rayleigh）、clearModalDamping、快照拒绝（toJSON/saveBinary）、Explicit 拒绝、错误码。
// 6) 悬臂梁（一致质量）模态阻尼；Steel01 屈服后重新 modalDamping（模态基绑定调用时刻切线）。
import {
  Model,
  Truss,
  Elastic,
  Steel01,
  Newmark,
  HHT,
  TRBDF2,
  GeneralizedAlpha,
  ExplicitDifference,
  Linear,
  NewtonRaphson,
  ConstantSeries,
  ElasticBeamColumn2D,
  LoadControl,
} from "fea.js";

let checks = 0;
let passed = 0;
function check(name, ok, detail) {
  checks++;
  if (!ok) throw new Error(`CHECK FAILED: ${name} — ${detail}`);
  passed++;
  console.log(`  [ok] ${name}${detail ? " — " + detail : ""}`);
}

const newton = (tol = 1e-10, maxIter = 30) => new NewtonRaphson({ tol, maxIter });
const K_SPRING = 100;

/** 2-DOF 串联链：节点 1 全固；节点 2/3 仅 ux 自由、m=1；两根 Truss k=100 → K=[[200,-100],[-100,100]], M=I。 */
function buildChain2() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  const n3 = m.addNode(3, 2, 0);
  n1.fix("all");
  for (const n of [n2, n3]) {
    n.fix("uy");
    n.mass({ ux: 1 });
  }
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: K_SPRING }) }));
  m.addElement(new Truss({ i: n2, j: n3, A: 1, material: new Elastic({ E: K_SPRING }) }));
  return m;
}

function setFreeState(model, u, v, a) {
  const j = JSON.parse(model.toJSON());
  const rows = [
    [u[0], v[0], a[0]],
    [u[1], v[1], a[1]],
  ];
  for (let k = 0; k < 2; k++) {
    const n = j.nodes.find((x) => x.tag === 2 + k);
    const [uu, vv, aa] = rows[k];
    n.disp[0] = uu;
    n.dispCommit[0] = uu;
    n.vel[0] = vv;
    n.velCommit[0] = vv;
    n.accel[0] = aa;
    n.accelCommit[0] = aa;
  }
  return Model.fromJSON(JSON.stringify(j));
}

const freeDisp = (m) => [m.node(2).disp()[0], m.node(3).disp()[0]];
const freeVel = (m) => [m.node(2).vel()[0], m.node(3).vel()[0]];
const freeAccel = (m) => [m.node(2).accel()[0], m.node(3).accel()[0]];
function maxDiff(a, b) {
  let d = 0;
  for (let i = 0; i < a.length; i++) d = Math.max(d, Math.abs(a[i] - b[i]));
  return d;
}

function expectCode(fn, code) {
  try {
    fn();
  } catch (e) {
    if (e && e.name === "FeaError" && e.code === code) return e.message;
    throw new Error(`expected FeaError ${code}, got ${e && e.name}:${e && e.code} ${e && e.message}`);
  }
  throw new Error(`expected FeaError ${code}, but call succeeded`);
}

// 解析：λ = 150 ∓ 50√5；ω = √λ；M-归一振型 φ_i = [1, 2 − λ_i/100] / norm
const s5 = Math.sqrt(5);
const lambda = [150 - 50 * s5, 150 + 50 * s5];
const omega = [Math.sqrt(lambda[0]), Math.sqrt(lambda[1])];
const phi = lambda.map((lam) => {
  const r = 2 - lam / K_SPRING;
  const n = Math.sqrt(1 + r * r);
  return [1 / n, r / n];
});
function analyticFree(zeta, q0, t) {
  const u = [0, 0];
  for (let i = 0; i < 2; i++) {
    const wd = omega[i] * Math.sqrt(1 - zeta[i] * zeta[i]);
    const q =
      Math.exp(-zeta[i] * omega[i] * t) *
      q0[i] *
      (Math.cos(wd * t) + ((zeta[i] * omega[i]) / wd) * Math.sin(wd * t));
    for (let j = 0; j < 2; j++) u[j] += phi[i][j] * q;
  }
  return u;
}

// ---------------------------------------------------------------------------
console.log(`1) 2-DOF 链解析：ω1 = ${omega[0].toFixed(9)}, ω2 = ${omega[1].toFixed(9)}；ζ1=0.05, ζ2=0.02`);
{
  const e = buildChain2().eigen(2);
  check(
    "eigen 与解析频率一致",
    Math.abs(e.frequencies[0] - omega[0]) < 1e-10 && Math.abs(e.frequencies[1] - omega[1]) < 1e-10,
    `λ=[${e.eigenvalues[0].toFixed(6)}, ${e.eigenvalues[1].toFixed(6)}]`,
  );
  // 模态隔离：初始位移 = φ1（一致 a0 = −ω1²φ1），只阻尼模态 1（ζ2 设 0.37 但未被激励）
  const zetaMix = [0.05, 0.37];
  const u0 = [phi[0][0], phi[0][1]];
  let m = setFreeState(buildChain2(), u0, [0, 0], [-(omega[0] ** 2) * u0[0], -(omega[0] ** 2) * u0[1]]);
  m.modalDamping({ ratios: [[0, zetaMix[0]], [1, zetaMix[1]]] });
  const dt = 0.002;
  let maxErr = 0;
  let maxOther = 0;
  for (let k = 0; k < 1000; k++) {
    m.analysis("transient", { dt, integrator: new Newmark(), algorithm: new Linear() }).run(1);
    const u = freeDisp(m);
    const ex = analyticFree(zetaMix, [1, 0], (k + 1) * dt);
    maxErr = Math.max(maxErr, Math.abs(u[0] - ex[0]), Math.abs(u[1] - ex[1]));
    maxOther = Math.max(maxOther, Math.abs(phi[1][0] * u[0] + phi[1][1] * u[1]));
  }
  const qEnd = phi[0][0] * freeDisp(m)[0] + phi[0][1] * freeDisp(m)[1];
  const env = Math.exp(-zetaMix[0] * omega[0] * 2.0);
  console.log(
    `   模态隔离（初始 u=φ1，t=2.0）: max|u−u_exact|=${maxErr.toExponential(3)}, max|q2|=${maxOther.toExponential(2)}, |q1(T)|=${Math.abs(qEnd).toFixed(6)} ≤ e^(−ζ1ω1T)=${env.toFixed(6)}`,
  );
  check("模态 1 隔离（模态 2 坐标≈0）", maxOther < 1e-10, `max|q2|=${maxOther.toExponential(2)}`);
  check("模态 1 衰减包络", Math.abs(qEnd) <= env * 1.05, `|q1(T)|=${Math.abs(qEnd).toFixed(6)}`);
  check("解析对照（Newmark，一致 a0，O(dt²)）", maxErr < 2e-4, `max|u−u_exact|=${maxErr.toExponential(2)}`);
  // 模态 2 隔离
  let m2 = setFreeState(
    buildChain2(),
    [phi[1][0], phi[1][1]],
    [0, 0],
    [-(omega[1] ** 2) * phi[1][0], -(omega[1] ** 2) * phi[1][1]],
  );
  m2.modalDamping({ ratios: [[0, 0.37], [1, 0.02]] });
  let maxErr2 = 0;
  let maxOther2 = 0;
  for (let k = 0; k < 1000; k++) {
    m2.analysis("transient", { dt, integrator: new Newmark(), algorithm: new Linear() }).run(1);
    const u = freeDisp(m2);
    const ex = analyticFree([0.37, 0.02], [0, 1], (k + 1) * dt);
    maxErr2 = Math.max(maxErr2, Math.abs(u[0] - ex[0]), Math.abs(u[1] - ex[1]));
    maxOther2 = Math.max(maxOther2, Math.abs(phi[0][0] * u[0] + phi[0][1] * u[1]));
  }
  console.log(`   模态 2 隔离: max|u−u_exact|=${maxErr2.toExponential(3)}, max|q1|=${maxOther2.toExponential(2)}`);
  check("模态 2 隔离（模态 1 坐标≈0）", maxOther2 < 1e-10, `max|q1|=${maxOther2.toExponential(2)}`);
  check("模态 2 解析对照", maxErr2 < 4e-3, `max|u−u_exact|=${maxErr2.toExponential(2)}`);
  // O(dt²) 收敛
  const errs = [];
  for (const dtx of [0.004, 0.002, 0.001]) {
    let mm = setFreeState(
      buildChain2(),
      [phi[0][0], phi[0][1]],
      [0, 0],
      [-(omega[0] ** 2) * phi[0][0], -(omega[0] ** 2) * phi[0][1]],
    );
    mm.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] });
    const n = Math.round(1 / dtx);
    let e2 = 0;
    for (let k = 0; k < n; k++) {
      mm.analysis("transient", { dt: dtx, integrator: new Newmark(), algorithm: new Linear() }).run(1);
      const ex = analyticFree([0.05, 0.02], [1, 0], (k + 1) * dtx);
      const u = freeDisp(mm);
      e2 = Math.max(e2, Math.abs(u[0] - ex[0]), Math.abs(u[1] - ex[1]));
    }
    errs.push(e2);
  }
  console.log(
    `   dt=0.004/0.002/0.001 误差: ${errs.map((x) => x.toExponential(3)).join(" / ")}（比值 ${(errs[0] / errs[1]).toFixed(3)} / ${(errs[1] / errs[2]).toFixed(3)}）`,
  );
  check(
    "O(dt²) 收敛（误差比 ≈4）",
    errs[0] / errs[1] > 3.9 && errs[1] / errs[2] > 3.9,
    `ratios=${(errs[0] / errs[1]).toFixed(2)}/${(errs[1] / errs[2]).toFixed(2)}`,
  );
}

// ---------------------------------------------------------------------------
console.log("\n2) 与 Rayleigh 2 参数等价（ζ_i = αM/(2ω_i) + βK·ω_i/2）：四隐式积分器");
const zeta = [0.05, 0.02];
const alphaM = (2 * omega[0] * omega[1] * (zeta[0] * omega[1] - zeta[1] * omega[0])) / (omega[1] ** 2 - omega[0] ** 2);
const betaK = (2 * (zeta[1] * omega[1] - zeta[0] * omega[0])) / (omega[1] ** 2 - omega[0] ** 2);
console.log(`   αM=${alphaM.toFixed(12)}, βK=${betaK.toExponential(6)}（ζ1=${(alphaM / (2 * omega[0]) + (betaK * omega[0]) / 2).toFixed(12)}, ζ2=${(alphaM / (2 * omega[1]) + (betaK * omega[1]) / 2).toFixed(12)}）`);
{
  const u0 = [0.3, -0.2];
  const v0 = [0.1, 0.05];
  const dt = 0.01;
  const steps = 60;
  const integrators = [
    ["Newmark", new Newmark()],
    ["HHT(0.9)", new HHT({ alpha: 0.9 })],
    ["TRBDF2", new TRBDF2()],
    ["GA(ρ∞=0.8)", new GeneralizedAlpha({ rhoInf: 0.8 })],
    ["GA(ρ∞=1.0)", new GeneralizedAlpha({ rhoInf: 1.0 })],
  ];
  for (const [name, integ] of integrators) {
    const a = setFreeState(buildChain2(), u0, v0, [0, 0]);
    a.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
    const b = setFreeState(buildChain2(), u0, v0, [0, 0]);
    b.rayleigh({ alphaM, betaK });
    let maxD = 0;
    for (let k = 0; k < steps; k++) {
      a.analysis("transient", { dt, integrator: integ, algorithm: new Linear() }).run(1);
      b.analysis("transient", { dt, integrator: integ, algorithm: new Linear() }).run(1);
      maxD = Math.max(
        maxD,
        maxDiff(freeDisp(a), freeDisp(b)),
        maxDiff(freeVel(a), freeVel(b)),
        maxDiff(freeAccel(a), freeAccel(b)),
      );
      const ra = a.reactions();
      const rb = b.reactions();
      maxD = Math.max(maxD, Math.abs(ra[2] - rb[2]), Math.abs(ra[4] - rb[4]));
    }
    console.log(`   ${name.padEnd(12)} modal vs Rayleigh max|Δ(u,v,a,R_free)|=${maxD.toExponential(3)}`);
    check(`${name}: 与等价 Rayleigh 一致（≤1e-9）`, maxD <= 1e-9, `max diff=${maxD.toExponential(2)}`);
  }
}

// ---------------------------------------------------------------------------
console.log("\n3) 四隐式积分器衰减对照解析（ζ=[0.06,0.03]，dt=0.002，1000 步 t=2.0）");
{
  const zeta3 = [0.06, 0.03];
  const u0 = [phi[0][0], phi[0][1]];
  const a0 = [-(omega[0] ** 2) * u0[0], -(omega[0] ** 2) * u0[1]];
  const integrators = [
    ["Newmark", new Newmark()],
    ["HHT(0.9)", new HHT({ alpha: 0.9 })],
    ["TRBDF2", new TRBDF2()],
    ["GA(ρ∞=0.8)", new GeneralizedAlpha({ rhoInf: 0.8 })],
  ];
  for (const [name, integ] of integrators) {
    const m = setFreeState(buildChain2(), u0, [0, 0], a0);
    m.modalDamping({ ratios: [[0, zeta3[0]], [1, zeta3[1]]] });
    let maxErr = 0;
    let maxIt = 0;
    let maxNorm = 0;
    for (let k = 0; k < 1000; k++) {
      const r = m.analysis("transient", { dt: 0.002, integrator: integ, algorithm: newton() }).run(1);
      maxIt = Math.max(maxIt, r.iterations[0]);
      maxNorm = Math.max(maxNorm, Math.abs(r.norms[0]));
      const ex = analyticFree(zeta3, [1, 0], (k + 1) * 0.002);
      const u = freeDisp(m);
      maxErr = Math.max(maxErr, Math.abs(u[0] - ex[0]), Math.abs(u[1] - ex[1]));
    }
    console.log(
      `   ${name.padEnd(12)} max|u−u_exact|=${maxErr.toExponential(3)}, iterations max=${maxIt}, norms max=${maxNorm.toExponential(2)}, |q1(T)|=${Math.abs(phi[0][0] * freeDisp(m)[0] + phi[0][1] * freeDisp(m)[1]).toFixed(6)}`,
    );
    check(`${name}: 衰减与解析一致`, maxErr < 2e-3, `max|u−u_exact|=${maxErr.toExponential(2)}`);
    check(`${name}: iterations/norms 合理`, maxIt >= 1 && maxIt <= 8 && maxNorm < 1e-8, `it=${maxIt}, norm=${maxNorm.toExponential(1)}`);
  }
  // run(1) 循环 vs run(n)（GA + TRBDF2）
  for (const [name, integ] of [
    ["Newmark", new Newmark()],
    ["TRBDF2", new TRBDF2()],
    ["GA(ρ∞=0.8)", new GeneralizedAlpha({ rhoInf: 0.8 })],
  ]) {
    const mk = () => {
      const m = setFreeState(buildChain2(), [0.25, 0.1], [-0.05, 0.08], [0, 0]);
      m.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
      return m;
    };
    const a = mk();
    a.analysis("transient", { dt: 0.01, integrator: integ, algorithm: newton() }).run(8);
    const b = mk();
    for (let k = 0; k < 8; k++) {
      b.analysis("transient", { dt: 0.01, integrator: integ, algorithm: newton() }).run(1);
    }
    const d = Math.max(maxDiff(freeDisp(a), freeDisp(b)), maxDiff(freeVel(a), freeVel(b)), maxDiff(freeAccel(a), freeAccel(b)));
    console.log(`   ${name.padEnd(12)} run(1)×8 vs run(8) max diff=${d.toExponential(1)}`);
    check(`${name}: run(1) 循环 == run(n)`, d === 0, `diff=${d}`);
  }
}

// ---------------------------------------------------------------------------
console.log("\n4) GA 首步 a0 含 C·v0（v0≠0）与反力含 C·v");
{
  // 2×2 独立参考：GA 加权方程 + Newmark 运动学（M = I）
  const k = [
    [2 * K_SPRING, -K_SPRING],
    [-K_SPRING, K_SPRING],
  ];
  const cModal = [
    [0, 0],
    [0, 0],
  ];
  for (let i = 0; i < 2; i++) {
    const ck = 2 * zeta[i] * omega[i];
    for (let a = 0; a < 2; a++) for (let b = 0; b < 2; b++) cModal[a][b] += ck * phi[i][a] * phi[i][b];
  }
  const mmul = (A, x) => [A[0][0] * x[0] + A[0][1] * x[1], A[1][0] * x[0] + A[1][1] * x[1]];
  const msolve = (A, b) => {
    const det = A[0][0] * A[1][1] - A[0][1] * A[1][0];
    return [(b[0] * A[1][1] - A[0][1] * b[1]) / det, (A[0][0] * b[1] - b[0] * A[1][0]) / det];
  };
  function gaRef(ga, u, v, a, dt, pn, pn1) {
    const { alphaM: am, alphaF: af, gamma, beta } = ga;
    const a0 = 1 / (beta * dt * dt);
    const a1 = gamma / (beta * dt);
    const a2 = 1 / (beta * dt);
    const a3 = 1 / (2 * beta) - 1;
    const cv = 1 - gamma / beta;
    const ca = dt * (1 - gamma / (2 * beta));
    const wm = 1 - am;
    const wf = 1 - af;
    const keff = [
      [wf * k[0][0] + wf * a1 * cModal[0][0] + wm * a0, wf * k[0][1] + wf * a1 * cModal[0][1]],
      [wf * k[1][0] + wf * a1 * cModal[1][0], wf * k[1][1] + wf * a1 * cModal[1][1] + wm * a0],
    ];
    const constM = [
      wm * (-a0 * u[0] - a2 * v[0] - a3 * a[0]) + am * a[0],
      wm * (-a0 * u[1] - a2 * v[1] - a3 * a[1]) + am * a[1],
    ];
    const cConst = mmul(cModal, [-a1 * u[0] + cv * v[0] + ca * a[0], -a1 * u[1] + cv * v[1] + ca * a[1]]);
    const cv0 = mmul(cModal, v);
    const ku = mmul(k, u);
    const rhs = [0, 1].map((i) => wf * pn1[i] + af * pn[i] - (constM[i] + wf * cConst[i] + af * cv0[i] + af * ku[i]));
    const un = msolve(keff, rhs);
    const an = [a0 * (un[0] - u[0]) - a2 * v[0] - a3 * a[0], a0 * (un[1] - u[1]) - a2 * v[1] - a3 * a[1]];
    const vn = [a1 * (un[0] - u[0]) + cv * v[0] + ca * a[0], a1 * (un[1] - u[1]) + cv * v[1] + ca * a[1]];
    return [un, vn, an];
  }
  const ga = new GeneralizedAlpha({ rhoInf: 0.8 });
  const dt = 0.01;
  const p0 = [0.2, -0.1];
  const u0 = [0, 0];
  const v0 = [0.3, -0.2];
  const mk = (kind) => {
    let m = setFreeState(buildChain2(), u0, v0, [0, 0]);
    const pat = m.plainPattern(new ConstantSeries({ factor: 1 }));
    pat.nodalLoad(m.node(2), { fx: p0[0] });
    pat.nodalLoad(m.node(3), { fx: p0[1] });
    if (kind === "modal") m.modalDamping({ ratios: [[0, zeta[0]], [1, zeta[1]]] });
    if (kind === "rayleigh") m.rayleigh({ alphaM, betaK });
    return m;
  };
  const m = mk("modal");
  m.analysis("transient", { dt, integrator: ga, algorithm: new Linear() }).run(1);
  const cv0 = mmul(cModal, v0);
  const a0 = [p0[0] - cv0[0], p0[1] - cv0[1]]; // a0 = M⁻¹(P0 − C v0 − f_int(u0))
  const [un, vn, an] = gaRef(ga, u0, v0, a0, dt, p0, p0);
  const [un2, , an2] = gaRef(ga, u0, v0, p0, dt, p0, p0); // 若 a0 不含 C v0
  const dRef = Math.max(maxDiff(freeDisp(m), un), maxDiff(freeVel(m), vn), maxDiff(freeAccel(m), an));
  console.log(
    `   a0=[${a0[0].toFixed(6)}, ${a0[1].toFixed(6)}]（C v0=[${cv0[0].toExponential(3)}, ${cv0[1].toExponential(3)}]）；模型 vs 独立参考 max|Δ|=${dRef.toExponential(3)}；a0 含/不含 C v0 的 a1 差=${maxDiff(an, an2).toExponential(3)}`,
  );
  check("GA 首步 a0 含 C·v0（与独立参考 ≤1e-12）", dRef < 1e-12, `dRef=${dRef.toExponential(2)}`);
  check("a0 的阻尼项真实生效（a1 差>1e-2）", maxDiff(an, an2) > 1e-2, `Δa1=${maxDiff(an, an2).toExponential(2)}`);
  const r = mk("rayleigh");
  r.analysis("transient", { dt, integrator: ga, algorithm: new Linear() }).run(1);
  const dRay = Math.max(maxDiff(freeDisp(m), freeDisp(r)), maxDiff(freeVel(m), freeVel(r)), maxDiff(freeAccel(m), freeAccel(r)));
  check("GA 首步 modal vs 等价 Rayleigh（≤1e-9）", dRay <= 1e-9, `diff=${dRay.toExponential(2)}`);

  // 反力含 C v：自由振动 40 步；自由 dof 反力 = K u + M a + C v ≈ 0 且与解析 C 一致
  const zeta2 = [0.06, 0.02];
  const c2 = [
    [0, 0],
    [0, 0],
  ];
  for (let i = 0; i < 2; i++) {
    const ck = 2 * zeta2[i] * omega[i];
    for (let a = 0; a < 2; a++) for (let b = 0; b < 2; b++) c2[a][b] += ck * phi[i][a] * phi[i][b];
  }
  let f = setFreeState(buildChain2(), [phi[0][0], phi[0][1]], [0, 0], [-(omega[0] ** 2) * phi[0][0], -(omega[0] ** 2) * phi[0][1]]);
  f.modalDamping({ ratios: [[0, zeta2[0]], [1, zeta2[1]]] });
  let maxRes = 0;
  let maxCv = 0;
  for (let step = 0; step < 40; step++) {
    f.analysis("transient", { dt: 0.002, integrator: new Newmark(), algorithm: newton() }).run(1);
    const u = freeDisp(f);
    const v = freeVel(f);
    const a = freeAccel(f);
    const ku = mmul(k, u);
    const cv = mmul(c2, v);
    const rAll = f.reactions();
    maxRes = Math.max(maxRes, Math.abs(ku[0] + a[0] + cv[0] - rAll[2]), Math.abs(ku[1] + a[1] + cv[1] - rAll[4]));
    maxCv = Math.max(maxCv, Math.abs(cv[0]), Math.abs(cv[1]));
  }
  const rAll = f.reactions();
  console.log(
    `   反力：max|R_free − (K u + M a + C v)|=${maxRes.toExponential(2)}, max|C v|=${maxCv.toFixed(4)}, 固定端 R[0]=${rAll[0].toFixed(4)}, 自由 dof R[2]=${rAll[2].toExponential(2)}, R[4]=${rAll[4].toExponential(2)}`,
  );
  check("反力含 C·v（自由 dof 平衡残差 ≤1e-8）", maxRes < 1e-8, `maxRes=${maxRes.toExponential(2)}`);
  check("C·v 显著（>1e-3）且固定端反力非零", maxCv > 1e-3 && Math.abs(rAll[0]) > 1e-3, `max|C v|=${maxCv.toFixed(4)}, R0=${rAll[0].toFixed(4)}`);
}

// ---------------------------------------------------------------------------
console.log("\n5) 互斥 / clearModalDamping / 快照拒绝 / Explicit 拒绝 / 错误码");
{
  // 互斥：先 rayleigh 再 modalDamping → 只保留 modal；先 modalDamping 再 rayleigh → 只保留 rayleigh
  const dt = 0.01;
  const run = (m) => {
    m.analysis("transient", { dt, integrator: new Newmark(), algorithm: new Linear() }).run(20);
    return m;
  };
  const pureM = run((() => {
    const m = setFreeState(buildChain2(), [0.2, -0.1], [0.05, 0.02], [0, 0]);
    m.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] });
    return m;
  })());
  const mixed1 = run((() => {
    const m = setFreeState(buildChain2(), [0.2, -0.1], [0.05, 0.02], [0, 0]);
    m.rayleigh({ alphaM: 0.5 });
    m.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] });
    return m;
  })());
  const pureR = run((() => {
    const m = setFreeState(buildChain2(), [0.2, -0.1], [0.05, 0.02], [0, 0]);
    m.rayleigh({ alphaM: 0.5 });
    return m;
  })());
  const mixed2 = run((() => {
    const m = setFreeState(buildChain2(), [0.2, -0.1], [0.05, 0.02], [0, 0]);
    m.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] });
    m.rayleigh({ alphaM: 0.5 });
    return m;
  })());
  const undamped = run(setFreeState(buildChain2(), [0.2, -0.1], [0.05, 0.02], [0, 0]));
  console.log(
    `   互斥：rayleigh→modal vs 纯 modal max|Δu|=${maxDiff(freeDisp(pureM), freeDisp(mixed1)).toExponential(1)}；modal→rayleigh vs 纯 rayleigh=${maxDiff(freeDisp(pureR), freeDisp(mixed2)).toExponential(1)}；modal vs 无阻尼=${maxDiff(freeDisp(pureM), freeDisp(undamped)).toExponential(3)}`,
  );
  check("互斥：后设置者生效（rayleigh→modal）", maxDiff(freeDisp(pureM), freeDisp(mixed1)) === 0);
  check("互斥：后设置者生效（modal→rayleigh）", maxDiff(freeDisp(pureR), freeDisp(mixed2)) === 0);
  check("模态阻尼真实改变响应", maxDiff(freeDisp(pureM), freeDisp(undamped)) > 1e-3);

  // clearModalDamping → 回到默认无阻尼（与未设置模型逐位一致）
  const cleared = setFreeState(buildChain2(), [0.2, -0.1], [0.05, 0.02], [0, 0]);
  cleared.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] });
  cleared.clearModalDamping();
  cleared.modalDamping({ ratios: [[0, 0.05]] });
  cleared.clearModalDamping();
  run(cleared);
  check("clearModalDamping → 无阻尼", maxDiff(freeDisp(undamped), freeDisp(cleared)) === 0);

  // 快照拒绝 / 清除后恢复 / 只读
  const c = buildChain2();
  const j0 = c.toJSON();
  c.modalDamping({ ratios: [[0, 0.05], [1, 0.02]] });
  const msgJ = expectCode(() => c.toJSON(), "unimplemented");
  const msgB = expectCode(() => c.saveBinary(), "unimplemented");
  console.log(`   快照拒绝: toJSON → ${msgJ.slice(0, 72)}…`);
  check("快照拒绝（toJSON/saveBinary → unimplemented，消息含 modal damping）", msgJ.includes("modal damping") && msgB.includes("modal damping"));
  const ej = buildChain2().eigen(2);
  const ej2 = c.eigen(2);
  check("modalDamping 后 eigen 仍可用且不变", JSON.stringify(ej.eigenvalues) === JSON.stringify(ej2.eigenvalues));
  c.clearModalDamping();
  check("clearModalDamping 后 toJSON 与设置前逐位一致（模型只读）", c.toJSON() === j0);
  const bin = c.saveBinary();
  check("清除后 saveBinary 恢复可用并往返", Model.loadBinary(bin).toJSON() === j0);
  check("诊断：清除后二进制快照可用", bin instanceof Uint8Array && bin.length > 0, `${bin.length} B`);

  // ExplicitDifference 拒绝 modal damping（run(0) 也校验）；rayleigh 恢复
  const ex = setFreeState(buildChain2(), [0.1, 0], [0, 0], [0, 0]);
  ex.modalDamping({ ratios: [[0, 0.05]] });
  const msgE0 = expectCode(
    () => ex.analysis("transient", { dt: 0.01, integrator: new ExplicitDifference(), algorithm: new Linear() }).run(0),
    "badArgs",
  );
  const msgE1 = expectCode(
    () => ex.analysis("transient", { dt: 0.01, integrator: new ExplicitDifference(), algorithm: new Linear() }).run(1),
    "badArgs",
  );
  console.log(`   ExplicitDifference + modalDamping（run(0)/run(1)）: badArgs — ${msgE0.slice(0, 66)}…`);
  check("ExplicitDifference 拒绝模态阻尼（run(0) 也校验）", msgE0.includes("ExplicitDifference does not support modal damping") && msgE1.includes("modal damping"));
  ex.rayleigh({ alphaM: 0.1 });
  const stEx = ex.analysis("transient", { dt: 0.01, integrator: new ExplicitDifference(), algorithm: new Linear() }).run(1);
  check("set_rayleigh 后 ExplicitDifference 恢复可用", stEx.steps === 1);

  // 错误码
  const errs = [];
  for (const [label, fn, code] of [
    ["ratios 缺失", () => buildChain2().modalDamping({}), "badArgs"],
    ["未知键", () => buildChain2().modalDamping({ ratios: [[0, 0.05]], foo: 1 }), "badArgs"],
    ["空 ratios", () => buildChain2().modalDamping({ ratios: [] }), "badArgs"],
    ["重复 mode", () => buildChain2().modalDamping({ ratios: [[0, 0.05], [0, 0.02]] }), "badArgs"],
    ["mode 越界", () => buildChain2().modalDamping({ ratios: [[2, 0.05]] }), "badArgs"],
    ["非整数 mode", () => buildChain2().modalDamping({ ratios: [[0.5, 0.05]] }), "badArgs"],
    ["ζ<0", () => buildChain2().modalDamping({ ratios: [[0, -0.01]] }), "badArgs"],
    ["ζ=1", () => buildChain2().modalDamping({ ratios: [[0, 1]] }), "badArgs"],
    ["ζ=NaN", () => buildChain2().modalDamping({ ratios: [[0, NaN]] }), "nonFinite"],
    ["ζ=Inf", () => buildChain2().modalDamping({ ratios: [[0, Infinity]] }), "nonFinite"],
    ["null 选项", () => buildChain2().modalDamping(null), "badArgs"],
    ["非数组 pair", () => buildChain2().modalDamping({ ratios: [[0]] }), "badArgs"],
  ]) {
    expectCode(fn, code);
    errs.push(`${label}→${code}`);
  }
  console.log(`   错误码: ${errs.join(", ")}`);
  check("错误码（12 类）全部符合预期", errs.length === 12);
}

// ---------------------------------------------------------------------------
console.log("\n6) 悬臂梁（一致质量，12 自由 dof）与 Steel01 屈服后重新 modalDamping（模态基绑定调用时刻切线）");
{
  // 4×ElasticBeamColumn2D（L=10, E=1000, A=1, I=0.01, rho=1, consistent）
  const buildCant = () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const nodes = [];
    for (let k = 0; k <= 4; k++) nodes.push(m.addNode(k + 1, 2.5 * k, 0));
    nodes[0].fix("all");
    for (let k = 0; k < 4; k++) {
      m.addElement(
        new ElasticBeamColumn2D({ i: nodes[k], j: nodes[k + 1], A: 1, E: 1000, I: 0.01, rho: 1, consistent: true }),
      );
    }
    return m;
  };
  const e = buildCant().eigen(2);
  const w1 = e.frequencies[0];
  const w2 = e.frequencies[1];
  console.log(`   悬臂梁 ω1=${w1.toExponential(6)}, ω2=${w2.toExponential(6)}（一致质量前 2 阶）`);
  const zetaB = [0.02, 0.03];
  const aRay = (2 * w1 * w2 * (zetaB[0] * w2 - zetaB[1] * w1)) / (w2 * w2 - w1 * w1);
  const bRay = (2 * (zetaB[1] * w2 - zetaB[0] * w1)) / (w2 * w2 - w1 * w1);
  const buildCantState = (ray) => {
    const m = buildCant();
    const phi1 = e.modeShapes[0];
    // 初始位移 = 0.2·φ1（经公开 API toJSON/fromJSON 写节点初态；一致 a0 = −ω1²·0.2·φ1）
    const j = JSON.parse(m.toJSON());
    for (let i = 1; i <= 4; i++) {
      const n = j.nodes.find((x) => x.tag === i + 1);
      for (let d = 0; d < 3; d++) {
        const g = i * 3 + d;
        const u0 = 0.2 * phi1[g];
        n.disp[d] = u0;
        n.dispCommit[d] = u0;
        n.accel[d] = -w1 * w1 * u0;
        n.accelCommit[d] = -w1 * w1 * u0;
      }
    }
    const m2 = Model.fromJSON(JSON.stringify(j));
    if (ray) m2.rayleigh({ alphaM: aRay, betaK: bRay });
    else m2.modalDamping({ ratios: [[0, zetaB[0]], [1, zetaB[1]]] });
    return m2;
  };
  const integrators = [
    ["Newmark", new Newmark()],
    ["HHT", new HHT({ alpha: 0.9 })],
    ["TRBDF2", new TRBDF2()],
    ["GA(ρ∞=0.8)", new GeneralizedAlpha({ rhoInf: 0.8 })],
  ];
  for (const [name, integ] of integrators) {
    const a = buildCantState(false);
    const b = buildCantState(true);
    let maxD = 0;
    for (let k = 0; k < 20; k++) {
      a.analysis("transient", { dt: 0.05, integrator: integ, algorithm: newton() }).run(1);
      b.analysis("transient", { dt: 0.05, integrator: integ, algorithm: newton() }).run(1);
      const ra = a.reactions();
      const rb = b.reactions();
      // 固定 dof（0..2）反力口径不同（Rayleigh βK·K v 全 dof 行非零，模态 C 固定 dof 行为 0）→ 只比自由 dof
      for (let i = 3; i < ra.length; i++) maxD = Math.max(maxD, Math.abs(ra[i] - rb[i]));
      for (let tag = 2; tag <= 5; tag++) {
        maxD = Math.max(maxD, maxDiff(a.node(tag).disp(), b.node(tag).disp()));
        maxD = Math.max(maxD, maxDiff(a.node(tag).vel(), b.node(tag).vel()));
      }
    }
    console.log(`   ${name.padEnd(12)} 悬臂梁 modal vs 等价 Rayleigh max diff=${maxD.toExponential(3)}`);
    check(`${name}: 悬臂梁（一致质量）modal vs Rayleigh ≤1e-9`, maxD <= 1e-9, `diff=${maxD.toExponential(2)}`);
  }

  // Steel01（E=100, Fy=1, b=0.1, m=1）：弹性 ω=10；屈服后切线 bE=10 → ω=√10。
  // 屈服后重新 modalDamping → 与 αM = 2ζ√10 的 Rayleigh 等价（模态基取自调用时刻切线）。
  const buildSteel = () => {
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    n2.mass({ ux: 1 });
    m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Steel01({ Fy: 1, E: 100, b: 0.1 }) }));
    return { m, n2 };
  };
  const s = buildSteel();
  s.m.plainPattern().nodalLoad(s.n2, { fx: 1 });
  s.m.modalDamping({ ratios: [[0, 0.05]] }); // 调用时刻：弹性切线（ω=10）
  // LoadControl 1.5 一步 → t=1.5、u=0.06（屈服后，切线 bE=10）
  s.m
    .analysis("static", { integrator: new LoadControl({ stepSize: 1.5 }), algorithm: newton(1e-12, 30) })
    .run(1);
  const uPost = s.n2.disp()[0];
  console.log(`   Steel01 LoadControl(1.5): t=${s.m.analysis("static").time}, u=${uPost.toFixed(9)}（屈服后，切线 0.1E=10）`);
  check("Steel01 屈服后 u=0.06", Math.abs(uPost - 0.06) < 1e-9, `u=${uPost}`);
  // 重新 modalDamping（ζ=0.05，ω_post=√10 → 2ζω = 0.316227766；1-DOF 下 C = 2ζω·m → αM = 2ζω）
  const zetaS = 0.05;
  const alphaPost = 2 * zetaS * Math.sqrt(10);
  const mkPost = (ray) => {
    // 同一屈服状态（经 toJSON/fromJSON 复制；注意 modal 生效时不能 toJSON，故从新建模型重放）
    const x = buildSteel();
    x.m.plainPattern().nodalLoad(x.n2, { fx: 1 });
    x.m
      .analysis("static", { integrator: new LoadControl({ stepSize: 1.5 }), algorithm: newton(1e-12, 30) })
      .run(1);
    if (ray) x.m.rayleigh({ alphaM: alphaPost });
    else x.m.modalDamping({ ratios: [[0, zetaS]] });
    return x;
  };
  const pModal = mkPost(false);
  const pRay = mkPost(true);
  let maxD = 0;
  for (let k = 0; k < 20; k++) {
    const dt = 0.005;
    pModal.m.analysis("transient", { dt, integrator: new Newmark(), algorithm: newton() }).run(1);
    pRay.m.analysis("transient", { dt, integrator: new Newmark(), algorithm: newton() }).run(1);
    maxD = Math.max(maxD, Math.abs(pModal.n2.disp()[0] - pRay.n2.disp()[0]));
  }
  console.log(
    `   屈服后重新 modalDamping vs Rayleigh(αM=2ζ√10=${alphaPost.toFixed(9)}) 20 步 max|Δu|=${maxD.toExponential(3)}`,
  );
  check("屈服后重新 modalDamping 用新切线（与 αM=2ζ√10 等价 ≤1e-9）", maxD <= 1e-9, `max|Δu|=${maxD.toExponential(2)}`);
}
console.log(`\nOK: M7-08 modal damping example complete (${passed}/${checks} checks).`);
