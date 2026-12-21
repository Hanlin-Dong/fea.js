// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-05 · GeneralizedAlpha（Chung–Hulbert 1993）与 ExplicitDifference（中心差分显式）示例。
//
//   node examples/transient_integrators.js
//
// 1) SDOF 自由振动（u0=1, v0=0, m=1, k=100, ω=10）：Newmark / GeneralizedAlpha(ρ∞=1/0.8/0)
//    / ExplicitDifference 与解析解 cos(ωt) 误差 + 能量漂移 + ρ∞=0 高频耗散衰减。
// 2) SDOF 受迫阶跃荷载 P=1：与解析 u=(1−cos ωt)/k 对照（Explicit 用 P(t_n)，首步含 P(0)）。
// 3) 2-DOF 链 + Rayleigh 4 项阻尼：GeneralizedAlpha(ρ∞=1) 与 Newmark 等值对照（含 4 项权重）。
// 4) 显式稳定 dt vs 超临界 dt 爆炸；一致质量 / betaK 阻尼 / 零质量显式拒绝。
import {
  Model,
  Truss,
  Elastic,
  ConstantSeries,
  GeneralizedAlpha,
  ExplicitDifference,
  Newmark,
  Linear,
  NewtonRaphson,
} from "fea.js";

let checks = 0;
let passed = 0;
function check(name, ok, detail) {
  checks++;
  if (!ok) throw new Error(`CHECK FAILED: ${name} — ${detail}`);
  passed++;
  console.log(`  [ok] ${name}${detail ? " — " + detail : ""}`);
}

const W = 10;
const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });

/** SDOF：节点 1 全固；节点 2 ux 自由、m=1；Truss A=1 E=100 → k=100。 */
function buildSdof(opts = {}) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  n2.mass({ ux: opts.mass ?? 1 });
  m.addElement(
    new Truss({
      i: n1,
      j: n2,
      A: 1,
      material: new Elastic({ E: 100 }),
      ...(opts.rho !== undefined ? { rho: opts.rho } : {}),
      ...(opts.consistent !== undefined ? { consistent: opts.consistent } : {}),
    }),
  );
  if (opts.load) {
    const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
    p.nodalLoad(n2, { fx: opts.load });
  }
  if (opts.rayleigh) m.rayleigh(opts.rayleigh);
  return { m, n2 };
}

/** 用 toJSON/fromJSON 设置节点初始状态（公开 API；等价于从含初态的快照恢复）。 */
function withInitial(model, tag, { u = 0, v = 0, a = 0 }) {
  const j = JSON.parse(model.toJSON());
  const n = j.nodes.find((x) => x.tag === tag);
  n.disp[0] = u;
  n.dispCommit[0] = u;
  n.vel[0] = v;
  n.velCommit[0] = v;
  n.accel[0] = a;
  n.accelCommit[0] = a;
  return Model.fromJSON(JSON.stringify(j));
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

// ---------------------------------------------------------------------------
console.log("1) SDOF 自由振动 u0=1, v0=0, m=1, k=100（ω=10）；dt=0.02，63 步（t=1.26）");
const dtF = 0.02;
const nF = 63;
const rows = [];
function runFree(label, makeIntegrator, dt = dtF, steps = nF) {
  const { m } = buildSdof();
  // 一致初始加速度 a0 = −ω²u0 = −100（Newmark 需显式给；GA/Explicit 在 t=0 自动按平衡确定）
  const m0 = withInitial(m, 2, { u: 1, a: -100 });
  const n2 = m0.node(2);
  const a = m0.analysis("transient", {
    dt,
    integrator: makeIntegrator(),
    algorithm: label === "ExplicitDifference" ? new Linear() : newton(),
  });
  let maxErr = 0;
  let e0 = 50;
  let maxDrift = 0;
  for (let k = 1; k <= steps; k++) {
    a.run(1);
    const u = n2.disp()[0];
    const v = n2.vel()[0];
    const t = k * dt;
    maxErr = Math.max(maxErr, Math.abs(u - Math.cos(W * t)));
    const E = 0.5 * (v * v + W * W * u * u);
    maxDrift = Math.max(maxDrift, Math.abs(E - e0));
  }
  return { m: m0, n2, a, maxErr, maxDrift, relDrift: maxDrift / e0, uEnd: n2.disp()[0], vEnd: n2.vel()[0] };
}
const rNew = runFree("Newmark", () => new Newmark());
const rGa1 = runFree("GeneralizedAlpha(ρ∞=1)", () => new GeneralizedAlpha({ rhoInf: 1 }));
const rGa08 = runFree("GeneralizedAlpha(ρ∞=0.8)", () => new GeneralizedAlpha({ rhoInf: 0.8 }));
const rGa0 = runFree("GeneralizedAlpha(ρ∞=0)", () => new GeneralizedAlpha({ rhoInf: 0 }));
const rExp = runFree("ExplicitDifference", () => new ExplicitDifference(), 0.02, nF);

console.log(
  `   Newmark                : max|u−cos|=${rNew.maxErr.toExponential(3)}  max|ΔE|/E0=${rNew.relDrift.toExponential(3)}  u_end=${rNew.uEnd.toFixed(6)}`,
);
console.log(
  `   GeneralizedAlpha(ρ=1)  : max|u−cos|=${rGa1.maxErr.toExponential(3)}  max|ΔE|/E0=${rGa1.relDrift.toExponential(3)}  u_end=${rGa1.uEnd.toFixed(6)}`,
);
console.log(
  `   GeneralizedAlpha(ρ=0.8): max|u−cos|=${rGa08.maxErr.toExponential(3)}  max|ΔE|/E0=${rGa08.relDrift.toExponential(3)}  u_end=${rGa08.uEnd.toFixed(6)}`,
);
console.log(
  `   GeneralizedAlpha(ρ=0)  : max|u−cos|=${rGa0.maxErr.toExponential(3)}  max|ΔE|/E0=${rGa0.relDrift.toExponential(3)}  u_end=${rGa0.uEnd.toFixed(6)}`,
);
console.log(
  `   ExplicitDifference     : max|u−cos|=${rExp.maxErr.toExponential(3)}  max|ΔE|/E0=${rExp.relDrift.toExponential(3)}  u_end=${rExp.uEnd.toFixed(6)}`,
);
check(
  "GA(ρ∞=1) 与 Newmark(0.5,0.25) 同解",
  rGa1.maxErr < 0.05 && rNew.maxErr < 0.05 && Math.abs(rGa1.uEnd - rNew.uEnd) < 1e-12,
  `err=${rGa1.maxErr.toExponential(2)}/${rNew.maxErr.toExponential(2)}, Δu_end=${Math.abs(rGa1.uEnd - rNew.uEnd).toExponential(1)}`,
);
check("GA(ρ∞=0.8) 保持二阶精度", rGa08.maxErr < 0.05, rGa08.maxErr.toExponential(2));
check("Explicit 二阶精度（离散色散）", rExp.maxErr < 0.02, rExp.maxErr.toExponential(2));
check(
  "无耗散方案能量近似守恒（Newmark/GA；Explicit O(dt²) 振荡）",
  rNew.relDrift < 1e-10 && rGa1.relDrift < 1e-10 && rExp.relDrift < 0.02,
  `ΔE/E0 = ${rNew.relDrift.toExponential(1)} / ${rGa1.relDrift.toExponential(1)} / ${rExp.relDrift.toExponential(1)}`,
);
// ρ∞=0 长时数值耗散（Ω=2, dt=0.2, 60 步）
const g0 = buildSdof();
const mG0 = withInitial(g0.m, 2, { u: 1 });
const aG0 = mG0.analysis("transient", { dt: 0.2, integrator: new GeneralizedAlpha({ rhoInf: 0 }), algorithm: newton() });
for (let k = 0; k < 60; k++) aG0.run(1);
const g1 = buildSdof();
const mG1 = withInitial(g1.m, 2, { u: 1 });
const aG1 = mG1.analysis("transient", { dt: 0.2, integrator: new GeneralizedAlpha({ rhoInf: 1 }), algorithm: newton() });
let maxG1 = 0;
for (let k = 0; k < 60; k++) {
  aG1.run(1);
  maxG1 = Math.max(maxG1, Math.abs(mG1.node(2).disp()[0]));
}
const uG0 = Math.abs(mG0.node(2).disp()[0]);
console.log(`   ρ∞=0 高频耗散（Ω=2, 60 步）: |u_end|=${uG0.toExponential(3)}（理论 ~0）；ρ∞=1 max|u|=${maxG1.toFixed(6)}`);
check("ρ∞=0 数值耗散衰减", uG0 < 1e-2, `|u|=${uG0.toExponential(2)}`);
check("ρ∞=1 无高频耗散（振幅≈1）", maxG1 > 0.99 && maxG1 < 1.001, `max|u|=${maxG1.toFixed(6)}`);

// ---------------------------------------------------------------------------
console.log("\n2) SDOF 受迫阶跃荷载 P=1（Constant）：解析 u(t) = (1−cos ωt)/k；dt=0.01，t=1.0");
function runForced(label, makeIntegrator) {
  const { m } = buildSdof({ load: 1 });
  const n2 = m.node(2);
  const a = m.analysis("transient", { dt: 0.01, integrator: makeIntegrator(), algorithm: newton() });
  let maxErr = 0;
  let its = null;
  for (let k = 1; k <= 100; k++) {
    const r = a.run(1);
    if (k === 1) its = r.iterations;
    maxErr = Math.max(maxErr, Math.abs(n2.disp()[0] - (1 - Math.cos(W * k * 0.01)) / 100));
  }
  return { maxErr, u1: n2.disp()[0], its };
}
const fNew = runForced("Newmark", () => new Newmark());
const fGa = runForced("GeneralizedAlpha(ρ∞=0.8)", () => new GeneralizedAlpha({ rhoInf: 0.8 }));
const fExp = runForced("ExplicitDifference", () => new ExplicitDifference());
console.log(`   Newmark                 max|u−u_exact|=${fNew.maxErr.toExponential(3)}`);
console.log(`   GeneralizedAlpha(ρ=0.8) max|u−u_exact|=${fGa.maxErr.toExponential(3)}`);
console.log(`   ExplicitDifference      max|u−u_exact|=${fExp.maxErr.toExponential(3)}`);
check("受迫振动 GA 二阶精度", fGa.maxErr < 3e-4, fGa.maxErr.toExponential(2));
check("受迫振动 Explicit 二阶精度", fExp.maxErr < 3e-4, fExp.maxErr.toExponential(2));
check("Newton 迭代诊断（GA 首步）", Array.isArray(fGa.its) && fGa.its.length === 1 && fGa.its[0] >= 1, `iterations=[${fGa.its}]`);

// ---------------------------------------------------------------------------
console.log("\n3) 2-DOF 链（节点 1 固、节点 2/3 ux 自由，m=1，k=100）+ Rayleigh 4 项阻尼");
const ray4 = { alphaM: 0.05, betaK: 0.02, betaKinit: 0.01, betaKcomm: 0.03 };
function buildChain2() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  const n3 = m.addNode(3, 2, 0);
  n1.fix("all");
  n2.fix("uy");
  n3.fix("uy");
  n2.mass({ ux: 1 });
  n3.mass({ ux: 1 });
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  m.addElement(new Truss({ i: n2, j: n3, A: 1, material: new Elastic({ E: 100 }) }));
  const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
  p.nodalLoad(n2, { fx: 1 });
  p.nodalLoad(n3, { fx: 0.5 });
  m.rayleigh(ray4);
  return { m, n1, n2, n3 };
}
// 一致初始加速度：t=0 平衡 R0=0 → a0 = M⁻¹ P0 = [1, 0.5]
function chainWithA0() {
  const c = buildChain2();
  const j = JSON.parse(c.m.toJSON());
  for (const [tag, a0] of [
    [2, 1],
    [3, 0.5],
  ]) {
    const n = j.nodes.find((x) => x.tag === tag);
    n.accel[0] = a0;
    n.accelCommit[0] = a0;
  }
  const m = Model.fromJSON(JSON.stringify(j));
  return { ...c, m, n2: m.node(2), n3: m.node(3) };
}
const cGa = chainWithA0();
const cNw = chainWithA0();
const aGa = cGa.m.analysis("transient", { dt: 0.01, integrator: new GeneralizedAlpha({ rhoInf: 1 }), algorithm: new Linear() });
const aNw = cNw.m.analysis("transient", { dt: 0.01, integrator: new Newmark(), algorithm: new Linear() });
let spread = 0;
for (let k = 0; k < 30; k++) {
  aGa.run(1);
  aNw.run(1);
  for (const tag of [2, 3]) {
    for (const d of [0]) spread = Math.max(spread, Math.abs(cGa.m.node(tag).disp()[d] - cNw.m.node(tag).disp()[d]));
  }
}
console.log(
  `   GA(ρ∞=1) vs Newmark（含 4 项阻尼，30 步）: max|Δu|=${spread.toExponential(3)}；末位移 u2=${cGa.n2.disp()[0].toFixed(6)}, u3=${cGa.n3.disp()[0].toFixed(6)}`,
);
check("2-DOF + Rayleigh 4 项：GA(ρ∞=1) 与 Newmark 等值", spread < 1e-10, `max|Δu|=${spread.toExponential(2)}`);
check("2-DOF 响应有阻尼衰减（有限）", Number.isFinite(cGa.n3.disp()[0]) && Math.abs(cGa.n3.disp()[0]) < 0.05);

// ---------------------------------------------------------------------------
console.log("\n4) 显式条件稳定 dt < 2/ω = 0.2；一致质量 / betaK 阻尼 / 零质量拒绝");
const eStable = buildSdof();
const mStable = withInitial(eStable.m, 2, { u: 1 });
const aStable = mStable.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference(), algorithm: new Linear() });
let maxStable = 0;
for (let k = 0; k < 200; k++) {
  aStable.run(1);
  maxStable = Math.max(maxStable, Math.abs(mStable.node(2).disp()[0]));
}
console.log(`   dt=0.05（稳定）200 步: max|u|=${maxStable.toFixed(6)}（有界 ≈1）`);
check("显式稳定 dt 有界", maxStable < 1.001, `max|u|=${maxStable.toFixed(6)}`);

const eUnstable = buildSdof();
const mUnstable = withInitial(eUnstable.m, 2, { u: 1 });
const aUnstable = mUnstable.analysis("transient", { dt: 0.3, integrator: new ExplicitDifference(), algorithm: new Linear() });
for (let k = 0; k < 8; k++) aUnstable.run(1);
const huge = Math.abs(mUnstable.node(2).disp()[0]);
console.log(`   dt=0.3（ωdt=3 > 2，超临界）8 步: |u|=${huge.toExponential(3)}（指数增长 6.854^n）`);
check("显式超临界 dt 发散", huge > 1e5, `|u|=${huge.toExponential(2)}`);

const badConsistent = buildSdof({ rho: 0.1, consistent: true });
const msgC = expectCode(
  () => badConsistent.m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference() }).run(1),
  "badArgs",
);
console.log(`   一致质量拒绝: badArgs — ${msgC.slice(0, 78)}…`);
check("一致质量 → badArgs（diagonal/lumped mass）", msgC.includes("diagonal") && msgC.includes("lumped"));

const badDamp = buildSdof({ rayleigh: { alphaM: 0.1, betaK: 0.01 } });
const msgD = expectCode(
  () => badDamp.m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference() }).run(0),
  "badArgs",
);
console.log(`   betaK 阻尼拒绝（run(0) 即校验）: badArgs — ${msgD.slice(0, 78)}…`);
check("betaK 阻尼 → badArgs（mass-proportional only）", msgD.includes("mass-proportional damping only"));

const badMass = buildSdof({ mass: 0 });
const msgM = expectCode(() => badMass.m.analysis("transient", { dt: 0.05, integrator: new ExplicitDifference() }).run(1), "badArgs");
console.log(`   零质量拒绝: badArgs — ${msgM.slice(0, 78)}…`);
check("自由 dof 零质量 → badArgs", msgM.includes("mass"));

console.log(`\nOK: M7-05 transient integrators complete (${passed}/${checks} checks).`);
