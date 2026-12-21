// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-06 · responseSpectrum 反应谱分析示例（clean-room：参与系数 / 有效模态质量 / Sa 插值 /
// 谱位移 / 模态基底剪力 / SRSS / CQC）。
//
//   node examples/response_spectrum.js
//
// 1) 3 层剪切型框架（串联弹簧-质量：每层抗侧刚度 k=1000、楼面质量 m=1；Truss 等效），
//    设计谱 [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]]，numModes=3：
//    打印各模态 T / Γ / M_eff / ratio / Sa / Sd / V 与 SRSS / CQC 组合顶层位移 / 基底剪力 /
//    massRatioSum；与独立手算（解析特征值 + 由 eigen/massMatrix 独立重建 Γ/Sa/Sd/SRSS/CQC）对照；
// 2) 1-DOF 解析核对：u = Sd = Sa/ω²，V = m·Sa。
import { Model, Truss, Elastic } from "fea.js";

let checks = 0;
let passed = 0;
function check(name, ok, detail) {
  checks++;
  if (!ok) throw new Error(`CHECK FAILED: ${name} — ${detail}`);
  passed++;
  console.log(`  [ok] ${name}${detail ? " — " + detail : ""}`);
}

const PI = Math.PI;

/** 3 层剪切型链条：固定端节点 1；楼层节点 2..4（ux 自由、uy 固定，m=1）；每层 k=1000。 */
function buildShearFrame() {
  const k = 1000;
  const mFloor = 1;
  const m = new Model({ ndm: 2, ndf: 2 });
  const nodes = [m.addNode(1, 0, 0), m.addNode(2, 1, 0), m.addNode(3, 2, 0), m.addNode(4, 3, 0)];
  nodes[0].fix("all");
  for (let i = 1; i <= 3; i++) {
    nodes[i].fix("uy");
    nodes[i].mass({ ux: mFloor });
  }
  for (let i = 0; i < 3; i++) {
    m.addElement(new Truss({ i: nodes[i], j: nodes[i + 1], A: 1, material: new Elastic({ E: k }) }));
  }
  return { m, nodes, k, mFloor };
}

/** 独立手算：端点常值外推 + 分段线性。 */
function handSa(spec, t) {
  if (t <= spec[0][0]) return spec[0][1];
  const last = spec.length - 1;
  if (t >= spec[last][0]) return spec[last][1];
  for (let i = 0; i < last; i++) {
    const [t0, s0] = spec[i];
    const [t1, s1] = spec[i + 1];
    if (t >= t0 && t <= t1) return s0 + ((s1 - s0) * (t - t0)) / (t1 - t0);
  }
  return spec[last][1];
}

/** 独立手算 CQC 相关系数（Der Kiureghian 1981，等阻尼）：r = ω_i/ω_j。 */
function handRho(wi, wj, z) {
  const r = wi / wj;
  const num = 8 * z * z * (1 + r) * Math.pow(r, 1.5);
  const den = Math.pow(1 - r * r, 2) + 4 * z * z * r * Math.pow(1 + r, 2);
  return num / den;
}

// ============================================================================
// 1) 3 层剪切型框架
// ============================================================================
console.log("1) 3 层剪切型框架（串联弹簧-质量：k=1000, m=1；Truss 等效）");
const spec = [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]];
console.log(`   设计谱 [[T,Sa]] = ${JSON.stringify(spec)}；direction=0（ux）；numModes=3`);
const { m: frame, k, mFloor } = buildShearFrame();
const srss = frame.responseSpectrum({ spectrum: spec, direction: 0, numModes: 3 });
const cqc = frame.responseSpectrum({ spectrum: spec, direction: 0, numModes: 3, combine: "CQC" });

console.log("\nmode   T (s)       Γ           M_eff       ratio       Sa          Sd           Sv           V");
for (const md of srss.modes) {
  console.log(
    `${String(md.mode).padStart(4)} ${md.period.toFixed(6).padStart(10)} ${md.participationFactor.toFixed(6).padStart(11)} ${md.effectiveModalMass.toFixed(6).padStart(11)} ${md.massRatio.toFixed(6).padStart(11)} ${md.spectralAccel.toFixed(6).padStart(11)} ${md.spectralDisp.toFixed(8).padStart(12)} ${md.spectralVel.toFixed(8).padStart(12)} ${md.baseShear.toFixed(6).padStart(11)}`,
  );
}
const top = 6; // 节点 1..4 × [ux, uy]：顶层（节点 4）ux = 6
console.log("");
console.log(
  `SRSS: 顶层 ux = ${srss.combined.displacements[top].toFixed(10)}  baseShear = ${srss.combined.baseShear.toFixed(10)}  massRatioSum = ${srss.combined.massRatioSum.toFixed(12)}  combine = ${srss.combined.combine}`,
);
console.log(
  `CQC : 顶层 ux = ${cqc.combined.displacements[top].toFixed(10)}  baseShear = ${cqc.combined.baseShear.toFixed(10)}  massRatioSum = ${cqc.combined.massRatioSum.toFixed(12)}  damping = ${cqc.damping}  combine = ${cqc.combined.combine}`,
);

// ---- 独立手算对照 ----
// (a) 解析特征值 λ_j = (4k/m)·sin²((2j−1)π/14)
let maxLamRel = 0;
for (let j = 0; j < 3; j++) {
  const lam = (4 * k / mFloor) * Math.pow(Math.sin(((2 * j + 1) * PI) / 14), 2);
  maxLamRel = Math.max(maxLamRel, Math.abs(srss.modes[j].eigenvalue - lam) / lam);
}
check("前 3 阶特征值 vs 解析 λ_j=(4k/m)sin²((2j−1)π/14)", maxLamRel < 1e-10, `max rel = ${maxLamRel.toExponential(2)}`);

// (b) 由 eigen + massMatrix 独立重建 Γ / M_eff / Sa / Sd / V / SRSS / CQC
const eig = frame.eigen(3);
const coo = frame.massMatrix();
const ndof = 8;
const M = Array.from({ length: ndof }, () => new Array(ndof).fill(0));
for (let t = 0; t < coo.values.length; t++) M[coo.rowIndices[t]][coo.colIndices[t]] += coo.values[t];
const r = new Array(ndof).fill(0);
for (const g of [2, 4, 6]) r[g] = 1; // 自由 ux：node2=2、node3=4、node4=6
const Mr = M.map((row) => row.reduce((s, v, j) => s + v * r[j], 0));
const MTot = r.reduce((s, v, i) => s + v * Mr[i], 0);
const hand = eig.modeShapes.map((phi, j) => {
  const gamma = phi.reduce((s, v, i) => s + v * Mr[i], 0);
  const meff = gamma * gamma;
  const lam = eig.eigenvalues[j];
  const omega = Math.sqrt(lam);
  const T = (2 * PI) / omega;
  const Sa = handSa(spec, T);
  const Sd = Sa / lam;
  const u = phi.map((v) => gamma * v * Sd);
  return { gamma, meff, T, Sa, Sd, V: meff * Sa, u };
});
let maxModeDiff = 0;
for (let j = 0; j < 3; j++) {
  const md = srss.modes[j];
  maxModeDiff = Math.max(
    maxModeDiff,
    Math.abs(md.participationFactor - hand[j].gamma),
    Math.abs(md.effectiveModalMass - hand[j].meff),
    Math.abs(md.massRatio - hand[j].meff / MTot),
    Math.abs(md.spectralAccel - hand[j].Sa),
    Math.abs(md.spectralDisp - hand[j].Sd),
    Math.abs(md.baseShear - hand[j].V),
  );
}
let uSrssTop = 0;
let vSrss = 0;
for (let j = 0; j < 3; j++) {
  uSrssTop += hand[j].u[top] ** 2;
  vSrss += hand[j].V ** 2;
}
uSrssTop = Math.sqrt(uSrssTop);
vSrss = Math.sqrt(vSrss);
const maxSrssDiff = Math.max(
  Math.abs(srss.combined.displacements[top] - uSrssTop),
  Math.abs(srss.combined.baseShear - vSrss),
  Math.abs(srss.combined.massRatioSum - 1),
  Math.abs(srss.totalMass - MTot),
);

const z = cqc.damping;
const rho = [0, 1, 2].map((i) => [0, 1, 2].map((j) => (i === j ? 1 : handRho(eig.frequencies[i], eig.frequencies[j], z))));
let uCqcTop = 0;
let vCqc = 0;
for (let i = 0; i < 3; i++) {
  for (let j2 = 0; j2 < 3; j2++) {
    uCqcTop += rho[i][j2] * hand[i].u[top] * hand[j2].u[top];
    vCqc += rho[i][j2] * hand[i].V * hand[j2].V;
  }
}
uCqcTop = Math.sqrt(uCqcTop);
vCqc = Math.sqrt(vCqc);
let maxRhoDiff = 0;
for (let i = 0; i < 3; i++) {
  for (let j2 = 0; j2 < 3; j2++) {
    maxRhoDiff = Math.max(maxRhoDiff, Math.abs(cqc.modeCorrelation[i][j2] - rho[i][j2]));
  }
}
const maxCqcDiff = Math.max(
  Math.abs(cqc.combined.displacements[top] - uCqcTop),
  Math.abs(cqc.combined.baseShear - vCqc),
  Math.abs(cqc.combined.massRatioSum - 1),
  maxRhoDiff,
);
console.log("");
check("各模态 Γ/M_eff/ratio/Sa/Sd/V vs 独立手算", maxModeDiff <= 1e-12, `max |Δ| = ${maxModeDiff.toExponential(2)}`);
check("SRSS 顶层位移/基底剪力/massRatioSum vs 独立手算", maxSrssDiff <= 1e-12, `max |Δ| = ${maxSrssDiff.toExponential(2)}`);
check("CQC 顶层位移/基底剪力/massRatioSum/ρ vs 独立手算", maxCqcDiff <= 1e-12, `max |Δ| = ${maxCqcDiff.toExponential(2)}`);
check("全 3 模态 massRatioSum = ΣM_eff/M_tot ≈ 1", Math.abs(srss.combined.massRatioSum - 1) <= 1e-12, `= ${srss.combined.massRatioSum.toFixed(12)}`);
check("CQC 基底剪力 > SRSS（ρ>0 且 V_i>0）", cqc.combined.baseShear > srss.combined.baseShear, `CQC=${cqc.combined.baseShear.toFixed(6)} > SRSS=${srss.combined.baseShear.toFixed(6)}`);
for (let i = 0; i < 3; i++) {
  for (let j2 = 0; j2 < 3; j2++) {
    if (cqc.modeCorrelation[i][j2] !== cqc.modeCorrelation[j2][i]) {
      throw new Error("modeCorrelation must be exactly symmetric");
    }
  }
  if (cqc.modeCorrelation[i][i] !== 1) throw new Error("modeCorrelation diagonal must be 1");
}
check("ρ_ij = ρ_ji（逐位）且 ρ_ii = 1", true, `ρ12=${cqc.modeCorrelation[0][1].toFixed(6)}, ρ23=${cqc.modeCorrelation[1][2].toFixed(6)}`);

// ============================================================================
// 2) 1-DOF 解析核对：u = Sd = Sa/ω²
// ============================================================================
console.log("\n2) 1-DOF 弹簧-质量（k=100, m=2 → λ=50；常量谱 Sa=0.3）");
const sdof = new Model({ ndm: 2, ndf: 2 });
const s1 = sdof.addNode(1, 0, 0);
const s2 = sdof.addNode(2, 1, 0);
s1.fix("all");
s2.fix("uy");
s2.mass({ ux: 2 });
sdof.addElement(new Truss({ i: s1, j: s2, A: 1, material: new Elastic({ E: 100 }) }));
const r1 = sdof.responseSpectrum({ spectrum: [[0, 0.3], [10, 0.3]], direction: 0 });
const lam1 = 50;
const omega1 = Math.sqrt(lam1);
const Sa1 = 0.3;
const Sd1 = Sa1 / lam1;
const md1 = r1.modes[0];
const du = Math.abs(r1.combined.displacements[2] - Sd1);
const dv = Math.abs(r1.combined.baseShear - 2 * Sa1);
console.log(
  `   λ=${md1.eigenvalue.toFixed(6)}  ω=${md1.omega.toFixed(6)}  T=${md1.period.toFixed(6)}  Γ=${md1.participationFactor.toFixed(6)}  M_eff=${md1.effectiveModalMass.toFixed(6)}  massRatio=${md1.massRatio.toFixed(6)}  Sa=${md1.spectralAccel.toFixed(6)}  Sd=${md1.spectralDisp.toFixed(8)}  V=${md1.baseShear.toFixed(6)}`,
);
console.log(
  `   组合：u_ux=${r1.combined.displacements[2].toFixed(10)}（Sa/ω²=${Sd1.toFixed(10)}） baseShear=${r1.combined.baseShear.toFixed(10)}（m·Sa=${(2 * Sa1).toFixed(10)}） massRatioSum=${r1.combined.massRatioSum.toFixed(12)}`,
);
check("1-DOF u = Sd = Sa/ω²", du <= 1e-12, `|Δ| = ${du.toExponential(2)}`);
check("1-DOF V = m·Sa", dv <= 1e-12, `|Δ| = ${dv.toExponential(2)}`);
check("1-DOF Γ = √m, M_eff = m, massRatio = 1", Math.abs(md1.participationFactor - Math.sqrt(2)) <= 1e-12 && Math.abs(md1.effectiveModalMass - 2) <= 1e-12 && Math.abs(md1.massRatio - 1) <= 1e-12);
check("1-DOF T = 2π/ω", Math.abs(md1.period - (2 * PI) / omega1) <= 1e-12, `T=${md1.period.toFixed(12)}`);

console.log(`\nOK: M7-06 responseSpectrum example complete (${passed}/${checks} checks).`);
