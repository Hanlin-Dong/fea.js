// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-02 · eigen 模态分析示例。
//
//   node examples/modal_analysis.js
//
// 1) 2D 悬臂梁（8 单元 ElasticBeamColumn2D，一致质量 rho=1）：打印前 3 阶 λ / ω / f / T 与
//    振型摘要，对比 Euler–Bernoulli 理论 ω_n = (β_nL)²/L²·√(EI/(ρA))；打印残差与 M-正交性；
// 2) 非线性切线：Steel01 硬化杆（E=100, Fy=1, b=0.1）弹性/屈服后 eigen → 频率下降；
//    eigen 不修改模型状态。
import { Model, Truss, Elastic, Steel01, ElasticBeamColumn2D, LoadControl, NewtonRaphson } from "fea.js";

function denseFromCOO(coo) {
  const a = Array.from({ length: coo.n }, () => new Array(coo.n).fill(0));
  for (let t = 0; t < coo.values.length; t++) a[coo.rowIndices[t]][coo.colIndices[t]] += coo.values[t];
  return a;
}
const matVec = (a, x) => a.map((row) => row.reduce((s, v, j) => s + v * x[j], 0));

// ---------------- 1) 2D 悬臂梁 ----------------
const L = 10, E = 1000, A = 1, I = 0.01, rho = 1;
const nEl = 8;
const m = new Model({ ndm: 2, ndf: 3 });
const nodes = [];
for (let k = 0; k <= nEl; k++) nodes.push(m.addNode(k + 1, (L * k) / nEl, 0));
nodes[0].fix("all");
for (let k = 0; k < nEl; k++) {
  m.addElement(
    new ElasticBeamColumn2D({
      i: nodes[k],
      j: nodes[k + 1],
      A,
      E,
      I,
      rho,
      consistent: true,
    }),
  );
}
const res = m.eigen(3);
const betaL = [1.875104068711961, 4.694091132974175, 7.854757438237613];
console.log(`2D cantilever beam — ${nEl} ElasticBeamColumn2D elements (L=10, E=1000, A=1, I=0.01, rho=1, consistent mass)`);
console.log("mode    eigenvalue λ      ω (rad/s)        f (Hz)        T (s)     ω_theory     rel.err");
for (let i = 0; i < res.numModes; i++) {
  const wTheory = ((betaL[i] * betaL[i]) / (L * L)) * Math.sqrt((E * I) / (rho * A));
  const rel = Math.abs(res.frequencies[i] - wTheory) / wTheory;
  console.log(
    `${String(i + 1).padStart(4)} ${res.eigenvalues[i].toFixed(9).padStart(16)} ${res.frequencies[i].toFixed(9).padStart(14)} ${(res.frequencies[i] / (2 * Math.PI)).toFixed(9).padStart(13)} ${res.periods[i].toFixed(6).padStart(11)} ${wTheory.toFixed(9).padStart(13)} ${rel.toExponential(2).padStart(11)}`,
  );
}
// 振型摘要（节点 tag 升序 × [ux, uy, rz]；固定节点 1 处为 0）
for (let i = 0; i < res.numModes; i++) {
  const phi = res.modeShapes[i];
  let imax = 0;
  for (let k = 1; k < phi.length; k++) if (Math.abs(phi[k]) > Math.abs(phi[imax])) imax = k;
  const nodeTag = Math.floor(imax / 3) + 1;
  const dofName = ["ux", "uy", "rz"][imax % 3];
  const tip = phi.slice(phi.length - 3);
  console.log(
    `mode ${i + 1}: max |φ| at node ${nodeTag}.${dofName} = ${phi[imax].toFixed(6)}; tip [ux,uy,rz] = [${tip.map((v) => v.toExponential(3)).join(", ")}]`,
  );
}
// 残差 / M-正交性（用导出的 K、M 核对）
const K = denseFromCOO(m.systemMatrix());
const M = denseFromCOO(m.massMatrix());
const free = [];
for (let k = 0; k < 3 * nEl; k++) free.push(3 + k);
let maxRes = 0, maxOrtho = 0;
const modes = res.modeShapes.map((s) => Array.from(s));
for (let mi = 0; mi < res.numModes; mi++) {
  const phi = modes[mi];
  const kphi = matVec(K, phi), mphi = matVec(M, phi);
  let modeRes = 0, scale = 0;
  for (const g of free) {
    modeRes = Math.max(modeRes, Math.abs(kphi[g] - res.eigenvalues[mi] * mphi[g]));
    scale = Math.max(scale, Math.abs(kphi[g]), Math.abs(res.eigenvalues[mi] * mphi[g]));
  }
  maxRes = Math.max(maxRes, modeRes / scale);
  for (let mj = 0; mj < res.numModes; mj++) {
    const mv = matVec(M, modes[mj]);
    const dot = phi.reduce((s, v, i) => s + v * mv[i], 0);
    maxOrtho = Math.max(maxOrtho, Math.abs(dot - (mi === mj ? 1 : 0)));
  }
}
console.log(
  `max relative residual ‖Kφ−λMφ‖ = ${maxRes.toExponential(3)}; max |ΦᵀMΦ − I| = ${maxOrtho.toExponential(3)} (M-normalized)`,
);

// ---------------- 2) 非线性切线：Steel01 屈服前后 ----------------
console.log("\nNonlinear tangent eigen — 1-DOF Steel01 hardening bar (E=100, Fy=1, b=0.1, m=1)");
const ms = new Model({ ndm: 2, ndf: 2 });
const s1 = ms.addNode(1, 0, 0);
const s2 = ms.addNode(2, 1, 0);
s1.fix("all");
s2.fix("uy");
s2.mass({ ux: 1 });
ms.addElement(new Truss({ i: s1, j: s2, A: 1, material: new Steel01({ Fy: 1, E: 100, b: 0.1 }) }));
ms.plainPattern().nodalLoad(s2, { fx: 1 });
const e0 = ms.eigen(1);
console.log(`elastic:   λ=${e0.eigenvalues[0].toFixed(6)}  ω=${e0.frequencies[0].toFixed(6)} rad/s`);
ms.analysis("static", {
  integrator: new LoadControl({ stepSize: 1.5 }),
  algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }),
}).run(1);
const uAfter = s2.disp()[0];
const e1 = ms.eigen(1);
console.log(
  `post-yield (t=1.5, u=${uAfter.toFixed(6)}): λ=${e1.eigenvalues[0].toFixed(6)}  ω=${e1.frequencies[0].toFixed(6)} rad/s  (tangent bE=10 → λ=10)`,
);
console.log(`state preserved after eigen: disp=${s2.disp()[0].toFixed(6)}, axial=${ms.element(1).axialForce().toFixed(6)}`);
console.log("\nOK: modal analysis + tangent-stiffness eigen complete.");
