// SPDX-License-Identifier: MIT OR Apache-2.0
// PDelta2D 几何变换 — 几何软化（P-Δ）效果的直观对照：Linear2D vs PDelta2D。
//
//   node examples/pdelta_column.js
//
// 竖柱 (0,0)-(0,100)，底固支，弹性梁柱 A=10, E=30000, I=100（EA=3e5, EI=3e6）；
// 先轴压 −80（Constant，LoadControl 1.0 → t=1），再侧向 Fx=1（Linear 序列）+ LoadControl 0.25 × 8 步（t 到 2.0）。
// PDelta2D 按 OpenSees 约定只加两项：
//   f += (N/L)·Δ·h       K += (N/L)·h·hᵀ      h = [s, −c, 0, −s, c, 0]，Δ = h·d = v_j' − v_i'
// 竖柱（c=0, s=1）侧向刚度 3EI/L³ = 9 加上 N/L = −0.8 → 8.2，位移放大 9/8.2 ≈ 1.0976。
import {
  Model,
  ElasticBeamColumn2D,
  Linear2D,
  PDelta2D,
  ConstantSeries,
  LoadControl,
  NewtonRaphson,
} from "fea.js";

function run(transform) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 100);
  n1.fix("all");
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 10, E: 30000, I: 100, transform }));
  const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: -80 });
  m.analysis("static", { algorithm: newton() }).run(1);
  m.plainPattern().nodalLoad(n2, { fx: 1 });
  const a = m.analysis("static", { integrator: new LoadControl({ stepSize: 0.25 }), algorithm: newton() });
  const steps = [];
  for (let k = 0; k < 8; k++) {
    const res = a.run(1);
    const d = n2.disp();
    const r = m.reactions();
    steps.push({ t: res.time, ux: d[0], uy: d[1], rz: d[2], R1z: r[2] });
  }
  return steps;
}

const lin = run(new Linear2D());
const pd = run(new PDelta2D());
console.log("  t     ux(Linear)   ux(PDelta)    ratio     rz(Linear)   rz(PDelta)   R1z(PDelta)");
for (let i = 0; i < lin.length; i++) {
  console.log(
    `${lin[i].t.toFixed(2).padStart(3)}  ${lin[i].ux.toFixed(7)}   ${pd[i].ux.toFixed(7)}   ` +
      `${(pd[i].ux / lin[i].ux).toFixed(5)}   ${lin[i].rz.toFixed(7)}   ${pd[i].rz.toFixed(7)}   ${pd[i].R1z.toFixed(4)}`,
  );
}
console.log(`final ratio ux(PDelta)/ux(Linear) = ${(pd[7].ux / lin[7].ux).toFixed(6)}  (analytic 9/8.2 = ${(9 / 8.2).toFixed(6)})`);
console.log(`axial uy unchanged: Linear ${lin[7].uy.toExponential(6)}  PDelta ${pd[7].uy.toExponential(6)}`);
