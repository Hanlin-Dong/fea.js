// SPDX-License-Identifier: MIT OR Apache-2.0
// M3-04 · 诊断（a.iterations() / a.testNorms() / a.time）· recorder · massMatrix。
//
//   node examples/diagnostics_recorder.js
//
// 模型：2D 桁架 ndm=2 ndf=2；节点 1 (0,0) 全固、节点 2 (1,0) 固定 uy、ux 自由且质量 m=1；
// Truss 1–2：A=1, E=100（k = 100）；UniformExcitation ux ← Constant(1)（P = −1）。
// dt = 0.05，5 步 Newmark Linear；节点记录器（disp / vel / reaction）、单元记录器（axialForce）。
import { Model, Elastic, Truss, ConstantSeries, Newmark, Linear } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 1, 0);
n1.fix("all");
n2.fix("uy");
n2.mass({ ux: 1 });
const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
m.uniformExcitation({ direction: "ux", series: new ConstantSeries({ factor: 1 }) });

// ---- 记录器（每个成功步自动记一条 (time, value)）----
const rDisp = m.recorder({ node: n2, dof: "ux" }); // response 默认 "disp"
const rVel = m.recorder({ node: n2, dof: "ux", response: "vel" });
const rAxial = m.recorder({ element: el, field: "axialForce" });

const a = m.analysis("transient", { dt: 0.05, integrator: new Newmark(), algorithm: new Linear() });
a.run(5);

// ---- 诊断 ----
console.log("a.iterations():", JSON.stringify(a.iterations())); // [1, 1, 1, 1, 1]
console.log("a.testNorms():", a.testNorms().map((x) => x.toExponential(4)).join(", "));
console.log("a.time:", a.time.toFixed(2));

// ---- recorder 历史 ----
console.log("\nstep   t      ux(rec)        vel(rec)       axial(rec)");
for (let k = 0; k < rDisp.length; k++) {
  console.log(
    `${String(k + 1).padStart(4)}  ${rDisp.times()[k].toFixed(2)}  ` +
      `${rDisp.values()[k].toExponential(6)}  ${rVel.values()[k].toExponential(6)}  ${rAxial.values()[k].toExponential(6)}`,
  );
}
console.log("\nCSV:\n" + rDisp.toCSV().trimEnd());

// 记录值与查询一致（已提交状态）
console.log("\nlast rec vs n2.disp()[0]:", rDisp.values()[4], n2.disp()[0]);
console.log("last rec vs el.axialForce():", rAxial.values()[4], el.axialForce());

// ---- 质量矩阵导出（COO）----
const mm = m.massMatrix();
let diag = 0;
for (let k = 0; k < mm.values.length; k++) {
  if (mm.rowIndices[k] === mm.colIndices[k]) diag += mm.values[k];
}
console.log(`\nmassMatrix: n=${mm.n}, nnz=${mm.values.length}, sum(diag)=${diag}`); // 1
