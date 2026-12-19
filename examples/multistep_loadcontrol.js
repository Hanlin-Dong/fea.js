// SPDX-License-Identifier: MIT OR Apache-2.0
// LoadControl 多步 + 时间序列：LinearSeries（默认）vs ConstantSeries / LinearSeries({factor})。
//
//   node examples/multistep_loadcontrol.js
//
// 单杆 1(0,0)–2(2,0)：E=100, A=1, 节点 2 受 Fx=50 → 单步位移 u = P·L/(EA) = 1.0。
// 每 run(1) 一步：伪时间 t += stepSize（默认 1）；荷载 = series.factor_at(t) · P。
import { Model, Elastic, Truss, LinearSeries, ConstantSeries } from "fea.js";

function runThree(series) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 2, 0);
  n1.fix("ux", "uy");
  n2.fix("uy");
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));

  const p = series ? m.plainPattern(series) : m.plainPattern(); // 不给 series = LinearSeries
  p.nodalLoad(n2, { fx: 50 });

  const a = m.analysis("static");
  const out = [];
  for (let i = 0; i < 3; i++) {
    a.run(1);
    out.push(Number(n2.disp()[0].toFixed(6)));
  }
  return out;
}

console.log("LinearSeries (default)   :", runThree(undefined)); // [1, 2, 3]
console.log("ConstantSeries           :", runThree(new ConstantSeries())); // [1, 1, 1]
console.log("LinearSeries({factor: 2}) :", runThree(new LinearSeries({ factor: 2 }))); // [2, 4, 6]
