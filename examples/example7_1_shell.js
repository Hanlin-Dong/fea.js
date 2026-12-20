// SPDX-License-Identifier: MIT OR Apache-2.0
// Example 7.1 — 3D 曲面壳屋顶（ShellMITC4 + ElasticMembranePlateSection）。
//
//   node examples/example7_1_shell.js
//
// 模型（OpenSees primer Example 7.1 风格；golden: tests/golden/L4_shell.json →
// values.example7_1）：8×2 MITC4 壳网格（3 列 × 9 行 = 27 节点 / 16 单元）；
// E=3000, nu=0.25, h=1.175；左/右列在 z=20 处向内收 10，中间列 x=0，屋面为
// 抛物线拱形 y=10·(1−((z−20)/20)²)；z=0 与 z=40 边节点固定 {ux,uy,uz,ry,rz}（rx 自由）；
// 节点 5/14/23 竖向荷载 fy = −0.25/−0.5/−0.25；LinearSeries 5 步 → 总荷载 fy = −5。
import { Model, ElasticMembranePlateSection, ShellMITC4, LinearSeries } from "fea.js";

const m = new Model({ ndm: 3, ndf: 6 });
const nodes = [];
for (let c = 0; c < 3; c++) {
  const sgn = c - 1; // -1, 0, +1
  for (let r = 0; r < 9; r++) {
    const z = 5 * r;
    const q = 1 - ((z - 20) / 20) ** 2; // 0 → 1 → 0
    const x = sgn * (20 - 10 * q);
    const y = 10 * q;
    nodes.push(m.addNode(1 + c * 9 + r, x, y, z));
  }
}

const section = new ElasticMembranePlateSection({ E: 3000, nu: 0.25, h: 1.175 });
const elems = [];
for (let c = 0; c < 2; c++) {
  for (let r = 0; r < 8; r++) {
    const a = c * 9 + r; // 0-based
    elems.push(m.addElement(new ShellMITC4({ nodes: [nodes[a], nodes[a + 1], nodes[a + 10], nodes[a + 9]], section })));
  }
}
for (let c = 0; c < 3; c++) {
  for (const r of [0, 8]) {
    nodes[c * 9 + r].fix("ux", "uy", "uz", "ry", "rz");
  }
}

const p = m.plainPattern(new LinearSeries());
p.nodalLoad(nodes[4], { fy: -0.25 });
p.nodalLoad(nodes[13], { fy: -0.5 });
p.nodalLoad(nodes[22], { fy: -0.25 });

const a = m.analysis("static", { solver: "bandGeneral" });
const res = a.run(5);
console.log(`run(5): ok=${res.ok} steps=${res.steps} iterations=[${res.iterations}]`);

const fmt = (v) => Array.from(v, (x) => x.toExponential(6)).join(", ");
console.log(`node 5  disp [ux uy uz rx ry rz] : [${fmt(nodes[4].disp())}]   (golden ux=-1.162605e-4, uy=-1.528358e-2, rz=-1.596382e-4)`);
console.log(`node 14 disp [ux uy uz rx ry rz] : [${fmt(nodes[13].disp())}]   (golden uy=-1.615351e-2)`);
console.log(`node 23 disp [ux uy uz rx ry rz] : [${fmt(nodes[22].disp())}]   (golden ux=+1.162605e-4, uy=-1.528358e-2, rz=+1.596382e-4)`);
const r = m.reactions();
let sum = [0, 0, 0, 0, 0, 0];
for (let i = 0; i < r.length; i += 6) for (let d = 0; d < 6; d++) sum[d] += r[i + d];
console.log(`reaction sum [Fx Fy Fz Mx My Mz] : [${fmt(sum)}]   (total load = [0, -5, 0, 0, 0, 0])`);
const f1 = elems[0].force();
console.log(`element 1 force (first 6)       : [${fmt(f1.slice(0, 6))}]`);
