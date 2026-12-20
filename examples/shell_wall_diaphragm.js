// SPDX-License-Identifier: MIT OR Apache-2.0
// 壳剪力墙 + 刚性隔板（ShellMITC4 + rigidDiaphragm）。
//
//   node examples/shell_wall_diaphragm.js
//
// 模型（golden: tests/golden/L4_shell.json → values.shell_wall_diaphragm）：
// 竖直 2×2 壳墙（xz 平面，y=0；高 2、宽 2，E=2000, nu=0.25, h=0.1）；底边节点 1,2,3
// 全固定；顶层节点 7(0,0,2)、8(1,0,2)、9(2,0,2) 用 rigidDiaphragm 以 8 为主节点、
// 法向 y（direction=2，xz 平面）绑成刚性隔板；荷载：节点 9 fx=1.0（面内）、节点 7 fy=-0.3
// （面外）；ConstantSeries 单步。
import { Model, ElasticMembranePlateSection, ShellMITC4, ConstantSeries } from "fea.js";

const m = new Model({ ndm: 3, ndf: 6 });
const nodes = [];
for (let j = 0; j < 3; j++) {
  for (let i = 0; i < 3; i++) {
    nodes.push(m.addNode(1 + j * 3 + i, i, 0, j));
  }
}

const section = new ElasticMembranePlateSection({ E: 2000, nu: 0.25, h: 0.1 });
const elems = [];
for (let j = 0; j < 2; j++) {
  for (let i = 0; i < 2; i++) {
    const a = j * 3 + i;
    elems.push(m.addElement(new ShellMITC4({ nodes: [nodes[a], nodes[a + 1], nodes[a + 4], nodes[a + 3]], section })));
  }
}
for (const t of [0, 1, 2]) nodes[t].fix("ux", "uy", "uz", "rx", "ry", "rz");

// 顶层刚性隔板：法向 y（xz 平面）→ 约束从节点 ux / uz / ry
m.rigidDiaphragm({ direction: 2, master: nodes[7], nodes: [nodes[6], nodes[8]] });

const p = m.plainPattern(new ConstantSeries({ factor: 1 }));
p.nodalLoad(nodes[8], { fx: 1.0 });
p.nodalLoad(nodes[6], { fy: -0.3 });

const a = m.analysis("static", { solver: "bandGeneral" });
const res = a.run(1);
console.log(`run(1): ok=${res.ok} steps=${res.steps} iterations=[${res.iterations}]`);

const fmt = (v) => Array.from(v, (x) => x.toExponential(6)).join(", ");
const um = nodes[7].disp();
console.log(`master node 8 disp [ux uy uz rx ry rz] : [${fmt(um)}]`);
for (const [tag, x] of [[7, 0], [9, 2]]) {
  const u = nodes[tag - 1].disp();
  const dx = x - 1;
  console.log(
    `slave  node ${tag} disp                  : [${fmt(u)}]   (ux=ux_m, uz=uz_m−dx·ry_m=${(um[2] - dx * um[4]).toExponential(6)}, ry=ry_m)`,
  );
}
const r = m.reactions();
let sum = [0, 0, 0, 0, 0, 0];
for (let i = 0; i < r.length; i += 6) for (let d = 0; d < 6; d++) sum[d] += r[i + d];
console.log(`reaction sum [Fx Fy Fz Mx My Mz]       : [${fmt(sum)}]   (total load = [1, -0.3, 0, 0, 0, 0])`);
const f1 = elems[0].force();
console.log(`element 1 force (first 6)              : [${fmt(f1.slice(0, 6))}]`);
