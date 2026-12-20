// SPDX-License-Identifier: MIT OR Apache-2.0
// Example 8.1 — 3D cantilever brick beam (Brick + ElasticIsotropic).
//
//   node examples/example8_1_brick_cantilever.js
//
// 模型（units: kip, in）：梁 2×2×10，2×2×6 六面体网格（63 节点 / 24 单元）；
// E=100, nu=0.25；z=0 面节点 1..9 全固定；节点 63 荷载 (0.1, 0.1, 0)，线性时间序列 5 步
// （LoadControl 步长 1 → 末步总荷载 5×(0.1,0.1,0) = (0.5,0.5,0)）。
// 对应 golden：tests/golden/L4_continuum_3d.json → values.example8_1。
import { Model, ElasticIsotropic, Brick, LinearSeries } from "fea.js";

const nx = 2;
const ny = 2;
const nz = 6;
const m = new Model({ ndm: 3, ndf: 3 });

const nodes = [];
for (let k = 0; k <= nz; k++) {
  const z = (10 * k) / nz;
  for (let j = 0; j <= ny; j++) {
    const y = -1 + (2 * j) / ny;
    for (let i = 0; i <= nx; i++) {
      const x = -1 + (2 * i) / nx;
      const tag = 1 + k * (nx + 1) * (ny + 1) + j * (nx + 1) + i;
      nodes[tag] = m.addNode(tag, x, y, z);
    }
  }
}

// 固定 z=0 面（节点 1..9，全部 3 个平动自由度）
for (let t = 1; t <= 9; t++) nodes[t].fix("ux", "uy", "uz");

const mat = new ElasticIsotropic({ E: 100, nu: 0.25 });
const elems = [];
for (let k = 0; k < nz; k++) {
  for (let j = 0; j < ny; j++) {
    for (let i = 0; i < nx; i++) {
      const b = 1 + k * (nx + 1) * (ny + 1) + j * (nx + 1) + i;
      const ns = [
        nodes[b],
        nodes[b + 1],
        nodes[b + 4],
        nodes[b + 3],
        nodes[b + 9],
        nodes[b + 10],
        nodes[b + 13],
        nodes[b + 12],
      ];
      elems.push(m.addElement(new Brick({ nodes: ns, material: mat })));
    }
  }
}

const loadNode = nodes.length - 1;
const p = m.plainPattern(new LinearSeries());
p.nodalLoad(nodes[loadNode], { fx: 0.1, fy: 0.1, fz: 0 });

const a = m.analysis("static", { solver: "bandGeneral" });
const res = a.run(5);
console.log(`run(5): ok=${res.ok} steps=${res.steps} iterations=[${res.iterations}]`);

const fmt = (v) => Array.from(v, (x) => x.toExponential(6)).join(", ");
console.log(`tip (node ${loadNode}) disp         : [${fmt(nodes[loadNode].disp())}]`);
const r = m.reactions();
let sx = 0;
let sy = 0;
let sz = 0;
for (let i = 0; i < r.length; i += 3) {
  sx += r[i];
  sy += r[i + 1];
  sz += r[i + 2];
}
console.log(`reaction sum (all nodes)      : [${fmt([sx, sy, sz])}]  (total load = [0.5, 0.5, 0])`);
const s0 = elems[23].stress();
const e0 = elems[23].strain();
console.log(`element 24 GP0 stress [s11,s22,s33,t12,t23,t31]: [${fmt(s0.slice(0, 6))}]`);
console.log(`element 24 GP0 strain [e11,e22,e33,g12,g23,g31]: [${fmt(e0.slice(0, 6))}]`);
