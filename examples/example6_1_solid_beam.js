// SPDX-License-Identifier: MIT OR Apache-2.0
// Example 6.1 — 2D solid simply supported beam (FourNodeQuad + ElasticIsotropic, plane strain).
//
//   node examples/example6_1_solid_beam.js
//
// 模型（units: kip, in）：梁 40×10，8×2 四边形网格（27 节点 / 16 单元）；
// E=1000, nu=0.25, thickness=1, PlaneStrain；节点 1 固定、节点 9（右下）竖向约束；
// 节点 5（底中）与节点 23（顶中）各 fy = −1（ConstantSeries，单静力步）。
// 对应 golden：tests/golden/L4_continuum_2d.json → values.example6_1。
import { Model, ElasticIsotropic, FourNodeQuad, ConstantSeries } from "fea.js";

const nx = 8;
const ny = 2;
const L = 40;
const H = 10;

const m = new Model({ ndm: 2, ndf: 2 });
const nodes = [];
for (let j = 0; j <= ny; j++) {
  for (let i = 0; i <= nx; i++) {
    nodes.push(m.addNode(1 + j * (nx + 1) + i, (L * i) / nx, (H * j) / ny));
  }
}

// pin at bottom-left (node 1), roller at bottom-right (node nx+1 = 9)
nodes[0].fix("ux", "uy");
nodes[nx].fix("uy");

const mat = new ElasticIsotropic({ E: 1000, nu: 0.25 });
const elems = [];
for (let j = 0; j < ny; j++) {
  for (let i = 0; i < nx; i++) {
    const a = 1 + j * (nx + 1) + i;
    const ns = [nodes[a - 1], nodes[a], nodes[a + nx + 1], nodes[a + nx]];
    elems.push(
      m.addElement(
        new FourNodeQuad({ nodes: ns, material: mat, thickness: 1, type: "PlaneStrain" }),
      ),
    );
  }
}

// two vertical point loads at bottom/top centreline nodes (5 and 23)
const l1 = nx / 2 + 1;
const l2 = l1 + ny * (nx + 1);
const p = m.plainPattern(new ConstantSeries());
p.nodalLoad(nodes[l1 - 1], { fy: -1 });
p.nodalLoad(nodes[l2 - 1], { fy: -1 });

const a = m.analysis("static", { solver: "bandGeneral" });
const res = a.run(1);
console.log(`run(1): ok=${res.ok} steps=${res.steps} iterations=[${res.iterations}]`);

const fmt = (v) => Array.from(v, (x) => x.toExponential(6)).join(", ");
console.log(`bottom centre (node ${l1}) disp : [${fmt(nodes[l1 - 1].disp())}]`);
console.log(`top centre    (node ${l2}) disp : [${fmt(nodes[l2 - 1].disp())}]`);

const r = m.reactions();
let rx = 0;
let ry = 0;
for (let i = 0; i < r.length; i += 2) {
  rx += r[i];
  ry += r[i + 1];
}
console.log(`reaction sum (all nodes)       : [${fmt([rx, ry])}]  (total load = [0, -2])`);
console.log(`R at pin node 1                : [${fmt([r[0], r[1]])}]`);
console.log(`R at roller node ${nx + 1}            : [${fmt([r[2 * nx], r[2 * nx + 1]])}]`);

const s0 = elems[0].stress();
const e0 = elems[0].strain();
console.log(`element 1 GP0 stress [s11,s22,t12]: [${fmt(s0.slice(0, 3))}]`);
console.log(`element 1 GP0 strain [e11,e22,g12]: [${fmt(e0.slice(0, 3))}]`);
