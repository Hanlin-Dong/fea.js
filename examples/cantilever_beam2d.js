// SPDX-License-Identifier: MIT OR Apache-2.0
// ElasticBeamColumn2D + Linear2D — 2D 悬臂梁（Euler–Bernoulli），闭合解 PL³/3EI。
//
//   node examples/cantilever_beam2d.js
//
// 节点 1 (0,0) 固定（ux, uy, rz）；节点 2 (120,0)；A=10, E=30000, I=100；节点 2 受 Fy = −10。
// 闭合解：u_y = −PL³/3EI = −1.92；θ_z = −PL²/2EI = −0.024；反力 [0, 10, 1200]。
import { Model, ElasticBeamColumn2D, Linear2D } from "fea.js";

// 1) frame model: ndm=2, ndf=3 → 每节点 [ux, uy, rz]
const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 120, 0);
n1.fix("ux", "uy", "rz");

// 2) element: ElasticBeamColumn2D（transform 省略 = Linear2D）
const el = m.addElement(
  new ElasticBeamColumn2D({ i: n1, j: n2, A: 10, E: 30000, I: 100, transform: new Linear2D() }),
);

// 3) load + static analysis
m.plainPattern().nodalLoad(n2, { fy: -10 });
const res = m.analysis("static", { solver: "bandSPD" }).run(1);
console.log(`run(1): ok=${res.ok} steps=${res.steps} iterations=[${res.iterations}] time=${res.time}`);

// 4) results
const fmt = (v) => Array.from(v, (x) => (Math.abs(x) < 1e-9 ? 0 : x).toFixed(6)).join(", ");
console.log(`node 2 disp  : [${fmt(n2.disp())}]   (uy = −PL³/3EI = −1.92, rz = −PL²/2EI = −0.024)`);
console.log(`reactions    : [${fmt(m.reactions().slice(0, 3))}]   (node 1; node 2 free ⇒ ≈0)`);
console.log(`el.force()   : [${fmt(el.force())}]   (global end forces = K_e d)`);
console.log(`basicForce   : [${fmt(el.basicForce())}]   ([N, M_i, M_j])`);
console.log(`basicDeform. : [${fmt(el.basicDeformation())}]   ([δ, θ_i', θ_j'])`);
