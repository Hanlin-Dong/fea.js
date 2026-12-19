// SPDX-License-Identifier: MIT OR Apache-2.0
// Example 1.1 — 2D 3-bar elastic truss, single static load (units: kip, in).
//
//   node examples/example1_1.js
//
// Prereq: `pnpm install`（一次）+ `pnpm build:js`（改了 Rust 之后）。
import { Model, Elastic, Truss } from "fea.js";

// 1) model: 4 nodes, 2 DOF/node (ux, uy)
const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 144, 0);
const n3 = m.addNode(3, 168, 0);
const n4 = m.addNode(4, 72, 96);

// supports
n1.fix("ux", "uy");
n2.fix("ux", "uy");
n3.fix("ux", "uy");

// 2) material (reusable spec object) + 3 truss elements
const steel = new Elastic({ E: 3000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5, material: steel }));
const e3 = m.addElement(new Truss({ i: n3, j: n4, A: 5, material: steel }));

// 3) load pattern
const p = m.plainPattern();
p.nodalLoad(n4, { fx: 100, fy: -50 });

// 4) static analysis: LoadControl(1) + Linear + sparse LLT
const a = m.analysis("static", { solver: "bandSPD" });
const res = a.run(1);
console.log(`run(1): ok=${res.ok} steps=${res.steps} iterations=[${res.iterations}]`);

// 5) results
const fmt = (v) => Array.from(v, (x) => x.toFixed(6)).join(", ");
console.log(`node 4 disp  : [${fmt(n4.disp())}]`);
console.log(`reactions    : [${fmt(m.reactions().slice(0, 6))}]  (nodes 1,2,3 × ux,uy; node 4 free ⇒ ≈0)`);
console.log(`axial forces : [${[e1.axialForce(), e2.axialForce(), e3.axialForce()].map((x) => x.toFixed(6)).join(", ")}]  (tension +)`);
