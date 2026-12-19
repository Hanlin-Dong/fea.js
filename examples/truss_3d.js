// SPDX-License-Identifier: MIT OR Apache-2.0
// 3D truss — 3-bar space truss (tripod), ndm=3, ndf=3, single static load.
//
//   node examples/truss_3d.js
//
// Base nodes 1–3 fixed; apex node 4 loaded with (Fx, Fy, Fz) = (10, −5, −20).
import { Model, Elastic, Truss } from "fea.js";

const m = new Model({ ndm: 3, ndf: 3 });
const n1 = m.addNode(1, 0, 0, 0);
const n2 = m.addNode(2, 4, 0, 0);
const n3 = m.addNode(3, 0, 4, 0);
const n4 = m.addNode(4, 1.5, 1.5, 3);

for (const n of [n1, n2, n3]) n.fix("all"); // ux, uy, uz

const steel = new Elastic({ E: 29000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 2.0, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 1.5, material: steel }));
const e3 = m.addElement(new Truss({ i: n3, j: n4, A: 1.5, material: steel }));

const p = m.plainPattern();
p.nodalLoad(n4, { fx: 10, fy: -5, fz: -20 });

const a = m.analysis("static", { solver: "bandGeneral" });
a.run(1);

const fmt = (v) => Array.from(v, (x) => x.toFixed(6)).join(", ");
console.log(`apex disp (ux, uy, uz): [${fmt(n4.disp())}]`);
console.log(`reactions (nodes 1–3) : [${fmt(m.reactions().slice(0, 9))}]`);
console.log(`axial forces          : [${[e1.axialForce(), e2.axialForce(), e3.axialForce()].map((x) => x.toFixed(4)).join(", ")}]`);
