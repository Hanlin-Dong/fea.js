// SPDX-License-Identifier: MIT OR Apache-2.0
// 3D 刚架 — ElasticBeamColumn3D（3D 线弹性梁柱单元）+ Linear3D（vecxz 定向）。
//
//   node examples/beam3d_frame.js
//
// 3 杆 3D 刚架（ndm=3, ndf=6 → 每节点 [ux, uy, uz, rx, ry, rz]）：
//   node 1 (0,0,0) 固定；柱 1–2 到 2 (0,0,100)（vecxz=[1,0,0]）；
//   梁 2–3 到 3 (120,0,100)（vecxz=[0,0,1]）；梁 2–4 到 4 (0,−80,100)（vecxz=[0,0,1]）。
// 截面 A=10, E=30000, G=12000, J=50, Iy=60, Iz=100。
// 荷载：节点 3：Fy=5, Fz=−2, Mx=3；节点 4：Fx=4, My=−6；一步线性静力。
import { Model, ElasticBeamColumn3D, Linear3D } from "fea.js";

const m = new Model({ ndm: 3, ndf: 6 });
const n1 = m.addNode(1, 0, 0, 0);
const n2 = m.addNode(2, 0, 0, 100);
const n3 = m.addNode(3, 120, 0, 100);
const n4 = m.addNode(4, 0, -80, 100);
n1.fix("all");

const P = { A: 10, E: 30000, G: 12000, J: 50, Iy: 60, Iz: 100 };
const col = m.addElement(new ElasticBeamColumn3D({ i: n1, j: n2, ...P, transform: new Linear3D({ vecxz: [1, 0, 0] }) }));
const beamX = m.addElement(new ElasticBeamColumn3D({ i: n2, j: n3, ...P, transform: new Linear3D({ vecxz: [0, 0, 1] }) }));
const beamY = m.addElement(new ElasticBeamColumn3D({ i: n2, j: n4, ...P, transform: new Linear3D({ vecxz: [0, 0, 1] }) }));

const pat = m.plainPattern();
pat.nodalLoad(n3, { fy: 5, fz: -2, mx: 3 });
pat.nodalLoad(n4, { fx: 4, my: -6 });
const res = m.analysis("static").run(1);
console.log(`run(1): ok=${res.ok} steps=${res.steps} iterations=[${res.iterations}]`);

const fmt = (v) => Array.from(v).map((x) => x.toExponential(4).padStart(12)).join(" ");
console.log("disp2 [ux uy uz rx ry rz] :", fmt(n2.disp()));
console.log("disp3 [ux uy uz rx ry rz] :", fmt(n3.disp()));
console.log("disp4 [ux uy uz rx ry rz] :", fmt(n4.disp()));
console.log("R1    [ux uy uz rx ry rz] :", fmt(m.reactions().slice(0, 6)));
console.log("col  localForce (12)      :", fmt(col.basicForce()));
console.log("beamX localForce (12)     :", fmt(beamX.basicForce()));
console.log("beamY localForce (12)     :", fmt(beamY.basicForce()));
