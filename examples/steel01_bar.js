// SPDX-License-Identifier: MIT OR Apache-2.0
// Steel01 单杆 + Newton-Raphson — 双线性随动硬化，LoadControl 5 步（弹性 → 屈服 → 屈服后）。
//
//   node examples/steel01_bar.js
//
// 节点 1 (0,0) 固定 ux,uy；节点 2 (10,0) 固定 uy；A=1。
// Steel01: Fy=10, E=1000, b=0.05 → 屈服后切线 Et = b·E = 50；屈服位移 uy = Fy·L/E = 0.1。
// 荷载 Fx = 5 @ node 2，Linear 序列 → 第 k 步 P = 5k：
//   k=1: u = 0.05（弹性）；k=2: u = 0.1（刚到屈服）；k=3..5: u = 0.1 + (P − 10)/5 = 1.1, 2.1, 3.1
import { Model, Truss, Steel01, NewtonRaphson } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 10, 0);
n1.fix("ux", "uy");
n2.fix("uy");

const steel = new Steel01({ Fy: 10, E: 1000, b: 0.05 });
const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: steel }));
m.plainPattern().nodalLoad(n2, { fx: 5 });

const a = m.analysis("static", {
  solver: "bandGeneral",
  algorithm: new NewtonRaphson({ tol: 1e-10, maxIter: 30 }),
});

console.log("step   P     ux        axial     iterations");
for (let k = 1; k <= 5; k++) {
  const res = a.run(1);
  const P = 5 * k;
  console.log(
    `${String(k).padStart(4)}  ${String(P).padStart(3)}  ${n2.disp()[0].toFixed(6).padStart(8)}  ${el.axialForce().toFixed(4).padStart(8)}  [${res.iterations}]`,
  );
}
