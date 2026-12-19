// SPDX-License-Identifier: MIT OR Apache-2.0
// 查询类 API：`n.isFixed()` · `e.force()` · `m.systemMatrix()`。
//
//   node examples/queries.js
//
// 单杆：1(0,0) 固定；2(2,0) uy 固定；E=100, A=1 → EA/L = 50；节点 2 受 Fx=50 → u=1, N=50。
import { Model, Elastic, Truss } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 2, 0);
n1.fix("ux", "uy");
n2.fix("uy");
const e = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
m.plainPattern().nodalLoad(n2, { fx: 50 });

// 1) 约束查询
console.log("n1.isFixed('ux') =", n1.isFixed("ux"), "  n1.isFixed(2) =", n1.isFixed(2));
console.log("n2.isFixed('ux') =", n2.isFixed("ux"), "  n2.isFixed('uy') =", n2.isFixed("uy"));

// 2) 系统（切线刚度）矩阵：完整 dof（节点 tag 升序 × ndf），坐标格式
const sm = m.systemMatrix();
console.log(`systemMatrix: n=${sm.n}, triplets=${sm.values.length}`);
for (let t = 0; t < sm.values.length; t++) {
  console.log(`  K[${sm.rowIndices[t]}, ${sm.colIndices[t]}] = ${sm.values[t]}`);
}

// 3) 求解后：位移 / 轴力 / 单元节点力
m.analysis("static").run(1);
console.log("n2.disp()      =", Array.from(n2.disp()));
console.log("e.axialForce() =", e.axialForce());
console.log("e.force()      =", Array.from(e.force()));
