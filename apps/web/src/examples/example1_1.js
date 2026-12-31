// SPDX-License-Identifier: MIT OR Apache-2.0
// Example 1.1 — 2D 三杆弹性桁架（单位：kip, in）。
// 模型与 examples/example1_1.js 一致；golden：tests/golden/L1_example1_1.json → values。
// 脚本协议：函数体；参数 fea = fea.js 命名空间；必须 return 场景对象（mesh / frames / summary）。
const { Model, Elastic, Truss } = fea;

// 1) 模型：4 节点，每节点 2 dof（ux, uy）
const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 144, 0);
const n3 = m.addNode(3, 168, 0);
const n4 = m.addNode(4, 72, 96);
n1.fix("ux", "uy");
n2.fix("ux", "uy");
n3.fix("ux", "uy");

// 2) 材料与 3 根桁架杆：E = 3000，A = 10 / 5 / 5
const steel = new Elastic({ E: 3000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5, material: steel }));
const e3 = m.addElement(new Truss({ i: n3, j: n4, A: 5, material: steel }));

// 3) 荷载：节点 4 受 (Fx, Fy) = (100, −50)
const p = m.plainPattern();
p.nodalLoad(n4, { fx: 100, fy: -50 });

// 4) 线性静力（bandGeneral；1 步）
const res = m.analysis("static", { solver: "bandGeneral" }).run(1);

// 5) 场景对象：节点按 tag 顺序；每帧位移 = 节点数 × ndf 展平
const nodes = [n1, n2, n3, n4];
const snap = () => nodes.flatMap((n) => Array.from(n.disp()));
const u4 = n4.disp();
const maxDisp = (() => {
  let best = { value: 0, node: 1 };
  for (const n of nodes) {
    const d = n.disp();
    const v = Math.hypot(d[0], d[1]);
    if (v > best.value) best = { value: v, node: n.tag };
  }
  return best;
})();

return {
  title: "Example 1.1 — 2D Three-Bar Truss",
  ndm: 2,
  ndf: 2,
  mesh: {
    nodes: nodes.map((n) => ({ tag: n.tag, x: Array.from(n.coords())[0], y: Array.from(n.coords())[1], z: 0 })),
    elements: [
      { type: "truss", nodes: [1, 4], group: "Bar 1" },
      { type: "truss", nodes: [2, 4], group: "Bar 2" },
      { type: "truss", nodes: [3, 4], group: "Bar 3" },
    ],
  },
  supports: [
    { node: 1, fixed: [0, 1] },
    { node: 2, fixed: [0, 1] },
    { node: 3, fixed: [0, 1] },
  ],
  loads: [{ node: 4, values: [100, -50] }],
  frames: [
    { label: "t = 0", u: new Array(nodes.length * 2).fill(0) },
    { label: "Linear static solution", u: snap() },
  ],
  summary: {
    ok: true,
    steps: res.steps,
    iterations: Array.from(res.iterations),
    maxDisp: { value: maxDisp.value, node: maxDisp.node },
    extra: {
      "Node 4 displacement ux": String(u4[0]),
      "Node 4 displacement uy": String(u4[1]),
      "Bar 1 axial force": String(e1.axialForce()),
      "Bar 2 axial force": String(e2.axialForce()),
      "Bar 3 axial force": String(e3.axialForce()),
    },
  },
  logs: [
    `run(1): ok=${res.ok} steps=${res.steps} iterations=[${res.iterations}]`,
    `Node 4 displacement: [${u4[0].toFixed(6)}, ${u4[1].toFixed(6)}]`,
  ],
};
