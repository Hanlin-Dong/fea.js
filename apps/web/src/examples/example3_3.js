// SPDX-License-Identifier: MIT OR Apache-2.0
// Example 3.3 — 3D 两层两跨空间框架（ElasticBeamColumn3D + Linear3D，4 步 LoadControl）。
// 27 节点（3×3×3）· 42 单元（18 柱 + 24 梁）· 底部 9 节点固支；
// 顶层 9 节点承受侧向 +x（8/节点）与竖向重力 −z（12/节点）；默认 LinearSeries（t = 1..4）。
const { Model, ElasticBeamColumn3D, Linear3D } = fea;

const nx = 2;
const ny = 2;
const nz = 2;
const sx = 120;
const sy = 100;
const sz = 120;

const m = new Model({ ndm: 3, ndf: 6 });
const grid = new Map();
const nodeList = [];
let tag = 0;
for (let k = 0; k <= nz; k++) {
  for (let j = 0; j <= ny; j++) {
    for (let i = 0; i <= nx; i++) {
      const n = m.addNode(++tag, i * sx, j * sy, k * sz);
      grid.set(`${i},${j},${k}`, n);
      nodeList.push(n);
      if (k === 0) n.fix("ux", "uy", "uz", "rx", "ry", "rz");
    }
  }
}

const COL = { A: 24, E: 29000, G: 11200, J: 150, Iy: 2500, Iz: 2500 };
const BEAM = { A: 20, E: 29000, G: 11200, J: 100, Iy: 2000, Iz: 3000 };
const vecCol = new Linear3D({ vecxz: [1, 0, 0] });
const vecBeam = new Linear3D({ vecxz: [0, 0, 1] });

const elements = [];
const addBeam = (i1, j1, k1, i2, j2, k2, P, transform, group) => {
  const i = grid.get(`${i1},${j1},${k1}`);
  const j = grid.get(`${i2},${j2},${k2}`);
  m.addElement(new ElasticBeamColumn3D({ i, j, ...P, transform }));
  elements.push({ type: "beam", nodes: [i.tag, j.tag], group });
};

// 柱：沿 +z，vecxz = [1,0,0]
for (let k = 1; k <= nz; k++) {
  for (let j = 0; j <= ny; j++) {
    for (let i = 0; i <= nx; i++) addBeam(i, j, k - 1, i, j, k, COL, vecCol, "column");
  }
}
// 梁：每层沿 x / y 两向，vecxz = [0,0,1]
for (let k = 1; k <= nz; k++) {
  for (let j = 0; j <= ny; j++) {
    for (let i = 0; i < nx; i++) addBeam(i, j, k, i + 1, j, k, BEAM, vecBeam, "beam");
  }
  for (let i = 0; i <= nx; i++) {
    for (let j = 0; j < ny; j++) addBeam(i, j, k, i, j + 1, k, BEAM, vecBeam, "beam");
  }
}

// 顶层荷载：侧向 +x 与竖向重力 −z（参考值，按 LinearSeries 逐步放大）
// loads 仅用于视图箭头（参考荷载）；逐帧实际荷载随序列步 t=1..4 放大，箭头不代表逐帧实际值。
const loads = [];
const p = m.plainPattern();
for (let j = 0; j <= ny; j++) {
  for (let i = 0; i <= nx; i++) {
    const n = grid.get(`${i},${j},${nz}`);
    p.nodalLoad(n, { fx: 8, fz: -12 });
    loads.push({ node: n.tag, values: [8, 0, -12] });
  }
}

// 4 步 LoadControl（默认 LinearSeries → 每步 t = 1,2,3,4）
const a = m.analysis("static", { solver: "bandGeneral" });
const nodes = nodeList;
const snap = () => nodes.flatMap((n) => Array.from(n.disp()));
const frames = [{ label: "t = 0", u: new Array(nodes.length * 6).fill(0) }];
const iterations = [];
for (let step = 1; step <= 4; step++) {
  const res = a.run(1);
  iterations.push(...Array.from(res.iterations));
  frames.push({ label: `Step ${step} (t = ${step})`, u: snap() });
}

const last = frames[frames.length - 1].u;
let top = { value: 0, node: nodes[0].tag };
for (const n of nodes) {
  const d = n.disp();
  const v = Math.hypot(d[0], d[1], d[2]);
  if (v > top.value) top = { value: v, node: n.tag };
}
const topNode = grid.get(`${nx},${ny},${nz}`);
const td = topNode.disp();
const fmt = (v) => Array.from(v, (x) => x.toFixed(6)).join(", ");

return {
  title: "Example 3.3 — 3D Two-Story Space Frame",
  ndm: 3,
  ndf: 6,
  mesh: {
    nodes: nodes.map((n) => {
      const c = Array.from(n.coords());
      return { tag: n.tag, x: c[0], y: c[1], z: c[2] };
    }),
    elements,
  },
  supports: nodes
    .filter((n) => n.tag <= (nx + 1) * (ny + 1))
    .map((n) => ({ node: n.tag, fixed: [0, 1, 2, 3, 4, 5] })),
  loads,
  frames,
  summary: {
    ok: true,
    steps: 4,
    iterations,
    maxDisp: { value: top.value, node: top.node },
    extra: {
      "Roof node": String(top.node),
      "Roof displacement [ux, uy, uz]": `[${fmt(td.slice(0, 3))}]`,
      "Roof total displacement": top.value.toFixed(6),
      "Roof lateral drift ux": td[0].toFixed(6),
      "Roof vertical displacement uz": td[2].toFixed(6),
      "Mesh size": "27 nodes / 42 elements (18 columns + 24 beams)",
      "Load steps": "4 steps (LinearSeries, roof reference load Fx=8, Fz=−12) per node",
    },
  },
  logs: [
    `nodes=${nodes.length} elements=${elements.length} dof=${nodes.length * 6}`,
    `4 steps completed: iterations=[${iterations}]`,
    `Roof node ${top.node} displacement = [${fmt(td.slice(0, 3))}]  |u|=${top.value.toFixed(6)}`,
  ],
};
