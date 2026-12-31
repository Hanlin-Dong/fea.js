// SPDX-License-Identifier: MIT OR Apache-2.0
// Example 3.1 — 2D 两层两跨钢框架 pushover（Steel01 纤维截面 + DispBeamColumn2D + DisplacementControl）。
// 9 节点（3×3）· 10 单元（6 柱 + 4 梁）；底层 3 节点固支；先重力 −120/节点（ConstantSeries），
// 再侧向位移控制：屋顶中节点 ux 每步 +0.1，共 20 步（顶点 2.0）；Lobatto 5 点积分、NewtonRaphson。
const {
  Model,
  Steel01,
  FiberSection,
  RectPatch,
  DispBeamColumn2D,
  Lobatto,
  ConstantSeries,
  NewtonRaphson,
  DisplacementControl,
} = fea;

const m = new Model({ ndm: 2, ndf: 3 });
const xs = [0, 120, 240];
const ys = [0, 120, 240];
const grid = [];
let tag = 0;
for (let lv = 0; lv < 3; lv++) {
  grid[lv] = [];
  for (let c = 0; c < 3; c++) {
    grid[lv][c] = m.addNode(++tag, xs[c], ys[lv]);
  }
  if (lv === 0) for (let c = 0; c < 3; c++) grid[lv][c].fix("ux", "uy", "rz");
}

// 全钢纤维截面：16 × 8 in（10 条纤维；Steel01 Fy=50, E=29000, b=0.01）
const steel = new Steel01({ Fy: 50, E: 29000, b: 0.01 });
const sec = new FiberSection({
  patches: [new RectPatch({ yI: -8, zI: -4, yJ: 8, zJ: 4, ny: 10, nz: 1, material: steel })],
});
const newton = () => new NewtonRaphson({ tol: 1e-8, maxIter: 60 });

// 单元：每层 3 柱 + 2 梁
const elements = [];
const addBeam = (i, j, group) => {
  m.addElement(
    new DispBeamColumn2D({ i, j, section: sec, integration: new Lobatto({ points: 5 }) }),
  );
  elements.push({ type: "beam", nodes: [i.tag, j.tag], group });
};
for (let lv = 1; lv < 3; lv++) {
  for (let c = 0; c < 3; c++) addBeam(grid[lv - 1][c], grid[lv][c], "column");
  for (let c = 0; c < 2; c++) addBeam(grid[lv][c], grid[lv][c + 1], "beam");
}

// 1) 重力：每层 3 节点各 fy = −120（ConstantSeries，保持常量）
const pg = m.plainPattern(new ConstantSeries());
for (let c = 0; c < 3; c++) {
  pg.nodalLoad(grid[1][c], { fy: -120 });
  pg.nodalLoad(grid[2][c], { fy: -120 });
}
const gres = m.analysis("static", { algorithm: newton() }).run(1);

// 2) 侧向参考荷载：一层 fx=100、屋顶 fx=200（默认 LinearSeries，随位移控制加载）
const pl = m.plainPattern();
for (let c = 0; c < 3; c++) {
  pl.nodalLoad(grid[1][c], { fx: 100 });
  pl.nodalLoad(grid[2][c], { fx: 200 });
}

const nodes = grid.flat();
const snap = () => nodes.flatMap((n) => Array.from(n.disp()));
const frames = [
  { label: "t = 0", u: new Array(nodes.length * 3).fill(0) },
  { label: "Gravity", u: snap() },
];
const roof = grid[2][1];
const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: roof, dof: "ux", step: 0.1 }),
  algorithm: newton(),
});
const iterations = Array.from(gres.iterations);
const steps = 20;
for (let k = 1; k <= steps; k++) {
  const res = a.run(1);
  iterations.push(...Array.from(res.iterations));
  frames.push({ label: `pushover ${k} (ux=${(0.1 * k).toFixed(1)})`, u: snap() });
}

const rd = roof.disp();
let top = { value: 0, node: nodes[0].tag };
for (const n of nodes) {
  const d = n.disp();
  const v = Math.hypot(d[0], d[1]);
  if (v > top.value) top = { value: v, node: n.tag };
}
const r = m.reactions();
let baseV = 0;
let baseVY = 0;
for (let i = 0; i < r.length; i += 3) {
  baseV -= r[i];
  baseVY -= r[i + 1];
}
const fmt = (v) => Array.from(v, (x) => x.toFixed(6)).join(", ");

// 仅用于视图箭头：参考/组合荷载（侧向为 DisplacementControl 的参考荷载，随加载步按比例放大；
// 竖向为重力常量）；不是逐帧实际荷载值。
const loads = [];
for (let c = 0; c < 3; c++) loads.push({ node: grid[1][c].tag, values: [100, -120] });
for (let c = 0; c < 3; c++) loads.push({ node: grid[2][c].tag, values: [200, -120] });

return {
  title: "Example 3.1 — 2D Steel Frame Pushover",
  ndm: 2,
  ndf: 3,
  mesh: {
    nodes: nodes.map((n) => {
      const c = Array.from(n.coords());
      return { tag: n.tag, x: c[0], y: c[1], z: 0 };
    }),
    elements,
  },
  supports: grid[0].map((n) => ({ node: n.tag, fixed: [0, 1, 2] })),
  loads,
  frames,
  summary: {
    ok: true,
    steps,
    iterations,
    maxDisp: { value: top.value, node: top.node },
    extra: {
      "Roof node": String(roof.tag),
      "Roof displacement [ux, uy]": `[${fmt(rd.slice(0, 2))}]`,
      "Roof lateral drift ux": rd[0].toFixed(6),
      "Roof vertical displacement uy": rd[1].toFixed(6),
      "Base shear Vx": baseV.toFixed(2),
      "Base vertical reaction resultant": baseVY.toFixed(2),
      "Max displacement |u|": top.value.toFixed(6),
      "Pushover control": "DisplacementControl (ux +0.1 per step, 20 steps → 2.0)",
      "Section / Material": "16×8 all-steel fiber section (10 fibers, Steel01 Fy=50, E=29000, b=0.01)",
    },
  },
  logs: [
    `Gravity step: iterations=[${gres.iterations}] roof uy=${grid[2][1].disp()[1].toExponential(4)}`,
    `pushover ${steps} steps completed: roof ux=${rd[0].toFixed(3)} uy=${rd[1].toFixed(4)} base shear=${baseV.toFixed(1)}`,
    `Iterations per step: [${iterations}]`,
  ],
};
