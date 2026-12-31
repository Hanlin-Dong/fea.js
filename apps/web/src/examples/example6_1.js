// SPDX-License-Identifier: MIT OR Apache-2.0
// Example 6.1 — 2D 实体简支梁（FourNodeQuad 8×2 网格 + ElasticIsotropic，平面应变）。
// 模型与 examples/example6_1_solid_beam.js 一致；golden：tests/golden/L4_continuum_2d.json → values.example6_1。
const { Model, ElasticIsotropic, FourNodeQuad, ConstantSeries } = fea;

const nx = 8;
const ny = 2;
const L = 40;
const H = 10;

// 1) 27 节点网格（tag = 1 + j·(nx+1) + i，j 为行）
const m = new Model({ ndm: 2, ndf: 2 });
const nodes = [];
for (let j = 0; j <= ny; j++) {
  for (let i = 0; i <= nx; i++) {
    nodes.push(m.addNode(1 + j * (nx + 1) + i, (L * i) / nx, (H * j) / ny));
  }
}

// 2) 支座：左下节点 1 固定，右下节点 9 竖向约束
nodes[0].fix("ux", "uy");
nodes[nx].fix("uy");

// 3) 16 个四节点四边形单元（PlaneStrain，厚度 1）
const mat = new ElasticIsotropic({ E: 1000, nu: 0.25 });
const elems = [];
for (let j = 0; j < ny; j++) {
  for (let i = 0; i < nx; i++) {
    const a = 1 + j * (nx + 1) + i;
    elems.push(
      m.addElement(
        new FourNodeQuad({
          nodes: [nodes[a - 1], nodes[a], nodes[a + nx + 1], nodes[a + nx]],
          material: mat,
          thickness: 1,
          type: "PlaneStrain",
        }),
      ),
    );
  }
}

// 4) 底中节点 5 与顶中节点 23 各受 fy = −1（ConstantSeries）
const l1 = nx / 2 + 1;
const l2 = l1 + ny * (nx + 1);
const p = m.plainPattern(new ConstantSeries());
p.nodalLoad(nodes[l1 - 1], { fy: -1 });
p.nodalLoad(nodes[l2 - 1], { fy: -1 });

// 5) 线性静力（bandGeneral）
const res = m.analysis("static", { solver: "bandGeneral" }).run(1);

const snap = () => nodes.flatMap((n) => Array.from(n.disp()));
const d5 = nodes[l1 - 1].disp();
const d23 = nodes[l2 - 1].disp();
const ex = (v) => Array.from(v, (x) => x.toExponential(6)).join(", ");
const maxDisp = (() => {
  let best = { value: 0, node: 1 };
  for (const n of nodes) {
    const d = n.disp();
    const v = Math.hypot(d[0], d[1]);
    if (v > best.value) best = { value: v, node: n.tag };
  }
  return best;
})();
const r = m.reactions();
let rx = 0;
let ry = 0;
for (let i = 0; i < r.length; i += 2) {
  rx += r[i];
  ry += r[i + 1];
}

return {
  title: "Example 6.1 — 2D Solid Simply Supported Beam",
  ndm: 2,
  ndf: 2,
  mesh: {
    nodes: nodes.map((n) => {
      const c = Array.from(n.coords());
      return { tag: n.tag, x: c[0], y: c[1], z: 0 };
    }),
    elements: (() => {
      const out = [];
      for (let j = 0; j < ny; j++) {
        for (let i = 0; i < nx; i++) {
          const a = 1 + j * (nx + 1) + i;
          out.push({ type: "quad", nodes: [a, a + 1, a + nx + 1, a + nx], group: `Row ${j + 1}` });
        }
      }
      return out;
    })(),
  },
  supports: [
    { node: 1, fixed: [0, 1] },
    { node: nx + 1, fixed: [1] },
  ],
  loads: [
    { node: l1, values: [0, -1] },
    { node: l2, values: [0, -1] },
  ],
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
      [`Node ${l1} displacement (bottom center)`]: `[${ex(d5)}]`,
      [`Node ${l2} displacement (top center)`]: `[${ex(d23)}]`,
      "Reaction resultant [Rx, Ry]": `[${ex([rx, ry])}]`,
      "Element 1 GP0 stress": `[${ex(elems[0].stress().slice(0, 3))}]`,
      "Element 1 GP0 strain": `[${ex(elems[0].strain().slice(0, 3))}]`,
    },
  },
  logs: [
    `run(1): ok=${res.ok} steps=${res.steps} iterations=[${res.iterations}]`,
    `Bottom center node ${l1}: [${ex(d5)}] · Top center node ${l2}: [${ex(d23)}]`,
    `Reaction resultant: [${ex([rx, ry])}] (total load [0, −2])`,
  ],
};
