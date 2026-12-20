// SPDX-License-Identifier: MIT OR Apache-2.0
// M4 · 2D continuum `eleLoad` (bodyForce / surfaceLoad) + Tri31 + stress()/strain().
//
//   node examples/continuum_eleload.js
//
// 两个小模型（对应 golden L4_continuum_2d → quad_body_distorted / tri31_edge_load）：
//  1) 畸变四边形 FourNodeQuad：体荷载 [1, 0.5]，plane stress，t=1；打印位移/应力/应变。
//  2) 三角形 Tri31：edge 2 与 edge 3 上的 surfaceLoad；打印位移/应力/应变。
import { Model, ElasticIsotropic, FourNodeQuad, Tri31, ConstantSeries } from "fea.js";

const fmt = (v, n = 6) => Array.from(v, (x) => x.toExponential(n)).join(", ");

// --- 1) FourNodeQuad + bodyForce
{
  const m = new Model({ ndm: 2, ndf: 2 });
  const pts = [
    [0.0, 0.0],
    [2.0, 0.0],
    [1.5, 1.0],
    [0.2, 0.8],
  ];
  const ns = pts.map(([x, y], i) => m.addNode(i + 1, x, y));
  ns[0].fix("ux", "uy");
  ns[1].fix("uy");
  ns[3].fix("ux");
  const el = m.addElement(
    new FourNodeQuad({
      nodes: ns,
      material: new ElasticIsotropic({ E: 1000, nu: 0.3 }),
      thickness: 1,
    }),
  );
  const p = m.plainPattern(new ConstantSeries());
  p.eleLoad(el, { type: "bodyForce", values: [1.0, 0.5] });
  const a = m.analysis("static", { solver: "bandGeneral" });
  a.run(1);
  console.log("FourNodeQuad bodyForce:");
  console.log(`  node 3 disp      : [${fmt(ns[2].disp())}]`);
  console.log(`  el.stress() GP0  : [${fmt(el.stress().slice(0, 3))}]`);
  console.log(`  el.strain() GP0  : [${fmt(el.strain().slice(0, 3))}]`);
}

// --- 2) Tri31 + surfaceLoad (two edges)
{
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 2, 0);
  const n3 = m.addNode(3, 0, 1);
  n1.fix("ux", "uy");
  n2.fix("uy");
  const el = m.addElement(
    new Tri31({
      nodes: [n1, n2, n3],
      material: new ElasticIsotropic({ E: 1000, nu: 0.3 }),
      thickness: 1.5,
    }),
  );
  const p = m.plainPattern(new ConstantSeries());
  p.eleLoad(el, { type: "surfaceLoad", edge: 2, values: [-0.3, 0.4] });
  p.eleLoad(el, { type: "surfaceLoad", edge: 3, values: [0.5, -0.25] });
  const a = m.analysis("static", { solver: "bandGeneral" });
  a.run(1);
  console.log("\nTri31 surfaceLoad (edge 2 + edge 3):");
  console.log(`  node 3 disp      : [${fmt(n3.disp())}]`);
  console.log(`  el.stress()      : [${fmt(el.stress())}]`);
  console.log(`  el.strain()      : [${fmt(el.strain())}]`);
}
