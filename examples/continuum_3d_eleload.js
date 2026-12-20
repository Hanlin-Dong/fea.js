// SPDX-License-Identifier: MIT OR Apache-2.0
// M4-02 · 3D 连续体 eleLoad（bodyForce / surfaceLoad）+ SSPbrick / SSPquad + stress()/strain()。
//
//   node examples/continuum_3d_eleload.js
//
// 三个小模型（对应 golden L4_continuum_3d → sspbrick_cube_body / sspquad_distorted_face /
// brick_face_load）：
//  1) 2×1×1 长方体 SSPbrick：体荷载 [1,2,-3]（底面固定），打印位移 / 应力 / 应变。
//  2) 畸变 SSPquad：edge 2 上的 surfaceLoad [0.8,-0.6]，PlaneStrain，t=1.2。
//  3) 畸变 Brick：face 2（顶面平行四边形）上的 surfaceLoad [0.3,-0.4,0.5]。
import { Model, ElasticIsotropic, Brick, SSPbrick, SSPquad, ConstantSeries } from "fea.js";

const fmt = (v, n = 6) => Array.from(v, (x) => x.toExponential(n)).join(", ");

// --- 1) SSPbrick + bodyForce
{
  const m = new Model({ ndm: 3, ndf: 3 });
  const pts = [
    [0, 0, 0],
    [2, 0, 0],
    [2, 1, 0],
    [0, 1, 0],
    [0, 0, 1],
    [2, 0, 1],
    [2, 1, 1],
    [0, 1, 1],
  ];
  const ns = pts.map(([x, y, z], i) => {
    const n = m.addNode(i + 1, x, y, z);
    return n;
  });
  for (let i = 0; i < 4; i++) ns[i].fix("ux", "uy", "uz");
  const el = m.addElement(
    new SSPbrick({ nodes: ns, material: new ElasticIsotropic({ E: 1000, nu: 0.3 }) }),
  );
  const p = m.plainPattern(new ConstantSeries());
  p.eleLoad(el, { type: "bodyForce", values: [1.0, 2.0, -3.0] });
  m.analysis("static", { solver: "bandGeneral" }).run(1);
  console.log("SSPbrick bodyForce [1,2,-3]:");
  console.log(`  node 7 disp      : [${fmt(ns[6].disp())}]`);
  console.log(`  el.stress()      : [${fmt(el.stress())}]`);
  console.log(`  el.strain()      : [${fmt(el.strain())}]`);
}

// --- 2) SSPquad + surfaceLoad on edge 2 (PlaneStrain)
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
    new SSPquad({
      nodes: ns,
      material: new ElasticIsotropic({ E: 2000, nu: 0.2 }),
      thickness: 1.2,
      type: "PlaneStrain",
    }),
  );
  const p = m.plainPattern(new ConstantSeries());
  p.eleLoad(el, { type: "surfaceLoad", edge: 2, values: [0.8, -0.6] });
  m.analysis("static", { solver: "bandGeneral" }).run(1);
  console.log("\nSSPquad surfaceLoad (edge 2):");
  console.log(`  node 3 disp      : [${fmt(ns[2].disp())}]`);
  console.log(`  el.stress()      : [${fmt(el.stress())}]`);
  console.log(`  el.strain()      : [${fmt(el.strain())}]`);
}

// --- 3) Brick + surfaceLoad on face 2 (top face)
{
  const m = new Model({ ndm: 3, ndf: 3 });
  const pts = [
    [0.0, 0.0, 0.0],
    [2.0, 0.0, 0.0],
    [2.2, 1.0, 0.0],
    [0.2, 1.1, 0.0],
    [0.1, 0.2, 1.2],
    [2.1, 0.2, 1.2],
    [2.3, 1.2, 1.2],
    [0.3, 1.2, 1.2],
  ];
  const ns = pts.map(([x, y, z], i) => m.addNode(i + 1, x, y, z));
  for (let i = 0; i < 4; i++) ns[i].fix("ux", "uy", "uz");
  const el = m.addElement(
    new Brick({ nodes: ns, material: new ElasticIsotropic({ E: 1500, nu: 0.25 }) }),
  );
  const p = m.plainPattern(new ConstantSeries());
  p.eleLoad(el, { type: "surfaceLoad", face: 2, values: [0.3, -0.4, 0.5] });
  m.analysis("static", { solver: "bandGeneral" }).run(1);
  console.log("\nBrick surfaceLoad (face 2):");
  console.log(`  node 7 disp      : [${fmt(ns[6].disp())}]`);
  console.log(`  el.stress() GP0  : [${fmt(el.stress().slice(0, 6))}]`);
  console.log(`  el.strain() GP0  : [${fmt(el.strain().slice(0, 6))}]`);
}
