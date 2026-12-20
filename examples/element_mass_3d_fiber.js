// SPDX-License-Identifier: MIT OR Apache-2.0
// 单元质量补全（M3-07）—— ElasticBeamColumn3D / DispBeamColumn2D / ForceBeamColumn2D 的 rho + consistent。
//
//   node examples/element_mass_3d_fiber.js
//
// 1) 3D 悬臂 (0,0,0)-(5,0,0)：A=2, E=100, G=50, J=1, Iy=2, Iz=3, rho=0.02（m = rho·A·L = 0.2），vecxz=[0,0,1]，
//    端载 Fy=1；dt=0.05。集中：每节点平动 m/2、转动 0；一致：轴向 + xy / xz 两平面 Euler–Bernoulli 一致质量
//    （无扭转项，xz 平面 w↔θy 耦合反号）。
// 2) 2D 纤维悬臂 (0,0)-(5,0)：纤维 y=±1, A=1, E=1000（ΣA=2，EA=EI=2000），rho=0.02（m = rho·ΣA·L = 0.2），
//    端载 Fy=1；DispBeamColumn2D（Legendre 3）与 ForceBeamColumn2D（Lobatto 3）质量矩阵同 ElasticBeamColumn2D
//    （A=2, E=1000, I=2）→ 三者时程响应一致。
import {
  Model,
  Elastic,
  ElasticBeamColumn3D,
  Linear3D,
  DispBeamColumn2D,
  ForceBeamColumn2D,
  FiberSection,
  StraightLayer,
  Legendre,
  Lobatto,
  ConstantSeries,
  Newmark,
} from "fea.js";

const DT = 0.05;
const RHO = 0.02;

function beam3d(consistent) {
  const m = new Model({ ndm: 3, ndf: 6 });
  const n1 = m.addNode(1, 0, 0, 0);
  const n2 = m.addNode(2, 5, 0, 0);
  n1.fix("all");
  m.addElement(
    new ElasticBeamColumn3D({
      i: n1,
      j: n2,
      A: 2,
      E: 100,
      G: 50,
      J: 1,
      Iy: 2,
      Iz: 3,
      transform: new Linear3D({ vecxz: [0, 0, 1] }),
      rho: RHO,
      consistent,
    }),
  );
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: 1 });
  const a = m.analysis("transient", { dt: DT, integrator: new Newmark() });
  a.run(1);
  return { uy: n2.disp()[1], rz: n2.disp()[5], mass: m.massMatrix().values.length };
}

function fiberSection() {
  return new FiberSection({
    layers: [
      new StraightLayer({ n: 1, area: 1, y: 1, z: 0, material: new Elastic({ E: 1000 }) }),
      new StraightLayer({ n: 1, area: 1, y: -1, z: 0, material: new Elastic({ E: 1000 }) }),
    ],
  });
}

function fiberBeam(kind, consistent) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 5, 0);
  n1.fix("all");
  const opts = { i: n1, j: n2, section: fiberSection(), rho: RHO, consistent };
  if (kind === "disp") {
    m.addElement(new DispBeamColumn2D({ ...opts, integration: new Legendre({ points: 3 }) }));
  } else {
    m.addElement(new ForceBeamColumn2D({ ...opts, integration: new Lobatto({ points: 3 }) }));
  }
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: 1 });
  const a = m.analysis("transient", { dt: DT, integrator: new Newmark() });
  a.run(1);
  return { uy: n2.disp()[1], rz: n2.disp()[2] };
}

console.log("ElasticBeamColumn3D · cantilever (0,0,0)-(5,0,0), m = rho·A·L = 0.2, Fy=1, first step (dt=0.05):");
for (const consistent of [false, true]) {
  const r = beam3d(consistent);
  console.log(
    `  ${consistent ? "consistent" : "lumped    "}: uy = ${r.uy.toFixed(12)}  rz = ${r.rz.toFixed(12)}  massMatrix nnz = ${r.mass}`,
  );
}
console.log("\nFiber beam (ΣA=2, rho=0.02 → m = 0.2), first step (dt=0.05):");
for (const consistent of [false, true]) {
  const d = fiberBeam("disp", consistent);
  const f = fiberBeam("force", consistent);
  console.log(
    `  ${consistent ? "consistent" : "lumped    "}: Disp uy = ${d.uy.toFixed(12)} rz = ${d.rz.toFixed(12)} | Force uy = ${f.uy.toFixed(12)} rz = ${f.rz.toFixed(12)}`,
  );
}
