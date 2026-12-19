// SPDX-License-Identifier: MIT OR Apache-2.0
// 悬臂梁时程 — ElasticBeamColumn2D 单元质量（rho）+ Newmark(0.5, 0.25)。
//
//   node examples/beam2d_mass_newmark.js
//
// 模型：2D 框架 ndm=2 ndf=3；节点 1 (0,0) 全固、节点 2 (1,0) 自由；
// 梁 1–2：A=1, E=100, I=0.01，rho=0.02（总质量 m = rho·A·L = 0.02；集中质量 = 每节点平动 m/2、转动 0）；
// 节点 2 竖载 Fy=1（ConstantSeries）；dt=0.05，10 步。每步打印节点 2 的 uy、rz、vy。
// 首步闭式（集中质量）：(K + a0·M)·d = F，a0 = 1/(β·dt²) = 1600 → uy = 1/19，rz = 3/38。
import { Model, ElasticBeamColumn2D, ConstantSeries, Newmark } from "fea.js";

function run(consistent) {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 100, I: 0.01, rho: 0.02, consistent }));
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: 1 });
  const dt = 0.05;
  const a = m.analysis("transient", { dt, integrator: new Newmark({ gamma: 0.5, beta: 0.25 }) });
  console.log(`\n${consistent ? "consistent" : "lumped"} mass (rho=0.02):`);
  console.log("step      t            uy              rz              vy");
  for (let k = 1; k <= 10; k++) {
    const res = a.run(1);
    console.log(
      `${String(k).padStart(4)}  ${res.time.toFixed(2).padStart(6)}  ${n2.disp()[1].toExponential(6).padStart(14)}  ${n2.disp()[2].toExponential(6).padStart(14)}  ${n2.vel()[1].toExponential(6).padStart(14)}`,
    );
  }
}

run(false);
run(true);
