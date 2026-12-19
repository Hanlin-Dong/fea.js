// SPDX-License-Identifier: MIT OR Apache-2.0
// 力法（柔度法）纤维梁 pushover — ForceBeamColumn2D + Steel01 截面 + DisplacementControl。
//
//   node examples/force_beam_pushover.js
//
// 柱：竖向悬臂 (0,0)-(0,100)，底固支；全钢截面 20×20（Steel01 60/29000/0.01，RectPatch 10×1）；
// 先轴压 −80（Constant），再侧向位移控制 ux(2) 每步 0.05 × 80 步（到 4.0）；积分 Lobatto 5 点。
// 力法单元在每次 update 内做「单元状态确定」内迭代：g(Q) = L Σ w bᵀ e_k(Q) − q = 0（Newton + 线搜索）。
import {
  Model,
  Steel01,
  FiberSection,
  RectPatch,
  ForceBeamColumn2D,
  Lobatto,
  ConstantSeries,
  NewtonRaphson,
  DisplacementControl,
} from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 0, 100);
n1.fix("all");

const sec = new FiberSection({
  patches: [
    new RectPatch({
      yI: -10,
      zI: -10,
      yJ: 10,
      zJ: 10,
      ny: 10,
      nz: 1,
      material: new Steel01({ Fy: 60, E: 29000, b: 0.01 }),
    }),
  ],
});
const el = m.addElement(
  new ForceBeamColumn2D({ i: n1, j: n2, section: sec, integration: new Lobatto({ points: 5 }) }),
);
const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });

// 1) 轴压 −80（Constant 序列）
m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: -80 });
m.analysis("static", { algorithm: newton() }).run(1);
console.log(`axial: uy=${n2.disp()[1].toExponential(6)}  R1y=${m.reactions()[1].toFixed(4)}`);

// 2) 侧向 pushover：参考 Fx=1 + 位移控制
m.plainPattern().nodalLoad(n2, { fx: 1 });
const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: newton(),
});
console.log("step   ux       uy        baseV      baseM       N       iters");
for (let k = 1; k <= 80; k++) {
  const res = a.run(1);
  if (k % 10 === 0 || k === 1) {
    const d = n2.disp();
    const r = m.reactions();
    const [N, Mi] = el.basicForce();
    console.log(
      `${String(k).padStart(4)}  ${d[0].toFixed(3)}  ${d[1].toExponential(4)}  ` +
        `${(-r[0]).toFixed(4).padStart(8)}  ${r[2].toFixed(2).padStart(10)}  ` +
        `${N.toFixed(2).padStart(7)}  [${res.iterations[0]}]`,
    );
  }
}
const sf = el.sectionForce();
console.log(
  `section force (5 IPs, [N, M]): tip N=${sf[0].toFixed(2)} M(ξ=0)=${sf[1].toFixed(2)} M(ξ=1)=${sf[9].toExponential(2)}`,
);
