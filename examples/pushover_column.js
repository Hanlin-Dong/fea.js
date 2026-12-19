// SPDX-License-Identifier: MIT OR Apache-2.0
// 纤维截面柱的侧向 pushover — DispBeamColumn2D（位移法纤维梁）+ Concrete01/Steel01
// + DisplacementControl。
//
//   node examples/pushover_column.js
//
// 柱：竖向悬臂 (0,0)-(0,100)，底固支；截面 20×20（RectPatch 10×1 混凝土 + 上下各 3 根 A=0.8 @ y=±8）；
// 先轴压 −80（Constant），再侧向位移控制 ux(2) 每步 0.05 × 80 步（到 4.0）。
// 积分：Lobatto 5 点（另见 Legendre 5 点的对照）。
import {
  Model,
  Concrete01,
  Steel01,
  FiberSection,
  RectPatch,
  StraightLayer,
  DispBeamColumn2D,
  Lobatto,
  ConstantSeries,
  NewtonRaphson,
  DisplacementControl,
} from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 0, 100);
n1.fix("all");

const conc = new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });
const sec = new FiberSection({
  patches: [new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 10, nz: 1, material: conc })],
  layers: [
    new StraightLayer({ n: 3, area: 0.8, y: 8, z: [-8, 0, 8], material: steel }),
    new StraightLayer({ n: 3, area: 0.8, y: -8, z: [-8, 0, 8], material: steel }),
  ],
});
const el = m.addElement(new DispBeamColumn2D({ i: n1, j: n2, section: sec, integration: new Lobatto({ points: 5 }) }));
const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });

// 1) 轴压 −80
m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: -80 });
m.analysis("static", { algorithm: newton() }).run(1);
console.log(`axial: uy=${n2.disp()[1].toExponential(6)}  R1y=${m.reactions()[1].toFixed(4)}`);

// 2) 侧向 pushover：参考 Fx=1 + 位移控制
m.plainPattern().nodalLoad(n2, { fx: 1 });
const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.05 }),
  algorithm: newton(),
});
console.log("step   ux       uy        baseV     baseM      N        iters");
for (let k = 1; k <= 80; k++) {
  const res = a.run(1);
  if (k % 10 === 0 || k === 1) {
    const d = n2.disp();
    const r = m.reactions();
    const [N, Mi] = el.basicForce();
    console.log(
      `${String(k).padStart(4)}  ${d[0].toFixed(3)}  ${d[1].toExponential(4)}  ` +
        `${(-r[0]).toFixed(4).padStart(8)}  ${r[2].toFixed(2).padStart(9)}  ` +
        `${N.toFixed(2).padStart(7)}  [${res.iterations[0]}]`,
    );
  }
}
const sd = el.sectionDeformation();
console.log(`section deformation (5 IPs, [eps0, kappa]): first kappa=${sd[1].toExponential(4)}, last kappa=${sd[9].toExponential(4)}`);
