// SPDX-License-Identifier: MIT OR Apache-2.0
// Moment–curvature（截面弯矩-曲率）— FiberSection(Concrete01 + Steel01) + ZeroLengthSection
// + DisplacementControl。
//
//   node examples/moment_curvature.js
//
// 截面：24×24 矩形（y∈[−12,12], z∈[−12,12]）混凝土 Patch(10×1) + 上下各 3 根 A=0.6 @ y=±9；
// Concrete01: fpc=−4, epsc0=−0.002, fpcu=−0.5, epsU=−0.02；Steel01: Fy=60, E=29000, b=0.01。
// 轴压 −100（Constant）后，用 DisplacementControl 在 rz 上加 2e-5/步共 30 步（κ 到 6e-4）。
import {
  Model,
  Concrete01,
  Steel01,
  FiberSection,
  RectPatch,
  StraightLayer,
  ZeroLengthSection,
  ConstantSeries,
  NewtonRaphson,
  DisplacementControl,
} from "fea.js";

const m = new Model({ ndm: 2, ndf: 3 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 0, 0);
n1.fix("all");
n2.fix("uy");

const conc = new Concrete01({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });
const sec = new FiberSection({
  patches: [new RectPatch({ yI: -12, zI: -12, yJ: 12, zJ: 12, ny: 10, nz: 1, material: conc })],
  layers: [
    new StraightLayer({ n: 3, area: 0.6, y: 9, z: [-9, 0, 9], material: steel }),
    new StraightLayer({ n: 3, area: 0.6, y: -9, z: [-9, 0, 9], material: steel }),
  ],
});
const el = m.addElement(new ZeroLengthSection({ i: n1, j: n2, section: sec }));

// 1) 轴压 −100（Constant 序列 = 恒载）
m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: -100 });
m.analysis("static", { algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 20 }) }).run(1);
console.log(`axial step: ux=${n2.disp()[0].toExponential(6)}  N=${el.basicForce()[0].toFixed(4)}`);

// 2) 参考弯矩 unit Mz=1（默认 Linear 序列）+ 位移控制 30 步
m.plainPattern().nodalLoad(n2, { mz: 1 });
const a = m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "rz", step: 2e-5 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 20 }),
});
console.log("step     kappa        M          ux        iters");
for (let k = 1; k <= 30; k++) {
  const res = a.run(1);
  if (k % 5 === 0 || k === 1) {
    const [N, M] = el.basicForce();
    const d = n2.disp();
    console.log(
      `${String(k).padStart(4)}  ${d[2].toExponential(4)}  ${M.toFixed(2).padStart(9)}  ${d[0].toExponential(4)}  [${res.iterations}]  (N=${N.toFixed(2)})`,
    );
  }
}
