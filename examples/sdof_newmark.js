// SPDX-License-Identifier: MIT OR Apache-2.0
// SDOF 动力时程 — Newmark(0.5, 0.25) + 对角节点质量 + Rayleigh 阻尼（αM）。
//
//   node examples/sdof_newmark.js
//
// 模型：2D 桁架 ndm=2 ndf=2；节点 1 (0,0) 全固、节点 2 (1,0) 固定 uy、ux 自由且质量 m=1；
// Truss 1–2：A=1, E=100（k = EA/L = 100）。恒载 F=1（ConstantSeries）；rayleigh({ alphaM: 0.2 })；
// dt = 0.05，200 步 Newmark 平均加速度法，算法默认 Linear。
// 每步结果：n2.disp() / n2.vel() / n2.accel()；res.time = 当前时间。
import { Model, Elastic, Truss, ConstantSeries, Newmark } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 1, 0);
n1.fix("all");
n2.fix("uy");
n2.mass({ ux: 1 });

m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 1 });
m.rayleigh({ alphaM: 0.2 });            // C = 0.2·M

const dt = 0.05;
const a = m.analysis("transient", { dt, integrator: new Newmark({ gamma: 0.5, beta: 0.25 }) });
console.log("step      t         u            v            a");
for (let k = 1; k <= 200; k++) {
  const res = a.run(1);
  if (k <= 5 || k % 50 === 0) {
    console.log(
      `${String(k).padStart(4)}  ${res.time.toFixed(2).padStart(6)}  ${n2.disp()[0].toExponential(6)}  ${n2.vel()[0].toExponential(6)}  ${n2.accel()[0].toExponential(6)}`,
    );
  }
}
