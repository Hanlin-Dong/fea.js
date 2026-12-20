// SPDX-License-Identifier: MIT OR Apache-2.0
// HHT-α / TRBDF2 积分器 + Rayleigh 阻尼 4 项（M3-05）。
//
//   node examples/hht_trbdf2_rayleigh.js
//
// 模型：2D 桁架 SDOF（节点 1 (0,0) 全固、节点 2 (1,0) 固定 uy、ux 自由且 m=1；Truss A=1 E=100 → k=100）。
// 恒载 F=1（ConstantSeries）。对比三种积分器（dt = 0.05，40 步；Newmark 默认 = 平均加速度法 0.5/0.25）：
//   Newmark()          — 基准
//   HHT({ alpha: 0.9 }) — 带数值阻尼；alpha = 1 等价 Newmark
//   TRBDF2()            — 第 1 步梯形，第 2 步 BDF2，交替
// 再演示 Rayleigh 4 项：C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c
// （K_0 = 段首切线；K_c = 上一收敛步切线；`set_rayleigh`/`rayleigh()` 重置本段）。
import { Model, Elastic, Truss, ConstantSeries, Newmark, HHT, TRBDF2 } from "fea.js";

function run(integrator, rayleigh) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  n2.mass({ ux: 1 });
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 1 });
  if (rayleigh) m.rayleigh(rayleigh);
  const a = m.analysis("transient", { dt: 0.05, integrator });
  const out = [];
  for (let k = 1; k <= 40; k++) {
    a.run(1);
    if (k === 1 || k === 2 || k === 10 || k === 20 || k === 40) {
      out.push({ k, u: n2.disp()[0], v: n2.vel()[0], a: n2.accel()[0] });
    }
  }
  return out;
}

const cases = [
  ["Newmark()", new Newmark(), null],
  ["HHT(alpha=0.9)", new HHT({ alpha: 0.9 }), null],
  ["TRBDF2()", new TRBDF2(), null],
  ["Newmark + rayleigh(4 项)", new Newmark(), { alphaM: 0.05, betaK: 0.001, betaKinit: 0.0005, betaKcomm: 0.0005 }],
];

for (const [name, integrator, ray] of cases) {
  console.log(`\n== ${name}`);
  console.log("step      t         u            v            a");
  for (const { k, u, v, a } of run(integrator, ray)) {
    console.log(
      `${String(k).padStart(4)}  ${(k * 0.05).toFixed(2).padStart(6)}  ${u.toExponential(6)}  ${v.toExponential(6)}  ${a.toExponential(6)}`,
    );
  }
}
