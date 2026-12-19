// SPDX-License-Identifier: MIT OR Apache-2.0
// 地震动激励（UniformExcitation）— 单自由度体系受地面加速度时程 Path / Trig（M3-03）。
//
//   node examples/uniform_excitation.js
//
// 模型：2D 桁架 ndm=2 ndf=2；节点 1 (0,0) 全固、节点 2 (1,0) 固定 uy、ux 自由且节点质量 m=1；
// Truss 1–2：A=1, E=100（k=100）。地震动激励（方向 ux）：
//   Path：dt=0.05，values=[0, 1, 2, 1, 0, −1]，factor=2 → a_g(t)=2·v(t)（t≥0.25 后为 0）
//   Trig：tStart=0, tEnd=0.5, period=0.4, factor=2, shift=0.3, zeroShift=0.5
// 等效荷载 P_eff(t) = −a_g(t)·(M·r)（r = ux 方向影响向量；m=1 → −a_g）。
// Newmark(0.5, 0.25)，dt=0.05，12 步。
import { Model, Elastic, Truss, Path, Trig, Newmark } from "fea.js";

function run(label, series) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  n2.mass({ ux: 1 });
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  m.uniformExcitation({ direction: "ux", series });
  const dt = 0.05;
  const a = m.analysis("transient", { dt, integrator: new Newmark({ gamma: 0.5, beta: 0.25 }) });
  console.log(`\n${label}:`);
  console.log("step      t              u              v              a");
  for (let k = 1; k <= 12; k++) {
    const res = a.run(1);
    console.log(
      `${String(k).padStart(4)}  ${res.time.toFixed(2).padStart(6)}  ${n2.disp()[0].toExponential(6).padStart(14)}  ${n2.vel()[0].toExponential(6).padStart(14)}  ${n2.accel()[0].toExponential(6).padStart(14)}`,
    );
  }
}

run("Path: values=[0,1,2,1,0,-1], dt=0.05, factor=2", new Path({ dt: 0.05, values: [0, 1, 2, 1, 0, -1], factor: 2 }));
run("Trig: tStart=0, tEnd=0.5, period=0.4, factor=2, shift=0.3, zeroShift=0.5", new Trig({ tStart: 0, tEnd: 0.5, period: 0.4, factor: 2, shift: 0.3, zeroShift: 0.5 }));
