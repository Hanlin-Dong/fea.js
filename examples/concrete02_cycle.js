// SPDX-License-Identifier: MIT OR Apache-2.0
// Concrete02 循环加载 — Kent–Scott–Park 受压包络 + 线性受拉软化 + 卸载/再加载退化。
//
//   node examples/concrete02_cycle.js
//
// 单杆桁架（A=1, L=1，应变 = ux(2)）+ 竖向弹性撑，参考荷载 fx=1，DisplacementControl 分段位移路径：
//   +0.0005 → −0.001 → −0.002（峰值）→ −0.005（下降段）→ +0.001（卸载过零到受拉，材料已完全开裂）
//   → −0.005（反向再加载）→ −0.003（卸载 E2 段）→ −0.005（折返）→ +0.003（卸载至拉死）。
// 参数：fpc=−4, epsc0=−0.002, fpcu=−0.5, epsU=−0.02, lambda=0.1, ft=0.4, Ets=200
//   → E0=2fpc/epsc0=4000，ε_cr=ft/E0=0.0001，ε_tu=ε_cr+ft/Ets=0.0021。
import { Model, Concrete02, Elastic, Truss, DisplacementControl, NewtonRaphson } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 1, 0);
const n3 = m.addNode(3, 1, 1);
n1.fix("all");
n3.fix("all");
const c02 = new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02, lambda: 0.1, ft: 0.4, Ets: 200 });
const bar = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: c02 }));
m.addElement(new Truss({ i: n2, j: n3, A: 1, material: new Elastic({ E: 1000 }) }));
m.plainPattern().nodalLoad(n2, { fx: 1 });

const segments = [
  [0.0001, 5],   // → +0.0005 受拉上升→软化
  [-0.0001, 15], // → −0.001  卸载过零进受压
  [-0.00025, 4], // → −0.002  受压峰值
  [-0.0005, 6],  // → −0.005  下降段
  [0.0006, 10],  // → +0.001  卸载过零到受拉（εp=−0.00294 → ε′=0.0039 > ε_tu：拉死）
  [-0.0006, 10], // → −0.005  反向再加载（受拉零段 → 再加载割线 → 回到 εc）
  [0.0004, 5],   // → −0.003  卸载（E2 段）
  [-0.0004, 5],  // → −0.005  折返
  [0.0005, 16],  // → +0.003  卸载到受拉 → 拉死
];
const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });
let step = 0;
console.log("step      u        N(σ)      t=荷载因子");
for (const [du, count] of segments) {
  const an = m.analysis("static", {
    integrator: new DisplacementControl({ node: n2, dof: "ux", step: du }),
    algorithm: newton(),
  });
  for (let c = 0; c < count; c++) {
    const res = an.run(1);
    step += 1;
    if (step === 1 || step % 5 === 0 || c === count - 1) {
      const u = n2.disp()[0];
      console.log(
        `${String(step).padStart(4)}  ${u.toExponential(4).padStart(10)}  ${bar.axialForce().toFixed(6).padStart(10)}  ${res.time.toFixed(6).padStart(10)}`,
      );
    }
  }
}
console.log(`total steps = ${step}; final u = ${n2.disp()[0]}, N = ${bar.axialForce()}`);
