// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-01 · ArcLength 软化路径 pushover + MinUnbalDispNorm 自适应荷载步示例。
//
//   node examples/arc_length_pushover.js
//
// 模型：1-DOF 受压软化桁架（Truss L=10, A=2 + Concrete01 单轴 Kent–Scott–Park 包络，
// 参考荷载 fx=-1 线性增长）。解析平衡路径 t(u) = -A·σ(u/L)，峰值 t=8 在 u=-0.02（ε=epsc0）。
//  - ArcLength（位移范数约束 ‖Δu‖=Δs=0.003）15 步：u 每步 -0.003，越过峰值后 t 下降；
//    与 DisplacementControl 同位移路径逐步对照 t 差；
//  - MinUnbalDispNorm（dlambda1=0.5, Jd=5, maxLambda=0.6）8 步：打印自适应 Δλ / 迭代次数。
import {
  Model,
  Truss,
  Concrete01,
  ArcLength,
  MinUnbalDispNorm,
  DisplacementControl,
  NewtonRaphson,
} from "fea.js";

const FPC = -4, EPSC0 = -0.002, FPCU = -0.5, EPSCU = -0.02;

function build() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 10, 0);
  n1.fix("all");
  n2.fix("uy");
  const el = m.addElement(
    new Truss({
      i: n1,
      j: n2,
      A: 2,
      material: new Concrete01({ fpc: FPC, epsc0: EPSC0, fpcu: FPCU, epsU: EPSCU }),
    }),
  );
  m.plainPattern().nodalLoad(n2, { fx: -1 });
  return { m, n1, n2, el };
}

/** 解析平衡路径：t(u) = -A·σ(u/L)。 */
function tAnalytic(u) {
  const eps = u / 10;
  let sig;
  if (eps > EPSC0) {
    const eta = eps / EPSC0;
    sig = FPC * (2 * eta - eta * eta);
  } else if (eps > EPSCU) {
    const tan = (FPC - FPCU) / (EPSC0 - EPSCU);
    sig = FPC + tan * (eps - EPSC0);
  } else {
    sig = FPCU;
  }
  return -2 * sig;
}

const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });

// ---------------- 1) ArcLength ----------------
console.log("ArcLength pushover — Concrete01 softening truss (L=10, A=2, Δs=0.003)");
console.log("step       u           t        t_analytic   residual    iters");
const step = 0.003;
const A = build();
const aArc = A.m.analysis("static", {
  integrator: new ArcLength({ step }),
  algorithm: newton(),
});
const arcRows = [];
for (let k = 1; k <= 15; k++) {
  const r = aArc.run(1);
  const u = A.n2.disp()[0];
  const N = A.el.axialForce();
  const tExact = tAnalytic(u);
  const residual = Math.abs(-r.time - N);
  console.log(
    `${String(k).padStart(4)} ${u.toExponential(6).padStart(12)} ${r.time.toFixed(9).padStart(11)} ${tExact.toFixed(9).padStart(12)} ${residual.toExponential(2).padStart(11)}   [${r.iterations}]`,
  );
  arcRows.push({ u, t: r.time });
}
const maxT = Math.max(...arcRows.map((r) => r.t));
const peakRow = arcRows.find((r) => r.t === maxT);
console.log(
  `peak sampled: step ${arcRows.indexOf(peakRow) + 1}  t=${maxT.toFixed(9)}  u=${peakRow.u.toFixed(6)}  (analytic peak t=8.0 @ u=-0.02; sampled near peak because Δs=0.003)`,
);
console.log(
  `final: t=${arcRows[arcRows.length - 1].t.toFixed(9)}  u=${arcRows[arcRows.length - 1].u.toFixed(6)}  (descending branch)`,
);
console.log(`a.time = ${aArc.time.toFixed(9)}, iterations per step = [${aArc.iterations().join(", ")}]`);

// ---------------- 2) 与 DisplacementControl 对照 ----------------
const D = build();
const aDc = D.m.analysis("static", {
  integrator: new DisplacementControl({ node: D.n2, dof: "ux", step: -step }),
  algorithm: newton(),
});
let maxDiff = 0;
for (let k = 0; k < 15; k++) {
  const rd = aDc.run(1);
  maxDiff = Math.max(maxDiff, Math.abs(rd.time - arcRows[k].t));
}
console.log(
  `\nDisplacementControl (ux step -${step}) same 15 u points: max |Δt(ArcLength − DC)| = ${maxDiff.toExponential(3)}`,
);

// ---------------- 3) MinUnbalDispNorm（上升段） ----------------
console.log("\nMinUnbalDispNorm (dlambda1=0.5, Jd=5, maxLambda=0.6) — ascending branch");
const B = build();
const aMu = B.m.analysis("static", {
  integrator: new MinUnbalDispNorm({ dlambda1: 0.5, Jd: 5, minLambda: 1e-8, maxLambda: 0.6 }),
  algorithm: newton(),
});
console.log("step      Δλ         t      t_analytic   iters");
let tPrev = 0;
for (let k = 1; k <= 8; k++) {
  const r = aMu.run(1);
  const dt = r.time - tPrev;
  console.log(
    `${String(k).padStart(4)} ${dt.toFixed(9).padStart(11)} ${r.time.toFixed(9).padStart(11)} ${tAnalytic(B.n2.disp()[0]).toFixed(9).padStart(12)}   [${r.iterations}]`,
  );
  tPrev = r.time;
}
console.log(`MinUnbalDispNorm final t = ${aMu.time.toFixed(9)} (peak t=8.0 not crossed by design: load-control branch only)`.slice(0, 120));
console.log("\nOK: ArcLength crosses the softening peak; MinUnbalDispNorm adapts Δλ.");
