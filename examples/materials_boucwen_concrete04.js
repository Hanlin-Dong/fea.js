// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-03 · BoucWen（Bouc–Wen–Baber–Noori 光滑滞回 + 退化）与 Concrete04（Popovics 受压 +
// Karsan–Jirsa 卸载/再加载 + 指数受拉软化）示例：
//   node examples/materials_boucwen_concrete04.js
//
// 1) BoucWen 单轴滞回（桁架 L=1, A=1 → N=σ）：0 → +0.05 → −0.05 → 0 位移控制 40 步，
//    打印峰值应力与闭环耗能；
// 2) Concrete04 单轴循环：受压到 −0.004 / 受拉到 +0.0008 再反向压碎边缘，打印压/拉峰值、耗能；
// 3) 纤维截面压弯：RectPatch(Concrete04) + StraightLayer(BoucWen) + DispBeamColumn2D，
//    轴压 + 侧移 6 步，打印位移/反力/截面力。
import {
  Model,
  Truss,
  Elastic,
  BoucWen,
  Concrete04,
  DisplacementControl,
  NewtonRaphson,
  FiberSection,
  RectPatch,
  StraightLayer,
  DispBeamColumn2D,
  Lobatto,
} from "fea.js";

const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 40 });

function buildTruss(material) {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  const n3 = m.addNode(3, 1, 1);
  n1.fix("all");
  n3.fix("all");
  const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material }));
  m.addElement(new Truss({ i: n2, j: n3, A: 1, material: new Elastic({ E: 1000 }) }));
  m.plainPattern().nodalLoad(n2, { fx: 1 });
  return { m, n2, el };
}

/** 按位移增量路径运行（DisplacementControl），返回 [strain, stress] 列表。 */
function runPath(material, increments) {
  const { m, n2, el } = buildTruss(material);
  const rows = [[0, 0]];
  for (const du of increments) {
    const an = m.analysis("static", {
      integrator: new DisplacementControl({ node: n2, dof: "ux", step: du }),
      algorithm: newton(),
    });
    an.run(1);
    rows.push([n2.disp()[0], el.axialForce()]);
  }
  return rows;
}

function hystStats(rows) {
  let peakPos = -Infinity;
  let peakNeg = Infinity;
  let work = 0;
  for (let i = 0; i < rows.length; i++) {
    const [, s] = rows[i];
    peakPos = Math.max(peakPos, s);
    peakNeg = Math.min(peakNeg, s);
    if (i > 0) {
      const [e0, s0] = rows[i - 1];
      const [e1, s1] = rows[i];
      work += 0.5 * (s0 + s1) * (e1 - e0);
    }
  }
  return { peakPos, peakNeg, work, endStress: rows[rows.length - 1][1] };
}

// ---------------- 1) BoucWen 滞回环 ----------------
const bw = new BoucWen({
  alpha: 0.02,
  ko: 1000,
  n: 1,
  gamma: 0.5,
  beta: 0.5,
  Ao: 1,
  deltaA: 0.05,
  deltaNu: 0.02,
  deltaEta: 0.02,
});
const bwInc = [
  ...Array(10).fill(0.005), // 0 → +0.05
  ...Array(20).fill(-0.005), // +0.05 → −0.05
  ...Array(10).fill(0.005), // −0.05 → 0（闭环）
];
const bwRows = runPath(bw, bwInc);
const bwS = hystStats(bwRows);
console.log("1) BoucWen 单轴滞回（alpha=0.02, ko=1000, n=1, beta=gamma=0.5, 退化 0.05/0.02/0.02）");
console.log(`   steps=${bwInc.length}  peak σ=${bwS.peakPos.toFixed(6)}  min σ=${bwS.peakNeg.toFixed(6)}`);
console.log(
  `   闭环滞回耗能 ∮σ dε = ${bwS.work.toFixed(6)}（>0）  末态 σ=${bwS.endStress.toExponential(3)}`,
);

// ---------------- 2) Concrete04 循环 ----------------
const c04 = new Concrete04({
  fpc: -4,
  epsc0: -0.002,
  epscu: -0.02,
  Ec0: 4000,
  ft: 0.4,
  etu: 0.001,
  beta: 0.5,
});
const targets = [
  -0.0005,
  -0.001,
  -0.002,
  -0.003,
  -0.004,
  -0.002,
  0,
  0.00005,
  0.0001,
  0.0002,
  0.0005,
  0.0008,
  0,
  -0.001,
  -0.002,
  -0.003,
  -0.006,
  0,
];
const cInc = [];
let prevE = 0;
for (const e of targets) {
  cInc.push(e - prevE);
  prevE = e;
}
const cRows = runPath(c04, cInc);
const cS = hystStats(cRows);
console.log("\n2) Concrete04 单轴循环（Popovics + Karsan–Jirsa + 指数受拉 beta=0.5）");
console.log(
  `   steps=${cInc.length}  受压峰值 σ=${cS.peakNeg.toFixed(6)}（理论 −4 @ ε=−0.002）  受拉峰值 σ=${cS.peakPos.toFixed(6)}（ft=0.4）`,
);
console.log(
  `   闭环滞回耗能 ∮σ dε = ${cS.work.toFixed(6)}（>0）  末态 σ=${cS.endStress.toExponential(3)}`,
);

// ---------------- 3) 纤维截面压弯 ----------------
const fm = new Model({ ndm: 2, ndf: 3 });
const fn1 = fm.addNode(1, 0, 0);
const fn2 = fm.addNode(2, 0, 100);
fn1.fix("all");
const section = new FiberSection({
  patches: [
    new RectPatch({
      yI: -10,
      zI: -10,
      yJ: 10,
      zJ: 10,
      ny: 8,
      nz: 1,
      material: new Concrete04({
        fpc: -4,
        epsc0: -0.002,
        epscu: -0.02,
        Ec0: 4000,
        ft: 0.4,
        etu: 0.001,
        beta: 0.5,
      }),
    }),
  ],
  layers: [
    new StraightLayer({
      n: 2,
      area: 1.0,
      y: 8,
      z: [-8, 8],
      material: new BoucWen({
        alpha: 0.02,
        ko: 29000,
        n: 2,
        gamma: 0.5,
        beta: 0.5,
        Ao: 1,
        deltaA: 0,
        deltaNu: 0,
        deltaEta: 0,
      }),
    }),
    new StraightLayer({
      n: 2,
      area: 1.0,
      y: -8,
      z: [-8, 8],
      material: new BoucWen({
        alpha: 0.02,
        ko: 29000,
        n: 2,
        gamma: 0.5,
        beta: 0.5,
        Ao: 1,
        deltaA: 0,
        deltaNu: 0,
        deltaEta: 0,
      }),
    }),
  ],
});
const col = fm.addElement(
  new DispBeamColumn2D({ i: fn1, j: fn2, section, integration: new Lobatto({ points: 3 }) }),
);
fm.plainPattern().nodalLoad(fn2, { fy: -40, fx: 1 });
console.log("\n3) 纤维截面压弯（RectPatch Concrete04 + 2×StraightLayer BoucWen，DispBeamColumn2D Lobatto3）");
console.log("   step      ux        base Rx      N_top       M_base");
const an = fm.analysis("static", {
  integrator: new DisplacementControl({ node: fn2, dof: "ux", step: 0.05 }),
  algorithm: newton(),
});
for (let k = 1; k <= 6; k++) {
  const res = an.run(1);
  const r = fm.reactions();
  const sf = col.sectionForce();
  console.log(
    `   ${String(k).padStart(3)}  ${fn2.disp()[0].toFixed(6).padStart(10)}  ${(-r[0]).toFixed(4).padStart(10)}  ${sf[0].toFixed(4).padStart(10)}  ${sf[1].toFixed(4).padStart(11)}  (t=${res.time.toFixed(3)})`,
  );
}
console.log("\nmaterials_boucwen_concrete04: OK");
