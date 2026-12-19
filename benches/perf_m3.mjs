// SPDX-License-Identifier: MIT OR Apache-2.0
// M3 性能基准（docs/02 §5.4）：1000 dof × 1000 步 Newmark（release wasm）。
//
//   node benches/perf_m3.mjs            # 两个模型都跑
//   node benches/perf_m3.mjs truss      # 只用桁架链
//   node benches/perf_m3.mjs frame      # 只用 2D 框架
//
// 预算（docs/02 §5.4）：1000 dof × 1000 步 wasm < 2 s（目标 < 1 s native）。超预算退出码 1。
//
// 模型 A「truss」：ndm=1 ndf=1 杆链 —— 1001 节点 / 1000 根 Truss / 1000 自由 dof；
//   每自由 dof 节点质量 1；UniformExcitation ux ← Constant(1)（P = −1）；dt=0.001，1000 步 Newmark Linear。
// 模型 B「frame」：ndm=2 ndf=3 悬臂柱 —— 334 节点竖向链 / 333 根 ElasticBeamColumn2D / 1002 dof；
//   每节点质量 (1,1,0)；同激励；dt=0.001，1000 步 Newmark Linear。
// 说明：`pnpm --filter fea.js build:release`（wasm-pack --release）后跑才是有意义的数字；
// 默认 `pnpm build:js` 是 `--dev` 构建（未优化，慢 ~20×）。
import { performance } from "node:perf_hooks";
import { Model, Elastic, Truss, ElasticBeamColumn2D, ConstantSeries, Newmark, Linear } from "fea.js";

const steps = 1000;
const dt = 0.001;

function benchTruss() {
  const N = 1000;
  const m = new Model({ ndm: 1, ndf: 1 });
  const nodes = [];
  for (let i = 1; i <= N + 1; i++) {
    const n = m.addNode(i, i - 1);
    if (i === 1) n.fix("all");
    else n.mass({ ux: 1 });
    nodes.push(n);
  }
  const mat = new Elastic({ E: 100 });
  for (let i = 2; i <= N + 1; i++) {
    m.addElement(new Truss({ i: nodes[i - 2], j: nodes[i - 1], A: 1, material: mat }));
  }
  m.uniformExcitation({ direction: "ux", series: new ConstantSeries({ factor: 1 }) });
  const a = m.analysis("transient", { dt, integrator: new Newmark(), algorithm: new Linear() });
  const t0 = performance.now();
  const res = a.run(steps);
  const ms = performance.now() - t0;
  const uLast = nodes[N].disp()[0];
  return { name: "truss", dof: N, steps, ms, res, uLast };
}

function benchFrame() {
  const nodesN = 334; // 333 根梁 → 1002 dof
  const m = new Model({ ndm: 2, ndf: 3 });
  const nodes = [];
  for (let i = 1; i <= nodesN; i++) {
    const n = m.addNode(i, 0, i - 1);
    if (i === 1) n.fix("all");
    else n.mass({ ux: 1, uy: 1 });
    nodes.push(n);
  }
  for (let i = 2; i <= nodesN; i++) {
    m.addElement(
      new ElasticBeamColumn2D({ i: nodes[i - 2], j: nodes[i - 1], A: 1, E: 100, I: 0.01 }),
    );
  }
  m.uniformExcitation({ direction: "ux", series: new ConstantSeries({ factor: 1 }) });
  const a = m.analysis("transient", { dt, integrator: new Newmark(), algorithm: new Linear() });
  const t0 = performance.now();
  const res = a.run(steps);
  const ms = performance.now() - t0;
  const uLast = nodes[nodesN - 1].disp()[0];
  return { name: "frame", dof: nodesN * 3, steps, ms, res, uLast };
}

const which = process.argv[2] ?? "all";
const runs = [];
if (which === "all" || which === "truss") runs.push(benchTruss);
if (which === "all" || which === "frame") runs.push(benchFrame);

let over = false;
for (const fn of runs) {
  const r = fn();
  const verdict = r.ms < 2000 ? "OK" : "OVER";
  if (r.ms >= 2000) over = true;
  console.log(
    `M3 perf [${r.name}] ${r.dof} dof × ${r.steps} steps: ${r.ms.toFixed(0)} ms ` +
      `(${(r.ms / r.steps).toFixed(2)} ms/step, budget 2000 ms) ${verdict}; t=${r.res.time}, u_last=${r.uLast.toExponential(4)}`,
  );
}
if (over) process.exitCode = 1;
