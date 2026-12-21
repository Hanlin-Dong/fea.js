// SPDX-License-Identifier: MIT OR Apache-2.0
// M6.5 · save / restore 示例：非线性 pushover 中断续算（toJSON/fromJSON 与 saveBinary/loadBinary）。
//
//   node examples/save_restore_pushover.js
//
// 模型：纤维柱 DispBeamColumn2D（Concrete02 + Steel01 截面，Lobatto 5）+ 轴压 −80 + 侧向
// DisplacementControl ux(2) 0.05/步。连续跑 10 步作为基准；另一模型跑 5 步后分别用 JSON 与
// 二进制快照保存 → Model.fromJSON / Model.loadBinary 恢复（用 m.node(tag)/m.element(tag)
// 取回句柄）→ 继续 5 步，与连续路径逐步比较最大差（期望 0，≤1e-12）。
import {
  Model,
  Concrete02,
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

function build() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 100);
  n1.fix("all");
  const conc = new Concrete02({ fpc: -4, epsc0: -0.002, fpcu: -0.5, epsU: -0.02 });
  const steel = new Steel01({ Fy: 60, E: 29000, b: 0.01 });
  const sec = new FiberSection({
    patches: [new RectPatch({ yI: -10, zI: -10, yJ: 10, zJ: 10, ny: 8, nz: 1, material: conc })],
    layers: [
      new StraightLayer({ n: 3, area: 0.8, y: 8, z: [-8, 0, 8], material: steel }),
      new StraightLayer({ n: 3, area: 0.8, y: -8, z: [-8, 0, 8], material: steel }),
    ],
  });
  const el = m.addElement(
    new DispBeamColumn2D({ i: n1, j: n2, section: sec, integration: new Lobatto({ points: 5 }) }),
  );
  const newton = () => new NewtonRaphson({ tol: 1e-9, maxIter: 30 });
  // 轴压 −80（Constant）
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fy: -80 });
  m.analysis("static", { algorithm: newton() }).run(1);
  // 侧向参考 Fx = 1（默认 Linear）
  m.plainPattern().nodalLoad(n2, { fx: 1 });
  return { m, n2, el };
}

function step(ctx) {
  const res = ctx.m
    .analysis("static", {
      integrator: new DisplacementControl({ node: ctx.n2, dof: "ux", step: 0.05 }),
      algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
    })
    .run(1);
  return {
    ux: ctx.n2.disp()[0],
    uy: ctx.n2.disp()[1],
    disp: Array.from(ctx.n2.disp()),
    reactions: Array.from(ctx.m.reactions()),
    basicForce: Array.from(ctx.el.basicForce()),
    sectionForce: Array.from(ctx.el.sectionForce()),
    iterations: Array.from(res.iterations),
  };
}

function stateDiff(a, b) {
  let d = 0;
  for (const key of ["disp", "reactions", "basicForce", "sectionForce"]) {
    for (let i = 0; i < a[key].length; i++) d = Math.max(d, Math.abs(a[key][i] - b[key][i]));
  }
  return d;
}

function bytesEqual(a, b) {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
  return true;
}

// 1) 连续 10 步基准
const cont = build();
const want = [];
for (let k = 1; k <= 10; k++) {
  const s = step(cont);
  if (k > 5) want.push(s);
}

// 2) 中断：跑 5 步 → 快照
const mid = build();
for (let k = 1; k <= 5; k++) step(mid);
const json = mid.m.toJSON();
const bin = mid.m.saveBinary();
const parsed = JSON.parse(json);
const magic = String.fromCharCode(...Array.from(bin.subarray(0, 8)));
const version = new DataView(bin.buffer, bin.byteOffset, bin.byteLength).getUint32(8, true);
console.log(`snapshot @ step 5: json=${json.length} chars (version=${parsed.version}, nodes=${parsed.nodes.length}, elements=${parsed.elements.length}), binary=${bin.length} bytes (magic=${JSON.stringify(magic)}, version=${version})`);

// 3) 恢复（JSON / 二进制）并续跑 5 步
const rj = Model.fromJSON(json);
const rb = Model.loadBinary(bin);
console.log(
  `roundtrip exact: JSON.toJSON==json ${rj.toJSON() === json}, binary.saveBinary==bin ${bytesEqual(rb.saveBinary(), bin)}, binary.toJSON==json ${rb.toJSON() === json}`,
);
const ctxJ = { m: rj, n2: rj.node(2), el: rj.element(1) };
const ctxB = { m: rb, n2: rb.node(2), el: rb.element(1) };
let dJson = 0;
let dBin = 0;
console.log("step   ux      continuous uy    JSON/resume uy   binary/resume uy  iters(cont/json/bin)");
for (let k = 0; k < 5; k++) {
  const sj = step(ctxJ);
  const sb = step(ctxB);
  const w = want[k];
  const dj = stateDiff(w, sj);
  const db = stateDiff(w, sb);
  dJson = Math.max(dJson, dj);
  dBin = Math.max(dBin, db);
  console.log(
    `${String(k + 6).padStart(4)}  ${w.ux.toFixed(3)}   ${w.uy.toExponential(4)}     ${sj.uy.toExponential(4)}       ${sb.uy.toExponential(4)}        ` +
      `[${w.iterations[0]}/${sj.iterations[0]}/${sb.iterations[0]}]`,
  );
}
console.log(`max diff vs continuous (steps 6..10): JSON=${dJson.toExponential(3)}, binary=${dBin.toExponential(3)}  (threshold 1e-12: ${dJson <= 1e-12 && dBin <= 1e-12 ? "PASS" : "FAIL"})`);
if (!(dJson <= 1e-12 && dBin <= 1e-12)) process.exitCode = 1;
