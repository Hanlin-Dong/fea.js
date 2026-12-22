// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-13 · 多节点/多自由度向量 recorder（`nodes × dofs` 通道、扁平 `values`、`width`）。
//
//   node examples/vector_recorder.js
//
// 1) 2D 三节点悬臂梁（2 单元）10 步：`m.recorder({ nodes:[n2,n3], dofs:[1,2] })` width=4，
//    通道顺序 = 节点外层/dof 内层（非排序输入同样保持原顺序），每通道与对应标量 recorder 逐位一致。
// 2) 重复节点/dof → 重复通道；时程四响应（disp/vel/accel/reaction）向量 vs 标量逐位。
// 3) `every=2/3` 组合：采样点 == every=1 向量序列过滤（逐位），相位计数正确。
// 4) 快照：`kind:"nodeSet"` 规格、扁平 values、静态与 transient 奇/偶中断 `toJSON`/`saveBinary`
//    恢复续算 == 连续运行逐字节；畸形 JSON → badArgs；旧标量快照兼容。
// 5) JS 参数校验矩阵与 envelopeRecorder 不支持向量（badArgs）；toCSV 多列格式。
import {
  Model,
  ElasticBeamColumn2D,
  Linear,
  LinearSeries,
  LoadControl,
  Newmark,
  NewtonRaphson,
} from "fea.js";

let checks = 0;
let passed = 0;
function check(name, cond, detail = "") {
  checks += 1;
  if (cond) {
    passed += 1;
    console.log(`  [OK] ${name}${detail ? "  " + detail : ""}`);
  } else {
    console.log(`  [FAIL] ${name}${detail ? "  " + detail : ""}`);
  }
}
function bitsEqual(a, b) {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) {
    if (a[i] !== b[i] || (a[i] === 0 && 1 / a[i] !== 1 / b[i])) return false;
  }
  return true;
}
function bytesEqual(a, b) {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
  return true;
}
function filtered(seq, every) {
  return seq.filter((_, i) => (i + 1) % every === 0);
}
function filterVector(vals, width, every) {
  const out = [];
  for (let s = 0; s < vals.length / width; s++) {
    if ((s + 1) % every === 0) out.push(...vals.slice(s * width, (s + 1) * width));
  }
  return out;
}
function channelValues(rec, width, ch) {
  const out = [];
  for (let s = 0; s < rec.length; s++) out.push(rec.values()[s * width + ch]);
  return out;
}
function expectCode(fn, code) {
  try {
    fn();
  } catch (e) {
    return e.name === "FeaError" && e.code === code ? e : null;
  }
  return null;
}
function newton() {
  return new NewtonRaphson({ tol: 1e-10, maxIter: 30 });
}
function runNewton(m, steps) {
  m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1 }),
    algorithm: newton(),
  }).run(steps);
}
function runLinear(m, steps) {
  m.analysis("static", { integrator: new LoadControl({ stepSize: 1 }), algorithm: new Linear() }).run(steps);
}
function runTransient(m, steps) {
  m.analysis("transient", { dt: 0.02, integrator: new Newmark(), algorithm: new Linear() }).run(steps);
}

function buildCantilever3() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 3);
  const n3 = m.addNode(3, 0, 6);
  n1.fix("all");
  const el = m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 1000, I: 0.01 }));
  m.addElement(new ElasticBeamColumn2D({ i: n2, j: n3, A: 1, E: 1000, I: 0.01 }));
  m.plainPattern(new LinearSeries()).nodalLoad(n3, { fx: 0.2, fy: -0.1, mz: 0.05 });
  return { m, n1, n2, n3, el };
}
function buildDynamicCantilever3() {
  const { m, n1, n2, n3 } = buildCantilever3();
  n2.mass({ ux: 1, uy: 1, rz: 0.1 });
  n3.mass({ ux: 1, uy: 1, rz: 0.1 });
  return { m, n1, n2, n3 };
}
function buildVectorSnapshotModel() {
  const { m, n1, n2, n3 } = buildCantilever3();
  m.recorder({ nodes: [n2, n3], dofs: [1, 2], response: "disp", every: 2 });
  m.recorder({ node: n3, dof: "uy", every: 2 });
  m.envelopeRecorder({ node: n3, dof: "uy", every: 2 });
  return { m, n1, n2, n3 };
}

// ============================================================================
// 1) 宽度 / 通道布局 / 与标量逐位一致
// ============================================================================
console.log("\n=== 1) 向量 recorder 宽度/通道布局 vs 标量 ===");
{
  const { m, n2, n3 } = buildCantilever3();
  const scalars = [];
  for (const n of [n2, n3]) for (const d of [1, 2]) scalars.push(m.recorder({ node: n, dof: d, response: "disp" }));
  const v = m.recorder({ nodes: [n2, n3], dofs: [1, 2], response: "disp" });
  check("width = nodes(2) × dofs(2) = 4", v.width === 4);
  check("标量 recorder width = 1", scalars.every((s) => s.width === 1));
  runNewton(m, 10);
  check("times 每样本 1 个时刻", bitsEqual(v.times(), filtered(Array.from({ length: 10 }, (_, i) => i + 1), 1)));
  check("values 扁平长度 = times.len * width = 40", v.values().length === 40 && v.length === 10);
  const chOk = scalars.every((s, ci) => bitsEqual(channelValues(v, 4, ci), s.values()));
  check("4 通道逐一 == 对应标量 recorder（逐位）", chOk, `width=4, len=${v.length}`);

  // 非排序输入顺序保持：nodes=[n3,n2], dofs=[2,1] → 通道 (n3 uy, n3 ux, n2 uy, n2 ux)
  const { m: m2, n2: a2, n3: a3 } = buildCantilever3();
  const s2 = [];
  for (const n of [a3, a2]) for (const d of [2, 1]) s2.push(m2.recorder({ node: n, dof: d }));
  const v2 = m2.recorder({ nodes: [a3, a2], dofs: [2, 1] });
  runNewton(m2, 10);
  check(
    "非排序 nodes=[n3,n2], dofs=[2,1] 顺序保持（非排序）",
    v2.width === 4 && s2.every((s, ci) => bitsEqual(channelValues(v2, 4, ci), s.values())),
  );
  check("通道 0 = n3 uy 非零，通道 3 = n2 ux 非零", channelValues(v2, 4, 0)[9] !== 0 && channelValues(v2, 4, 3)[9] !== 0);

  // 重复节点/dof 允许 → 重复通道
  const { m: m3, n3: b3 } = buildCantilever3();
  const ref = m3.recorder({ node: b3, dof: 2 });
  const dup = m3.recorder({ nodes: [b3, b3], dofs: [2, 2] });
  runNewton(m3, 5);
  const dv = dup.values();
  const rv = ref.values();
  let dupOk = dup.width === 4;
  for (let k = 0; k < 5; k++) for (let c = 0; c < 4; c++) if (!Object.is(dv[k * 4 + c], rv[k])) dupOk = false;
  check("重复 nodes/dofs 允许且产生重复通道", dupOk);
}

// ============================================================================
// 2) 时程四响应向量 vs 标量
// ============================================================================
console.log("\n=== 2) 时程四响应（disp/vel/accel/reaction）向量 vs 标量 ===");
{
  const { m, n2, n3 } = buildDynamicCantilever3();
  const responses = ["disp", "vel", "accel", "reaction"];
  const pairs = [];
  for (const response of responses) {
    const scalars = [];
    for (const n of [n3, n2]) for (const d of [2, 1]) scalars.push(m.recorder({ node: n, dof: d, response }));
    const v = m.recorder({ nodes: [n3, n2], dofs: [2, 1], response });
    pairs.push({ response, v, scalars });
  }
  runTransient(m, 8);
  for (const { response, v, scalars } of pairs) {
    const ok = v.width === 4 && v.length === 8 && v.values().length === 32 &&
      scalars.every((s, ci) => bitsEqual(channelValues(v, 4, ci), s.values()));
    check(`transient ${response}: 4 通道 == 标量（逐位）`, ok);
  }
  check(
    "vel/accel/reaction 响应序列非零",
    pairs.slice(1).every(({ v }) => Array.from(v.values()).some((x) => x !== 0)),
  );
  check("disp 与 vel 通道 0 样本 0 不同（响应分派正确）", !Object.is(pairs[0].v.values()[0], pairs[1].v.values()[0]));
}

// ============================================================================
// 3) every 组合
// ============================================================================
console.log("\n=== 3) every=2/3 组合（向量过滤逐位 + 相位） ===");
{
  const { m, n2, n3 } = buildCantilever3();
  const full = m.recorder({ nodes: [n2, n3], dofs: [1, 2] });
  const v2 = m.recorder({ nodes: [n2, n3], dofs: [1, 2], every: 2 });
  const v3 = m.recorder({ nodes: [n2, n3], dofs: [1, 2], every: 3 });
  const v20 = m.recorder({ nodes: [n2, n3], dofs: [1, 2], every: 20 });
  const s2 = m.recorder({ node: n3, dof: 2, every: 2 });
  runNewton(m, 10);
  check(
    "every=2：times == 过滤 [2,4,6,8,10]，values == 向量过滤（逐位）",
    bitsEqual(v2.times(), filtered(Array.from(full.times()), 2)) &&
      bitsEqual(v2.values(), filterVector(Array.from(full.values()), 4, 2)) &&
      v2.length === 5 && v2.values().length === 20,
    `times=[${Array.from(v2.times())}]`,
  );
  check("every=2 相位归零", v2.every === 2 && v2.stepsSinceRecord === 0);
  check(
    "every=3：times=[3,6,9]、相位 1、逐位过滤",
    bitsEqual(v3.times(), [3, 6, 9]) &&
      bitsEqual(v3.values(), filterVector(Array.from(full.values()), 4, 3)) &&
      v3.stepsSinceRecord === 1,
  );
  check(
    "every=20 > 步数：空样本，相位 10",
    v20.length === 0 && v20.values().length === 0 && v20.stepsSinceRecord === 10 && v20.width === 4,
  );
  check(
    "向量 every=2 通道 3 == 标量 every=2（逐位）",
    s2.every === 2 && bitsEqual(channelValues(v2, 4, 3), s2.values()),
  );
}

// ============================================================================
// 4) 快照：规格 / 往返 / 奇偶中断续算 / 畸形 / 旧快照
// ============================================================================
console.log("\n=== 4) 快照：nodeSet 规格 / 续算相位 / 畸形 / 旧快照 ===");
{
  const total = 6;
  const { m: cont, n2, n3 } = buildVectorSnapshotModel();
  runNewton(cont, total);
  const contJson = cont.toJSON();
  const contBin = cont.saveBinary();
  const cp = JSON.parse(contJson);
  check(
    "spec 形态 kind=nodeSet / 0-based dofs / 原顺序",
    cp.recorders[0].spec.kind === "nodeSet" &&
      JSON.stringify(cp.recorders[0].spec.nodes) === "[2,3]" &&
      JSON.stringify(cp.recorders[0].spec.dofs) === "[0,1]" &&
      cp.recorders[0].spec.response === "disp",
  );
  check("values 扁平：every=2 → 3 样本 × width 4 = 12", cp.recorders[0].values.length === 12 && cp.recorders[0].times.length === 3);
  let allCutsOk = true;
  let roundtripOk = true;
  let resumeOk = true;
  const cuts = [];
  for (let cut = 1; cut < total; cut++) {
    const { m: mid } = buildVectorSnapshotModel();
    runNewton(mid, cut);
    const json = mid.toJSON();
    const bin = mid.saveBinary();
    const p = JSON.parse(json);
    const phaseOk =
      p.recorders[0].every === 2 &&
      p.recorders[0].stepsSinceRecord === cut % 2 &&
      p.recorders[0].values.length === p.recorders[0].times.length * 4 &&
      p.envelopes[0].stepsSinceRecord === cut % 2;
    if (!phaseOk) allCutsOk = false;
    cuts.push(`cut=${cut} phase=${p.recorders[0].stepsSinceRecord}`);
    const rj = Model.fromJSON(json);
    const rb = Model.loadBinary(bin);
    if (rj.toJSON() !== json || rb.toJSON() !== json || !bytesEqual(rb.saveBinary(), bin)) roundtripOk = false;
    runNewton(rj, total - cut);
    runNewton(rb, total - cut);
    if (rj.toJSON() !== contJson || rb.toJSON() !== contJson || !bytesEqual(rj.saveBinary(), contBin) || !bytesEqual(rb.saveBinary(), contBin)) {
      resumeOk = false;
    }
    const out = JSON.parse(rj.toJSON());
    if (!bitsEqual(out.recorders[0].values, cp.recorders[0].values)) resumeOk = false;
  }
  check("cut=1..5（奇/偶）相位保留 cut%2、values 扁平长度一致", allCutsOk, cuts.join(", "));
  check("JSON 往返 / 二进制往返逐字节一致", roundtripOk);
  check("恢复续算（JSON+二进制）== 连续 6 步逐字节（含 values 逐位）", resumeOk);

  // transient 中途续算（every=2，cut=1..5）
  const ttotal = 6;
  const buildT = () => {
    const { m, n2: a2, n3: a3 } = buildDynamicCantilever3();
    m.recorder({ nodes: [a2, a3], dofs: [1, 2], response: "disp", every: 2 });
    m.recorder({ nodes: [a3, a2], dofs: [2, 1], response: "accel", every: 2 });
    return m;
  };
  const tcont = buildT();
  runTransient(tcont, ttotal);
  const tcontJson = tcont.toJSON();
  const tcontBin = tcont.saveBinary();
  const tp = JSON.parse(tcontJson);
  check("transient every=2：3 样本 × width 4 = 12（disp/accel 各）", tp.recorders[0].values.length === 12 && tp.recorders[1].values.length === 12);
  let tOk = true;
  for (let cut = 1; cut < ttotal; cut++) {
    const mid = buildT();
    runTransient(mid, cut);
    const json = mid.toJSON();
    const bin = mid.saveBinary();
    const p = JSON.parse(json);
    if (p.recorders[0].stepsSinceRecord !== cut % 2 || p.recorders[1].stepsSinceRecord !== cut % 2) tOk = false;
    const rj = Model.fromJSON(json);
    const rb = Model.loadBinary(bin);
    runTransient(rj, ttotal - cut);
    runTransient(rb, ttotal - cut);
    if (rj.toJSON() !== tcontJson || rb.toJSON() !== tcontJson || !bytesEqual(rb.saveBinary(), tcontBin)) tOk = false;
  }
  check("transient 中途恢复（JSON+二进制）== 连续 6 步逐字节（every=2 相位）", tOk);

  // 畸形 JSON → badArgs
  const base = contJson;
  const rejects = [
    [(v) => (v.recorders[0].spec.nodes = []), (msg) => msg.includes("nodes")],
    [(v) => delete v.recorders[0].spec.dofs, (msg) => msg.includes("dofs")],
    [(v) => (v.recorders[0].spec.dofs = [0, 3]), (msg) => msg.includes("out of range")],
    [(v) => (v.recorders[0].spec.nodes = [2, 1.5]), (msg) => msg.includes("nodes")],
    [(v) => (v.recorders[0].spec.response = "bogus"), (msg) => msg.includes("unknown response")],
    [(v) => v.recorders[0].values.pop(), (msg) => msg.includes("width 4") && msg.includes("expected 12")],
    [(v) => (v.recorders[0].extra = 1), (msg) => msg.includes("unknown field")],
  ];
  let malformedOk = true;
  for (const [mutate, pred] of rejects) {
    const v = JSON.parse(base);
    mutate(v);
    const e = expectCode(() => Model.fromJSON(JSON.stringify(v)), "badArgs");
    if (!e || !pred(String(e.message))) malformedOk = false;
  }
  const envMut = JSON.parse(base);
  envMut.envelopes[0].spec = JSON.parse(JSON.stringify(envMut.recorders[0].spec));
  const envErr = expectCode(() => Model.fromJSON(JSON.stringify(envMut)), "badArgs");
  check("畸形 JSON（空 nodes / 缺 dofs / 越界 / 非整数 / response / 长度不符 / 未知键 / envelope nodeSet）→ badArgs", malformedOk && !!envErr && String(envErr.message).includes("nodeSet"));

  // 旧标量快照（删 every/stepsSinceRecord，无 nodeSet）兼容
  const { m: om, n3: on3 } = buildCantilever3();
  om.recorder({ node: on3, dof: "uy" });
  om.envelopeRecorder({ node: on3, dof: "uy" });
  runNewton(om, 2);
  const oldJson = om.toJSON();
  const oldObj = JSON.parse(oldJson);
  for (const key of ["recorders", "envelopes"]) {
    for (const item of oldObj[key]) {
      delete item.every;
      delete item.stepsSinceRecord;
    }
  }
  const restoredOld = Model.fromJSON(JSON.stringify(oldObj));
  check("旧快照无 nodeSet/定时字段 → 默认 1/0，重发逐字节一致", restoredOld.toJSON() === oldJson);
}

// ============================================================================
// 5) 参数校验 / Envelope 不支持 / toCSV
// ============================================================================
console.log("\n=== 5) JS 参数校验、envelopeRecorder 不支持、toCSV ===");
{
  const { m, n1, n2, el } = buildCantilever3();
  const before = m.toJSON();
  const bad = (fn, code = "badArgs", part) => {
    const e = expectCode(fn, code);
    return !!e && (part === undefined || String(e.message).includes(part));
  };
  let ok = true;
  ok = ok && bad(() => m.recorder({ nodes: [n2] }), "badArgs", "dofs");
  ok = ok && bad(() => m.recorder({ dofs: [1] }), "badArgs", "nodes");
  ok = ok && bad(() => m.recorder({ nodes: [], dofs: [1] }), "badArgs", "nodes");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [] }), "badArgs", "dofs");
  ok = ok && bad(() => m.recorder({ nodes: n2, dofs: [1] }), "badArgs", "nodes");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: 1 }), "badArgs", "dofs");
  ok = ok && bad(() => m.recorder({ nodes: [n2, "x"], dofs: [1] }), "badArgs", "nodes[1]");
  ok = ok && bad(() => m.recorder({ nodes: [n2, el], dofs: [1] }), "badArgs", "nodes[1]");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [0] }), "badArgs", "dof");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [4] }), "badArgs", "out of range");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [1.5] }), "badArgs", "dof");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: ["bogus"] }), "badArgs", "unknown dof");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [NaN] }), "nonFinite", "dof");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [Infinity] }), "nonFinite", "dof");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [1], node: n1 }), "badArgs", "cannot be combined");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [1], dof: 1 }), "badArgs", "cannot be combined");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [1], element: el }), "badArgs", "cannot be combined");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [1], field: "axialForce" }), "badArgs", "cannot be combined");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [1], component: 0 }), "badArgs", "cannot be combined");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [1], response: "bogus" }), "badArgs", "response");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [1], foo: 1 }), "badArgs", "foo");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [1], every: 0 }), "badArgs", "every");
  ok = ok && bad(() => m.recorder({ nodes: [n2], dofs: [1], every: NaN }), "nonFinite", "every");
  ok = ok && bad(() => m.recorder(null), "badArgs");
  ok = ok && bad(() => m.recorder([]), "badArgs");
  check("参数校验矩阵（缺/空/非数组/非句柄/越界/0/负/小数/字符串/NaN/Inf/混用/未知键/every）→ badArgs/nonFinite", ok);
  check("失败调用不追加记录器", m.toJSON() === before);

  const eEnv = expectCode(() => m.envelopeRecorder({ nodes: [n2, n1], dofs: [1, 2] }), "badArgs");
  check(
    "envelopeRecorder({nodes,dofs}) → badArgs（不支持向量 nodeSet）",
    !!eEnv && String(eEnv.message).includes("envelopeRecorder") && String(eEnv.message).includes("nodeSet"),
  );
  check("envelopeRecorder 失败不追加包络", JSON.parse(m.toJSON()).envelopes.length === 0);

  // toCSV：width=4 多列表头 + 逐样本一行；width=1 保持 time,value
  const { m: cm, n2: c2, n3: c3 } = buildCantilever3();
  const rv = cm.recorder({ nodes: [c2, c3], dofs: [1, 2] });
  const rs = cm.recorder({ node: c3, dof: 2 });
  runNewton(cm, 2);
  const lines = rv.toCSV().trimEnd().split("\n");
  const sline = rs.toCSV().trimEnd().split("\n");
  const rowOk = lines.length === 3 && lines.every((l, i) => (i === 0 ? l === "time,c0,c1,c2,c3" : l.split(",").length === 5));
  const valOk = Object.is(Number(lines[1].split(",")[1]), rv.values()[0]) &&
    Object.is(Number(lines[2].split(",")[4]), rv.values()[7]);
  check("toCSV width=4：表头 time,c0..c3 + 每样本一行 5 列", rowOk && valOk);
  check("toCSV width=1：保持 time,value（逐位不变）", sline[0] === "time,value" && sline.length === 3 && Object.is(Number(sline[2].split(",")[1]), rs.values()[1]));
}

console.log(`\n${passed === checks ? "OK" : "FAIL"}: M7-13 vector_recorder (${passed}/${checks} checks).`);
if (passed !== checks) process.exitCode = 1;
