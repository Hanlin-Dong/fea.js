// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-12 · recorder 采样定时器 every（每 k 个成功步采样）。
//
//   node examples/recorder_sampling.js
//
// 1) 2D 弹性悬臂梁（ElasticBeamColumn2D）受端部斜荷载 10 步：every=1 参考 + every=2/3/20
//    recorder 与 every=2/3 envelopeRecorder → 采样点 == 参考序列按 [k-1,2k-1,…] 过滤（逐位）；
//    Envelope 极值/首达时刻与手算一致；every>步数 → 空样本/NaN。
// 2) 快照相位：连续 6 步 vs 第 1/2/3 步（奇/偶中途）toJSON/saveBinary → 恢复续跑，
//    every / stepsSinceRecord 保留、toJSON 与二进制逐字节一致。
// 3) JS 选项校验（0/负/小数/字符串/NaN/Inf/null）与快照畸形/旧快照兼容。
import {
  Model,
  ElasticBeamColumn2D,
  Linear,
  LoadControl,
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
function manualEnvelope(times, values) {
  let mx = NaN, mxt = NaN, mn = NaN, mnt = NaN, ax = NaN, axt = NaN;
  for (let k = 0; k < values.length; k++) {
    const v = values[k], t = times[k];
    if (Number.isNaN(v)) continue;
    if (Number.isNaN(mx) || v > mx) { mx = v; mxt = t; }
    if (Number.isNaN(mn) || v < mn) { mn = v; mnt = t; }
    if (Number.isNaN(ax) || Math.abs(v) > Math.abs(ax)) { ax = v; axt = t; }
  }
  return { max: mx, maxTime: mxt, min: mn, minTime: mnt, absMax: ax, absMaxTime: axt };
}
function envMatches(env, want) {
  return (
    env.max() === want.max &&
    env.maxTime() === want.maxTime &&
    env.min() === want.min &&
    env.minTime() === want.minTime &&
    env.absMax() === want.absMax &&
    env.absMaxTime() === want.absMaxTime
  );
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

function buildCantilever() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 3);
  n1.fix("all");
  const el = m.addElement(
    new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 1000, I: 0.01 }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 0.2, fy: -0.1, mz: 0.05 });
  return { m, n1, n2, el };
}

// ============================================================================
// 1) 采样语义：every=2/3/20 vs every=1 过滤
// ============================================================================
console.log("\n=== 1) 2D 悬臂梁 every=2/3/20 采样 vs every=1 过滤 ===");
{
  const { m, n2, el } = buildCantilever();
  const ref = m.recorder({ node: n2, dof: "ux", response: "disp" });
  const r2 = m.recorder({ node: n2, dof: "ux", every: 2 });
  const r3 = m.recorder({ node: n2, dof: "ux", every: 3 });
  const r20 = m.recorder({ node: n2, dof: "ux", every: 20 });
  const rEl = m.recorder({ element: el, field: "basicForce", component: 2, every: 2 });
  const e2 = m.envelopeRecorder({ node: n2, dof: "ux", every: 2 });
  const e3 = m.envelopeRecorder({ node: n2, dof: "ux", every: 3 });
  const e20 = m.envelopeRecorder({ node: n2, dof: "ux", every: 20 });
  runNewton(m, 10);

  const refT = Array.from(ref.times());
  const refV = Array.from(ref.values());
  check("reference every=1 has 10 samples", refT.length === 10 && refT[0] === 1 && refT[9] === 10);
  check("every=2 samples == filtered every=1 (bitwise)", bitsEqual(r2.values(), filtered(refV, 2)) && r2.length === 5, `times=[${Array.from(r2.times())}]`);
  check("every=3 samples == filtered every=1 (bitwise)", bitsEqual(r3.values(), filtered(refV, 3)) && r3.length === 3 && bitsEqual(r3.times(), filtered(refT, 3)));
  check("every=20 > 10 steps → empty samples", r20.length === 0 && r20.every === 20 && r20.stepsSinceRecord === 10);
  check("every=2 element recorder also filtered", rEl.length === 5 && rEl.every === 2);
  const w2 = manualEnvelope(filtered(refT, 2), filtered(refV, 2));
  const w3 = manualEnvelope(filtered(refT, 3), filtered(refV, 3));
  check("envelope every=2 == manual sampled extrema", envMatches(e2, w2) && e2.length === 5, `max=${e2.max().toExponential(4)} @${e2.maxTime()}`);
  check("envelope every=3 == manual sampled extrema", envMatches(e3, w3) && e3.length === 3 && e3.stepsSinceRecord === 1);
  check(
    "envelope every=20 → count=0 / NaN getters",
    e20.length === 0 &&
      Number.isNaN(e20.max()) &&
      Number.isNaN(e20.min()) &&
      Number.isNaN(e20.absMax()) &&
      e20.stepsSinceRecord === 10,
  );
  check(
    "getters every / stepsSinceRecord reflect phase",
    r2.every === 2 && r2.stepsSinceRecord === 0 && r3.stepsSinceRecord === 1 && e3.every === 3 && e3.stepsSinceRecord === 1,
  );
  // run(1)×N 与 run(N) 一致（另建模型）
  const buildPair = () => {
    const c = buildCantilever();
    c.m.recorder({ node: c.n2, dof: "ux", every: 2 });
    c.m.envelopeRecorder({ node: c.n2, dof: "ux", every: 3 });
    return c.m;
  };
  const batch = buildPair();
  runNewton(batch, 7);
  const stepwise = buildPair();
  for (let i = 0; i < 7; i++) runNewton(stepwise, 1);
  check("run(1)×7 == run(7) (JSON bytes)", stepwise.toJSON() === batch.toJSON());
  const pBatch = JSON.parse(batch.toJSON());
  check("7 steps: every=2 → 3 samples, every=3 envelope → 2 samples (phase 1)", pBatch.recorders[0].times.length === 3 && pBatch.envelopes[0].count === 2 && pBatch.envelopes[0].stepsSinceRecord === 1);
}

// ============================================================================
// 2) 快照相位：奇/偶步中断 → 恢复续算与连续逐字节一致
// ============================================================================
console.log("\n=== 2) 快照相位续算（JSON + binary）===");
function buildSnapshotModel() {
  const { m, n2 } = buildCantilever();
  m.recorder({ node: n2, dof: "ux", every: 1 });
  m.recorder({ node: n2, dof: "ux", every: 2 });
  m.recorder({ node: n2, dof: "ux", every: 3 });
  m.envelopeRecorder({ node: n2, dof: "ux", every: 2 });
  m.envelopeRecorder({ node: n2, dof: "ux", every: 3 });
  return m;
}
{
  const total = 6;
  const cont = buildSnapshotModel();
  runNewton(cont, total);
  const contJson = cont.toJSON();
  const contBin = cont.saveBinary();
  const contParsed = JSON.parse(contJson);
  check(
    "continuous 6 steps: every=2 → 3, every=3 → 2 samples",
    contParsed.recorders[1].times.length === 3 && contParsed.recorders[2].times.length === 2 && contParsed.envelopes[1].count === 2,
  );
  let allOk = true;
  for (let cut = 1; cut < total; cut++) {
    const mid = buildSnapshotModel();
    runNewton(mid, cut);
    const json = mid.toJSON();
    const bin = mid.saveBinary();
    const p = JSON.parse(json);
    const phaseOk =
      p.recorders[1].every === 2 &&
      p.recorders[1].stepsSinceRecord === cut % 2 &&
      p.recorders[2].every === 3 &&
      p.recorders[2].stepsSinceRecord === cut % 3 &&
      p.envelopes[0].stepsSinceRecord === cut % 2 &&
      p.envelopes[1].stepsSinceRecord === cut % 3;
    const rj = Model.fromJSON(json);
    const rb = Model.loadBinary(bin);
    const roundtrip = rj.toJSON() === json && rb.toJSON() === json && bytesEqual(rb.saveBinary(), bin);
    runNewton(rj, total - cut);
    runNewton(rb, total - cut);
    const resumed =
      rj.toJSON() === contJson &&
      rb.toJSON() === contJson &&
      bytesEqual(rj.saveBinary(), contBin) &&
      bytesEqual(rb.saveBinary(), contBin);
    check(`cut=${cut} (phase ${cut % 2}/${cut % 3}): fields + roundtrip + resume bytes`, phaseOk && roundtrip && resumed);
    allOk = allOk && phaseOk && roundtrip && resumed;
  }
  check("odd/even mid-phase snapshots resume phase-identical", allOk);
}

// ============================================================================
// 3) 选项校验 / 快照畸形 / 旧快照兼容
// ============================================================================
console.log("\n=== 3) 选项校验与快照畸形 / 旧快照 ===");
{
  const { m, n2 } = buildCantilever();
  const bad = [0, -1, 1.5, "2", true, 4294967296];
  let allBad = true;
  for (const every of bad) {
    const e1 = expectCode(() => m.recorder({ node: n2, dof: "ux", every }), "badArgs");
    const e2 = expectCode(() => m.envelopeRecorder({ node: n2, dof: "ux", every }), "badArgs");
    allBad = allBad && !!e1 && !!e2 && String(e1.message).includes("every") && String(e2.message).includes("every");
  }
  check("every 0/-1/1.5/'2'/true/2^32 → badArgs (messages contain every)", allBad);
  let allNonFinite = true;
  for (const every of [NaN, Infinity, -Infinity]) {
    const e1 = expectCode(() => m.recorder({ node: n2, dof: "ux", every }), "nonFinite");
    const e2 = expectCode(() => m.envelopeRecorder({ node: n2, dof: "ux", every }), "nonFinite");
    allNonFinite = allNonFinite && !!e1 && !!e2 && String(e1.message).includes("every");
  }
  check("every NaN/±Infinity → nonFinite", allNonFinite);
  const rNull = m.recorder({ node: n2, dof: "ux", every: null });
  check("every null → default 1", rNull.every === 1);
  const eUnknown = expectCode(() => m.recorder({ node: n2, dof: "ux", every: 2, foo: 1 }), "badArgs");
  check("unknown key still badArgs", !!eUnknown && String(eUnknown.message).includes("foo"));

  // 畸形快照（every=0 / phase>=every / 未知键）
  runNewton(m, 1);
  const base = m.toJSON();
  const mutateReject = (mutate) => {
    const v = JSON.parse(base);
    mutate(v);
    const e = expectCode(() => Model.fromJSON(JSON.stringify(v)), "badArgs");
    return e && String(e.message);
  };
  const m1 = mutateReject((v) => (v.recorders[0].every = 0));
  const m2 = mutateReject((v) => (v.recorders[0].stepsSinceRecord = 2));
  const m3 = mutateReject((v) => (v.recorders[0].every = 1.5));
  check(
    "malformed snapshot every=0 / phase>=every / every=1.5 → badArgs",
    !!m1 && m1.includes("every") && !!m2 && m2.includes("stepsSinceRecord") && !!m3,
  );

  // 旧快照：删除 every / stepsSinceRecord（every=1 模型）→ 默认 1/0，重发逐字节相同
  const { m: om, n2: on2 } = buildCantilever();
  om.recorder({ node: on2, dof: "ux" });
  om.envelopeRecorder({ node: on2, dof: "ux" });
  runNewton(om, 2);
  const oldJson = om.toJSON();
  const oldObj = JSON.parse(oldJson);
  for (const key of ["recorders", "envelopes"]) {
    for (const item of oldObj[key]) {
      delete item.every;
      delete item.stepsSinceRecord;
    }
  }
  const restored = Model.fromJSON(JSON.stringify(oldObj));
  check("old snapshot without timing fields defaults 1/0 (re-emit byte-identical)", restored.toJSON() === oldJson);
}

console.log(`\n${passed === checks ? "OK" : "FAIL"}: M7-12 recorder_sampling (${passed}/${checks} checks).`);
if (passed !== checks) process.exitCode = 1;
