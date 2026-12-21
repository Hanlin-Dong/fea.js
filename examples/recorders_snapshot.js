// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-07 · recorder 更多单元字段（field + component / Envelope 同步）+ 快照保留 recorder / envelope 历史。
//
//   node examples/recorders_snapshot.js
//
// 1) 2D 弹性悬臂梁（ElasticBeamColumn2D）：节点 disp/reaction、单元 axialForce（旧形态）/
//    basicForce 分量 / basicDeformation 分量 recorder + Envelope；连续 4 步 vs 第 2 步
//    toJSON/saveBinary 快照恢复后继续 2 步（逐字节一致）。
// 2) 2D 四节点平面单元（FourNodeQuad PlaneStress）：stress/strain 分量 recorder + stress Envelope；
//    同一中断续算对比。打印关键值与检查计数。
import {
  Model,
  Elastic,
  ElasticBeamColumn2D,
  ElasticIsotropic,
  FourNodeQuad,
  Linear,
  LoadControl,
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
function bytesEqual(a, b) {
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
  return true;
}
function step(m) {
  m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1 }),
    algorithm: new Linear(),
  }).run(1);
}
function envelopeFromHistory(times, values) {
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

// ============================================================================
// 1) 2D 悬臂梁：basicForce / basicDeformation / axialForce / node disp / reaction
// ============================================================================
function buildFrame() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 3);
  n1.fix("all");
  const el = m.addElement(
    new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 1000, I: 0.01 }),
  );
  m.plainPattern().nodalLoad(n2, { fx: 0.2, fy: -0.1, mz: 0.05 });
  m.recorder({ node: n2, dof: "ux", response: "disp" });
  m.recorder({ node: n1, dof: "uy", response: "reaction" });
  m.recorder({ element: el, field: "axialForce" });
  m.recorder({ element: el, field: "basicForce", component: 1 });
  m.recorder({ element: el, field: "basicForce", component: 2 });
  m.recorder({ element: el, field: "basicDeformation", component: 2 });
  m.envelopeRecorder({ node: n2, dof: "ux", response: "disp" });
  m.envelopeRecorder({ element: el, field: "basicForce", component: 2 });
  return { m, n1, n2, el };
}

function runScenario(name, build, extraChecks) {
  const cont = build();
  for (let k = 0; k < 4; k++) step(cont.m);
  const wantJson = cont.m.toJSON();
  const wantParsed = JSON.parse(wantJson);

  const mid = build();
  for (let k = 0; k < 2; k++) step(mid.m);
  const json = mid.m.toJSON();
  const bin = mid.m.saveBinary();
  const parsed = JSON.parse(json);
  console.log(`\n${name}: snapshot @ step 2 json=${json.length} chars, binary=${bin.length} bytes`);
  console.log(
    `  recorders=${parsed.recorders.length}, envelopes=${parsed.envelopes.length}, ` +
      `history=${parsed.recorders[0].times.length} steps`,
  );
  check(`${name}: snapshot has recorders/envelopes`, parsed.recorders.length > 0 && parsed.envelopes.length > 0);
  check(
    `${name}: history has 2 samples & legal NaN tags absent`,
    parsed.recorders.every((r) => r.times.length === 2 && r.values.length === 2),
  );

  const rj = Model.fromJSON(json);
  const rb = Model.loadBinary(bin);
  check(`${name}: JSON roundtrip byte-identical`, rj.toJSON() === json);
  check(`${name}: binary -> JSON equals JSON`, rb.toJSON() === json);
  check(`${name}: binary roundtrip bytes identical`, bytesEqual(rb.saveBinary(), bin));
  check(
    `${name}: restored histories identical`,
    JSON.stringify(JSON.parse(rj.toJSON()).recorders) === JSON.stringify(parsed.recorders) &&
      JSON.stringify(JSON.parse(rj.toJSON()).envelopes) === JSON.stringify(parsed.envelopes),
  );

  for (let k = 0; k < 2; k++) {
    step(rj);
    step(rb);
  }
  const finalJ = rj.toJSON();
  const finalB = rb.toJSON();
  check(`${name}: resumed JSON == continuous (bytes)`, finalJ === wantJson);
  check(`${name}: resumed binary == continuous (bytes)`, finalB === wantJson);
  check(
    `${name}: resumed binary output == continuous binary`,
    bytesEqual(rj.saveBinary(), cont.m.saveBinary()),
  );
  const fp = JSON.parse(finalJ);
  check(
    `${name}: recorder histories extended to 4 steps`,
    fp.recorders.every((r) => r.times.length === 4 && r.values.length === 4) &&
      fp.recorders.every((r, i) => JSON.stringify(r) === JSON.stringify(wantParsed.recorders[i])),
  );
  check(
    `${name}: envelopes extended to count 4 and match continuous`,
    fp.envelopes.every((e, i) => e.count === 4 && JSON.stringify(e) === JSON.stringify(wantParsed.envelopes[i])),
  );
  extraChecks({ cont, mid, rj, rb, wantParsed, finalParsed: fp });
  return fp;
}

console.log("=== 1) 2D 悬臂梁（ElasticBeamColumn2D）===");
const frameFinal = runScenario("frame", buildFrame, ({ cont, wantParsed }) => {
  const recs = wantParsed.recorders;
  const env = wantParsed.envelopes[0];
  const hist = envelopeFromHistory(recs[4].times, recs[4].values);
  check("frame: disp recorder last == n2.disp()[0]", recs[0].values[3] === cont.n2.disp()[0]);
  check("frame: axialForce recorder last == el.axialForce()", recs[2].values[3] === cont.el.axialForce());
  check("frame: basicForce[1] recorder last == el.basicForce()[1]", recs[3].values[3] === cont.el.basicForce()[1]);
  check("frame: basicForce[2] recorder last == el.basicForce()[2]", recs[4].values[3] === cont.el.basicForce()[2]);
  check(
    "frame: basicDeformation[2] recorder last == el.basicDeformation()[2]",
    recs[5].values[3] === cont.el.basicDeformation()[2],
  );
  check(
    "frame: disp envelope matches recorder history",
    env.max === Math.max(...recs[0].values) && env.min === Math.min(...recs[0].values) && env.count === 4,
    `max=${env.max.toExponential(4)} min=${env.min.toExponential(4)}`,
  );
  const env2 = wantParsed.envelopes[1];
  check(
    "frame: basicForce[2] envelope matches recorder history",
    env2.max === hist.max &&
      env2.maxTime === hist.maxTime &&
      env2.min === hist.min &&
      env2.minTime === hist.minTime &&
      env2.absMax === hist.absMax &&
      env2.absMaxTime === hist.absMaxTime,
    `max=${env2.max.toExponential(4)} @t=${env2.maxTime}`,
  );
  check("frame: recorder times [1,2,3,4]", JSON.stringify(recs[0].times) === "[1,2,3,4]");
});
const fEnv = frameFinal.envelopes[0];
console.log(
  `frame key values: ux=${frameFinal.recorders[0].values[3].toExponential(6)}, ` +
    `basicForce=[N=${frameFinal.recorders[2].values[3].toExponential(4)}, M1=${frameFinal.recorders[3].values[3].toExponential(4)}, ` +
    `M2=${frameFinal.recorders[4].values[3].toExponential(4)}], dispEnv max=${fEnv.max.toExponential(4)} @t=${fEnv.maxTime}`,
);

// ============================================================================
// 2) 2D FourNodeQuad：stress / strain 分量 + stress Envelope
// ============================================================================
function buildQuad() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  const n3 = m.addNode(3, 1, 1);
  const n4 = m.addNode(4, 0, 1);
  n1.fix("ux", "uy");
  n2.fix("uy");
  n4.fix("ux");
  const el = m.addElement(
    new FourNodeQuad({
      nodes: [n1, n2, n3, n4],
      thickness: 1,
      type: "PlaneStress",
      material: new ElasticIsotropic({ E: 1000, nu: 0.3 }),
    }),
  );
  m.plainPattern().nodalLoad(n3, { fx: 1, fy: 0.5 });
  m.recorder({ element: el, field: "stress", component: 0 });
  m.recorder({ element: el, field: "stress", component: 5 });
  m.recorder({ element: el, field: "strain", component: 3 });
  m.envelopeRecorder({ element: el, field: "stress", component: 0 });
  return { m, el };
}

console.log("\n=== 2) 2D 四节点平面单元（FourNodeQuad PlaneStress）===");
const quadFinal = runScenario("quad", buildQuad, ({ cont, wantParsed }) => {
  const recs = wantParsed.recorders;
  const env = wantParsed.envelopes[0];
  check("quad: stress[0] recorder last == el.stress()[0]", recs[0].values[3] === cont.el.stress()[0]);
  check("quad: stress[5] recorder last == el.stress()[5]", recs[1].values[3] === cont.el.stress()[5]);
  check("quad: strain[3] recorder last == el.strain()[3]", recs[2].values[3] === cont.el.strain()[3]);
  check(
    "quad: stress[0] envelope matches recorder history",
    env.max === Math.max(...recs[0].values) &&
      env.min === Math.min(...recs[0].values) &&
      env.maxTime === recs[0].times[recs[0].values.indexOf(env.max)] &&
      env.count === 4,
    `max=${env.max.toExponential(4)} min=${env.min.toExponential(4)}`,
  );
  check(
    "quad: stress is non-trivial",
    Math.abs(recs[0].values[3]) > 1e-6 && Math.abs(recs[2].values[3]) > 1e-9,
  );
});
console.log(
  `quad key values: stress[0]=${quadFinal.recorders[0].values[3].toExponential(6)}, ` +
    `stress[5]=${quadFinal.recorders[1].values[3].toExponential(6)}, ` +
    `strain[3]=${quadFinal.recorders[2].values[3].toExponential(6)}, ` +
    `env max=${quadFinal.envelopes[0].max.toExponential(4)}`,
);

console.log(`\n${passed === checks ? "OK" : "FAIL"}: M7-07 recorders_snapshot (${passed}/${checks} checks).`);
if (passed !== checks) process.exitCode = 1;
