// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-12 · recorder 采样定时器 every（每 k 个成功步采样）：JS API / 参数矩阵 / 静力·时程·积分器
// / Envelope / 多 recorder / run(0) / 失败步 / clear / 快照相位续算 / 旧快照 / 畸形 JSON+二进制 / d.ts。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import {
  ArcLength,
  ConstantSeries,
  DisplacementControl,
  Elastic,
  ElasticBeamColumn2D,
  Linear,
  LinearSeries,
  LoadControl,
  MinUnbalDispNorm,
  Model,
  Newmark,
  NewtonRaphson,
  Truss,
} from "fea.js";

function expectFeaError(fn: () => unknown, code: string): any {
  let err: any = null;
  try {
    fn();
  } catch (e) {
    err = e;
  }
  expect(err, `expected FeaError(${code})`).not.toBeNull();
  expect(err.name).toBe("FeaError");
  expect(err.code).toBe(code);
  return err;
}

const newton = () => new NewtonRaphson({ tol: 1e-10, maxIter: 30 });

function runStatic(m: any, steps: number, algorithm: any = new Linear()) {
  m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1 }),
    algorithm,
  }).run(steps);
}

function runLinear(m: any, steps: number) {
  runStatic(m, steps, new Linear());
}

function runNewton(m: any, steps: number) {
  runStatic(m, steps, newton());
}

function arr(x: ArrayLike<number>): number[] {
  return Array.from(x);
}

function expectBits(got: ArrayLike<number>, want: number[], what = "series") {
  const g = arr(got);
  expect(g.length, `${what} length: ${g} vs ${want}`).toBe(want.length);
  for (let i = 0; i < want.length; i++) {
    expect(Object.is(g[i], want[i]), `${what}[${i}]: ${g[i]} vs ${want[i]}`).toBe(true);
  }
}

function filtered<T>(seq: T[], every: number): T[] {
  return seq.filter((_, i) => (i + 1) % every === 0);
}

function manualEnvelope(times: number[], values: number[]) {
  let mx = NaN,
    mxt = NaN,
    mn = NaN,
    mnt = NaN,
    ax = NaN,
    axt = NaN;
  for (let k = 0; k < values.length; k++) {
    const v = values[k];
    const t = times[k];
    if (Number.isNaN(v)) continue;
    if (Number.isNaN(mx) || v > mx) {
      mx = v;
      mxt = t;
    }
    if (Number.isNaN(mn) || v < mn) {
      mn = v;
      mnt = t;
    }
    if (Number.isNaN(ax) || Math.abs(v) > Math.abs(ax)) {
      ax = v;
      axt = t;
    }
  }
  return { count: values.length, max: mx, maxTime: mxt, min: mn, minTime: mnt, absMax: ax, absMaxTime: axt };
}

function expectEnvMatches(env: any, want: ReturnType<typeof manualEnvelope>) {
  expect(env.max()).toBe(want.max);
  expect(env.maxTime()).toBe(want.maxTime);
  expect(env.min()).toBe(want.min);
  expect(env.minTime()).toBe(want.minTime);
  expect(env.absMax()).toBe(want.absMax);
  expect(env.absMaxTime()).toBe(want.absMaxTime);
  expect(env.length).toBe(want.count);
}

// ---------------------------------------------------------------------------
// 模型
// ---------------------------------------------------------------------------

function buildBeam2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 3);
  n1.fix("all");
  const el = m.addElement(
    new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 1000, I: 0.01 }),
  );
  m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 0.2, fy: -0.1, mz: 0.05 });
  return { m, n1, n2, el };
}

function buildSdofStatic() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 1 });
  return { m, n2 };
}

function buildSdofDynamic() {
  const m = new Model({ ndm: 2, ndf: 2 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 1, 0);
  n1.fix("all");
  n2.fix("uy");
  n2.mass({ ux: 1 });
  m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
  m.plainPattern(new ConstantSeries()).nodalLoad(n2, { fx: 1 });
  return { m, n2 };
}

// ---------------------------------------------------------------------------
// 1. 默认回归 / 采样语义
// ---------------------------------------------------------------------------

describe("M7-12 · recorder every 采样语义", () => {
  it("default every=1 keeps per-step recording; getters every / stepsSinceRecord", () => {
    const { m, n2 } = buildBeam2d();
    const rDefault = m.recorder({ node: n2, dof: "ux" });
    const rExplicit = m.recorder({ node: n2, dof: "ux", response: "disp", every: 1 });
    const eDefault = m.envelopeRecorder({ node: n2, dof: "ux" });
    const eExplicit = m.envelopeRecorder({ node: n2, dof: "ux", every: 1 });
    expect(rDefault.every).toBe(1);
    expect(rDefault.stepsSinceRecord).toBe(0);
    expect(eDefault.every).toBe(1);
    expect(eDefault.stepsSinceRecord).toBe(0);
    runNewton(m, 4);
    for (const r of [rDefault, rExplicit]) {
      expect(r.every).toBe(1);
      expect(r.stepsSinceRecord).toBe(0);
      expect(arr(r.times())).toEqual([1, 2, 3, 4]);
      expect(r.length).toBe(4);
    }
    expectBits(rDefault.values(), arr(rExplicit.values()), "default vs explicit every=1");
    for (const e of [eDefault, eExplicit]) {
      expect(e.every).toBe(1);
      expect(e.stepsSinceRecord).toBe(0);
      expect(e.length).toBe(4);
      expectEnvMatches(e, manualEnvelope(arr(rDefault.times()), arr(rDefault.values())));
    }
    expect(rDefault.values()[3]).toBe(n2.disp()[0]);
  });

  it("static every=2/3/5 samples match every=1 filtered bitwise; every>steps → empty/NaN", () => {
    const { m, n2 } = buildBeam2d();
    const ref = m.recorder({ node: n2, dof: "ux" });
    const r2 = m.recorder({ node: n2, dof: "ux", every: 2 });
    const r3 = m.recorder({ node: n2, dof: "ux", every: 3 });
    const r5 = m.recorder({ node: n2, dof: "ux", every: 5 });
    const r20 = m.recorder({ node: n2, dof: "ux", every: 20 });
    const e2 = m.envelopeRecorder({ node: n2, dof: "ux", every: 2 });
    const e3 = m.envelopeRecorder({ node: n2, dof: "ux", every: 3 });
    const e20 = m.envelopeRecorder({ node: n2, dof: "ux", every: 20 });
    runNewton(m, 10);
    const refT = arr(ref.times());
    const refV = arr(ref.values());
    expect(refT.length).toBe(10);
    for (const [r, k] of [
      [r2, 2],
      [r3, 3],
      [r5, 5],
      [r20, 20],
    ] as const) {
      expect(r.every).toBe(k);
      expect(r.stepsSinceRecord).toBe(k === 20 ? 10 : 10 % k);
      expectBits(r.times(), filtered(refT, k), `every=${k} times`);
      expectBits(r.values(), filtered(refV, k), `every=${k} values`);
    }
    expect(r20.length).toBe(0);
    expect(arr(r20.times())).toEqual([]);
    expect(arr(r20.values())).toEqual([]);
    expect(e20.length).toBe(0);
    expect(e20.every).toBe(20);
    expect(e20.stepsSinceRecord).toBe(10);
    for (const k of ["max", "maxTime", "min", "minTime", "absMax", "absMaxTime"] as const) {
      expect(Number.isNaN(e20[k]())).toBe(true);
    }
    expectEnvMatches(e2, manualEnvelope(filtered(refT, 2), filtered(refV, 2)));
    expectEnvMatches(e3, manualEnvelope(filtered(refT, 3), filtered(refV, 3)));
    expect(r3.every).toBe(3);
    expect(r3.stepsSinceRecord).toBe(1);
    expect(e3.stepsSinceRecord).toBe(1);
  });

  it("transient every=k samples match every=1 filtered bitwise (Newmark)", () => {
    const { m, n2 } = buildSdofDynamic();
    const ref = m.recorder({ node: n2, dof: "ux" });
    const r2 = m.recorder({ node: n2, dof: "ux", every: 2 });
    const r3 = m.recorder({ node: n2, dof: "ux", every: 3 });
    const r4 = m.recorder({ node: n2, dof: "ux", every: 4 });
    const e3 = m.envelopeRecorder({ node: n2, dof: "ux", every: 3 });
    m.analysis("transient", { dt: 0.05, integrator: new Newmark(), algorithm: new Linear() }).run(12);
    const refT = arr(ref.times());
    const refV = arr(ref.values());
    expect(refT.length).toBe(12);
    for (const [r, k] of [
      [r2, 2],
      [r3, 3],
      [r4, 4],
    ] as const) {
      expectBits(r.times(), filtered(refT, k), `transient every=${k} times`);
      expectBits(r.values(), filtered(refV, k), `transient every=${k} values`);
    }
    expect(r3.length).toBe(4);
    expect(e3.length).toBe(4);
    expectEnvMatches(e3, manualEnvelope(filtered(refT, 3), filtered(refV, 3)));
  });

  it("DisplacementControl / ArcLength / MinUnbalDispNorm honor every", () => {
    // DC
    {
      const { m, n2 } = buildSdofStatic();
      const ref = m.recorder({ node: n2, dof: "ux" });
      const rec = m.recorder({ node: n2, dof: "ux", every: 2 });
      m.analysis("static", {
        integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
        algorithm: newton(),
      }).run(6);
      expectBits(rec.times(), filtered(arr(ref.times()), 2), "DC times");
      expectBits(rec.values(), filtered(arr(ref.values()), 2), "DC values");
      expect(rec.length).toBe(3);
    }
    // ArcLength
    {
      const { m, n2 } = buildSdofStatic();
      const ref = m.recorder({ node: n2, dof: "ux" });
      const rec = m.recorder({ node: n2, dof: "ux", every: 2 });
      m.analysis("static", {
        integrator: new ArcLength({ step: 0.01 }),
        algorithm: newton(),
      }).run(6);
      expectBits(rec.times(), filtered(arr(ref.times()), 2), "ArcLength times");
      expectBits(rec.values(), filtered(arr(ref.values()), 2), "ArcLength values");
      expect(rec.length).toBe(3);
    }
    // MinUnbalDispNorm
    {
      const { m, n2 } = buildSdofStatic();
      const ref = m.recorder({ node: n2, dof: "ux" });
      const rec = m.recorder({ node: n2, dof: "ux", every: 2 });
      m.analysis("static", {
        integrator: new MinUnbalDispNorm({ dlambda1: 0.5, Jd: 2, minLambda: 1e-3, maxLambda: 2 }),
        algorithm: newton(),
      }).run(6);
      expectBits(rec.times(), filtered(arr(ref.times()), 2), "MinUnbal times");
      expectBits(rec.values(), filtered(arr(ref.values()), 2), "MinUnbal values");
      expect(rec.length).toBe(3);
    }
  });

  it("multiple recorders/envelopes count independently; run(0) does not advance", () => {
    const { m, n2 } = buildBeam2d();
    const r1 = m.recorder({ node: n2, dof: "ux", every: 1 });
    const r2 = m.recorder({ node: n2, dof: "ux", every: 2 });
    const r3 = m.recorder({ node: n2, dof: "ux", every: 3 });
    const e2 = m.envelopeRecorder({ node: n2, dof: "ux", every: 2 });
    const e3 = m.envelopeRecorder({ node: n2, dof: "ux", every: 3 });
    runNewton(m, 1);
    expect(r1.length).toBe(1);
    expect(r2.length).toBe(0);
    expect(r2.stepsSinceRecord).toBe(1);
    expect(r3.stepsSinceRecord).toBe(1);
    expect(e2.length).toBe(0);
    expect(e3.stepsSinceRecord).toBe(1);
    // run(0)：不推进相位、toJSON 逐字节不变
    const before = m.toJSON();
    runNewton(m, 0);
    expect(m.toJSON()).toBe(before);
    expect(r2.stepsSinceRecord).toBe(1);
    expect(e2.stepsSinceRecord).toBe(1);
    runNewton(m, 1);
    expect(arr(r1.times())).toEqual([1, 2]);
    expect(arr(r2.times())).toEqual([2]);
    expect(r2.stepsSinceRecord).toBe(0);
    expect(e2.length).toBe(1);
    expect(e2.maxTime()).toBe(2);
    expect(r3.stepsSinceRecord).toBe(2);
    runNewton(m, 1);
    expect(arr(r3.times())).toEqual([3]);
    expect(r2.stepsSinceRecord).toBe(1);
    expect(e3.length).toBe(1);
    expect(e3.maxTime()).toBe(3);
    expect(r1.length).toBe(3);
  });

  it("failed step does not advance phase or record; clear resets phase and keeps every", () => {
    const { m, n2 } = buildBeam2d();
    const ref = m.recorder({ node: n2, dof: "ux" });
    const rec = m.recorder({ node: n2, dof: "ux", every: 2 });
    const env = m.envelopeRecorder({ node: n2, dof: "ux", every: 2 });
    runLinear(m, 1);
    expect(rec.stepsSinceRecord).toBe(1);
    const before = m.toJSON();
    const err = expectFeaError(
      () => runStatic(m, 1, new NewtonRaphson({ tol: 1e-12, maxIter: 1 })),
      "convergence",
    );
    expect(String(err.message).length).toBeGreaterThan(0);
    expect(m.toJSON()).toBe(before);
    expect(rec.stepsSinceRecord).toBe(1);
    expect(env.length).toBe(0);
    expect(rec.length).toBe(0);
    runLinear(m, 1);
    expect(arr(rec.times())).toEqual([2]);
    expect(rec.values()[0]).toBe(ref.values()[1]);
    expect(env.length).toBe(1);

    // clear：清空历史 + 相位归零，every 不变
    const c = buildBeam2d();
    const cr = c.m.recorder({ node: c.n2, dof: "ux", every: 3 });
    const ce = c.m.envelopeRecorder({ node: c.n2, dof: "ux", every: 3 });
    runNewton(c.m, 4); // 步 3 记录；步 4 相位 1
    expect(arr(cr.times())).toEqual([3]);
    expect(ce.length).toBe(1);
    expect(cr.stepsSinceRecord).toBe(1);
    cr.clear();
    ce.clear();
    expect(cr.every).toBe(3);
    expect(cr.stepsSinceRecord).toBe(0);
    expect(cr.length).toBe(0);
    expect(ce.every).toBe(3);
    expect(ce.stepsSinceRecord).toBe(0);
    expect(ce.length).toBe(0);
    expect(Number.isNaN(ce.max())).toBe(true);
    runNewton(c.m, 3); // 重置后第 3 个成功步（t=7）才采样
    expect(arr(cr.times())).toEqual([7]);
    expect(ce.length).toBe(1);
    expect(ce.maxTime()).toBe(7);
    expect(ce.every).toBe(3);
  });

  it("run(1)×N matches run(N); every works on imposedMotion model", () => {
    const build = () => {
      const { m, n2 } = buildBeam2d();
      m.recorder({ node: n2, dof: "ux", every: 2 });
      m.envelopeRecorder({ node: n2, dof: "ux", every: 3 });
      return m;
    };
    const batch = build();
    runNewton(batch, 7);
    const stepwise = build();
    for (let i = 0; i < 7; i++) runNewton(stepwise, 1);
    expect(stepwise.toJSON()).toBe(batch.toJSON());
    expect(arr(stepwise.saveBinary())).toEqual(arr(batch.saveBinary()));
    const p = JSON.parse(batch.toJSON());
    expect(p.recorders[0].times).toEqual([2, 4, 6]);
    expect(p.envelopes[0].count).toBe(2);
    expect(p.envelopes[0].stepsSinceRecord).toBe(1);

    // imposedMotion：节点 2 ux = 0.01·t（t=1..4 → 0.01..0.04）
    const m = new Model({ ndm: 2, ndf: 2 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 1, 0);
    n1.fix("all");
    n2.fix("uy");
    m.addElement(new Truss({ i: n1, j: n2, A: 1, material: new Elastic({ E: 100 }) }));
    m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 1 });
    m.imposedMotion({ node: n2, dof: 1, series: new LinearSeries({ factor: 0.01 }) });
    const r = m.recorder({ node: n2, dof: "ux", every: 2 });
    const e = m.envelopeRecorder({ node: n2, dof: "ux", every: 2 });
    runLinear(m, 4);
    expect(arr(r.times())).toEqual([2, 4]);
    expect(arr(r.values())).toEqual([0.02, 0.04]);
    expect(e.length).toBe(2);
    expect(e.max()).toBe(0.04);
    expect(e.maxTime()).toBe(4);
  });
});

// ---------------------------------------------------------------------------
// 2. 快照：相位往返 / 续算 / 旧快照 / 畸形
// ---------------------------------------------------------------------------

function buildSamplingSnapshotModel() {
  const { m, n2 } = buildBeam2d();
  m.recorder({ node: n2, dof: "ux", every: 1 });
  m.recorder({ node: n2, dof: "ux", every: 2 });
  m.recorder({ node: n2, dof: "ux", every: 3 });
  m.envelopeRecorder({ node: n2, dof: "ux", every: 2 });
  m.envelopeRecorder({ node: n2, dof: "ux", every: 3 });
  return m;
}

function fnv1a32(bytes: Uint8Array): number {
  let h = 0x811c9dc5;
  for (let i = 0; i < bytes.length; i++) {
    h ^= bytes[i];
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return h >>> 0;
}

function resign(bytes: Uint8Array) {
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  view.setUint32(bytes.length - 4, fnv1a32(bytes.subarray(0, bytes.length - 4)), true);
}

function findAscii(hay: Uint8Array, needle: string, from = 0): number {
  const pat = Array.from(needle, (c) => c.charCodeAt(0));
  outer: for (let i = from; i + pat.length <= hay.length; i++) {
    for (let j = 0; j < pat.length; j++) if (hay[i + j] !== pat[j]) continue outer;
    return i;
  }
  return -1;
}

function replaceAscii(bytes: Uint8Array, from: string, to: string) {
  expect(from.length).toBe(to.length);
  const at = findAscii(bytes, from);
  expect(at, `binary payload should contain ${from}`).toBeGreaterThanOrEqual(0);
  for (let i = 0; i < to.length; i++) bytes[at + i] = to.charCodeAt(i);
  resign(bytes);
}

describe("M7-12 · 快照 every / stepsSinceRecord", () => {
  it("snapshot roundtrip and resume preserve phase at odd/even cuts (JSON + binary)", () => {
    const total = 6;
    const cont = buildSamplingSnapshotModel();
    runNewton(cont, total);
    const contJson = cont.toJSON();
    const contBin = cont.saveBinary();
    const cp = JSON.parse(contJson);
    expect(cp.recorders[1].times).toEqual([2, 4, 6]);
    expect(cp.recorders[2].times).toEqual([3, 6]);
    expect(cp.recorders[1].every).toBe(2);
    expect(cp.recorders[1].stepsSinceRecord).toBe(0);
    expect(cp.recorders[2].every).toBe(3);
    expect(cp.recorders[2].stepsSinceRecord).toBe(0);
    expect(cp.envelopes[0].count).toBe(3);
    expect(cp.envelopes[1].count).toBe(2);
    expect(cp.envelopes[1].every).toBe(3);

    for (let cut = 1; cut < total; cut++) {
      const mid = buildSamplingSnapshotModel();
      runNewton(mid, cut);
      const json = mid.toJSON();
      const bin = mid.saveBinary();
      const p = JSON.parse(json);
      [1, 2, 3].forEach((every, i) => {
        expect(p.recorders[i].every).toBe(every);
        expect(p.recorders[i].stepsSinceRecord).toBe(cut % every);
      });
      [2, 3].forEach((every, i) => {
        expect(p.envelopes[i].every).toBe(every);
        expect(p.envelopes[i].stepsSinceRecord).toBe(cut % every);
      });
      const rj = Model.fromJSON(json);
      const rb = Model.loadBinary(bin);
      expect(rj.toJSON()).toBe(json);
      expect(rb.toJSON()).toBe(json);
      expect(arr(rb.saveBinary())).toEqual(arr(bin));
      runNewton(rj, total - cut);
      runNewton(rb, total - cut);
      expect(rj.toJSON()).toBe(contJson);
      expect(rb.toJSON()).toBe(contJson);
      expect(arr(rj.saveBinary())).toEqual(arr(contBin));
      expect(arr(rb.saveBinary())).toEqual(arr(contBin));
      const out = JSON.parse(rj.toJSON());
      // 记录器采样时刻/值与连续一致
      expect(out.recorders).toEqual(cp.recorders);
      expect(out.envelopes).toEqual(cp.envelopes);
    }
  });

  it("old snapshots without every/stepsSinceRecord default to 1/0", () => {
    const { m, n2 } = buildBeam2d();
    m.recorder({ node: n2, dof: "ux" });
    m.envelopeRecorder({ node: n2, dof: "ux" });
    runLinear(m, 2);
    const json = m.toJSON();
    const old = JSON.parse(json);
    for (const key of ["recorders", "envelopes"]) {
      for (const item of old[key]) {
        delete item.every;
        delete item.stepsSinceRecord;
      }
    }
    const oldText = JSON.stringify(old);
    const r = Model.fromJSON(oldText);
    expect(r.toJSON()).toBe(json);
    const p = JSON.parse(r.toJSON());
    expect(p.recorders[0].every).toBe(1);
    expect(p.recorders[0].stepsSinceRecord).toBe(0);
    expect(p.envelopes[0].every).toBe(1);
    expect(p.envelopes[0].stepsSinceRecord).toBe(0);
    // 旧二进制（删字段后由 Rust 构造不可行；此处以 JSON 往返 + 二进制往返一致性覆盖）
    const rb = Model.loadBinary(r.saveBinary());
    expect(rb.toJSON()).toBe(json);
  });

  it("malformed timing fields rejected as FeaError(badArgs) (JSON)", () => {
    const { m, n2 } = buildBeam2d();
    m.recorder({ node: n2, dof: "ux", every: 2 });
    m.envelopeRecorder({ node: n2, dof: "ux", every: 2 });
    runNewton(m, 1); // 相位 1
    const base = m.toJSON();
    const reject = (mutate: (v: any) => void, needles: string[]) => {
      const v = JSON.parse(base);
      mutate(v);
      const e = expectFeaError(() => Model.fromJSON(JSON.stringify(v)), "badArgs");
      for (const n of needles) expect(String(e.message)).toContain(n);
    };
    for (const key of ["recorders", "envelopes"] as const) {
      const path0 = `${key}[0]`;
      for (const bad of [0, -1, 1.5, "2", "NaN", null, 4294967296, true, [2]]) {
        reject((v) => (v[key][0].every = bad), [path0, "every"]);
      }
      for (const bad of [-1, 2, 3, 0.5, "0", "NaN", null, false]) {
        reject((v) => (v[key][0].stepsSinceRecord = bad), [path0, "stepsSinceRecord"]);
      }
      reject((v) => (v[key][0].pending = 1), [path0, "pending"]);
    }
    // 合法边界（phase = every - 1）接受并稳定往返
    const ok = JSON.parse(base);
    ok.recorders[0].stepsSinceRecord = 1;
    ok.envelopes[0].stepsSinceRecord = 1;
    const r = Model.fromJSON(JSON.stringify(ok));
    const out = r.toJSON();
    expect(Model.fromJSON(out).toJSON()).toBe(out);
    expect(JSON.parse(out).recorders[0].stepsSinceRecord).toBe(1);
    // 显式 null → badArgs（旧快照缺字段才按缺省）
    const nullEvery = JSON.parse(base);
    nullEvery.recorders[0].every = null;
    const e = expectFeaError(() => Model.fromJSON(JSON.stringify(nullEvery)), "badArgs");
    expect(String(e.message)).toContain("every");
  });

  it("malformed timing fields rejected as FeaError(badArgs) (binary patch + resign)", () => {
    const { m, n2 } = buildBeam2d();
    m.recorder({ node: n2, dof: "ux", every: 2 });
    m.envelopeRecorder({ node: n2, dof: "ux", every: 2 });
    runNewton(m, 1); // stepsSinceRecord=1
    const bin = m.saveBinary();

    // every: 2 → 0（同长度替换 + 重签校验和）
    const b1 = bin.slice();
    replaceAscii(b1, '"every":2', '"every":0');
    const e1 = expectFeaError(() => Model.loadBinary(b1), "badArgs");
    expect(String(e1.message)).toContain("recorders[0]");
    expect(String(e1.message)).toContain("every");

    // stepsSinceRecord: 1 → 2（>= every=2）
    const b2 = bin.slice();
    replaceAscii(b2, '"stepsSinceRecord":1', '"stepsSinceRecord":2');
    const e2 = expectFeaError(() => Model.loadBinary(b2), "badArgs");
    expect(String(e2.message)).toContain("recorders[0]");
    expect(String(e2.message)).toContain("stepsSinceRecord");

    // 合法快照仍可加载
    expect(Model.loadBinary(bin).toJSON()).toBe(m.toJSON());
  });
});

// ---------------------------------------------------------------------------
// 3. JS 参数矩阵 / d.ts / 未知键
// ---------------------------------------------------------------------------

describe("M7-12 · JS 选项校验与 d.ts", () => {
  it("every option contract: valid/invalid matrix, messages, no state change on failure", () => {
    const { m, n2, el } = buildBeam2d();
    const nodeOpts = { node: n2, dof: "ux" as const };
    const elemOpts = { element: el, field: "axialForce" as const };
    // 合法：缺省 / null / undefined / 1 / 2 / 上界
    expect(m.recorder({ ...nodeOpts }).every).toBe(1);
    expect((m as any).recorder({ ...nodeOpts, every: null }).every).toBe(1);
    expect((m as any).recorder({ ...nodeOpts, every: undefined }).every).toBe(1);
    expect(m.recorder({ ...nodeOpts, every: 2 }).every).toBe(2);
    expect(m.recorder({ ...elemOpts, every: 3 }).every).toBe(3);
    expect((m as any).envelopeRecorder({ ...nodeOpts, every: null }).every).toBe(1);
    expect(m.envelopeRecorder({ ...elemOpts, every: 4294967295 }).every).toBe(4294967295);
    expect(m.recorder({ ...nodeOpts, every: 4294967295 }).every).toBe(4294967295);

    const before = JSON.parse(m.toJSON());
    const nRec = before.recorders.length;
    const nEnv = before.envelopes.length;
    const badArgs: any[] = [0, -1, 1.5, "2", true, {}, [], 4294967296, Number.MAX_SAFE_INTEGER];
    for (const every of badArgs) {
      for (const make of [
        () => (m as any).recorder({ ...nodeOpts, every }),
        () => (m as any).recorder({ ...elemOpts, every }),
        () => (m as any).envelopeRecorder({ ...nodeOpts, every }),
        () => (m as any).envelopeRecorder({ ...elemOpts, every }),
      ]) {
        const e = expectFeaError(make, "badArgs");
        expect(String(e.message)).toContain("every");
      }
    }
    for (const every of [NaN, Infinity, -Infinity]) {
      for (const make of [
        () => (m as any).recorder({ ...nodeOpts, every }),
        () => (m as any).recorder({ ...elemOpts, every }),
        () => (m as any).envelopeRecorder({ ...nodeOpts, every }),
        () => (m as any).envelopeRecorder({ ...elemOpts, every }),
      ]) {
        const e = expectFeaError(make, "nonFinite");
        expect(String(e.message)).toContain("every");
      }
    }
    // 未知键仍 badArgs（含 every 的组合）
    const eKey = expectFeaError(
      () => (m as any).recorder({ ...nodeOpts, every: 2, foo: 1 }),
      "badArgs",
    );
    expect(String(eKey.message)).toContain("foo");
    expectFeaError(
      () => (m as any).envelopeRecorder({ ...elemOpts, every: 2, bar: 1 }),
      "badArgs",
    );
    // 非对象 / 数组 / null
    expectFeaError(() => (m as any).recorder(null), "badArgs");
    expectFeaError(() => (m as any).envelopeRecorder([]), "badArgs");
    // every 校验失败不追加记录器
    const after = JSON.parse(m.toJSON());
    expect(after.recorders.length).toBe(nRec);
    expect(after.envelopes.length).toBe(nEnv);
    // 既有节点/单元互斥键语义仍生效
    expectFeaError(
      () => (m as any).recorder({ ...nodeOpts, every: 2, field: "axialForce" }),
      "badArgs",
    );
    expectFeaError(
      () => (m as any).recorder({ ...elemOpts, every: 2, dof: "ux" }),
      "badArgs",
    );
  });

  it("d.ts declares every option and Recorder/EnvelopeRecorder getters", () => {
    const here = path.dirname(new URL(import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, "$1"));
    const dts = readFileSync(path.join(here, "../../packages/fea.js/dist/index.d.ts"), "utf8");
    expect(dts).toContain('response?: "disp" | "vel" | "accel" | "reaction"; every?: number }');
    expect(dts).toContain("field: ElementField; component?: number; every?: number }");
    expect(dts.match(/readonly every: number;/g)?.length).toBe(2);
    expect(dts.match(/readonly stepsSinceRecord: number;/g)?.length).toBe(2);
    expect(dts).toMatch(/export type RecorderOptions =/);
  });
});
