// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-13 · 多节点/多自由度向量 recorder（`nodes × dofs`）JS API：宽度/扁平布局/通道顺序、
// 与标量逐位一致、四响应、every 组合、clear/run(0)/失败步、参数矩阵、Envelope 不支持、
// toCSV 格式、TwoNodeLink 模型、快照往返/奇偶续算/旧快照/畸形 JSON+二进制、d.ts。
import { describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import path from "node:path";
import {
  ConstantSeries,
  Elastic,
  ElasticBeamColumn2D,
  Linear,
  LinearSeries,
  LoadControl,
  Model,
  Newmark,
  NewtonRaphson,
  Truss,
  TwoNodeLink,
} from "fea.js";

function expectFeaError(fn: () => unknown, code: string, part?: string): any {
  let err: any = null;
  try {
    fn();
  } catch (e) {
    err = e;
  }
  expect(err, `expected FeaError(${code})`).not.toBeNull();
  expect(err.name).toBe("FeaError");
  expect(err.code).toBe(code);
  if (part !== undefined) expect(String(err.message)).toContain(part);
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
function runTransient(m: any, steps: number, dt = 0.02) {
  m.analysis("transient", {
    dt,
    integrator: new Newmark(),
    algorithm: new Linear(),
  }).run(steps);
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
function filterVector(vals: number[], width: number, every: number): number[] {
  const out: number[] = [];
  const n = vals.length / width;
  for (let s = 0; s < n; s++) {
    if ((s + 1) % every === 0) out.push(...vals.slice(s * width, (s + 1) * width));
  }
  return out;
}

/** 向量 recorder 每通道逐位 == 对应标量 recorder；宽度/扁平长度一致。 */
function expectVectorMatchesScalars(vrec: any, scalars: any[], label: string) {
  const w = vrec.width;
  const times = arr(vrec.times());
  const vals = arr(vrec.values());
  expect(w, `${label}: width`).toBe(scalars.length);
  expect(vrec.length, `${label}: length`).toBe(times.length);
  expect(vals.length, `${label}: values.len == times.len*width`).toBe(times.length * w);
  scalars.forEach((s: any, ci: number) => {
    expect(s.width, `${label}: scalar width`).toBe(1);
    const st = arr(s.times());
    const sv = arr(s.values());
    expect(s.length, `${label}: scalar length`).toBe(st.length);
    expectBits(vrec.times(), st, `${label}: times ch${ci}`);
    for (let k = 0; k < st.length; k++) {
      expect(
        Object.is(vals[k * w + ci], sv[k]),
        `${label}: ch${ci} sample ${k}: ${vals[k * w + ci]} vs ${sv[k]}`,
      ).toBe(true);
    }
  });
}

// ---------------------------------------------------------------------------
// 模型
// ---------------------------------------------------------------------------

function buildBeam2d() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 3);
  n1.fix("all");
  const el = m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 1000, I: 0.01 }));
  m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 0.2, fy: -0.1, mz: 0.05 });
  return { m, n1, n2, el };
}

function buildDynamicBeam() {
  const m = new Model({ ndm: 2, ndf: 3 });
  const n1 = m.addNode(1, 0, 0);
  const n2 = m.addNode(2, 0, 3);
  const n3 = m.addNode(3, 0, 6);
  n1.fix("all");
  m.addElement(new ElasticBeamColumn2D({ i: n1, j: n2, A: 1, E: 1000, I: 0.01 }));
  m.addElement(new ElasticBeamColumn2D({ i: n2, j: n3, A: 1, E: 1000, I: 0.01 }));
  n2.mass({ ux: 1, uy: 1, rz: 0.1 });
  n3.mass({ ux: 1, uy: 1, rz: 0.1 });
  m.plainPattern(new LinearSeries()).nodalLoad(n3, { fx: 0.2, fy: -0.1, mz: 0.05 });
  return { m, n1, n2, n3 };
}

// ---------------------------------------------------------------------------
// 1. 语义：width / 布局 / 四响应 / every
// ---------------------------------------------------------------------------

describe("M7-13 · 向量 recorder 语义与通道布局", () => {
  it("width = nodes×dofs, flat values, non-sorted node/dof order matches scalar channels", () => {
    const { m, n1, n2 } = buildBeam2d();
    const scalarRec = m.recorder({ node: n2, dof: "ux" });
    expect(scalarRec.width).toBe(1);
    // nodes 非排序 [n2, n1]，dofs 非排序 [2, 1]（1-based）
    const nodes = [n2, n1];
    const dofs = [2, 1];
    const scalars = [];
    for (const n of nodes) {
      for (const d of dofs) {
        const s = m.recorder({ node: n, dof: d, response: "disp" });
        expect(s.width).toBe(1);
        scalars.push(s);
      }
    }
    const v = m.recorder({ nodes, dofs, response: "disp" });
    expect(v.width).toBe(4);
    expect(v.length).toBe(0);
    expect(v.every).toBe(1);
    expect(v.stepsSinceRecord).toBe(0);
    runNewton(m, 5);
    expect(v.width).toBe(4);
    expect(v.length).toBe(5);
    expect(arr(v.times())).toEqual([1, 2, 3, 4, 5]);
    expect(v.values().length).toBe(20);
    expectVectorMatchesScalars(v, scalars, "nodes=[n2,n1] dofs=[2,1]");
    // 通道 0 = n2 dof2 (uy)，通道 1 = n2 dof1 (ux)，通道 2/3 = 固定端 n1 = 0
    const vals = arr(v.values());
    expect(Object.is(vals[0], arr(scalars[0].values())[0])).toBe(true);
    expect(Math.abs(vals[0])).toBeGreaterThan(0);
    expect(vals[2]).toBe(0);
    expect(vals[3]).toBe(0);
    // 标量 width=1 / values.len == times.len 保持不变
    expect(arr(scalarRec.times()).length).toBe(5);
    expect(arr(scalarRec.values()).length).toBe(5);
    // 快照规格形态：kind nodeSet / 0-based dofs / 原始顺序 / values 扁平
    const snap = JSON.parse(m.toJSON());
    expect(snap.recorders[5].spec).toEqual({
      kind: "nodeSet",
      nodes: [2, 1],
      dofs: [1, 0],
      response: "disp",
    });
    expect(snap.recorders[5].values.length).toBe(20);
    expect(snap.recorders[5].times.length).toBe(5);
  });

  it("duplicate nodes and dofs allowed and repeat channels; default response is disp", () => {
    const { m, n2 } = buildBeam2d();
    const v = m.recorder({ nodes: [n2, n2], dofs: [2, 2] });
    const s = m.recorder({ node: n2, dof: "uy" });
    expect(v.width).toBe(4);
    runNewton(m, 4);
    const vals = arr(v.values());
    const sv = arr(s.values());
    for (let k = 0; k < 4; k++) {
      for (let c = 0; c < 4; c++) {
        expect(Object.is(vals[k * 4 + c], sv[k]), `sample ${k} ch ${c}`).toBe(true);
      }
    }
    // dof 名称字符串与 1-based 数字等价
    const { m: m2, n2: n2b } = buildBeam2d();
    const vn = m2.recorder({ nodes: [n2b], dofs: ["ux", "uy"] });
    const vd = m2.recorder({ nodes: [n2b], dofs: [1, 2] });
    runNewton(m2, 3);
    expect(vn.width).toBe(2);
    expectBits(vn.values(), arr(vd.values()), "dof names vs 1-based");
  });

  it("four responses in transient match scalar per channel (disp/vel/accel/reaction)", () => {
    const { m, n2, n3 } = buildDynamicBeam();
    const responses = ["disp", "vel", "accel", "reaction"] as const;
    const refs: Array<{ v: any; scalars: any[] }> = [];
    for (const response of responses) {
      const scalars = [];
      for (const n of [n3, n2]) {
        for (const d of [2, 1]) {
          scalars.push(m.recorder({ node: n, dof: d, response }));
        }
      }
      const v = m.recorder({ nodes: [n3, n2], dofs: [2, 1], response });
      refs.push({ v, scalars });
    }
    runTransient(m, 8);
    refs.forEach(({ v, scalars }, i) => {
      expect(v.width).toBe(4);
      expect(arr(v.times()).length).toBe(8);
      expect(v.values().length).toBe(32);
      expectVectorMatchesScalars(v, scalars, `response ${responses[i]}`);
    });
    // vel/accel/reaction 序列非零（避免响应分派被 disp 掩盖）
    expect(arr(refs[1].v.values()).some((x) => x !== 0)).toBe(true);
    expect(arr(refs[2].v.values()).some((x) => x !== 0)).toBe(true);
    expect(arr(refs[3].v.values()).some((x) => x !== 0)).toBe(true);
    expect(Object.is(arr(refs[0].v.values())[0], arr(refs[1].v.values())[0])).toBe(false);
  });

  it("static reaction vector matches scalar channels", () => {
    const { m, n1, n2 } = buildBeam2d();
    const scalars = [];
    for (const n of [n2, n1]) {
      for (const d of [1, 2, 3]) {
        scalars.push(m.recorder({ node: n, dof: d, response: "reaction" }));
      }
    }
    const v = m.recorder({ nodes: [n2, n1], dofs: [1, 2, 3], response: "reaction" });
    expect(v.width).toBe(6);
    runNewton(m, 3);
    expect(v.values().length).toBe(18);
    expectVectorMatchesScalars(v, scalars, "static reaction");
    // 固定端 n1 reaction 非零（通道 3..5）
    expect(Math.abs(arr(v.values())[3])).toBeGreaterThan(0);
  });

  it("every combinations: vector filtered bitwise == every=1; scalar every=k per channel", () => {
    const { m, n1, n2 } = buildBeam2d();
    const nodes = [n2, n1];
    const dofs = [2, 1];
    const full = m.recorder({ nodes, dofs });
    const v2 = m.recorder({ nodes, dofs, every: 2 });
    const v3 = m.recorder({ nodes, dofs, every: 3 });
    const v20 = m.recorder({ nodes, dofs, every: 20 });
    const scalarEvery2 = [];
    for (const n of nodes) {
      for (const d of dofs) scalarEvery2.push(m.recorder({ node: n, dof: d, every: 2 }));
    }
    runNewton(m, 10);
    const ft = arr(full.times());
    const fv = arr(full.values());
    expect(ft.length).toBe(10);
    expect(fv.length).toBe(40);
    for (const [rec, k] of [
      [v2, 2],
      [v3, 3],
      [v20, 20],
    ] as const) {
      expect(rec.width).toBe(4);
      expect(rec.every).toBe(k);
      expect(rec.stepsSinceRecord).toBe(k === 20 ? 10 : 10 % k);
      expectBits(rec.times(), filtered(ft, k), `vector every=${k} times`);
      expectBits(rec.values(), filterVector(fv, 4, k), `vector every=${k} values`);
      expect(rec.values().length).toBe(rec.times().length * 4);
      expect(rec.length).toBe(arr(rec.times()).length);
    }
    expect(arr(v20.times())).toEqual([]);
    expect(arr(v20.values())).toEqual([]);
    expectVectorMatchesScalars(v2, scalarEvery2, "every=2 vector vs scalar every=2");

    // transient every=2/3（动态模型）
    const { m: tm, n2: tn2, n3: tn3 } = buildDynamicBeam();
    const tfull = tm.recorder({ nodes: [tn3, tn2], dofs: [2, 1] });
    const t2 = tm.recorder({ nodes: [tn3, tn2], dofs: [2, 1], every: 2 });
    const t3 = tm.recorder({ nodes: [tn3, tn2], dofs: [2, 1], every: 3 });
    runTransient(tm, 9);
    const tft = arr(tfull.times());
    const tfv = arr(tfull.values());
    expectBits(t2.times(), filtered(tft, 2), "transient every=2 times");
    expectBits(t2.values(), filterVector(tfv, 4, 2), "transient every=2 values");
    expectBits(t3.times(), filtered(tft, 3), "transient every=3 times");
    expectBits(t3.values(), filterVector(tfv, 4, 3), "transient every=3 values");
    const t2t = arr(t2.times());
    expect(t2t.length).toBe(4);
    expect(t2t[0]).toBe(0.04);
    expect(t2t[3]).toBe(0.16);
  });

  it("run(1)×N == run(n); run(0) noop; failed step no advance; clear resets and keeps width/every", () => {
    const build = () => {
      const { m, n1, n2 } = buildBeam2d();
      m.recorder({ nodes: [n2, n1], dofs: [2, 1], every: 2 });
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
    expect(p.recorders[0].values.length).toBe(12);
    expect(p.recorders[0].stepsSinceRecord).toBe(1);

    // run(0) 不推进相位、不改变 JSON
    const { m, n1, n2 } = buildBeam2d();
    const r = m.recorder({ nodes: [n2, n1], dofs: [2, 1], every: 2 });
    const ref = m.recorder({ nodes: [n2, n1], dofs: [2, 1] });
    runLinear(m, 1);
    expect(r.stepsSinceRecord).toBe(1);
    const before = m.toJSON();
    runLinear(m, 0);
    expect(m.toJSON()).toBe(before);
    expect(r.stepsSinceRecord).toBe(1);
    expect(r.length).toBe(0);

    // 失败步不推进/不记录
    const err = expectFeaError(
      () => runStatic(m, 1, new NewtonRaphson({ tol: 1e-12, maxIter: 1 })),
      "convergence",
    );
    expect(String(err.message).length).toBeGreaterThan(0);
    expect(m.toJSON()).toBe(before);
    expect(r.stepsSinceRecord).toBe(1);
    runLinear(m, 1);
    expect(arr(r.times())).toEqual([2]);
    expect(r.values().length).toBe(4);
    expectBits(r.values(), arr(ref.values()).slice(4, 8), "step2 vector == ref step2");

    // clear：清空历史并归零相位，保留 width / every
    const c = buildBeam2d();
    const cr = c.m.recorder({ nodes: [c.n2, c.n1], dofs: [2, 1], every: 3 });
    runNewton(c.m, 4);
    expect(arr(cr.times())).toEqual([3]);
    expect(cr.stepsSinceRecord).toBe(1);
    cr.clear();
    expect(cr.width).toBe(4);
    expect(cr.every).toBe(3);
    expect(cr.length).toBe(0);
    expect(arr(cr.values())).toEqual([]);
    expect(cr.stepsSinceRecord).toBe(0);
    runNewton(c.m, 3);
    expect(arr(cr.times())).toEqual([7]);
    expect(cr.values().length).toBe(4);
    expect(cr.width).toBe(4);
  });

  it("vector recorder works on TwoNodeLink model and matches scalar channels", () => {
    const m = new Model({ ndm: 2, ndf: 3 });
    const n1 = m.addNode(1, 0, 0);
    const n2 = m.addNode(2, 0, 0);
    n1.fix("all");
    m.addElement(
      new TwoNodeLink({
        i: n1,
        j: n2,
        materials: [new Elastic({ E: 1000 }), new Elastic({ E: 500 }), new Elastic({ E: 300 })],
        orientation: [0.6, 0.8],
      }),
    );
    m.plainPattern(new LinearSeries()).nodalLoad(n2, { fx: 1.2, fy: -0.6, mz: 0.3 });
    const scalars = [];
    for (const d of [1, 2, 3]) scalars.push(m.recorder({ node: n2, dof: d }));
    const v = m.recorder({ nodes: [n2], dofs: [1, 2, 3] });
    runNewton(m, 3);
    expect(v.width).toBe(3);
    expectVectorMatchesScalars(v, scalars, "TwoNodeLink");
  });
});

// ---------------------------------------------------------------------------
// 2. JS 参数矩阵 / Envelope 不支持 / toCSV
// ---------------------------------------------------------------------------

describe("M7-13 · JS 参数校验、Envelope 不支持、toCSV", () => {
  it("nodes/dofs option matrix: valid forms and badArgs/nonFinite errors without state change", () => {
    const { m, n1, n2, el } = buildBeam2d();
    const before = JSON.parse(m.toJSON());

    // 合法形态
    expect(m.recorder({ nodes: [n2], dofs: [1] }).width).toBe(1);
    expect(m.recorder({ nodes: [n2, n1], dofs: [1, 2, 3] }).width).toBe(6);
    expect(m.recorder({ nodes: [n2], dofs: ["ux", "uy"], response: "disp" }).width).toBe(2);
    for (const response of ["disp", "vel", "accel", "reaction"] as const) {
      expect(m.recorder({ nodes: [n2], dofs: [1], response }).width).toBe(1);
    }
    // null/undefined 可选字段视同缺省；null 混用键视同未给
    expect((m as any).recorder({ nodes: [n2], dofs: [1], response: null }).width).toBe(1);
    expect((m as any).recorder({ nodes: [n2], dofs: [1], every: null }).every).toBe(1);
    expect((m as any).recorder({ nodes: [n2], dofs: [1], every: undefined }).every).toBe(1);
    expect((m as any).recorder({ nodes: [n2], dofs: [1], dof: null, node: undefined }).width).toBe(1);
    // 重复节点/dof 允许；上界 every 接受
    expect(m.recorder({ nodes: [n2, n2], dofs: [1, 1] }).width).toBe(4);
    expect(m.recorder({ nodes: [n2], dofs: [1], every: 4294967295 }).every).toBe(4294967295);
    const afterValid = JSON.parse(m.toJSON());
    expect(afterValid.recorders.length).toBe(before.recorders.length + 13);

    // 失败不追加记录器
    const checkBad = (fn: () => unknown, code = "badArgs", part?: string) => {
      const beforeCount = JSON.parse(m.toJSON()).recorders.length;
      const e = expectFeaError(fn, code, part);
      expect(JSON.parse(m.toJSON()).recorders.length).toBe(beforeCount);
      return e;
    };

    // 缺 nodes / 缺 dofs / dofs 单独出现
    checkBad(() => (m as any).recorder({ nodes: [n2] }), "badArgs", "dofs");
    checkBad(() => (m as any).recorder({ nodes: [n2], dofs: null }), "badArgs", "dofs");
    checkBad(() => (m as any).recorder({ dofs: [1] }), "badArgs", "nodes");
    checkBad(() => (m as any).recorder({ nodes: null, dofs: [1] }), "badArgs", "nodes");
    // 空数组
    checkBad(() => m.recorder({ nodes: [], dofs: [1] }), "badArgs", "nodes");
    checkBad(() => m.recorder({ nodes: [n2], dofs: [] }), "badArgs", "dofs");
    // 非数组
    checkBad(() => (m as any).recorder({ nodes: n2, dofs: [1] }), "badArgs", "nodes");
    checkBad(() => (m as any).recorder({ nodes: "x", dofs: [1] }), "badArgs", "nodes");
    checkBad(() => (m as any).recorder({ nodes: [n2], dofs: 1 }), "badArgs", "dofs");
    checkBad(() => (m as any).recorder({ nodes: [n2], dofs: "ux" }), "badArgs", "dofs");
    // 非 Node 句柄元素
    for (const badNode of ["x", null, {}, 3, el, true]) {
      checkBad(() => (m as any).recorder({ nodes: [n2, badNode], dofs: [1] }), "badArgs", "nodes[1]");
    }
    // 非法 dofs：0/负/小数/越界/字符串/布尔/对象/null → badArgs
    for (const badDof of [0, -1, 1.5, "bogus", null, true, {}, [1]]) {
      checkBad(() => (m as any).recorder({ nodes: [n2], dofs: [badDof] }), "badArgs", "dof");
    }
    checkBad(() => (m as any).recorder({ nodes: [n2], dofs: [1, 4] }), "badArgs", "out of range");
    // NaN / ±Infinity → nonFinite
    for (const nf of [NaN, Infinity, -Infinity]) {
      checkBad(() => (m as any).recorder({ nodes: [n2], dofs: [1, nf] }), "nonFinite", "dof");
    }
    // 与 node/dof/element/field/component 混用 → badArgs
    const mixed: any[] = [
      { nodes: [n2], dofs: [1], node: n1 },
      { nodes: [n2], dofs: [1], dof: 1 },
      { nodes: [n2], dofs: [1], element: el },
      { nodes: [n2], dofs: [1], field: "axialForce" },
      { nodes: [n2], dofs: [1], component: 0 },
      { node: n2, dof: 1, nodes: [n2], dofs: [1] },
      { element: el, field: "axialForce", nodes: [n2], dofs: [1] },
      { node: n2, dof: 1, dofs: [1] },
      { element: el, field: "axialForce", dofs: [1] },
    ];
    for (const opts of mixed) {
      checkBad(() => (m as any).recorder(opts), "badArgs");
    }
    // 未知键 / 非法 response
    checkBad(() => (m as any).recorder({ nodes: [n2], dofs: [1], foo: 1 }), "badArgs", "foo");
    checkBad(() => (m as any).recorder({ nodes: [n2], dofs: [1], response: "bogus" }), "badArgs", "response");
    // 非对象 / 数组 / null
    checkBad(() => (m as any).recorder(null));
    checkBad(() => (m as any).recorder([]));
    // every 契约同标量
    for (const every of [0, -1, 1.5, "2", true, {}, [], 4294967296]) {
      checkBad(() => (m as any).recorder({ nodes: [n2], dofs: [1], every }), "badArgs", "every");
    }
    for (const every of [NaN, Infinity, -Infinity]) {
      checkBad(() => (m as any).recorder({ nodes: [n2], dofs: [1], every }), "nonFinite", "every");
    }
    // 既有标量入口仍拒绝 nodes/dofs 混用
    checkBad(() => (m as any).recorder({ node: n2, dof: 1, nodes: [n2] }), "badArgs");
    checkBad(() => (m as any).recorder({ element: el, field: "axialForce", dofs: [1] }), "badArgs");
  });

  it("envelopeRecorder rejects vector nodeSet forms with badArgs", () => {
    const { m, n1, n2 } = buildBeam2d();
    const before = JSON.parse(m.toJSON()).envelopes.length;
    for (const opts of [
      { nodes: [n2], dofs: [1] },
      { nodes: [n2, n1], dofs: [1, 2], response: "vel" },
      { nodes: [n2], dofs: [1], every: 2 },
    ]) {
      const e = expectFeaError(() => (m as any).envelopeRecorder(opts), "badArgs");
      expect(String(e.message)).toContain("envelopeRecorder");
      expect(String(e.message)).toContain("nodeSet");
    }
    // 畸形向量选项在解析阶段即 badArgs（空数组 / 越界 / 非句柄）
    expectFeaError(() => (m as any).envelopeRecorder({ nodes: [], dofs: [1] }), "badArgs");
    expectFeaError(() => (m as any).envelopeRecorder({ nodes: [n2], dofs: [4] }), "badArgs");
    expectFeaError(() => (m as any).envelopeRecorder({ nodes: ["x"], dofs: [1] }), "badArgs");
    expect(JSON.parse(m.toJSON()).envelopes.length).toBe(before);
    // 标量包络仍正常
    const e = m.envelopeRecorder({ node: n2, dof: "ux" });
    expect(e.every).toBe(1);
  });

  it("toCSV format: scalar unchanged; vector width>1 header c0..c{w-1} with flat columns", () => {
    // 标量：time,value 逐字节不变
    const { m, n1, n2 } = buildBeam2d();
    const rs = m.recorder({ node: n2, dof: "ux" });
    const v = m.recorder({ nodes: [n2, n1], dofs: [1, 2] });
    runNewton(m, 3);
    const csvS = rs.toCSV();
    const linesS = csvS.trimEnd().split("\n");
    expect(linesS[0]).toBe("time,value");
    expect(linesS.length).toBe(1 + 3);
    expect(Number(linesS[1].split(",")[0])).toBe(1);
    expect(Object.is(Number(linesS[1].split(",")[1]), arr(rs.values())[0])).toBe(true);

    const csv = v.toCSV();
    const lines = csv.trimEnd().split("\n");
    expect(lines[0]).toBe("time,c0,c1,c2,c3");
    expect(lines.length).toBe(1 + 3);
    const vt = arr(v.times());
    const vv = arr(v.values());
    for (let s = 0; s < 3; s++) {
      const cols = lines[s + 1].split(",");
      expect(cols.length).toBe(5);
      expect(Number(cols[0])).toBe(vt[s]);
      for (let c = 0; c < 4; c++) {
        expect(Object.is(Number(cols[1 + c]), vv[s * 4 + c]), `csv s${s} c${c}`).toBe(true);
      }
    }
    // 空记录器（未跑）：仅表头
    const empty = buildBeam2d();
    const ev = empty.m.recorder({ nodes: [empty.n2], dofs: [1, 2] });
    expect(ev.toCSV()).toBe("time,c0,c1\n");
    // clear 后同样只有表头
    v.clear();
    expect(v.toCSV()).toBe("time,c0,c1,c2,c3\n");
    expect(empty.m.recorder({ node: empty.n2, dof: "ux" }).toCSV()).toBe("time,value\n");
  });
});

// ---------------------------------------------------------------------------
// 3. 快照：往返 / 续算相位 / 旧快照 / 畸形 JSON + 二进制
// ---------------------------------------------------------------------------

function buildVectorSnapshotModel() {
  const { m, n1, n2 } = buildBeam2d();
  m.recorder({ nodes: [n2, n1], dofs: [2, 1], response: "disp", every: 2 });
  m.recorder({ nodes: [n2, n2], dofs: [2, 1], response: "disp" });
  m.recorder({ nodes: [n2, n1], dofs: [1, 2, 3], response: "reaction", every: 3 });
  m.recorder({ node: n2, dof: "ux", every: 2 });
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

describe("M7-13 · 快照（nodeSet 规格 / 扁平 values / 续算 / 畸形）", () => {
  it("static snapshot roundtrip and resume preserve every=2 phase at odd/even cuts (JSON + binary)", () => {
    const total = 6;
    const cont = buildVectorSnapshotModel();
    runNewton(cont, total);
    const contJson = cont.toJSON();
    const contBin = cont.saveBinary();
    const cp = JSON.parse(contJson);
    expect(cp.recorders[0].spec).toEqual({
      kind: "nodeSet",
      nodes: [2, 1],
      dofs: [1, 0],
      response: "disp",
    });
    expect(cp.recorders[0].every).toBe(2);
    expect(cp.recorders[0].stepsSinceRecord).toBe(0);
    expect(cp.recorders[0].times).toEqual([2, 4, 6]);
    expect(cp.recorders[0].values.length).toBe(12);
    expect(cp.recorders[1].spec.nodes).toEqual([2, 2]);
    expect(cp.recorders[1].values.length).toBe(24);
    expect(cp.recorders[2].values.length).toBe(12); // width 6 × 2 samples
    expect(cp.recorders[3].spec.kind).toBe("node");
    expect(cp.recorders[3].values.length).toBe(3);

    for (let cut = 1; cut < total; cut++) {
      const mid = buildVectorSnapshotModel();
      runNewton(mid, cut);
      const json = mid.toJSON();
      const bin = mid.saveBinary();
      const p = JSON.parse(json);
      [2, 1, 3, 2].forEach((every, i) => {
        expect(p.recorders[i].every).toBe(every);
        expect(p.recorders[i].stepsSinceRecord).toBe(cut % every);
        const width = [4, 4, 6, 1][i];
        expect(p.recorders[i].values.length).toBe(p.recorders[i].times.length * width);
      });
      expect(p.envelopes[0].every).toBe(3);
      expect(p.envelopes[0].stepsSinceRecord).toBe(cut % 3);

      const rj = Model.fromJSON(json);
      const rb = Model.loadBinary(bin);
      expect(rj.toJSON()).toBe(json);
      expect(rb.toJSON()).toBe(json);
      expect(arr(rb.saveBinary())).toEqual(arr(bin));
      // 恢复后继续读 width / 历史：通过快照规格读取 + 续跑一致
      runNewton(rj, total - cut);
      runNewton(rb, total - cut);
      expect(rj.toJSON()).toBe(contJson);
      expect(rb.toJSON()).toBe(contJson);
      expect(arr(rj.saveBinary())).toEqual(arr(contBin));
      expect(arr(rb.saveBinary())).toEqual(arr(contBin));
      const out = JSON.parse(rj.toJSON());
      expect(out.recorders).toEqual(cp.recorders);
      expect(out.envelopes).toEqual(cp.envelopes);
    }
  });

  it("transient snapshot resume with every=2 matches continuous bitwise (JSON + binary)", () => {
    const total = 8;
    const build = () => {
      const { m, n2, n3 } = buildDynamicBeam();
      m.recorder({ nodes: [n3, n2], dofs: [2, 1], response: "disp", every: 2 });
      m.recorder({ nodes: [n3, n2], dofs: [2, 1], response: "accel", every: 2 });
      return m;
    };
    const cont = build();
    runTransient(cont, total);
    const contJson = cont.toJSON();
    const contBin = cont.saveBinary();
    const cp = JSON.parse(contJson);
    expect(cp.recorders[0].spec.kind).toBe("nodeSet");
    expect(cp.recorders[0].times.length).toBe(4);
    expect(cp.recorders[0].times[0]).toBe(0.04);
    expect(cp.recorders[0].times[3]).toBe(0.16);
    expect(cp.recorders[0].values.length).toBe(16);
    expect(cp.recorders[1].values.length).toBe(16);

    for (let cut = 1; cut < total; cut++) {
      const mid = build();
      runTransient(mid, cut);
      const json = mid.toJSON();
      const bin = mid.saveBinary();
      const p = JSON.parse(json);
      expect(p.recorders[0].stepsSinceRecord).toBe(cut % 2);
      expect(p.recorders[1].stepsSinceRecord).toBe(cut % 2);
      const rj = Model.fromJSON(json);
      const rb = Model.loadBinary(bin);
      expect(rj.toJSON()).toBe(json);
      expect(arr(rb.saveBinary())).toEqual(arr(bin));
      runTransient(rj, total - cut);
      runTransient(rb, total - cut);
      expect(rj.toJSON()).toBe(contJson);
      expect(rb.toJSON()).toBe(contJson);
      expect(arr(rb.saveBinary())).toEqual(arr(contBin));
    }
  });

  it("old scalar snapshots without nodeSet or timing fields load and re-emit canonical JSON", () => {
    const { m, n2 } = buildBeam2d();
    m.recorder({ node: n2, dof: "ux" });
    m.recorder({ node: n2, dof: "uy" });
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
    expect(oldText).not.toContain("nodeSet");
    const r = Model.fromJSON(oldText);
    expect(r.toJSON()).toBe(json);
    const p = JSON.parse(r.toJSON());
    expect(p.recorders[0].every).toBe(1);
    expect(p.recorders[0].stepsSinceRecord).toBe(0);
    expect(p.envelopes[0].every).toBe(1);
    expect(p.envelopes[0].stepsSinceRecord).toBe(0);
    // 二进制往返一致
    const rb = Model.loadBinary(r.saveBinary());
    expect(rb.toJSON()).toBe(json);
  });

  it("malformed nodeSet JSON rejected as FeaError(badArgs)", () => {
    const { m, n1, n2 } = buildBeam2d();
    m.recorder({ nodes: [n2, n1], dofs: [2, 1], every: 2 });
    m.recorder({ node: n2, dof: "ux" });
    m.envelopeRecorder({ node: n2, dof: "ux" });
    runNewton(m, 2); // recorder[0]: 1 sample × width 4 = 4 values；every=2，相位 0
    const base = m.toJSON();
    const reject = (mutate: (v: any) => void, needles: string[]) => {
      const v = JSON.parse(base);
      mutate(v);
      const e = expectFeaError(() => Model.fromJSON(JSON.stringify(v)), "badArgs");
      for (const n of needles) expect(String(e.message)).toContain(n);
    };
    reject((v) => delete v.recorders[0].spec.nodes, ["recorders[0].spec", "nodes"]);
    reject((v) => (v.recorders[0].spec.nodes = []), ["recorders[0].spec", "nodes"]);
    reject((v) => delete v.recorders[0].spec.dofs, ["recorders[0].spec", "dofs"]);
    reject((v) => (v.recorders[0].spec.dofs = []), ["recorders[0].spec", "dofs"]);
    reject((v) => delete v.recorders[0].spec.response, ["recorders[0].spec", "response"]);
    for (const bad of [1.5, "2", null, true]) {
      reject((v) => (v.recorders[0].spec.nodes = [2, bad]), ["recorders[0].spec", "nodes"]);
    }
    reject((v) => (v.recorders[0].spec.nodes = [2, 99]), ["recorders[0].spec", "node 99 not found"]);
    reject((v) => (v.recorders[0].spec.dofs = [1, 3]), ["recorders[0].spec", "out of range"]);
    for (const bad of [-1, 0.5, "0", null, true]) {
      reject((v) => (v.recorders[0].spec.dofs = [1, bad]), ["recorders[0].spec", "dofs"]);
    }
    reject((v) => (v.recorders[0].spec.response = "bogus"), ["recorders[0].spec", "unknown response"]);
    reject((v) => (v.recorders[0].spec.extraSpec = 1), ["recorders[0].spec", "extraSpec"]);
    reject((v) => (v.recorders[0].extraRec = 1), ["recorders[0]", "extraRec"]);
    reject((v) => (v.recorders[0].spec.kind = "node"), ["recorders[0].spec", "unknown field"]);
    // values 长度必须 == times.len()*width（width=4，1 样本 → 4）
    reject((v) => v.recorders[0].values.pop(), ["recorders[0]", "width 4", "expected 4"]);
    reject((v) => v.recorders[0].values.push(1), ["recorders[0]", "width 4", "expected 4"]);
    reject((v) => v.recorders[0].times.push(3), ["recorders[0]", "expected 8"]);
    // 标量宽度校验保持旧消息
    reject((v) => v.recorders[1].values.pop(), ["recorders[1]", "must be equal"]);
    // envelope 的 spec 不得为 nodeSet
    reject((v) => (v.envelopes[0].spec = JSON.parse(JSON.stringify(v.recorders[0].spec))), [
      "envelopes[0]",
      "envelopeRecorder",
      "nodeSet",
    ]);
    // 合法边界：重复节点/dof 恢复成功且稳定往返
    const dup = JSON.parse(base);
    dup.recorders[0].spec.nodes = [2, 2];
    dup.recorders[0].spec.dofs = [1, 1];
    const r = Model.fromJSON(JSON.stringify(dup));
    const out = r.toJSON();
    expect(Model.fromJSON(out).toJSON()).toBe(out);
    expect(JSON.parse(out).recorders[0].spec.nodes).toEqual([2, 2]);
  });

  it("malformed nodeSet binary patches rejected as FeaError(badArgs)", () => {
    const { m, n1, n2 } = buildBeam2d();
    m.recorder({ nodes: [n2, n1], dofs: [2, 1], every: 2 });
    runNewton(m, 2); // 1 sample，相位 0
    const bin = m.saveBinary();
    const payloadNeedle = '"kind":"nodeSet","nodes":[2,1],"dofs":[1,0]';
    expect(findAscii(bin, payloadNeedle)).toBeGreaterThanOrEqual(0);

    // nodes [2,1] → [2,9]（节点不存在 → badArgs 包装）
    const b1 = bin.slice();
    replaceAscii(b1, '"kind":"nodeSet","nodes":[2,1],"dofs":[1,0]', '"kind":"nodeSet","nodes":[2,9],"dofs":[1,0]');
    const e1 = expectFeaError(() => Model.loadBinary(b1), "badArgs");
    expect(String(e1.message)).toContain("node 9 not found");

    // dofs [1,0] → [1,9]（越界 → badArgs）
    const b2 = bin.slice();
    replaceAscii(b2, '"kind":"nodeSet","nodes":[2,1],"dofs":[1,0]', '"kind":"nodeSet","nodes":[2,1],"dofs":[1,9]');
    const e2 = expectFeaError(() => Model.loadBinary(b2), "badArgs");
    expect(String(e2.message)).toContain("out of range");

    // 响应标签替换为同长度非法串（"disp" → "xxxx"）
    const b3 = bin.slice();
    replaceAscii(b3, '"response":"disp"}', '"response":"xxxx"}');
    const e3 = expectFeaError(() => Model.loadBinary(b3), "badArgs");
    expect(String(e3.message)).toContain("unknown response");

    // 原快照仍可加载
    expect(Model.loadBinary(bin).toJSON()).toBe(m.toJSON());
  });
});

// ---------------------------------------------------------------------------
// 4. d.ts
// ---------------------------------------------------------------------------

describe("M7-13 · d.ts", () => {
  it("declares nodes/dofs RecorderOptions variant and Recorder.width", () => {
    const here = path.dirname(new URL(import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, "$1"));
    const dts = readFileSync(path.join(here, "../../packages/fea.js/dist/index.d.ts"), "utf8");
    expect(dts).toContain(
      '| { nodes: Node[]; dofs: Array<string | number>; response?: "disp" | "vel" | "accel" | "reaction"; every?: number }',
    );
    expect(dts).toMatch(/export declare class Recorder \{[\s\S]*readonly width: number;/);
    expect(dts).toContain("readonly length: number;");
  });
});
