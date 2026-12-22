// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-16 · recorder 文件 sink（Node 入口 `sink` 选项）：创建初文件、每次 Analysis.run 成功后刷新完整内容、
// 字符串/对象 sink、csv/text、向量多列、every、多 sink、transient、run(0)、flushSink、错误路径（非法 sink /
// 目录不存在 / run 抛错不刷新）、envelopeRecorder 不支持、快照不含 sink、浏览器入口拦截、d.ts、facade 不破坏。
import { afterAll, describe, expect, it } from "vitest";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import os from "node:os";
import path from "node:path";
import { pathToFileURL } from "node:url";
import {
  Analysis,
  ElasticBeamColumn2D,
  Linear,
  LinearSeries,
  LoadControl,
  Model,
  Newmark,
  NewtonRaphson,
  Recorder,
} from "fea.js";

const tmpRoot = mkdtempSync(path.join(os.tmpdir(), "feajs-sink-"));
afterAll(() => {
  rmSync(tmpRoot, { recursive: true, force: true });
});

let seq = 0;
function tmpFile(name = "sink") {
  seq += 1;
  return path.join(tmpRoot, `${name}-${seq}.csv`);
}
function readText(p: string) {
  return readFileSync(p, "utf8");
}
function lines(text: string) {
  const t = text.trimEnd();
  return t.length === 0 ? [] : t.split("\n");
}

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

function buildCantilever() {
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
function runLinear(m: any, steps: number) {
  return m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1 }),
    algorithm: new Linear(),
  }).run(steps);
}
function runNewton(m: any, steps: number) {
  return m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1 }),
    algorithm: newton(),
  }).run(steps);
}
function runTransient(m: any, steps: number, dt = 0.02) {
  return m.analysis("transient", {
    dt,
    integrator: new Newmark(),
    algorithm: new Linear(),
  }).run(steps);
}

// ---------------------------------------------------------------------------
// 1. 初文件 / 每次 run 刷新 / 累积 / 格式
// ---------------------------------------------------------------------------

describe("M7-16 · recorder 文件 sink：初文件与 run 后刷新", () => {
  it("writes initial file at creation (overwrites pre-existing; header only for csv/vector/text)", () => {
    const { m, n2 } = buildCantilever();
    const p1 = tmpFile("init-scalar");
    writeFileSync(p1, "OLD CONTENT\n", "utf8");
    const r1 = m.recorder({ node: n2, dof: "ux", sink: p1 });
    expect(readText(p1)).toBe(r1.toCSV());
    expect(readText(p1)).toBe("time,value\n");

    const p2 = tmpFile("init-obj");
    const r2 = m.recorder({ node: n2, dof: "ux", sink: { path: p2, format: "csv" } });
    expect(readText(p2)).toBe(r2.toCSV());
    expect(readText(p2)).toBe("time,value\n");

    const p3 = tmpFile("init-vector");
    const r3 = m.recorder({ nodes: [n2], dofs: [1, 2], sink: p3 });
    expect(readText(p3)).toBe(r3.toCSV());
    expect(readText(p3)).toBe("time,c0,c1\n");

    // format "text"：本库 Recorder 仅导出 toCSV()（无独立 toText()），初文件同为表头文本
    const p4 = tmpFile("init-text");
    const r4 = m.recorder({ node: n2, dof: "ux", sink: { path: p4, format: "text" } });
    expect(readText(p4)).toBe(r4.toCSV());
    expect(readText(p4)).toBe("time,value\n");
  });

  it("refreshes file after each successful static run with full content (overwrite, accumulates)", () => {
    const { m, n2 } = buildCantilever();
    const p = tmpFile("accum");
    const r = m.recorder({ node: n2, dof: "ux", sink: p });
    expect(r.length).toBe(0);

    runLinear(m, 1);
    expect(r.length).toBe(1);
    expect(readText(p)).toBe(r.toCSV());
    expect(lines(readText(p))).toEqual(["time,value", "1," + Array.from(r.values())[0]]);

    runLinear(m, 2);
    expect(r.length).toBe(3);
    expect(readText(p)).toBe(r.toCSV());
    expect(lines(readText(p)).length).toBe(1 + 3);

    // 逐样本覆盖写累积（非追加）：磁盘行 == times/values
    const ls = lines(readText(p));
    expect(ls[0]).toBe("time,value");
    const times = Array.from(r.times());
    const vals = Array.from(r.values());
    for (let i = 0; i < times.length; i++) {
      const cols = ls[i + 1].split(",");
      expect(cols.length).toBe(2);
      expect(Object.is(Number(cols[0]), times[i])).toBe(true);
      expect(Object.is(Number(cols[1]), vals[i])).toBe(true);
    }
    // 再多步（run(1)×2）仍 == toCSV()
    runLinear(m, 1);
    runLinear(m, 1);
    expect(r.length).toBe(5);
    expect(readText(p)).toBe(r.toCSV());
  });

  it("format text equals toCSV(); string sink equals { path, format: 'csv' }", () => {
    const { m, n2 } = buildCantilever();
    const pStr = tmpFile("str");
    const pObj = tmpFile("obj");
    const pText = tmpFile("text");
    const rStr = m.recorder({ node: n2, dof: "ux", sink: pStr });
    const rObj = m.recorder({ node: n2, dof: "ux", sink: { path: pObj, format: "csv" } });
    const rText = m.recorder({ node: n2, dof: "uy", sink: { path: pText, format: "text" } });
    runNewton(m, 3);
    expect(readText(pStr)).toBe(rStr.toCSV());
    expect(readText(pObj)).toBe(rObj.toCSV());
    expect(readText(pStr)).toBe(readText(pObj));
    expect(readText(pText)).toBe(rText.toCSV());
    expect(readText(pText).startsWith("time,value\n")).toBe(true);
    expect(lines(readText(pText)).length).toBe(4);
  });

  it("vector recorder (width>1) CSV multi-column file matches toCSV()", () => {
    const { m, n1, n2 } = buildCantilever();
    const p = tmpFile("vector");
    const r = m.recorder({ nodes: [n2, n1], dofs: [1, 2], response: "disp", sink: p });
    expect(r.width).toBe(4);
    expect(readText(p)).toBe("time,c0,c1,c2,c3\n");
    runNewton(m, 3);
    expect(readText(p)).toBe(r.toCSV());
    const ls = lines(readText(p));
    expect(ls[0]).toBe("time,c0,c1,c2,c3");
    expect(ls.length).toBe(1 + 3);
    const vt = Array.from(r.times());
    const vv = Array.from(r.values());
    for (let s = 0; s < 3; s++) {
      const cols = ls[s + 1].split(",");
      expect(cols.length).toBe(5);
      expect(Object.is(Number(cols[0]), vt[s])).toBe(true);
      for (let c = 0; c < 4; c++) {
        expect(Object.is(Number(cols[1 + c]), vv[s * 4 + c])).toBe(true);
      }
    }
  });

  it("every=2 sampled rows land in file exactly (header-only until first sample)", () => {
    const { m, n2 } = buildCantilever();
    const p = tmpFile("every2");
    const r = m.recorder({ node: n2, dof: "ux", every: 2, sink: p });
    runLinear(m, 1);
    expect(r.length).toBe(0);
    expect(readText(p)).toBe(r.toCSV());
    expect(readText(p)).toBe("time,value\n");
    runLinear(m, 1);
    expect(r.length).toBe(1);
    expect(readText(p)).toBe(r.toCSV());
    runLinear(m, 3);
    expect(r.length).toBe(2);
    expect(readText(p)).toBe(r.toCSV());
    const ls = lines(readText(p));
    expect(ls.length).toBe(1 + 2);
    expect(Number(ls[1].split(",")[0])).toBe(2);
    expect(Number(ls[2].split(",")[0])).toBe(4);
  });

  it("multiple sinks on one model (scalar, vector, text, element, every) are independent", () => {
    const { m, n2, el } = buildCantilever();
    const pScalar = tmpFile("multi-scalar");
    const pVector = tmpFile("multi-vector");
    const pText = tmpFile("multi-text");
    const pElem = tmpFile("multi-elem");
    const pEvery = tmpFile("multi-every");
    const rScalar = m.recorder({ node: n2, dof: "ux", sink: pScalar });
    const rVector = m.recorder({ nodes: [n2], dofs: [1, 2], sink: pVector });
    const rText = m.recorder({ node: n2, dof: "uy", sink: { path: pText, format: "text" } });
    const rElem = m.recorder({ element: el, field: "basicForce", component: 2, sink: pElem });
    const rEvery = m.recorder({ node: n2, dof: "ux", every: 2, sink: pEvery });
    runNewton(m, 4);
    expect(readText(pScalar)).toBe(rScalar.toCSV());
    expect(readText(pVector)).toBe(rVector.toCSV());
    expect(readText(pText)).toBe(rText.toCSV());
    expect(readText(pElem)).toBe(rElem.toCSV());
    expect(readText(pEvery)).toBe(rEvery.toCSV());
    expect(rScalar.length).toBe(4);
    expect(rVector.length).toBe(4);
    expect(rEvery.length).toBe(2);
    expect(rElem.length).toBe(4);
    // 另一模型独立：run 不影响本模型文件
    const { m: other, n2: otherN2 } = buildCantilever();
    const pOther = tmpFile("multi-other");
    const rOther = other.recorder({ node: otherN2, dof: "ux", sink: pOther });
    const snapshotScalar = readText(pScalar);
    runLinear(other, 2);
    expect(readText(pOther)).toBe(rOther.toCSV());
    expect(readText(pScalar)).toBe(snapshotScalar);
    expect(rScalar.length).toBe(4);
  });

  it("transient analysis run also refreshes sink", () => {
    const { m, n3 } = buildDynamicBeam();
    const p = tmpFile("transient");
    const r = m.recorder({ node: n3, dof: "ux", response: "disp", sink: p });
    runTransient(m, 4);
    expect(r.length).toBe(4);
    expect(readText(p)).toBe(r.toCSV());
    const ls = lines(readText(p));
    expect(ls.length).toBe(1 + 4);
    expect(Object.is(Number(ls[1].split(",")[0]), 0.02)).toBe(true);
    expect(Object.is(Number(ls[4].split(",")[0]), 0.08)).toBe(true);
  });

  it("run(0) succeeds and rewrites unchanged content", () => {
    const { m, n2 } = buildCantilever();
    const p = tmpFile("run0");
    const r = m.recorder({ node: n2, dof: "ux", sink: p });
    runLinear(m, 2);
    const before = readText(p);
    expect(before).toBe(r.toCSV());
    const res = runLinear(m, 0);
    expect(res.ok).toBe(true);
    expect(res.steps).toBe(0);
    expect(readText(p)).toBe(before);
    expect(readText(p)).toBe(r.toCSV());
  });

  it("flushSink rewrites current content; no-sink recorder flushSink is a no-op", () => {
    const { m, n2 } = buildCantilever();
    const p = tmpFile("flush");
    const r = m.recorder({ node: n2, dof: "ux", sink: p });
    runLinear(m, 2);
    expect(lines(readText(p)).length).toBe(3);
    r.clear();
    // clear() 只清历史；文件保持上次成功 run 的内容，直到 flushSink 或下一次 run
    expect(lines(readText(p)).length).toBe(3);
    expect(r.flushSink()).toBeUndefined();
    expect(readText(p)).toBe("time,value\n");
    runLinear(m, 1);
    expect(readText(p)).toBe(r.toCSV());
    expect(lines(readText(p)).length).toBe(2);
    // 无 sink recorder：flushSink 存在且为 no-op
    const plain = m.recorder({ node: n2, dof: "ux" });
    expect(typeof plain.flushSink).toBe("function");
    expect(plain.flushSink()).toBeUndefined();
  });
});

// ---------------------------------------------------------------------------
// 2. 错误路径：非法 sink / 目录不存在 / run 抛错不刷新
// ---------------------------------------------------------------------------

describe("M7-16 · recorder 文件 sink：错误与失败语义", () => {
  it("envelopeRecorder rejects sink with FeaError(badArgs) without adding an envelope", () => {
    const { m, n2 } = buildCantilever();
    const before = JSON.parse(m.toJSON()).envelopes.length;
    const p = tmpFile("env-reject");
    const e1 = expectFeaError(() => (m as any).envelopeRecorder({ node: n2, dof: "ux", sink: p }), "badArgs", "sink");
    expect(String(e1.message)).toContain("envelopeRecorder");
    const e2 = expectFeaError(
      () => (m as any).envelopeRecorder({ node: n2, dof: "ux", sink: { path: p, format: "text" } }),
      "badArgs",
      "sink",
    );
    expect(String(e2.message)).toContain("envelopeRecorder");
    expect(JSON.parse(m.toJSON()).envelopes.length).toBe(before);
    // 普通 envelopeRecorder 仍正常
    const env = m.envelopeRecorder({ node: n2, dof: "ux" });
    expect(env.every).toBe(1);
    expect(JSON.parse(m.toJSON()).envelopes.length).toBe(before + 1);
  });

  it("invalid sink values throw FeaError(badArgs) and do not create a recorder", () => {
    const { m, n2 } = buildCantilever();
    const bad: any[] = [
      "",
      () => {},
      Symbol("sink"),
      123,
      null,
      true,
      {},
      [],
      { path: "" },
      { path: 1 },
      { path: undefined },
      { path: null },
      { path: tmpFile("bad-format"), format: "json" },
      { path: tmpFile("bad-format-null"), format: null },
      { path: tmpFile("bad-format-num"), format: 1 },
      { path: tmpFile("bad-extra"), extra: 1 },
      { path: tmpFile("bad-extra2"), format: "csv", extra: 1 },
    ];
    const checkBad = (opts: any) => {
      const before = JSON.parse(m.toJSON()).recorders.length;
      const e = expectFeaError(() => (m as any).recorder(opts), "badArgs");
      expect(String(e.message)).toContain("sink");
      expect(JSON.parse(m.toJSON()).recorders.length).toBe(before);
      return e;
    };
    for (const sink of bad) checkBad({ node: n2, dof: "ux", sink });
    // envelopeRecorder 非法 sink 同样不追加
    const beforeEnv = JSON.parse(m.toJSON()).envelopes.length;
    expectFeaError(() => (m as any).envelopeRecorder({ node: n2, dof: "ux", sink: 123 }), "badArgs");
    expect(JSON.parse(m.toJSON()).envelopes.length).toBe(beforeEnv);

    // sink: undefined 视同缺省（不落盘、不报错）；{ path, format: undefined } 缺省 csv
    const rUndef = (m as any).recorder({ node: n2, dof: "ux", sink: undefined });
    expect(rUndef.length).toBe(0);
    const p = tmpFile("format-undef");
    const rObj = (m as any).recorder({ node: n2, dof: "ux", sink: { path: p, format: undefined } });
    expect(readText(p)).toBe(rObj.toCSV());
  });

  it("missing directory on creation throws the original Node error; recorder added but sink not registered", () => {
    const { m, n2 } = buildCantilever();
    const missingDir = path.join(tmpRoot, "no-such-dir");
    const p = path.join(missingDir, "x.csv");
    const before = JSON.parse(m.toJSON()).recorders.length;
    let err: any = null;
    try {
      m.recorder({ node: n2, dof: "ux", sink: p });
    } catch (e) {
      err = e;
    }
    expect(err).not.toBeNull();
    expect(err.name).not.toBe("FeaError");
    expect(err.code).toBe("ENOENT");
    // 契约：先调原 recorder 再写初文件 → recorder 已在模型上创建，但 sink 未登记（后续 run 不写、不抛）
    expect(JSON.parse(m.toJSON()).recorders.length).toBe(before + 1);
    const res = runLinear(m, 1);
    expect(res.ok).toBe(true);
    expect(() => readText(p)).toThrow();
  });

  it("write failure on refresh propagates original Node error after the run advanced", () => {
    const { m, n2 } = buildCantilever();
    const sub = path.join(tmpRoot, "refresh-dir");
    mkdirSync(sub, { recursive: true });
    const p = path.join(sub, "out.csv");
    const r = m.recorder({ node: n2, dof: "ux", sink: p });
    runLinear(m, 1);
    expect(r.length).toBe(1);
    rmSync(sub, { recursive: true, force: true });
    let err: any = null;
    try {
      runLinear(m, 1);
    } catch (e) {
      err = e;
    }
    expect(err).not.toBeNull();
    expect(err.name).not.toBe("FeaError");
    expect(err.code).toBe("ENOENT");
    // run 本身已成功（模型推进、recorder 记录），写失败发生在 run 成功返回之后的刷新
    expect(r.length).toBe(2);
    expect(JSON.parse(m.toJSON()).time).toBe(2);
  });

  it("failed run (convergence) does not refresh the sink file", () => {
    const { m, n2 } = buildCantilever();
    const p = tmpFile("run-fail");
    const r = m.recorder({ node: n2, dof: "ux", sink: p });
    runLinear(m, 1);
    const before = readText(p);
    expect(before).toBe(r.toCSV());
    const jsonBefore = m.toJSON();
    expectFeaError(
      () =>
        m
          .analysis("static", {
            integrator: new LoadControl({ stepSize: 1 }),
            algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 1 }),
          })
          .run(1),
      "convergence",
    );
    expect(r.length).toBe(1);
    expect(m.toJSON()).toBe(jsonBefore);
    expect(readText(p)).toBe(before);
    // 后续成功 run 恢复刷新
    runLinear(m, 1);
    expect(r.length).toBe(2);
    expect(readText(p)).toBe(r.toCSV());
  });
});

// ---------------------------------------------------------------------------
// 3. 快照 / facade 兼容 / 浏览器入口 / d.ts
// ---------------------------------------------------------------------------

describe("M7-16 · 快照、facade 兼容、浏览器入口与 d.ts", () => {
  it("sink is not part of toJSON()/saveBinary(); restored recorder has no sink and writes nothing", () => {
    const { m, n2 } = buildCantilever();
    const p = tmpFile("snapshot");
    const r = m.recorder({ node: n2, dof: "ux", sink: p });
    runNewton(m, 2);
    const json = m.toJSON();
    expect(json).not.toContain("sink");
    expect(json).not.toContain(path.basename(p));
    const bin = m.saveBinary();
    const binText = Array.from(bin, (b) => String.fromCharCode(b)).join("");
    expect(binText).not.toContain("sink");
    expect(binText).not.toContain(path.basename(p));
    const before = readText(p);

    const restored = Model.fromJSON(json);
    expect(restored.toJSON()).toBe(json);
    const restoredBin = Model.loadBinary(bin);
    expect(restoredBin.toJSON()).toBe(json);
    // 恢复后的模型可正常 run，但不会写原 sink 文件（新实例无 sink 登记）
    runNewton(restored, 1);
    runNewton(restoredBin, 1);
    expect(readText(p)).toBe(before);
    // 原模型仍正常刷新
    runNewton(m, 1);
    expect(readText(p)).toBe(r.toCSV());
    expect(r.length).toBe(3);
  });

  it("facade wrappers preserve instances, Analysis.run return/diagnostics and Recorder methods", () => {
    const { m, n2 } = buildCantilever();
    const p = tmpFile("facade");
    const r = m.recorder({ node: n2, dof: "ux", sink: p });
    expect(m instanceof Model).toBe(true);
    expect(r instanceof Recorder).toBe(true);
    expect(Object.getPrototypeOf(r)).toBe(Recorder.prototype);
    const a = m.analysis("static", {
      integrator: new LoadControl({ stepSize: 1 }),
      algorithm: new Linear(),
    });
    expect(a instanceof Analysis).toBe(true);
    expect(Object.getPrototypeOf(a)).toBe(Analysis.prototype);
    const res = a.run(2);
    expect(res).toMatchObject({ ok: true, steps: 2, time: 2 });
    expect(Array.isArray(res.iterations)).toBe(true);
    expect(Array.isArray(res.norms)).toBe(true);
    expect(res.iterations.length).toBe(2);
    expect(res.norms.length).toBe(2);
    expect(a.iterations()).toEqual(res.iterations);
    expect(a.testNorms()).toEqual(res.norms);
    expect(a.time).toBe(2);
    expect(typeof r.toCSV).toBe("function");
    expect(typeof r.values).toBe("function");
    expect(typeof r.times).toBe("function");
    expect(typeof r.clear).toBe("function");
    expect(typeof r.flushSink).toBe("function");
    expect(r.width).toBe(1);
    expect(r.every).toBe(1);
    expect(r.stepsSinceRecord).toBe(0);
    expect(r.length).toBe(2);
    expect(r.toCSV().startsWith("time,value\n")).toBe(true);
    expect(Array.from(r.times())).toEqual([1, 2]);
    expect(Array.from(r.values()).length).toBe(2);
    // 同一模型第二个 analysis 仍绑定并刷新
    const a2 = m.analysis("static", {
      integrator: new LoadControl({ stepSize: 1 }),
      algorithm: new Linear(),
    });
    a2.run(1);
    expect(r.length).toBe(3);
    expect(readText(p)).toBe(r.toCSV());
  });

  it("browser entry intercepts sink statically and never imports node:fs; d.ts declares sink/flushSink", async () => {
    const here = path.dirname(new URL(import.meta.url).pathname.replace(/^\/([A-Za-z]:)/, "$1"));
    const dist = path.join(here, "../../packages/fea.js/dist");
    const web = readFileSync(path.join(dist, "fea.js"), "utf8");
    const node = readFileSync(path.join(dist, "index.js"), "utf8");
    const dts = readFileSync(path.join(dist, "index.d.ts"), "utf8");

    expect(web).toContain("recorder sink is only available in the Node entry (fea.js/dist/index.js)");
    // 审查修订：动态 import 浏览器入口（不 init wasm）并实际调用拦截，校验 name/code/message
    const webMod: any = await import(pathToFileURL(path.join(dist, "fea.js")).href);
    expect(typeof webMod.Model).toBe("function");
    let werr: any = null;
    try {
      webMod.Model.prototype.recorder.call({}, { node: {}, dof: 1, sink: "x.csv" });
    } catch (e) {
      werr = e;
    }
    expect(werr).not.toBeNull();
    expect(werr.name).toBe("FeaError");
    expect(werr.code).toBe("badArgs");
    expect(String(werr.message)).toContain("recorder sink is only available in the Node entry");
    expect(web).toContain("__webRejectSink");
    expect(web).not.toContain("node:fs");
    expect(web).not.toContain("writeFileSync");
    expect(web).toContain("envelopeRecorder");

    expect(node).toContain('from "node:fs"');
    expect(node).toContain("writeFileSync");
    expect(node).toContain("flushSink");

    expect(dts).toContain('export type RecorderSink = string | { path: string; format?: "csv" | "text" };');
    expect(dts).toContain("export type RecorderOptions = RecorderOptionsBase & { sink?: RecorderSink };");
    expect(dts).toContain("flushSink?(): void;");
    expect(dts).toContain("export type EnvelopeRecorderOptions = RecorderBaseOptions;");
    expect(dts).toContain("envelopeRecorder(opts: EnvelopeRecorderOptions): EnvelopeRecorder;");
    // 既有 RecorderOptions 形态保持
    expect(dts).toContain('response?: "disp" | "vel" | "accel" | "reaction"; every?: number }');
    expect(dts).toContain("field: ElementField; component?: number; every?: number }");
    expect(dts).toMatch(/export declare class Recorder \{[\s\S]*readonly width: number;/);
  });
});
