// SPDX-License-Identifier: MIT OR Apache-2.0
// M7-16 · recorder 文件 sink（Node 入口 `sink` 选项：CSV/text 落盘；创建时初文件；每次 Analysis.run 成功后刷新）。
//
//   node examples/recorder_file_sink.js
//
// 1) 2D 悬臂梁（ElasticBeamColumn2D）5 步：scalar / vector / text / every=2 / 元素字段 recorder 的 sink
//    创建时初文件（仅表头）→ 每次 run 后文件 == rec.toCSV()（覆盖写完整内容、随样本累积；多列/采样/every 原样）。
// 2) transient（Newmark 4 步）刷新、run(0) 不破坏文件、flushSink 手动重写（无 sink → no-op）。
// 3) 错误路径：非法 sink（类型/未知键/format/空 path）→ FeaError badArgs 且不创建 recorder；
//    envelopeRecorder + sink → badArgs；目录不存在 → 原始 Node 错误（ENOENT）；run 抛错不刷新；
//    刷新写失败 → 原始 Node 错误（run 本身已推进）。
// 4) 快照：toJSON()/saveBinary() 不含 sink；fromJSON/loadBinary 恢复的模型不写原 sink 文件。
// 5) 浏览器入口拦截（静态检查 dist/fea.js 含拦截消息且不 import node:fs）+ d.ts 声明。
// 所有文件写在 os.tmpdir() 的临时目录，结束清理；不写仓库内文件。
import {
  Model,
  ElasticBeamColumn2D,
  Linear,
  LinearSeries,
  LoadControl,
  Newmark,
  NewtonRaphson,
} from "fea.js";
import { mkdirSync, mkdtempSync, readFileSync, rmSync, writeFileSync } from "node:fs";
import os from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";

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
function expectCode(fn, code) {
  try {
    fn();
  } catch (e) {
    return e && e.name === "FeaError" && e.code === code ? e : null;
  }
  return null;
}
function expectNodeError(fn) {
  try {
    fn();
  } catch (e) {
    return e && e.name !== "FeaError" ? e : null;
  }
  return null;
}
function readText(p) {
  return readFileSync(p, "utf8");
}
function lines(text) {
  const t = text.trimEnd();
  return t.length === 0 ? [] : t.split("\n");
}
function newton() {
  return new NewtonRaphson({ tol: 1e-10, maxIter: 30 });
}
function runLinear(m, steps) {
  return m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1 }),
    algorithm: new Linear(),
  }).run(steps);
}
function runNewton(m, steps) {
  return m.analysis("static", {
    integrator: new LoadControl({ stepSize: 1 }),
    algorithm: newton(),
  }).run(steps);
}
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

const tmpDir = mkdtempSync(path.join(os.tmpdir(), "feajs-sink-example-"));
let seq = 0;
const tmpFile = (name) => {
  seq += 1;
  return path.join(tmpDir, `${name}-${seq}.csv`);
};

try {
  // ==========================================================================
  // 1) 初文件 / 每 run 刷新 / 多格式 / 向量 / every / 多 sink
  // ==========================================================================
  console.log("\n=== 1) 初文件与每次 run 刷新（scalar/vector/text/every/元素字段）===");
  {
    const { m, n2, el } = buildCantilever();
    const pScalar = tmpFile("scalar");
    writeFileSync(pScalar, "OLD\n", "utf8");
    const rScalar = m.recorder({ node: n2, dof: "ux", sink: pScalar });
    const pVector = tmpFile("vector");
    const rVector = m.recorder({ nodes: [n2], dofs: [1, 2], sink: pVector });
    const pText = tmpFile("text");
    const rText = m.recorder({ node: n2, dof: "uy", sink: { path: pText, format: "text" } });
    const pEvery = tmpFile("every");
    const rEvery = m.recorder({ node: n2, dof: "ux", every: 2, sink: pEvery });
    const pElem = tmpFile("elem");
    const rElem = m.recorder({ element: el, field: "basicForce", component: 2, sink: pElem });

    check("initial scalar file overwrites pre-existing → time,value header", readText(pScalar) === "time,value\n");
    check("initial scalar file == rec.toCSV()", readText(pScalar) === rScalar.toCSV());
    check("initial vector file == time,c0,c1 header", readText(pVector) === "time,c0,c1\n" && readText(pVector) === rVector.toCSV());
    check("initial text file == rec.toCSV() (no separate toText; header text)", readText(pText) === rText.toCSV());
    check("initial every/element files == toCSV()", readText(pEvery) === rEvery.toCSV() && readText(pElem) === rElem.toCSV());

    runNewton(m, 1);
    const ls1 = lines(readText(pScalar));
    check(
      "after run(1): all files == toCSV(); scalar has 1 row",
      readText(pScalar) === rScalar.toCSV() &&
        readText(pVector) === rVector.toCSV() &&
        readText(pText) === rText.toCSV() &&
        readText(pElem) === rElem.toCSV() &&
        ls1.length === 2,
    );
    const firstRow = ls1[1].split(",");
    check(
      "disk row matches rec.times()/values() (Object.is)",
      Object.is(Number(firstRow[0]), Array.from(rScalar.times())[0]) &&
        Object.is(Number(firstRow[1]), Array.from(rScalar.values())[0]),
    );

    runNewton(m, 4);
    const ls5 = lines(readText(pScalar));
    check(
      "after 5 total steps: scalar/vector/text/element files == toCSV(); scalar 5 rows",
      readText(pScalar) === rScalar.toCSV() &&
        readText(pVector) === rVector.toCSV() &&
        readText(pText) === rText.toCSV() &&
        readText(pElem) === rElem.toCSV() &&
        ls5.length === 1 + 5,
    );
    const vls = lines(readText(pVector));
    check(
      "vector CSV multi-column: header time,c0,c1 + 5 rows × 3 cols",
      vls[0] === "time,c0,c1" && vls.length === 6 && vls.every((l) => l.split(",").length === 3),
    );
    const vv = Array.from(rVector.values());
    const row3 = vls[3].split(",");
    check(
      "vector disk row 3 matches flat values[s*2+c]",
      Object.is(Number(row3[1]), vv[2 * 2 + 0]) && Object.is(Number(row3[2]), vv[2 * 2 + 1]),
    );
    const els = lines(readText(pEvery));
    check(
      "every=2: samples at times [2,4] in file == toCSV()",
      readText(pEvery) === rEvery.toCSV() &&
        els.length === 1 + 2 &&
        Number(els[1].split(",")[0]) === 2 &&
        Number(els[2].split(",")[0]) === 4,
    );
    check("element recorder sink file == toCSV() (5 rows)", lines(readText(pElem)).length === 1 + 5);
    check(
      "multiple sinks independent: file sizes/lengths differ as expected",
      rScalar.length === 5 && rVector.length === 5 && rEvery.length === 2 && rElem.length === 5,
    );
  }

  // ==========================================================================
  // 2) transient / run(0) / flushSink
  // ==========================================================================
  console.log("\n=== 2) transient 刷新、run(0)、flushSink ===");
  {
    const { m, n3 } = buildDynamicBeam();
    const p = tmpFile("transient");
    const r = m.recorder({ node: n3, dof: "ux", response: "disp", sink: p });
    const res = m
      .analysis("transient", { dt: 0.02, integrator: new Newmark(), algorithm: new Linear() })
      .run(4);
    const ls = lines(readText(p));
    check(
      "transient run(4) refreshes file == toCSV() (times 0.02..0.08)",
      res.ok === true &&
        readText(p) === r.toCSV() &&
        ls.length === 5 &&
        Object.is(Number(ls[1].split(",")[0]), 0.02) &&
        Object.is(Number(ls[4].split(",")[0]), 0.08),
    );
    const before0 = readText(p);
    const res0 = m
      .analysis("transient", { dt: 0.02, integrator: new Newmark(), algorithm: new Linear() })
      .run(0);
    check("run(0) succeeds and leaves file content unchanged", res0.ok === true && res0.steps === 0 && readText(p) === before0);

    r.clear();
    check("clear() does not touch file until flushSink/run", lines(readText(p)).length === 5);
    const flushRet = r.flushSink();
    check("flushSink() rewrites header-only content after clear()", flushRet === undefined && readText(p) === "time,value\n");
    const plain = m.recorder({ node: n3, dof: "ux" });
    check("no-sink recorder flushSink() is a no-op (undefined)", typeof plain.flushSink === "function" && plain.flushSink() === undefined);
  }

  // ==========================================================================
  // 3) 错误路径
  // ==========================================================================
  console.log("\n=== 3) 错误路径（非法 sink / envelope / 目录不存在 / run 抛错 / 刷新写失败）===");
  {
    const { m, n2 } = buildCantilever();
    const before = JSON.parse(m.toJSON()).recorders.length;
    const bad = [123, null, true, {}, [], { path: "" }, { path: 1 }, { path: tmpFile("bad"), format: "json" }, { path: tmpFile("bad2"), extra: 1 }];
    let allBad = true;
    for (const sink of bad) {
      const e = expectCode(() => m.recorder({ node: n2, dof: "ux", sink }), "badArgs");
      allBad = allBad && !!e && String(e.message).includes("sink");
    }
    check("invalid sink (type/empty path/unknown key/format) → FeaError badArgs (message contains sink)", allBad);
    check("invalid sink does not create recorder", JSON.parse(m.toJSON()).recorders.length === before);

    const envBefore = JSON.parse(m.toJSON()).envelopes.length;
    const envErr = expectCode(() => m.envelopeRecorder({ node: n2, dof: "ux", sink: tmpFile("env") }), "badArgs");
    check(
      "envelopeRecorder + sink → FeaError badArgs (no CSV/text export) and no envelope added",
      !!envErr && String(envErr.message).includes("envelopeRecorder") && JSON.parse(m.toJSON()).envelopes.length === envBefore,
    );

    const missingDir = path.join(tmpDir, "missing", "sub");
    const pMissing = path.join(missingDir, "x.csv");
    const recBefore = JSON.parse(m.toJSON()).recorders.length;
    const eMissing = expectNodeError(() => m.recorder({ node: n2, dof: "ux", sink: pMissing }));
    check(
      "missing directory on creation → original Node ENOENT error (not FeaError)",
      !!eMissing && eMissing.code === "ENOENT" && JSON.parse(m.toJSON()).recorders.length === recBefore + 1,
    );
    const afterMissing = runLinear(m, 1);
    check("failed initial write leaves recorder without sink (later run ok, file absent)", afterMissing.ok === true);

    // run 抛错不刷新
    const pFail = tmpFile("run-fail");
    const rFail = m.recorder({ node: n2, dof: "ux", sink: pFail });
    runLinear(m, 1);
    const failBefore = readText(pFail);
    const convErr = expectCode(
      () =>
        m
          .analysis("static", {
            integrator: new LoadControl({ stepSize: 1 }),
            algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 1 }),
          })
          .run(1),
      "convergence",
    );
    check(
      "failed run (convergence) does not refresh file; rec.length stays 1",
      !!convErr && readText(pFail) === failBefore && rFail.length === 1 && failBefore === rFail.toCSV(),
    );
    runLinear(m, 1);
    check("successful run after failure resumes refresh (2 rows)", rFail.length === 2 && readText(pFail) === rFail.toCSV());

    // 刷新写失败：run 已推进，写文件抛原始 Node 错误
    const sub = path.join(tmpDir, "refresh-dir");
    mkdirSync(sub, { recursive: true });
    const pRefresh = path.join(sub, "out.csv");
    const rRefresh = m.recorder({ node: n2, dof: "uy", sink: pRefresh });
    runLinear(m, 1);
    rmSync(sub, { recursive: true, force: true });
    const eRefresh = expectNodeError(() => runLinear(m, 1));
    check(
      "refresh write failure propagates original Node ENOENT after run advanced (rec.length 2)",
      !!eRefresh && eRefresh.code === "ENOENT" && rRefresh.length === 2,
    );
  }

  // ==========================================================================
  // 4) 快照不含 sink
  // ==========================================================================
  console.log("\n=== 4) 快照：toJSON/saveBinary 不含 sink；恢复模型不写原文件 ===");
  {
    const { m, n2 } = buildCantilever();
    const p = tmpFile("snap");
    const r = m.recorder({ node: n2, dof: "ux", sink: p });
    runNewton(m, 2);
    const json = m.toJSON();
    const bin = m.saveBinary();
    const binText = Array.from(bin, (b) => String.fromCharCode(b)).join("");
    check("toJSON()/saveBinary() contain no sink key or path", !json.includes("sink") && !json.includes(path.basename(p)) && !binText.includes("sink") && !binText.includes(path.basename(p)));
    const before = readText(p);
    const restored = Model.fromJSON(json);
    const restoredBin = Model.loadBinary(bin);
    check("fromJSON/loadBinary roundtrip byte-identical", restored.toJSON() === json && restoredBin.toJSON() === json);
    runNewton(restored, 1);
    runNewton(restoredBin, 1);
    check("restored models run without writing original sink file", readText(p) === before);
    runNewton(m, 1);
    check("original model still refreshes sink (3 rows)", r.length === 3 && readText(p) === r.toCSV());
  }

  // ==========================================================================
  // 5) 浏览器入口拦截（静态）与 d.ts
  // ==========================================================================
  console.log("\n=== 5) 浏览器入口拦截（静态检查）与 d.ts ===");
  {
    const dist = path.dirname(fileURLToPath(new URL("../packages/fea.js/dist/index.js", import.meta.url)));
    const web = readText(path.join(dist, "fea.js"));
    const nodeEntry = readText(path.join(dist, "index.js"));
    const dts = readText(path.join(dist, "index.d.ts"));
    check(
      "dist/fea.js contains Node-entry-only interception message",
      web.includes("recorder sink is only available in the Node entry (fea.js/dist/index.js)") && web.includes("__webRejectSink"),
    );
    check("dist/fea.js does not import node:fs / writeFileSync", !web.includes("node:fs") && !web.includes("writeFileSync"));
    check("dist/index.js imports node:fs and defines flushSink", nodeEntry.includes('from "node:fs"') && nodeEntry.includes("flushSink"));
    check(
      "d.ts declares RecorderSink / sink option / flushSink",
      dts.includes('export type RecorderSink = string | { path: string; format?: "csv" | "text" };') &&
        dts.includes("sink?: RecorderSink") &&
        dts.includes("flushSink?(): void;"),
        dts.includes("export type EnvelopeRecorderOptions = RecorderBaseOptions;"),
    );
  }
} finally {
  rmSync(tmpDir, { recursive: true, force: true });
}

console.log(`\n${passed === checks ? "OK" : "FAIL"}: M7-16 recorder file sink example complete (${passed}/${checks} checks).`);
if (passed !== checks) process.exitCode = 1;
