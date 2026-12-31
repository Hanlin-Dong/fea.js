// SPDX-License-Identifier: MIT OR Apache-2.0
// fea.js 模拟器 v0.1：Monaco 编辑器 + Worker（wasm 求解）+ Three.js 变形动画 + 结果面板。
import "./style.css";
import * as monaco from "monaco-editor/editor/editor.api.js";
import "monaco-editor/languages/definitions/javascript/register.js";
import editorWorker from "monaco-editor/editor/editor.worker.js?worker";
import { EXAMPLES } from "./examples/index.js";
import { createViewer } from "./viewer.js";

// 调试钩子（E2E 用）；字段语义见 docs/specs/M5-wasm-web-simulator.md。
// ready 在 boot() 完成（编辑器 / 视口 / Worker 启动流程都已走完）后才置 true。
const debug = {
  ready: false,
  editorReady: false,
  workerReady: false,
  lastRun: null,
  framesRendered: 0,
  sceneFramesRendered: 0,
  view3d: false,
  playing: false,
  frame: 0,
  frameCount: 0,
  title: null,
  error: null,
  workerVersion: null,
};
window.__feajsDebug = debug;

const $ = (id) => document.getElementById(id);
const selectEl = $("example-select");
const runBtn = $("run-btn");
const statusEl = $("status");
const statusText = $("status-text");
const editorEl = $("editor");
const canvas = $("viewport");
const viewportWrap = $("viewport-wrap");
const summaryEl = $("summary");
const summaryEmpty = $("summary-empty");
const summaryBody = $("summary-body");
const errorEl = $("error");
const playBtn = $("play-btn");
const scaleSlider = $("scale-slider");
const scaleLabel = $("scale-label");
const frameLabel = $("frame-label");
const resetViewBtn = $("reset-view-btn");
const sceneTitleEl = $("scene-title");
const sceneMetaEl = $("scene-meta");
const fallbackEl = $("viewer-fallback");
const fallbackMsg = $("viewer-fallback-msg");

const DEFAULT_TITLE = "fea.js Simulator · Structural FEA in your browser";

let editor = null;
let viewer = null;
let worker = null;
let workerReady = false;
let running = false;
let runSeq = 0;
let activeRunId = null;
let lastPlaying = null;
let lastFrameKey = "";
let lastRunInfo = null;
let runTimer = 0;
const DEFAULT_RUN_TIMEOUT_MS = 30000;

function clearRunTimer() {
  if (runTimer) {
    clearTimeout(runTimer);
    runTimer = 0;
  }
}

function runTimeoutMs() {
  const v = Number(window.__feajsTimeoutMs);
  return Number.isFinite(v) && v > 0 ? v : DEFAULT_RUN_TIMEOUT_MS;
}

function esc(s) {
  return String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
}

function setStatus(state, text) {
  document.body.dataset.status = state;
  statusEl.dataset.state = state;
  statusText.textContent = text;
}

function setBusy(busy) {
  running = busy;
  runBtn.disabled = busy || !workerReady || !editor;
  runBtn.classList.toggle("is-busy", busy);
  selectEl.disabled = busy;
  runBtn.setAttribute("aria-busy", busy ? "true" : "false");
}

function hideError() {
  errorEl.hidden = true;
  errorEl.innerHTML = "";
}

function syncPlayButton(playing) {
  const active = !!(viewer && viewer.ok && lastRunInfo && lastRunInfo.frameCount > 1);
  playBtn.disabled = !active;
  playBtn.dataset.playing = String(!!playing);
  playBtn.textContent = playing ? "⏸ Pause" : "▶ Play";
  playBtn.setAttribute("aria-label", playing ? "Pause deformation animation" : "Play deformation animation");
  if (canvas) canvas.dataset.playing = String(!!playing);
}

function clearSceneView() {
  if (viewer) viewer.clear();
  lastRunInfo = null;
  lastPlaying = null;
  lastFrameKey = "";
  debug.view3d = false;
  debug.playing = false;
  debug.frame = 0;
  debug.frameCount = 0;
  if (frameLabel) frameLabel.textContent = "Frame — / —";
  syncPlayButton(false);
  if (scaleSlider) scaleSlider.disabled = true;
  if (sceneTitleEl) sceneTitleEl.textContent = "Not run yet";
  if (sceneMetaEl) sceneMetaEl.textContent = "Run a script to see the deformation animation here";
}

function resetOutput() {
  hideError();
  clearSceneView();
  summaryBody.hidden = true;
  summaryBody.innerHTML = "";
  summaryEmpty.hidden = false;
  summaryEmpty.textContent = "Select an example and click Run; results will appear here.";
  debug.lastRun = null;
  debug.error = null;
  debug.title = null;
  document.title = DEFAULT_TITLE;
}

function fillSummaryEmpty(text) {
  summaryBody.hidden = true;
  summaryBody.innerHTML = "";
  summaryEmpty.hidden = false;
  summaryEmpty.textContent = text;
}

function computeMaxDisp(result, ndm, ndf) {
  const nodes = result.mesh.nodes;
  const comps = Math.min(Number(ndm) || 2, Number(ndf) || 2);
  let best = { value: 0, node: nodes[0]?.tag ?? "—" };
  for (const f of result.frames || []) {
    const u = f.u;
    for (let i = 0; i < nodes.length; i++) {
      let s = 0;
      for (let d = 0; d < comps; d++) {
        const v = Number(u[i * ndf + d]) || 0;
        s += v * v;
      }
      const mag = Math.sqrt(s);
      if (mag > best.value) best = { value: mag, node: nodes[i].tag };
    }
  }
  return best;
}

function validateScene(r) {
  if (!r || typeof r !== "object") {
    return { ok: false, message: `Script must return a scene object (got ${r === undefined ? "undefined" : typeof r})` };
  }
  if (!r.mesh || typeof r.mesh !== "object") return { ok: false, message: "Scene object is missing mesh" };
  if (!Array.isArray(r.mesh.nodes) || r.mesh.nodes.length === 0) {
    return { ok: false, message: "mesh.nodes must be a non-empty array" };
  }
  for (const n of r.mesh.nodes) {
    if (
      !n ||
      typeof n !== "object" ||
      !Number.isFinite(Number(n.tag)) ||
      !Number.isFinite(Number(n.x)) ||
      !Number.isFinite(Number(n.y))
    ) {
      return { ok: false, message: "Each mesh.nodes entry must have finite tag / x / y (z optional, defaults to 0)" };
    }
    const z = n.z === undefined ? 0 : Number(n.z);
    if (!Number.isFinite(z)) {
      return { ok: false, message: "mesh.nodes z must be a finite number (defaults to 0)" };
    }
  }
  if (!Array.isArray(r.mesh.elements)) return { ok: false, message: "mesh.elements must be an array" };
  const ndf = Number(r.ndf);
  if (!Number.isInteger(ndf) || ndf < 1 || ndf > 6) {
    return { ok: false, message: "ndf must be an integer in 1..6" };
  }
  const ndm = Number(r.ndm);
  if (ndm !== 2 && ndm !== 3) return { ok: false, message: "ndm must be 2 or 3" };
  if (!Array.isArray(r.frames) || r.frames.length === 0) {
    return { ok: false, message: "frames must be a non-empty array (at least 1 frame)" };
  }
  const need = r.mesh.nodes.length * ndf;
  for (const f of r.frames) {
    if (!f || (!Array.isArray(f.u) && !ArrayBuffer.isView(f.u))) {
      return { ok: false, message: "Each frame must contain a displacement array u (flattened in mesh.nodes order × ndf)" };
    }
    if (f.u.length !== need) {
      return { ok: false, message: `frames[].u length must equal nodes.length × ndf = ${need} (got ${f.u.length})` };
    }
    for (let i = 0; i < f.u.length; i++) {
      if (!Number.isFinite(Number(f.u[i]))) {
        return { ok: false, message: `frames[].u contains a non-finite value (index ${i})` };
      }
    }
  }
  return { ok: true, message: "" };
}

function renderSummary(result, elapsedMs) {
  const s = result.summary && typeof result.summary === "object" ? result.summary : {};
  const ndm = Number(result.ndm) === 3 ? 3 : 2;
  const ndf = Number(result.ndf) || (ndm === 3 ? 6 : 2);
  const frames = result.frames || [];
  const extra = s.extra && typeof s.extra === "object" ? s.extra : {};
  const logs = Array.isArray(result.logs) ? result.logs : [];
  const maxDisp =
    s.maxDisp && Number.isFinite(Number(s.maxDisp.value))
      ? { value: Number(s.maxDisp.value), node: s.maxDisp.node }
      : computeMaxDisp(result, ndm, ndf);
  const iters = Array.isArray(s.iterations) ? `[${s.iterations.join(", ")}]` : "—";
  const steps = s.steps !== undefined ? s.steps : "—";
  const nodeCount = result.mesh.nodes.length;
  const elCount = result.mesh.elements.length;
  const extraRows = Object.entries(extra)
    .map(([k, v]) => `<tr><th>${esc(k)}</th><td><code>${esc(v)}</code></td></tr>`)
    .join("");
  const logsHtml = logs.length
    ? `<details class="logs"><summary>Logs (${logs.length})</summary><pre>${esc(logs.join("\n"))}</pre></details>`
    : "";

  summaryEmpty.hidden = true;
  summaryBody.hidden = false;
  summaryBody.innerHTML = `
    <div class="res-head">
      <span class="badge ok">Solved</span>
      <h2 class="res-title">${esc(result.title || "Untitled scene")}</h2>
      <span class="res-time">${Number(elapsedMs).toFixed(1)} ms</span>
    </div>
    <div class="stat-grid">
      <div class="stat"><span>Analysis steps</span><b>${esc(steps)}</b></div>
      <div class="stat"><span>Iterations</span><b class="mono">${esc(iters)}</b></div>
      <div class="stat"><span>Deformation frames</span><b>${frames.length}</b></div>
      <div class="stat"><span>Max displacement</span><b>${maxDisp.value.toExponential(4)} <small>Node ${esc(maxDisp.node)}</small></b></div>
    </div>
    <div class="mesh-meta">${nodeCount} nodes · ${elCount} elements · ${ndm}D / ndf=${ndf} · ${frames.length} frames</div>
    ${extraRows ? `<table class="kv"><tbody>${extraRows}</tbody></table>` : ""}
    ${logsHtml}
  `;
}

function showError(err, elapsedMs) {
  clearRunTimer();
  const info = {
    name: err && err.name ? String(err.name) : "Error",
    code: err && err.code !== undefined && err.code !== null ? String(err.code) : null,
    message: err && err.message !== undefined ? String(err.message) : String(err),
    stack: err && err.stack ? String(err.stack) : "",
  };
  clearSceneView();
  summaryBody.hidden = true;
  summaryBody.innerHTML = "";
  summaryEmpty.hidden = false;
  summaryEmpty.textContent = "Run failed; see error details below.";
  errorEl.hidden = false;
  errorEl.innerHTML = `
    <div class="err-head">
      <span class="badge err">Run failed</span>
      <strong class="err-name">${esc(info.name)}</strong>
      ${info.code ? `<code class="err-code">${esc(info.code)}</code>` : ""}
      <span class="res-time">${Number(elapsedMs || 0).toFixed(1)} ms</span>
    </div>
    <p class="err-msg">${esc(info.message)}</p>
    ${info.stack ? `<details class="err-stack"><summary>Call stack</summary><pre>${esc(info.stack)}</pre></details>` : ""}
  `;
  debug.error = { name: info.name, code: info.code, message: info.message };
  debug.lastRun = {
    ok: false,
    title: null,
    frameCount: 0,
    summaryText: "",
    elapsedMs: Number(elapsedMs) || 0,
    error: debug.error,
  };
  debug.title = null;
  debug.view3d = false;
  debug.frameCount = 0;
  debug.playing = false;
  setBusy(false);
  setStatus("error", "Failed");
  document.title = `Run failed · ${DEFAULT_TITLE}`;
}

function handleTick(st) {
  debug.framesRendered = st.framesRendered;
  debug.sceneFramesRendered = Number.isFinite(st.sceneFramesRendered)
    ? st.sceneFramesRendered
    : debug.sceneFramesRendered;
  debug.playing = st.playing;
  debug.frame = st.frameIndex;
  debug.frameCount = st.frameCount;

  const active = !!(viewer && viewer.ok && lastRunInfo && lastRunInfo.frameCount > 0);
  playBtn.disabled = !(active && st.frameCount > 1);
  if (scaleSlider) scaleSlider.disabled = !(active && st.frameCount > 0);

  const key = `${st.frameIndex}/${st.frameCount}`;
  if (key !== lastFrameKey) {
    lastFrameKey = key;
    frameLabel.textContent = st.frameCount > 0 ? `Frame ${st.frameIndex + 1} / ${st.frameCount}` : "Frame — / —";
  }
  if (st.playing !== lastPlaying) {
    lastPlaying = st.playing;
    syncPlayButton(st.playing);
  }
}

function estimateSceneInfo(result) {
  const nodes = result.mesh.nodes;
  const is3d =
    Number(result.ndm) === 3 ||
    nodes.some((n) => {
      const z = n.z === undefined ? 0 : Number(n.z);
      return Number.isFinite(z) && Math.abs(z) > 1e-9;
    });
  return { is3d, frameCount: result.frames.length, autoScale: 1, noViewer: true };
}

function handleResult(msg) {
  if (msg.id !== activeRunId) return; // 忽略过期响应
  clearRunTimer();
  const elapsed = Number.isFinite(Number(msg.elapsedMs)) ? Number(msg.elapsedMs) : 0;
  if (!msg.ok) {
    showError(msg.error || { name: "Error", message: "Unknown error" }, elapsed);
    return;
  }
  const result = msg.result;
  const check = validateScene(result);
  if (!check.ok) {
    showError({ name: "FeaError", code: "badArgs", message: check.message }, elapsed);
    return;
  }
  const viewOk = !!(viewer && viewer.ok);
  let info;
  if (viewOk) {
    try {
      info = viewer.setScene(result);
    } catch (err) {
      showError(err, elapsed);
      return;
    }
  } else {
    // 无 WebGL：跳过 3D 场景，数值结果 / 成功状态照常输出（与 fallback 文案一致）。
    info = estimateSceneInfo(result);
    if (fallbackEl) {
      fallbackEl.hidden = false;
      fallbackMsg.textContent = "WebGL unavailable: showing numeric results only; the 3D deformation animation was skipped.";
    }
  }
  lastRunInfo = { frameCount: info.frameCount, is3d: info.is3d };
  lastPlaying = null;
  lastFrameKey = "";
  hideError();
  renderSummary(result, elapsed);
  setBusy(false);
  setStatus("ok", "Done");
  scaleSlider.disabled = !viewOk;
  debug.view3d = !!(viewOk && info.is3d);
  debug.title = result.title || null;
  debug.lastRun = {
    ok: true,
    title: result.title || "",
    frameCount: info.frameCount,
    summaryText: (summaryEl.innerText || summaryEl.textContent || "").trim(),
    elapsedMs: elapsed,
  };
  debug.error = null;
  if (sceneTitleEl) sceneTitleEl.textContent = result.title || "Untitled scene";
  if (sceneMetaEl) {
    const base = `${info.is3d ? "3D" : "2D"} · ${result.mesh.nodes.length} nodes · ${result.mesh.elements.length} elements · ${info.frameCount} frames`;
    sceneMetaEl.textContent =
      viewOk && Number.isFinite(info.autoScale)
        ? `${base} · auto scale ×${info.autoScale.toFixed(1)}`
        : `${base} · no WebGL (numeric results only)`;
  }
  document.title = `${result.title || "Scene"} · ${DEFAULT_TITLE}`;
  if (viewOk) {
    const st = viewer.getState();
    handleTick({
      framesRendered: debug.framesRendered,
      sceneFramesRendered: debug.sceneFramesRendered,
      playing: viewer.isPlaying(),
      frameIndex: st.frameIndex,
      frameCount: info.frameCount,
    });
  } else {
    handleTick({
      framesRendered: debug.framesRendered,
      sceneFramesRendered: debug.sceneFramesRendered,
      playing: false,
      frameIndex: 0,
      frameCount: info.frameCount,
    });
  }
}

function run() {
  if (running || !workerReady || !editor) return;
  const code = editor.getValue();
  if (!code || !code.trim()) {
    showError({ name: "FeaError", code: "badArgs", message: "Script is empty: write a script that returns a scene object." }, 0);
    return;
  }
  hideError();
  clearSceneView();
  fillSummaryEmpty("Solving…");
  setBusy(true);
  setStatus("running", "Solving…");
  activeRunId = ++runSeq;
  const id = activeRunId;
  const timeoutMs = runTimeoutMs();
  worker.postMessage({ type: "run", id, code });
  clearRunTimer();
  runTimer = setTimeout(() => handleRunTimeout(id, timeoutMs), timeoutMs);
}

function loadExample(id) {
  const ex = EXAMPLES.find((e) => e.id === id) || EXAMPLES[0];
  selectEl.value = ex.id;
  if (editor) editor.setValue(ex.code);
  resetOutput();
  if (!running) setStatus("idle", "Ready");
}

function initEditor() {
  self.MonacoEnvironment = { getWorker: () => new editorWorker() };
  monaco.editor.defineTheme("feajs-dark", {
    base: "vs-dark",
    inherit: true,
    rules: [
      { token: "comment", foreground: "6b7a90", fontStyle: "italic" },
      { token: "keyword", foreground: "7dd3fc" },
      { token: "string", foreground: "a5e4b0" },
      { token: "number", foreground: "fbbf24" },
      { token: "delimiter", foreground: "94a3b8" },
    ],
    colors: {
      "editor.background": "#10141a",
      "editor.foreground": "#dbe4ef",
      "editorLineNumber.foreground": "#465264",
      "editorLineNumber.activeForeground": "#a8b6c9",
      "editor.lineHighlightBackground": "#161d28",
      "editor.selectionBackground": "#1d4ed866",
      "editor.inactiveSelectionBackground": "#1d4ed833",
      "editorCursor.foreground": "#22d3ee",
      "editorIndentGuide.background1": "#1c2532",
      "editorIndentGuide.activeBackground1": "#2c3a4d",
      "editorWidget.background": "#141a22",
      "editorWidget.border": "#26303d",
      "editorSuggestWidget.background": "#141a22",
      "scrollbarSlider.background": "#33415566",
      "scrollbarSlider.hoverBackground": "#47556999",
      "scrollbarSlider.activeBackground": "#64748bbb",
    },
  });
  editor = monaco.editor.create(editorEl, {
    value: EXAMPLES[0].code,
    language: "javascript",
    theme: "feajs-dark",
    automaticLayout: true,
    fontFamily: "ui-monospace, SFMono-Regular, Menlo, Consolas, 'Cascadia Code', monospace",
    fontSize: 13,
    lineHeight: 20,
    minimap: { enabled: false },
    scrollBeyondLastLine: false,
    padding: { top: 14, bottom: 14 },
    tabSize: 2,
    wordWrap: "on",
    smoothScrolling: true,
    renderLineHighlight: "all",
    overviewRulerLanes: 0,
    hideCursorInOverviewRuler: true,
    lineNumbersMinChars: 3,
    scrollbar: { verticalScrollbarSize: 8, horizontalScrollbarSize: 8, useShadows: false },
    fixedOverflowWidgets: true,
    quickSuggestions: false,
    suggestOnTriggerCharacters: false,
    folding: true,
    contextmenu: true,
  });
  editor.addCommand(monaco.KeyMod.CtrlCmd | monaco.KeyCode.Enter, () => run());
  window.__feajsEditor = {
    getValue: () => editor.getValue(),
    setValue: (v) => editor.setValue(String(v)),
    focus: () => editor.focus(),
    run: () => run(),
    getEditor: () => editor,
  };
  debug.editorReady = true;
}

function initViewer() {
  try {
    viewer = createViewer(canvas, { onTick: handleTick });
    fallbackEl.hidden = true;
  } catch (err) {
    viewer = null;
    fallbackEl.hidden = false;
    fallbackMsg.textContent = `Failed to initialize WebGL view: ${err && err.message ? err.message : err}. Scripts can still run and show numeric results.`;
    console.error("WebGL viewer init failed:", err);
  }
}

function handleRunTimeout(id, timeoutMs) {
  if (id !== activeRunId || !running) return;
  runTimer = 0;
  const stale = worker;
  worker = null;
  workerReady = false;
  debug.workerReady = false;
  if (stale) {
    try {
      stale.terminate();
    } catch {
      /* 忽略终止异常 */
    }
  }
  showError(
    {
      name: "FeaError",
      code: "timeout",
      message: `Solve timed out (>${timeoutMs} ms): terminated and restarted the solver Worker. Check the script for infinite loops or excessive computation.`,
    },
    timeoutMs,
  );
  startWorker();
}

function startWorker() {
  let w;
  try {
    w = new Worker(new URL("./worker.js", import.meta.url), { type: "module" });
  } catch (err) {
    showError({ name: "Error", code: "worker", message: `Failed to create solver Worker: ${err && err.message ? err.message : err}` }, 0);
    return;
  }
  worker = w;
  workerReady = false;
  debug.workerReady = false;
  w.onmessage = (event) => {
    if (w !== worker) return; // 忽略已终止旧 Worker 的迟到消息
    const msg = event.data;
    if (!msg || typeof msg !== "object") return;
    if (msg.type === "ready") {
      workerReady = true;
      debug.workerReady = true;
      debug.workerVersion = msg.version || null;
      if (!running) {
        runBtn.disabled = !editor;
        if (document.body.dataset.status === "idle") setStatus("idle", "Ready");
      }
      return;
    }
    if (msg.type === "fatal") {
      workerReady = false;
      debug.workerReady = false;
      showError(msg.error || { name: "Error", message: "wasm initialization failed" }, 0);
      return;
    }
    if ("ok" in msg) handleResult(msg);
  };
  w.onerror = (event) => {
    if (w !== worker) return;
    workerReady = false;
    debug.workerReady = false;
    showError({ name: "Error", code: "worker", message: `Solver Worker error: ${event.message || "failed to load worker.js"}` }, 0);
  };
  w.postMessage({ type: "warmup" });
}

function bindUi() {
  for (const ex of EXAMPLES) {
    const opt = document.createElement("option");
    opt.value = ex.id;
    opt.textContent = ex.label;
    selectEl.appendChild(opt);
  }
  selectEl.value = EXAMPLES[0].id;
  selectEl.addEventListener("change", () => loadExample(selectEl.value));
  runBtn.addEventListener("click", () => run());
  playBtn.addEventListener("click", () => {
    if (!viewer || !viewer.ok || !lastRunInfo) return;
    const next = !viewer.isPlaying();
    viewer.setPlaying(next);
  });
  scaleSlider.value = "100";
  scaleLabel.textContent = "Deformation ×1.00";
  scaleSlider.addEventListener("input", () => {
    const pct = Number(scaleSlider.value);
    const factor = pct / 100;
    if (viewer && viewer.ok) viewer.setScale(factor);
    scaleLabel.textContent = `Deformation ×${factor.toFixed(2)}`;
  });
  resetViewBtn.addEventListener("click", () => {
    if (viewer && viewer.ok) viewer.resetCamera();
  });
  window.addEventListener("keydown", (e) => {
    if ((e.ctrlKey || e.metaKey) && e.key === "Enter") {
      e.preventDefault();
      run();
    }
  });
  viewportWrap.addEventListener("webglcontextlost", () => {
    fallbackEl.hidden = false;
    fallbackMsg.textContent = "WebGL context lost; the view is temporarily unavailable. Re-run the script to restore it.";
  });
}

function teardown() {
  clearRunTimer();
  if (viewer) {
    try {
      viewer.dispose();
    } catch {
      /* 页面卸载阶段忽略清理异常 */
    }
    viewer = null;
  }
  if (worker) {
    try {
      worker.terminate();
    } catch {
      /* 忽略终止异常 */
    }
    worker = null;
  }
  workerReady = false;
  debug.workerReady = false;
}

function boot() {
  document.title = DEFAULT_TITLE;
  setStatus("idle", "Loading wasm…");
  runBtn.disabled = true;
  window.addEventListener("pagehide", teardown);
  window.addEventListener("beforeunload", teardown);
  bindUi();
  initViewer();
  try {
    initEditor();
  } catch (err) {
    editorEl.innerHTML = `<div class="editor-fatal">Editor initialization failed: ${esc(err && err.message ? err.message : err)}</div>`;
    console.error("Monaco init failed:", err);
  }
  startWorker();
  debug.ready = true;
}

boot();
