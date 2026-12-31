// SPDX-License-Identifier: MIT OR Apache-2.0
// 求解 Worker（module worker）：导入 fea.js 的浏览器（web）构建并 await init()，
// 把编辑器脚本当作 AsyncFunction("fea", code) 执行（函数体，可 await，必须 return 场景对象）。
import * as fea from "fea.js";

const AsyncFunction = Object.getPrototypeOf(async function () {}).constructor;

function serializeError(err) {
  if (err === null || err === undefined) return { name: "Error", code: null, message: String(err), stack: "" };
  const name = err.name ? String(err.name) : "Error";
  const message = err.message !== undefined ? String(err.message) : String(err);
  const stack = err.stack !== undefined ? String(err.stack) : "";
  let code = null;
  if (err.code !== undefined && err.code !== null) {
    try {
      code = String(err.code);
    } catch {
      code = null;
    }
  }
  return { name, code, message, stack };
}

// 只回传结构化数据：TypedArray → 普通数组，丢弃函数/undefined/symbol。
// 深度上限 16：防深层递归/循环（不限制宽度/超大数组，超大结果仍会完整序列化）。
function toPlain(value, depth = 0) {
  if (depth > 16) return null;
  if (value === null) return null;
  const t = typeof value;
  if (t === "number" || t === "string" || t === "boolean") return value;
  if (t === "undefined" || t === "function" || t === "symbol" || t === "bigint") return undefined;
  if (Array.isArray(value) || ArrayBuffer.isView(value)) {
    const out = [];
    const arr = Array.from(value);
    for (const item of arr) {
      const v = toPlain(item, depth + 1);
      if (v !== undefined) out.push(v);
      else out.push(null);
    }
    return out;
  }
  if (t === "object") {
    const out = {};
    for (const key of Object.keys(value)) {
      const v = toPlain(value[key], depth + 1);
      if (v !== undefined) out[key] = v;
    }
    return out;
  }
  return undefined;
}

let ready = null;
let initError = null;
try {
  ready = Promise.resolve(fea.init()).catch((err) => {
    initError = serializeError(err);
    throw err;
  });
} catch (err) {
  initError = serializeError(err);
  ready = Promise.reject(err);
}
// 避免 ready 被拒绝时出现 unhandled rejection 警告（真正错误在 ready 上等待）。
ready.catch(() => {});

function announceReady() {
  ready.then(
    () => self.postMessage({ type: "ready", version: fea.version() }),
    () => self.postMessage({ type: "fatal", error: initError || { name: "FeaError", code: null, message: "wasm initialization failed" } }),
  );
}

async function handleRun(msg) {
  const id = msg.id;
  const t0 = performance.now();
  try {
    await ready;
    if (initError) throw Object.assign(new Error(initError.message), initError);
    const fn = new AsyncFunction("fea", String(msg.code));
    const result = await fn(fea);
    const elapsedMs = performance.now() - t0;
    self.postMessage({ id, ok: true, result: toPlain(result), elapsedMs });
  } catch (err) {
    self.postMessage({ id, ok: false, error: serializeError(err), elapsedMs: performance.now() - t0 });
  }
}

self.onmessage = (event) => {
  const msg = event.data;
  if (!msg || typeof msg !== "object") return;
  if (msg.type === "warmup") {
    announceReady();
    return;
  }
  if (typeof msg.code === "string") {
    handleRun(msg);
  }
};

announceReady();
