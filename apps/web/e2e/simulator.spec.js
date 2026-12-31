// SPDX-License-Identifier: MIT OR Apache-2.0
// fea.js 模拟器 E2E（默认系统 Edge msedge channel，headless 软件 WebGL；可用 PLAYWRIGHT_CHANNEL 覆盖）：
// 页面加载 / Example 1.1 / Example 3.3（Gate + 暂停冻结 + 截图）/ 3.1 / 6.1 / WASM 插件示例（运行时 fetch
// 插件 wasm）/ 错误处理与场景校验 / 无 WebGL 降级 / Worker 超时重启 / 编辑器改脚本 / 快捷键与缩放滑杆。
// 截图默认写 apps/web/test-results/m5-simulator.png（m6-plugin.png 为插件示例截图）；
// 仅 FEAJS_DOCS_SCREENSHOT=1 时写 docs/images/（可选）。
import { test, expect } from "@playwright/test";
import { existsSync, mkdirSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const DOCS_SHOT_PATH = fileURLToPath(new URL("../../../docs/images/m5-simulator.png", import.meta.url));
const DEFAULT_SHOT_PATH = fileURLToPath(new URL("../test-results/m5-simulator.png", import.meta.url));
const PLUGIN_DOCS_SHOT_PATH = fileURLToPath(new URL("../../../docs/images/m6-plugin.png", import.meta.url));
const PLUGIN_SHOT_PATH = fileURLToPath(new URL("../test-results/m6-plugin.png", import.meta.url));
const WRITE_DOCS_SHOT = process.env.FEAJS_DOCS_SCREENSHOT === "1";
const SHOT_PATH = WRITE_DOCS_SHOT ? DOCS_SHOT_PATH : DEFAULT_SHOT_PATH;

async function waitReady(page) {
  await page.waitForFunction(
    () =>
      window.__feajsDebug &&
      window.__feajsDebug.ready === true &&
      window.__feajsDebug.editorReady === true &&
      window.__feajsDebug.workerReady === true,
    null,
    { timeout: 30_000 },
  );
}

async function selectExample(page, id) {
  await page.getByTestId("example-select").selectOption(id);
  await expect(page.getByTestId("example-select")).toHaveValue(id);
}

async function waitFramesGrow(page, from, timeout = 25_000) {
  await page.waitForFunction((prev) => window.__feajsDebug.framesRendered > prev, from, { timeout });
}

async function waitSceneFramesGrow(page, from, timeout = 25_000) {
  await page.waitForFunction((prev) => window.__feajsDebug.sceneFramesRendered > prev, from, { timeout });
}

async function runAndWait(page) {
  const runBtn = page.getByTestId("run-btn");
  await expect(runBtn).toBeEnabled({ timeout: 20_000 });
  await runBtn.click();
  await page.waitForFunction(
    () => document.body.dataset.status === "ok" || document.body.dataset.status === "error",
    null,
    { timeout: 30_000 },
  );
}

const state = (page) => page.evaluate(() => window.__feajsDebug);

test("页面加载：示例库 5 个示例、Monaco 编辑器就绪、WebGL 视口可见、窄屏控制条不溢出", async ({ page }) => {
  const pageErrors = [];
  page.on("pageerror", (err) => pageErrors.push(err.message));
  await page.goto("/");
  await expect(page).toHaveTitle(/fea\.js Simulator/);
  const options = await page.getByTestId("example-select").locator("option").allTextContents();
  expect(options.length).toBe(5);
  for (const key of ["Example 1.1", "Example 3.1", "Example 3.3", "Example 6.1", "WASM Plugin"]) {
    expect(options.some((t) => t.includes(key)), `Example dropdown is missing ${key}`).toBe(true);
  }
  await waitReady(page);
  await expect(page.locator(".monaco-editor")).toBeVisible();
  await expect(page.getByTestId("editor")).toBeVisible();
  await expect(page.getByTestId("viewport")).toBeVisible();
  await expect(page.getByTestId("viewport")).toHaveAttribute("role", "img");
  const st = await state(page);
  expect(st.ready).toBe(true);
  expect(st.editorReady).toBe(true);
  expect(st.workerReady).toBe(true);
  expect(st.workerVersion).toBeTruthy();
  const code = await page.evaluate(() => window.__feajsEditor.getValue());
  expect(code).toContain("Example 1.1");
  // 窄屏（375 px）：视口底部控制条允许换行且不被裁切
  await page.setViewportSize({ width: 375, height: 720 });
  await page.waitForTimeout(250);
  const layout = await page.evaluate(() => {
    const el = document.querySelector(".viewport-controls");
    const r = el.getBoundingClientRect();
    return { left: r.left, right: r.right, width: r.width, vw: window.innerWidth };
  });
  expect(layout.left).toBeGreaterThanOrEqual(0);
  expect(layout.right).toBeLessThanOrEqual(layout.vw + 1);
  expect(layout.width).toBeLessThanOrEqual(layout.vw - 8);
  expect(pageErrors).toEqual([]);
});

test("Example 1.1：2D 三杆桁架，节点 4 位移与动画帧计数", async ({ page }) => {
  await page.goto("/");
  await waitReady(page);
  await selectExample(page, "example1_1");
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  await expect(page.getByTestId("error")).toBeHidden();
  const summary = page.getByTestId("summary");
  await expect(summary).toContainText("Example 1.1");
  await expect(summary).toContainText("0.530092");
  await expect(summary).toContainText("-0.177893");
  // 第一帧由 viewer 动画循环异步渲染；status=ok 可能早于首帧，先等首帧再取基线（防偶发竞态）
  await page.waitForFunction(() => window.__feajsDebug.framesRendered > 0, null, { timeout: 10_000 });
  const st = await state(page);
  expect(st.lastRun.ok).toBe(true);
  expect(st.lastRun.title).toContain("Example 1.1");
  expect(st.lastRun.frameCount).toBe(2);
  expect(st.lastRun.summaryText).toContain("0.530092");
  expect(st.view3d).toBe(false);
  const before = st.framesRendered;
  expect(before).toBeGreaterThan(0);
  await waitFramesGrow(page, before);
  await waitSceneFramesGrow(page, st.sceneFramesRendered);
  const after = await state(page);
  expect(after.framesRendered).toBeGreaterThan(before);
  expect(after.sceneFramesRendered).toBeGreaterThan(st.sceneFramesRendered);
  const box = await page.getByTestId("viewport").boundingBox();
  expect(box.width).toBeGreaterThan(200);
  expect(box.height).toBeGreaterThan(150);
});

test("Example 3.3（Gate）：3D 框架求解、变形动画运行/暂停冻结/恢复、截图", async ({ page }) => {
  await page.goto("/");
  await waitReady(page);
  await selectExample(page, "example3_3");
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  const st = await state(page);
  expect(st.lastRun.ok).toBe(true);
  expect(st.lastRun.title).toContain("Example 3.3");
  expect(st.view3d).toBe(true);
  expect(st.lastRun.frameCount).toBe(5);
  const summary = page.getByTestId("summary");
  await expect(summary).toContainText("Roof node");
  await expect(summary).toContainText("0.284899");
  await expect(summary).toContainText("-0.032171");

  // 有活动场景才会推进：渲染帧计数 + 场景动画计数都增长（不是空转 RAF）
  const before = st;
  await waitFramesGrow(page, before.framesRendered);
  await waitSceneFramesGrow(page, before.sceneFramesRendered);
  const after = await state(page);
  expect(after.framesRendered).toBeGreaterThan(before.framesRendered);
  expect(after.sceneFramesRendered).toBeGreaterThan(before.sceneFramesRendered);
  // 等动画进入中间帧（5 帧中的第 2–4 帧），再展示变形。
  await page.waitForFunction(() => window.__feajsDebug.frame >= 1, null, { timeout: 20_000 });

  const playBtn = page.getByTestId("play-btn");
  const viewport = page.getByTestId("viewport");
  await expect(playBtn).toBeEnabled();
  await expect(playBtn).toHaveAttribute("data-playing", "true");
  await playBtn.click();
  await expect(playBtn).toHaveAttribute("data-playing", "false");
  await expect(viewport).toHaveAttribute("data-playing", "false");
  // 暂停后场景动画帧计数与当前帧号冻结（500 ms 内不变）
  await page.waitForTimeout(100);
  const pausedA = await state(page);
  await page.waitForTimeout(500);
  const pausedB = await state(page);
  expect(pausedB.sceneFramesRendered).toBe(pausedA.sceneFramesRendered);
  expect(pausedB.frame).toBe(pausedA.frame);
  // 恢复播放后继续推进
  await playBtn.click();
  await expect(playBtn).toHaveAttribute("data-playing", "true");
  await waitSceneFramesGrow(page, pausedB.sceneFramesRendered);

  // 等 1.2 s 让变形动画处于中间帧再截图（1440×900）。
  await page.waitForTimeout(1200);
  mkdirSync(path.dirname(SHOT_PATH), { recursive: true });
  await page.screenshot({ path: SHOT_PATH, fullPage: false });
  expect(existsSync(SHOT_PATH)).toBe(true);
});

test("Example 3.1：2D 钢框架 pushover 多步非线性", async ({ page }) => {
  await page.goto("/");
  await waitReady(page);
  await selectExample(page, "example3_1");
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  await expect(page.getByTestId("error")).toBeHidden();
  const summary = page.getByTestId("summary");
  await expect(summary).toContainText("Example 3.1");
  await expect(summary).toContainText("pushover");
  await expect(summary).toContainText("Base shear");
  await expect(summary).toContainText("2.000000");
  const st = await state(page);
  expect(st.lastRun.ok).toBe(true);
  expect(st.lastRun.frameCount).toBeGreaterThanOrEqual(5);
  expect(st.lastRun.frameCount).toBe(22);
  expect(st.view3d).toBe(false);
});

test("Example 6.1：2D 实体简支梁，节点 5 / 23 位移", async ({ page }) => {
  await page.goto("/");
  await waitReady(page);
  await selectExample(page, "example6_1");
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  const summary = page.getByTestId("summary");
  await expect(summary).toContainText("Example 6.1");
  await expect(summary).toContainText("1.045290e-2");
  await expect(summary).toContainText("-3.235626e-2");
  await expect(summary).toContainText("-3.235861e-2");
  const st = await state(page);
  expect(st.lastRun.ok).toBe(true);
  expect(st.lastRun.title).toContain("Example 6.1");
  expect(st.lastRun.frameCount).toBe(2);
  expect(st.view3d).toBe(false);
});

test("WASM 插件示例：运行时 fetch /plugins/my-damper/plugin.wasm（200/fetch/点击后）、求解 ok、连续第二次 Run 仍 ok、帧计数增长并截图", async ({ page }) => {
  // 记录请求/响应：页面 ready 后清空，只保留点击 Run 之后发生的请求。
  const records = [];
  page.on("response", (res) => {
    const req = res.request();
    records.push({
      url: req.url(),
      resourceType: req.resourceType(),
      method: req.method(),
      status: res.status(),
      ok: res.ok(),
    });
  });
  await page.goto("/");
  await waitReady(page);
  await selectExample(page, "example_plugin");
  records.length = 0;
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  await expect(page.getByTestId("error")).toBeHidden();
  const summary = page.getByTestId("summary");
  await expect(summary).toContainText("MyDamper");
  await expect(summary).toContainText("plugin.wasm");
  await expect(summary).toContainText("WASM Plugin");
  const st = await state(page);
  expect(st.lastRun.ok).toBe(true);
  expect(st.lastRun.title).toContain("WASM Plugin");
  expect(st.lastRun.frameCount).toBe(11);
  expect(st.lastRun.summaryText).toContain("MyDamper");
  expect(st.lastRun.summaryText).toContain("plugin");
  expect(st.view3d).toBe(false);
  // 运行时 fetch 插件 wasm（Worker 内 loadWasmPlugin("/plugins/my-damper/plugin.wasm")）：
  // 必须发生在清空记录（页面 ready + 选示例）之后，resourceType = fetch，HTTP 200。
  const pluginReqs = records.filter((r) => r.url.includes("/plugins/my-damper/plugin.wasm"));
  expect(pluginReqs.length).toBeGreaterThanOrEqual(1);
  for (const r of pluginReqs) {
    expect(r.resourceType).toBe("fetch");
    expect(r.method).toBe("GET");
    expect(r.status).toBe(200);
    expect(r.ok).toBe(true);
  }
  const firstRunReqs = pluginReqs.length;
  const before = st.framesRendered;
  expect(before).toBeGreaterThan(0);
  await waitFramesGrow(page, before);
  const after = await state(page);
  expect(after.framesRendered).toBeGreaterThan(before);

  // 同一常驻 Worker 内连续第二次 Run（不重建 Worker）：缓存/幂等生效，仍 ok 且结果一致，
  // 不再触发新的插件 wasm fetch。
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  await expect(page.getByTestId("error")).toBeHidden();
  const st2 = await state(page);
  expect(st2.lastRun.ok).toBe(true);
  expect(st2.lastRun.title).toContain("WASM Plugin");
  expect(st2.lastRun.frameCount).toBe(11);
  expect(st2.lastRun.summaryText).toContain("MyDamper");
  // 结果一致（summary 含耗时 ms，数值行必须一致）
  expect(st2.lastRun.summaryText).toContain("5.000000");
  expect(st2.lastRun.summaryText).toContain("0.07499829");
  expect(st2.workerReady).toBe(true);
  const pluginReqsAfter = records.filter((r) => r.url.includes("/plugins/my-damper/plugin.wasm"));
  expect(pluginReqsAfter.length).toBe(firstRunReqs);

  // 截图：默认 apps/web/test-results/m6-plugin.png（不入库）；FEAJS_DOCS_SCREENSHOT=1 时写 docs/images/m6-plugin.png
  const shotPath = WRITE_DOCS_SHOT ? PLUGIN_DOCS_SHOT_PATH : PLUGIN_SHOT_PATH;
  mkdirSync(path.dirname(shotPath), { recursive: true });
  await page.screenshot({ path: shotPath, fullPage: false });
  expect(existsSync(shotPath)).toBe(true);
});

test("错误处理：FeaError/badArgs、场景校验、普通 Error 与切换示例恢复", async ({ page }) => {
  const pageErrors = [];
  page.on("pageerror", (err) => pageErrors.push(err.message));
  await page.goto("/");
  await waitReady(page);
  await page.evaluate(() =>
    window.__feajsEditor.setValue('const m = new fea.Model({ ndm: 9, ndf: 9 });\nreturn { title: "bad" };'),
  );
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "error");
  await expect(page.getByTestId("error")).toBeVisible();
  await expect(page.getByTestId("error")).toContainText("FeaError");
  await expect(page.getByTestId("error")).toContainText("badArgs");
  expect(await page.evaluate(() => document.body.dataset.status)).toBe("error");
  let st = await state(page);
  expect(st.lastRun.ok).toBe(false);
  expect(st.lastRun.error.code).toBe("badArgs");

  // 场景校验：非有限 z → badArgs（错误框显示，不崩）
  await page.evaluate(() =>
    window.__feajsEditor.setValue(
      'return { title: "bad z", ndm: 2, ndf: 2, mesh: { nodes: [{ tag: 1, x: 0, y: 0, z: Infinity }], elements: [] }, frames: [{ u: [0, 0] }] };',
    ),
  );
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "error");
  await expect(page.getByTestId("error")).toContainText("FeaError");
  await expect(page.getByTestId("error")).toContainText("badArgs");
  await expect(page.getByTestId("error")).toContainText("z");
  st = await state(page);
  expect(st.lastRun.ok).toBe(false);
  expect(st.lastRun.error.code).toBe("badArgs");

  // 场景校验：frames[].u 长度 ≠ nodes.length × ndf → badArgs
  await page.evaluate(() =>
    window.__feajsEditor.setValue(
      'return { title: "bad u len", ndm: 2, ndf: 2, mesh: { nodes: [{ tag: 1, x: 0, y: 0 }], elements: [] }, frames: [{ u: [0, 0, 0] }] };',
    ),
  );
  await runAndWait(page);
  await expect(page.getByTestId("error")).toContainText("badArgs");
  await expect(page.getByTestId("error")).toContainText("length");

  // 场景校验：frames[].u 含非有限值 → badArgs
  await page.evaluate(() =>
    window.__feajsEditor.setValue(
      'return { title: "nan u", ndm: 2, ndf: 2, mesh: { nodes: [{ tag: 1, x: 0, y: 0 }], elements: [] }, frames: [{ u: [0, Infinity] }] };',
    ),
  );
  await runAndWait(page);
  await expect(page.getByTestId("error")).toContainText("badArgs");
  await expect(page.getByTestId("error")).toContainText("non-finite");

  // 普通 Error 也能显示 message
  await page.evaluate(() => window.__feajsEditor.setValue('throw new Error("boom");'));
  await runAndWait(page);
  await expect(page.getByTestId("error")).toContainText("Error");
  await expect(page.getByTestId("error")).toContainText("boom");

  // 切回 Example 1.1，仍可正常求解
  await selectExample(page, "example1_1");
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  await expect(page.getByTestId("error")).toBeHidden();
  await expect(page.getByTestId("summary")).toContainText("0.530092");
  st = await state(page);
  expect(st.lastRun.ok).toBe(true);
  expect(pageErrors).toEqual([]);
});

test("无 WebGL 降级：仅数值结果显示、状态 ok、无致命错误、降级提示可见", async ({ page }) => {
  const pageErrors = [];
  page.on("pageerror", (err) => pageErrors.push(err.message));
  await page.addInitScript(() => {
    const orig = HTMLCanvasElement.prototype.getContext;
    HTMLCanvasElement.prototype.getContext = function (type, ...rest) {
      if (/^(webgl2?|experimental-webgl)$/i.test(String(type))) return null;
      return orig.call(this, type, ...rest);
    };
  });
  await page.goto("/");
  await waitReady(page);
  await selectExample(page, "example1_1");
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  await expect(page.getByTestId("error")).toBeHidden();
  expect(await page.evaluate(() => document.body.dataset.status)).toBe("ok");
  const summary = page.getByTestId("summary");
  await expect(summary).toContainText("Example 1.1");
  await expect(summary).toContainText("0.530092");
  await expect(summary).toContainText("-0.177893");
  await expect(page.locator("#viewer-fallback")).toBeVisible();
  await expect(page.locator("#viewer-fallback")).toContainText("WebGL");
  const st = await state(page);
  expect(st.lastRun.ok).toBe(true);
  expect(st.lastRun.frameCount).toBe(2);
  expect(st.view3d).toBe(false);
  expect(await page.getByTestId("play-btn").isDisabled()).toBe(true);
  expect(pageErrors).toEqual([]);
});

test("Worker 超时：死循环脚本按 __feajsTimeoutMs 报 timeout 并重启 Worker，随后仍可求解", async ({ page }) => {
  const pageErrors = [];
  page.on("pageerror", (err) => pageErrors.push(err.message));
  await page.addInitScript(() => {
    window.__feajsTimeoutMs = 1200;
  });
  await page.goto("/");
  await waitReady(page);
  await page.evaluate(() => window.__feajsEditor.setValue("while (true) {}"));
  const t0 = Date.now();
  await runAndWait(page);
  const elapsed = Date.now() - t0;
  expect(elapsed).toBeGreaterThanOrEqual(1000);
  expect(elapsed).toBeLessThan(20_000);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "error");
  expect(await page.evaluate(() => document.body.dataset.status)).toBe("error");
  const err = page.getByTestId("error");
  await expect(err).toBeVisible();
  await expect(err).toContainText("FeaError");
  await expect(err).toContainText("timeout");
  let st = await state(page);
  expect(st.lastRun.ok).toBe(false);
  expect(st.lastRun.error.name).toBe("FeaError");
  expect(st.lastRun.error.code).toBe("timeout");
  // 重建的新 Worker 完成 ready 握手后按钮恢复
  await expect(page.getByTestId("run-btn")).toBeEnabled({ timeout: 25_000 });
  st = await state(page);
  expect(st.workerReady).toBe(true);
  await selectExample(page, "example1_1");
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  await expect(page.getByTestId("summary")).toContainText("0.530092");
  st = await state(page);
  expect(st.lastRun.ok).toBe(true);
  expect(pageErrors).toEqual([]);
});

test("编辑器可改脚本重跑：荷载加倍 → 节点 4 位移加倍", async ({ page }) => {
  await page.goto("/");
  await waitReady(page);
  await selectExample(page, "example1_1");
  await runAndWait(page);
  const before = await state(page);
  expect(before.lastRun.ok).toBe(true);
  const original = await page.evaluate(() => window.__feajsEditor.getValue());
  expect(original).toContain("fx: 100, fy: -50");
  await page.evaluate(() => {
    const v = window.__feajsEditor.getValue();
    window.__feajsEditor.setValue(v.replace("fx: 100, fy: -50", "fx: 200, fy: -100"));
  });
  const edited = await page.evaluate(() => window.__feajsEditor.getValue());
  expect(edited).toContain("fx: 200, fy: -100");
  await runAndWait(page);
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  const summary = page.getByTestId("summary");
  await expect(summary).toContainText("1.060185");
  await expect(summary).toContainText("-0.355787");
  const after = await state(page);
  expect(after.lastRun.ok).toBe(true);
  expect(after.lastRun.summaryText).not.toBe(before.lastRun.summaryText);
  expect(after.lastRun.summaryText).toContain("1.060185");
});

test("快捷键 Ctrl+Enter 运行 + 变形缩放滑杆可调", async ({ page }) => {
  await page.goto("/");
  await waitReady(page);
  await selectExample(page, "example3_3");
  await page.locator(".monaco-editor").click({ position: { x: 240, y: 160 } });
  await page.keyboard.press("Control+Enter");
  await page.waitForFunction(
    () => document.body.dataset.status === "ok" || document.body.dataset.status === "error",
    null,
    { timeout: 30_000 },
  );
  await expect(page.getByTestId("status")).toHaveAttribute("data-state", "ok");
  const st = await state(page);
  expect(st.lastRun.ok).toBe(true);
  expect(st.view3d).toBe(true);
  const slider = page.getByTestId("scale-slider");
  await expect(slider).toBeEnabled();
  await slider.fill("50");
  await expect(page.locator("#scale-label")).toHaveText("Deformation ×0.50");
  await slider.fill("200");
  await expect(page.locator("#scale-label")).toHaveText("Deformation ×2.00");
  expect(await slider.inputValue()).toBe("200");
});
