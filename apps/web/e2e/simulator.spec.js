// SPDX-License-Identifier: MIT OR Apache-2.0
// fea.js 模拟器 E2E（系统 Edge msedge channel；headless 软件 WebGL）：
// 页面加载 / Example 1.1 / Example 3.3（Gate + 截图）/ 3.1 / 6.1 / 错误处理 / 编辑器改脚本 / 快捷键与缩放滑杆。
import { test, expect } from "@playwright/test";
import { existsSync, mkdirSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const SHOT_PATH = fileURLToPath(new URL("../../../docs/images/m5-simulator.png", import.meta.url));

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

test("页面加载：示例库 4 个示例、Monaco 编辑器就绪、WebGL 视口可见", async ({ page }) => {
  const pageErrors = [];
  page.on("pageerror", (err) => pageErrors.push(err.message));
  await page.goto("/");
  await expect(page).toHaveTitle(/fea\.js 模拟器/);
  const options = await page.getByTestId("example-select").locator("option").allTextContents();
  expect(options.length).toBeGreaterThanOrEqual(4);
  for (const key of ["Example 1.1", "Example 3.1", "Example 3.3", "Example 6.1"]) {
    expect(options.some((t) => t.includes(key)), `示例下拉缺少 ${key}`).toBe(true);
  }
  await waitReady(page);
  await expect(page.locator(".monaco-editor")).toBeVisible();
  await expect(page.getByTestId("editor")).toBeVisible();
  await expect(page.getByTestId("viewport")).toBeVisible();
  const st = await state(page);
  expect(st.ready).toBe(true);
  expect(st.editorReady).toBe(true);
  expect(st.workerReady).toBe(true);
  expect(st.workerVersion).toBeTruthy();
  const code = await page.evaluate(() => window.__feajsEditor.getValue());
  expect(code).toContain("Example 1.1");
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
  const st = await state(page);
  expect(st.lastRun.ok).toBe(true);
  expect(st.lastRun.title).toContain("Example 1.1");
  expect(st.lastRun.frameCount).toBe(2);
  expect(st.lastRun.summaryText).toContain("0.530092");
  expect(st.view3d).toBe(false);
  const before = st.framesRendered;
  expect(before).toBeGreaterThan(0);
  await waitFramesGrow(page, before);
  const after = await state(page);
  expect(after.framesRendered).toBeGreaterThan(before);
  const box = await page.getByTestId("viewport").boundingBox();
  expect(box.width).toBeGreaterThan(200);
  expect(box.height).toBeGreaterThan(150);
});

test("Example 3.3（Gate）：3D 框架求解、变形动画运行/暂停、截图", async ({ page }) => {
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
  await expect(summary).toContainText("顶点节点");
  await expect(summary).toContainText("0.284899");
  await expect(summary).toContainText("-0.032171");

  const before = st.framesRendered;
  await waitFramesGrow(page, before);
  const after = await state(page);
  expect(after.framesRendered).toBeGreaterThan(before);
  // 等动画进入中间帧（5 帧中的第 2–4 帧），再截图展示变形。
  await page.waitForFunction(() => window.__feajsDebug.frame >= 1, null, { timeout: 20_000 });

  const playBtn = page.getByTestId("play-btn");
  await expect(playBtn).toBeEnabled();
  await expect(playBtn).toHaveAttribute("data-playing", "true");
  await playBtn.click();
  await expect(playBtn).toHaveAttribute("data-playing", "false");
  await expect(page.getByTestId("viewport")).toHaveAttribute("data-playing", "false");
  await playBtn.click();
  await expect(playBtn).toHaveAttribute("data-playing", "true");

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
  await expect(summary).toContainText("基底剪力");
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

test("错误处理：FeaError 展示 code/message，应用不崩且切回示例可继续求解", async ({ page }) => {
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
  await expect(page.locator("#scale-label")).toHaveText("变形 ×0.50");
  await slider.fill("200");
  await expect(page.locator("#scale-label")).toHaveText("变形 ×2.00");
  expect(await slider.inputValue()).toBe("200");
});
