// SPDX-License-Identifier: MIT OR Apache-2.0
// Playwright E2E 配置：默认使用系统 Edge（channel: "msedge"，不下载浏览器）；
// 可用环境变量 PLAYWRIGHT_CHANNEL 覆盖（如 "chrome"、"chromium"——后者需先安装 Playwright 浏览器）；
// vite preview 提供构建产物。
import { defineConfig } from "@playwright/test";

const channel = process.env.PLAYWRIGHT_CHANNEL || "msedge";

export default defineConfig({
  testDir: "./e2e",
  timeout: 60_000,
  expect: { timeout: 15_000 },
  fullyParallel: false,
  workers: 1,
  reporter: [["list"]],
  use: {
    channel,
    headless: true,
    viewport: { width: 1440, height: 900 },
    baseURL: "http://127.0.0.1:4173",
    screenshot: "only-on-failure",
    trace: "off",
    launchOptions: {
      // 无 GPU 的 headless 环境走 SwiftShader 软件 WebGL（Three.js 场景需要）。
      args: ["--use-gl=angle", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--ignore-gpu-blocklist"],
    },
  },
  webServer: {
    command: "node node_modules/vite/bin/vite.js preview --port 4173 --strictPort --host 127.0.0.1",
    url: "http://127.0.0.1:4173",
    reuseExistingServer: false,
    timeout: 120_000,
  },
});
