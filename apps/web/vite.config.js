// SPDX-License-Identifier: MIT OR Apache-2.0
import { defineConfig } from "vite";

export default defineConfig({
  // 子路径部署时用 FEAJS_WEB_BASE=/<repo>/demo/ 覆盖（GitHub Pages）；默认站点根。
  base: process.env.FEAJS_WEB_BASE || "/",
  // 生产构建默认 base = "/"（dist/index.html 以 /assets/... 绝对路径引用资源，仅适合站点根路径部署）。
  // 部署到子路径时需显式配置 base（如 `vite build --base=/sub/` 或在此设 base: "/sub/"）。
  server: {
    // fea.js is a workspace package (symlinked): let Vite read the wasm from packages/fea.js/dist.
    fs: { allow: ["../.."] },
    // 允许通过 Tailscale MagicDNS 主机名（*.ts.net）访问 dev server（例如 `tailscale serve --http=8080 5173`）。
    allowedHosts: [".ts.net"],
  },
  // 求解 Worker 走 ES module 输出（保留 import.meta.url，wasm 资源由 Vite 自动发到 dist/assets）。
  worker: { format: "es" },
  build: {
    target: "esnext",
    // Monaco 编辑器本体较大（单 chunk > 2 MB），调高告警阈值；预算只对 wasm 体积设硬门限。
    chunkSizeWarningLimit: 8000,
  },
});
