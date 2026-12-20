// SPDX-License-Identifier: MIT OR Apache-2.0
import { defineConfig } from "vite";

export default defineConfig({
  server: {
    // fea.js is a workspace package (symlinked): let Vite read the wasm from packages/fea.js/dist.
    fs: { allow: ["../.."] },
  },
  // 求解 Worker 走 ES module 输出（保留 import.meta.url，wasm 资源由 Vite 自动发到 dist/assets）。
  worker: { format: "es" },
  build: {
    target: "esnext",
    // Monaco 编辑器本体较大（单 chunk > 2 MB），调高告警阈值；预算只对 wasm 体积设硬门限。
    chunkSizeWarningLimit: 8000,
  },
});
