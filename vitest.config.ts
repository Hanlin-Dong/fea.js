// SPDX-License-Identifier: MIT OR Apache-2.0
// vitest 跑 tests/js/*.test.ts（node 环境，直接 import "fea.js" → packages/fea.js/dist）。
// 先 `pnpm build:js`（或至少 pnpm --filter fea.js build）。
import { defineConfig } from "vitest/config";

export default defineConfig({
  test: {
    include: ["tests/js/**/*.test.ts"],
    environment: "node",
  },
});
