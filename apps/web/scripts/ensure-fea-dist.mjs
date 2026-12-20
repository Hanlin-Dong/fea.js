// SPDX-License-Identifier: MIT OR Apache-2.0
// E2E 前置检查：确认 packages/fea.js/dist 的 release 构建产物存在（dist 被 gitignore，干净检出时没有）。
// 缺失则打印明确的前置构建命令并以退出码 1 结束；存在则静默通过（dev 构建超过预算时给出提醒）。
import { existsSync, readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const here = path.dirname(fileURLToPath(import.meta.url));
const root = path.resolve(here, "..", "..", "..");
const dist = path.join(root, "packages", "fea.js", "dist");
const RAW_BUDGET = 1_572_864;

const required = [
  "index.js",
  "fea.js",
  "index.d.ts",
  "wasm-web/feajs_wasm.js",
  "wasm-web/feajs_wasm_bg.wasm",
  "wasm-node/feajs_wasm.js",
  "wasm-node/feajs_wasm_bg.wasm",
];

const missing = required.filter((rel) => !existsSync(path.join(dist, rel)));

if (missing.length > 0) {
  console.error("[ensure-fea-dist] 缺少 fea.js 构建产物（packages/fea.js/dist 被 gitignore，干净检出需先构建）：");
  for (const rel of missing) console.error(`  - packages/fea.js/dist/${rel}`);
  console.error("");
  console.error("请在仓库根目录依次运行：");
  console.error("  pnpm install");
  console.error("  env -u NODE_OPTIONS pnpm --filter fea.js build:release   # 推荐：release 构建（满足 wasm 体积预算）");
  console.error("  # 或仅验证功能（dev 构建，wasm 体积会超出预算）：env -u NODE_OPTIONS pnpm build:js");
  console.error("然后重试：");
  console.error("  env -u NODE_OPTIONS pnpm --filter feajs-web test:e2e");
  process.exit(1);
}

const wasmWeb = path.join(dist, "wasm-web", "feajs_wasm_bg.wasm");
// M6-03：WASM 插件静态产物（apps/web/public/plugins/...；由 pnpm build:plugins 构建并入库）
const pluginAssets = [
  path.join(root, "apps", "web", "public", "plugins", "my-damper", "plugin.wasm"),
  path.join(root, "apps", "web", "public", "plugins", "my-damper", "manifest.json"),
  path.join(root, "apps", "web", "public", "plugins", "truss2", "plugin.wasm"),
  path.join(root, "apps", "web", "public", "plugins", "truss2", "manifest.json"),
];
const missingPlugins = pluginAssets.filter((f) => !existsSync(f));
if (missingPlugins.length > 0) {
  console.error("[ensure-fea-dist] 缺少 WASM 插件静态产物（apps/web/public/plugins/...）：");
  for (const f of missingPlugins) console.error(`  - ${path.relative(root, f)}`);
  console.error("");
  console.error("请在仓库根目录运行（需要 Rust wasm32-unknown-unknown target）：");
  console.error("  env -u NODE_OPTIONS pnpm build:plugins");
  process.exit(1);
}
try {
  const raw = readFileSync(wasmWeb).byteLength;
  if (raw > RAW_BUDGET) {
    console.warn(
      `[ensure-fea-dist] 提示：wasm-web raw ${raw} B > 预算 ${RAW_BUDGET} B，当前可能是 dev 构建；` +
        "建议先运行 env -u NODE_OPTIONS pnpm --filter fea.js build:release（本检查不因体积失败）。",
    );
  }
} catch {
  /* 文件存在性已检查，读取失败交给后续构建报错 */
}
