// SPDX-License-Identifier: MIT OR Apache-2.0
// wasm 体积预算检查：读取 packages/fea.js/dist 的 release wasm，计算 raw 与 gzip -9 字节并断言门限。
//   raw ≤ 1,572,864 B（1.5 MiB） · gzip ≤ 512,000 B（≈500 KB）
import { existsSync, readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { gzipSync } from "node:zlib";

const here = path.dirname(fileURLToPath(import.meta.url));
const root = path.resolve(here, "..", "..", "..");
const RAW_BUDGET = 1_572_864;
const GZIP_BUDGET = 512_000;
// 软阈值（不改变硬门限）：gzip 接近上限时提示裁剪，每次 PR/功能新增后复测。
const GZIP_WARN = 508_000;
const dist = path.join(root, "packages", "fea.js", "dist");
const targets = [
  { name: "wasm-web", file: path.join(dist, "wasm-web", "feajs_wasm_bg.wasm"), required: true },
  { name: "wasm-node", file: path.join(dist, "wasm-node", "feajs_wasm_bg.wasm"), required: false },
];

const fmt = (n) => n.toLocaleString("en-US");
const kib = (n) => `${(n / 1024).toFixed(1)} KiB`;
const mib = (n) => `${(n / (1024 * 1024)).toFixed(2)} MiB`;

console.log("fea.js wasm 体积预算");
console.log(`  门限：raw ≤ ${fmt(RAW_BUDGET)} B (1.5 MiB) · gzip -9 ≤ ${fmt(GZIP_BUDGET)} B (≈500 KB)`);
console.log(`  dist：${dist}`);

let failed = false;
let checked = 0;
for (const t of targets) {
  if (!existsSync(t.file)) {
    if (t.required) {
      console.error(`  ✗ ${t.name}: 缺少 ${t.file}（请先运行 pnpm --filter fea.js build:release）`);
      failed = true;
    } else {
      console.log(`  - ${t.name}: 未构建，跳过`);
    }
    continue;
  }
  const buf = readFileSync(t.file);
  const raw = buf.byteLength;
  const gz = gzipSync(buf, { level: 9 }).byteLength;
  const rawOk = raw <= RAW_BUDGET;
  const gzOk = gz <= GZIP_BUDGET;
  const ok = rawOk && gzOk;
  checked++;
  console.log(
    `  ${ok ? "✓" : "✗"} ${t.name.padEnd(9)} raw ${fmt(raw).padStart(10)} B (${mib(raw)}, ${kib(raw)}) · gzip-9 ${fmt(gz).padStart(9)} B (${kib(gz)})`,
  );
  if (!rawOk) console.error(`      raw 超出 ${fmt(raw - RAW_BUDGET)} B`);
  if (!gzOk) console.error(`      gzip 超出 ${fmt(gz - GZIP_BUDGET)} B`);
  if (gzOk && gz >= GZIP_WARN) {
    console.warn(
      `      ⚠ gzip 软阈值警告：${fmt(gz)} B ≥ ${fmt(GZIP_WARN)} B（硬门限 ${fmt(GZIP_BUDGET)} B，余量 ${fmt(GZIP_BUDGET - gz)} B）——请优先裁剪 wasm 导出/字符串/类后复测`,
    );
  }
  if (!ok) failed = true;
}

if (failed) {
  const webFile = targets[0].file;
  if (existsSync(webFile)) {
    const raw = readFileSync(webFile).byteLength;
    if (raw > RAW_BUDGET) {
      console.error("提示：当前 dist 可能是 dev 构建（raw > 1.5 MiB）→ 请先运行：");
      console.error("  env -u NODE_OPTIONS pnpm --filter fea.js build:release");
    }
  }
  console.error("预算检查：未通过");
  process.exit(1);
}
if (checked === 0) {
  console.error("预算检查：未找到任何 wasm 产物");
  process.exit(1);
}
console.log(`预算检查：通过（${checked} 个 wasm 产物；Node zlib gzipSync level 9）`);
