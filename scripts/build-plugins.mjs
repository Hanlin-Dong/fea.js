// SPDX-License-Identifier: MIT OR Apache-2.0
// 构建示例 WASM 插件（my-damper / truss2 / bad-abi；wasm32-unknown-unknown --release），
// 并把产物复制到 web 静态目录（apps/web/public/plugins/...）与测试资产（tests/assets/plugins/bad-abi.wasm）。
// 用法：pnpm build:plugins（仓库根）。
import { execFileSync } from "node:child_process";
import { copyFileSync, existsSync, mkdirSync, statSync } from "node:fs";
import os from "node:os";
import path from "node:path";
import { fileURLToPath } from "node:url";

const here = path.dirname(fileURLToPath(import.meta.url));
const root = path.resolve(here, "..");
const target = path.resolve(root, process.env.CARGO_TARGET_DIR || "target");
const wasmDir = path.join(target, "wasm32-unknown-unknown", "release");
const cargoBinDir = path.join(os.homedir(), ".cargo", "bin");
const cargoExe = path.join(cargoBinDir, process.platform === "win32" ? "cargo.exe" : "cargo");
const cargo = existsSync(cargoExe) ? cargoExe : "cargo";

/** 复制到 web 静态目录的插件（plugin.wasm + manifest.json；入库，小文件）。 */
const webPlugins = [
  { crate: "my-damper", wasm: "my_damper.wasm", dir: "my-damper", manifest: "plugins/my-damper/manifest.json" },
  { crate: "truss2", wasm: "truss2.wasm", dir: "truss2", manifest: "plugins/truss2/manifest.json" },
];

/** 只复制 wasm 的测试资产（Node vitest 读取；不进 web 静态目录）。 */
const testAssets = [
  { crate: "bad-abi", wasm: "bad_abi.wasm", dest: "tests/assets/plugins/bad-abi.wasm" },
];

const crates = [...webPlugins.map((p) => p.crate), ...testAssets.map((p) => p.crate)];
console.log(`[build-plugins] cargo build --release --target wasm32-unknown-unknown -p ${crates.join(" -p ")}`);
execFileSync(
  cargo,
  ["build", "--release", "--target", "wasm32-unknown-unknown", ...crates.flatMap((c) => ["-p", c])],
  { cwd: root, stdio: "inherit", env: process.env },
);

const copy = (src, dest) => {
  mkdirSync(path.dirname(dest), { recursive: true });
  copyFileSync(src, dest);
  return statSync(dest).size;
};

for (const p of webPlugins) {
  const src = path.join(wasmDir, p.wasm);
  if (!existsSync(src)) {
    console.error(`[build-plugins] 缺少构建产物：${src}`);
    process.exit(1);
  }
  const dir = path.join(root, "apps", "web", "public", "plugins", p.dir);
  const wasmSize = copy(src, path.join(dir, "plugin.wasm"));
  const manifestSize = copy(path.join(root, p.manifest), path.join(dir, "manifest.json"));
  console.log(
    `[build-plugins] ✓ apps/web/public/plugins/${p.dir}/plugin.wasm ${wasmSize} B · manifest.json ${manifestSize} B`,
  );
}

for (const p of testAssets) {
  const src = path.join(wasmDir, p.wasm);
  if (!existsSync(src)) {
    console.error(`[build-plugins] 缺少构建产物：${src}`);
    process.exit(1);
  }
  const dest = path.join(root, p.dest);
  const size = copy(src, dest);
  console.log(`[build-plugins] ✓ ${p.dest} ${size} B`);
}

console.log("[build-plugins] 完成");
