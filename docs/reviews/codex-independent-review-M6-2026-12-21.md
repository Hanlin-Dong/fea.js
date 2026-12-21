# M6 独立 codex 审查报告（2026-12-21）

- 审查对象：M6 切片整体，基线 `38340d0`（M6-01 `2e9c061` → M6-02 `0014e0a` → M6-03 `38340d0`）：`Registry` + JS class 材料注册 · C ABI v1 / SDK / 原生 dylib 加载器 / CLI · WASM 插件运行时 / `truss2` / 四形态 Gate / 浏览器 demo。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），**只读约定**（不改仓库；不跑构建/E2E/文档站/插件构建）。
- 元信息：`PRE 38340d0 dirty=0` · `POST 38340d0 dirty=0` · `CODEX_EXIT=0`
- prompt / 输出存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M6_{prompt.md,out.txt,meta.txt}`
- 审查范围：`crates/feajs-core/src/registry.rs` · `feajs-materials/src/registry.rs` · `feajs-api/src/session.rs` · `feajs-wasm/src/{js_material.rs,js_element.rs,classes.rs}` · `feajs-plugin-abi`（C 头/常量）· `feajs-plugin-sdk{,-macros}` · `feajs-plugin-host` · `plugins/{my-damper,bad-abi,truss2}` · `feajs-cli` · `tests/golden/M6_four_forms.json` · `tests/js/{m6_js_material,m6_wasm_plugin,m6_four_forms}.test.ts` · `packages/fea.js/scripts/build.mjs`、dist · `apps/web`（第 5 示例、E2E、`public/plugins`）· `scripts/build-plugins.mjs` · `docs/plugins.md`、`docs/specs/M6-0{1,2,3}*.md`、`docs/MILESTONE-M6.md`、`docs/00` §3i、README、guide/site。

## 审查结论（codex 原文）

**不建议直接验收（0 Blocker / 4 Major / 5 Minor / 3 Nit），修订 4 个 Major 后可通过**；Registry、四形态 Gate、truss2 数学与 WASM 插件运行时主体正确，问题集中在 ABI 前置解引用、CLI 模板可构建性、WASM 材料句柄注入与示例幂等。

已确认核心正确项：`Registry` 与内置材料清单/默认参数/错误语义回归一致；ABI 结构尺寸与布局单测通过，版本错误 `AbiMismatch{got,want}` 正常；正常路径 `Arc<Library>`/`PluginInner::drop` 生命周期安全；四形态 Gate 重算 `maxWasmGolden=0`、`maxJsGolden=0`、`maxWasmJs=0`；truss2/ my-damper 独立数值核验通过。

### Major（4）

1. **ABI `size` 校验前按值解引用完整结构** — `crates/feajs-plugin-host/src/lib.rs:219` 先 `unsafe { *vtable }`，`:226` 才查 `vt.size`；`:343` 先复制 `FeajsPluginV1`，`:352` 才查 `entry.size`；`crates/feajs-plugin-sdk-macros/src/lib.rs:319` 先取 `&*host`，`:323` 才查 `host.size`。旧版/短 ABI 表会在拒绝前被越界读取（ABI UB）。建议：先读固定前缀 `abi_version`/`size` 并校验尺寸后再复制完整表；三处同修 + 短表测试。
2. **`feajs plugin new` 生成的仓库内模板不能按文档直接构建** — `crates/feajs-cli/src/main.rs:12,46,162,377` 声称 `cargo build -p <name>`；但根 `Cargo.toml:3` 为显式 members、CLI 不改根、模板无 `[workspace]`；`crates/feajs-cli/tests/cli.rs` 不跑 cargo 未捕获。建议：模板带独立 `[workspace]` 并改说明为 `cargo build --manifest-path plugins/<name>/Cargo.toml`（或加入根 members），同步 CLI/README/spec + 真实编译冒烟。
3. **WASM uniaxial 材料规格可注入 `__h` 覆盖内部句柄** — `packages/fea.js/scripts/build.mjs:444` 的 `ensureH` 信任 `self.__h`；`crates/feajs-wasm/src/js_material.rs:124,238` 复制除 `kind` 外全部自有键。复现：`{kind:"MyDamper", __h:4}` → K `[5,-5,-5,5]`、轴力 190.05；`__h=8` → 9.5e38；`__h=1053072` → −135.74；`__h=0` → status 1。建议：`Symbol`/`WeakMap`/私有字段保存句柄，或复制时跳过/拒绝 `__h`；补恶意规格测试。
4. **浏览器第 5 示例在常驻 Worker 内第二次运行必失败** — `apps/web/src/examples/example_plugin.js:14,15` 每次调 `loadWasmPlugin` → `registerUniaxialMaterial("MyDamper", proto)` 同名重注册 → `badArgs`（`js_material.rs:190,192`）。独立实验：同进程第 1 次 ok、第 2 次 `FeaError("badArgs")`。E2E 只运行一次未覆盖。建议：插件加载幂等（缓存/已注册检测），E2E 连续 Run 两次。

### Minor（5）

1. native host `init` 失败路径漏调 `shutdown`（`feajs-plugin-host/src/lib.rs:375,392-396`）。
2. `clone_box` 契约违约直接 panic（host `:634,643`、wasm `js_element.rs:458`）；文档已披露，建议前置校验/诊断 + 坏 clone 专项测试。
3. `JsElement` 忽略 bridge 可选 `clone()`（`build.mjs:679` 暴露 clone，但 `js_element.rs:458` 只重调 factory）；统一协议或移除 clone 并写明无状态限制。
4. native host 每次注册 `Box::leak` name/type_name（`:268,269`）；建议拥有型/intern/写明上限。
5. 提交/审查状态文档过期（README、`docs/00` 多处、MILESTONE-M6、M6-01/02/03 spec 仍写「待父代理验收后提交 / 未 commit / 审查待安排」）。

### Nit（3）

1. Gate 容差口径：golden `rtol=atol=1e-14`；Rust 用 `atol+rtol*max`，JS 直接断言最大绝对差 ≤1e-14（更严格）；建议统一或注明（实际差全 0）。
2. E2E 插件网络请求断言偏弱（仅 URL 包含 `/plugins/my-damper/plugin.wasm`，未验 HTTP 200/resourceType/点击 Run 之后）。
3. 防御性回归缺口：短 ABI 表、`__h` 注入、示例二次运行、坏 clone。

## 独立验证（codex 实测）

- PRE/POST `HEAD=38340d0 dirty=0`；仓库无改动；`docs/images/*` 与 `M6_four_forms.json` 无未提交变更。
- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **328 passed / 0 failed / 1 ignored**；`cargo test -p feajs-plugin-host` 13 passed；Host Gate：`builtin vs dylib max |diff| = 0e0`、`u_final = [0,0,0,-9.196640101745747e-19,5,0.07499828576360193]`、`t_final = 9.373071549714626e-4`、`builtin vs golden = 0e0`。
- `pnpm test` **28 files / 172 tests passed**；examples **26/26**；`check:budget` 通过（raw **1,056,182 B** / gzip-9 **371,973 B**）。
- 独立 Node 实验：`my-damper/plugin.wasm` 41,992 B / 0 imports，单步 `stress=0.9952736318407962`、`tangent=99.05707779510409`；`truss2/plugin.wasm` 1,623 B，水平杆 K/force 差 0、倾斜杆 K 差 3.55e-15、force 差 0、`kt=0` force 差 5.55e-17、零长度 K 全 NaN；`bad-abi.wasm` 146 B `abi_version=999` → `loadWasmPlugin` 抛真 `FeaError`（`code="abiMismatch"`，消息 `plugin ABI mismatch: got 999, want 1`）；四形态重算 `maxWasmGolden=0`、`maxJsGolden=0`、`maxWasmJs=0`，`u_final`/`t_final`/iterations 同 golden 完全一致。
- 产物/入库：`apps/web/public/plugins/{my-damper,truss2}/{plugin.wasm,manifest.json}`、`tests/assets/plugins/bad-abi.wasm`、`tests/golden/M6_four_forms.json` 已入库；dist/test-results 未入库。
- 未验证（只读约束）：未跑 `build:js`、`build:plugins`、`apps/web build`/`test:e2e`、`docs:build`、`oracle/gen.py`；未在浏览器实跑插件示例/E2E。

## 处理与修订记录（2026-12-21）

4 Major + 5 Minor + 3 Nit 全部处理（详见 `docs/specs/M6-03-wasm-plugins-and-gate.md` §审查修订、`docs/00` §3i、`docs/plugins.md`）：

1. **Major 1（ABI 前置解引用）**：`feajs-plugin-abi` 增 `FeajsAbiHeader { abi_version: u32, size: usize }` 公共前缀 + 校验辅助；host 加载器（vtable 与 plugin entry）与 SDK 宏 `init` 均先用 `ptr::read_unaligned` 读取并校验 header 的 `abi_version`/`size`（尺寸不足→`AbiMismatch`/错误，不构造完整引用），通过后再读取完整结构；新增 `plugins/bad-short-abi`（`abi_version=1, size=8`）测试加载返回错误且不越界读。
2. **Major 2（CLI 模板可构建）**：`feajs plugin new` 模板 `Cargo.toml` 加 `[workspace]`（独立 workspace），CLI 输出/README/`docs/plugins.md`/spec/`docs/00` 统一为 `cargo build --manifest-path plugins/<name>/Cargo.toml`；真实冒烟：生成到 `plugins/_cli_smoke_tmp` → `cargo build --manifest-path` 成功 → 清理（文档记录命令与结果）。
3. **Major 3（`__h` 句柄注入）**：loader 改为每个插件闭包 `Symbol("feajs.plugin.handle")` 保存句柄（`this[H]`），`Object.keys` 字符串属性复制不会带 Symbol；`copy_own_props` 同时跳过 `__h`/`__proto__`/`constructor` 等保留键；恶意规格 `{kind:"MyDamper", __h:4|8|0}` 结果与无 `__h` 完全一致（回归测试）。
4. **Major 4（示例 5 二次运行）**：`loadWasmPlugin` 增幂等缓存（Promise 缓存按 `kind+name+source`；重复调用返回同一 info 不重实例化/重注册）；wasm 增导出 `hasUniaxialMaterial(name)`；已注册同名材料/元素直接返回（不抛重名）；E2E 增加同一示例连续 Run 两次均成功断言；Node 测试补二次调用。
5. **Minor 1**：host `init` 失败路径统一调用 `shutdown`（若存在）再返回错误。
6. **Minor 2**：host 加载时校验全部必需函数指针（含 `clone`）非空；新增 `plugins/bad-clone`（clone 返回 null）测试（`#[should_panic(expected = "clone")]` 记录 ABI 违约行为）；文档明示坏插件可致 abort 风险与前置校验范围。
7. **Minor 3**：`JsElement::clone_box` 优先调用 bridge `clone()`（返回对象重新登记 id），无 clone 才回退重调 factory；协议文档更新。
8. **Minor 4**：host name/type_name 改进程内 intern（`OnceLock<Mutex<HashSet<&'static str>>>` 去重，仅首次 `Box::leak`）；文档写明上限。
9. **Minor 5 / Nit 1**：文档状态全部回填 `38340d0` + 审查结论（「不建议直接验收 → 修订 4 major」）+ 修订记录；Gate 容差口径注明（JS 用更严格绝对差 ≤1e-14；Rust 用 `atol+rtol*max`）。
10. **Nit 2/3**：E2E 插件请求断言加强（页面 ready 后记录，验证 `resourceType === "fetch"`、HTTP 200 且在点击 Run 后）；补短 ABI 表、`__h` 注入、示例二次运行、坏 clone 回归。

### 修订后复验

（见提交终报与 `docs/00` §3i：`cargo fmt --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **334 passed / 0 failed / 2 ignored**（含 `bad-short-abi`、`bad-clone` 前置校验与 clone ABI 违约 `#[should_panic]` 测试）· 插件 native 构建（`my-damper`/`bad-abi`/`truss2`/`bad-short-abi`/`bad-clone`）✓ · `pnpm build:plugins` + 宿主 release wasm raw **1,056,805 B** / gzip-9 **372,565 B** · `pnpm test` **28 files / 176 tests** · examples **26/26** · `pnpm --filter feajs-web check:budget` ✓ · `pnpm --filter feajs-web build` + `test:e2e` **11 passed**（3.2 min；插件示例断言 fetch/200/点击后 + 同一常驻 Worker 连续第二次 Run 仍 ok）· `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-` · CLI 模板真实构建冒烟（生成到 `plugins/_cli_smoke_tmp` → `cargo build --manifest-path` 成功 → 清理）✓。）
