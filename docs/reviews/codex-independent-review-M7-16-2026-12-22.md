# M7-16（recorder 文件 sink，Node 入口 `sink` 选项）独立 codex 审查报告（2026-12-22）

- 审查对象：M7-16（`docs/02` §M7 优先级 4 余项第三批），基线 `849923c`（`45ef3d5` → `849923c`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=849923c dirty=0` · `POST HEAD=849923c dirty=0` · `CODEX_EXIT=0`
- 存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_16_{prompt.md,out.txt,meta.txt}`、`M7_16_review_final.md`
- 范围：`packages/fea.js/scripts/build.mjs`（Node/web facade 生成 + dist，wasm 未变：raw 1,430,347 B / Node zlib gzip-9 491,552 B）· `tests/js/m7_recorder_file_sink.test.ts` · `examples/recorder_file_sink.js` · `docs/specs/M7-16-recorder-file-sink.md` 及关联文档。

## 审查结论（codex 原文）

**通过（0 Blocker / 0 Major / 4 Minor / 3 Nit）**。recorder 文件 sink 的核心语义、错误处理、隔离、失败不刷新、快照不含 sink、浏览器入口拦截与预算均符合 M7-16 spec；剩余问题属于文档一致性、类型声明或测试强度问题，不阻塞交付。`PRE HEAD=849923c dirty=0`；`POST HEAD=849923c dirty=0`。

### Minor（4）

1. **任务书要求的 `text` 格式存在偏差（spec 已如实记录）**（`spec:106,109`、`build.mjs:944`）：本库没有 `toText()`；`format:"text"` 写入内容与 `toCSV()` 相同，初文件只有表头而非空文件；`typeof rec.toText === "undefined"`。已诚实披露，建议保持契约并在验收时明确接受。
2. **d.ts 类型声明比运行时更宽**（`index.d.ts:110,553,560`）：`envelopeRecorder(opts: RecorderOptions)` 的 `RecorderOptions` 含 `sink`，TS 允许但运行时必抛 `badArgs`；`Recorder.flushSink(): void` 无条件声明，而浏览器入口 `flushSink` 为 undefined。建议 envelope 单独定义不含 `sink`/`nodes/dofs` 的选项类型，`flushSink` 在共享类型中可选。
3. **用户/进度文档仍有「文件 sink 未提供」旧表述**（`guide/getting-started.md:104`、`guide/api-analysis.md:482,605`、`docs/00:677`、`MILESTONE-M7.md:697,698`）：应更新为「文件 sink 已交付（Node 入口）；浏览器端下载/File System Access 未提供」，剩余仅快照压缩。
4. **文档数字/计数错误**：`MILESTONE-M7.md:605` raw 余量写成 143,385 B，实际 `1,572,864 − 1,430,347 = 142,517 B`（gzip 余量 20,448 B 正确）；`MILESTONE-M7.md:391`、`docs/00:733` 写「仍 51 个 wasm 类」，实际 **52**；`spec:95` 写「两个 WeakMap」实际 3 个（`__modelSinks`/`__recorderSinks`/`__analysisModels`）。

### Nit（3）

- 提交 hash 仍为占位：`README.md:3`、`docs/00:4,12,787`、`docs/02:748` 仍写「提交占位「父代理验收后提交」」；审查通过后应回填 `849923c` 与审查结论。
- 浏览器测试断言偏弱：`tests/js/m7_recorder_file_sink.test.ts:514` 只检查 `dist/fea.js` 源码子串，未动态 import 并实际调用拦截；错误矩阵 `:328` 未含 spec `:115` 的裸 `sink: ""`；建议补动态 import + 实际调用断言 `name/code/message` 与 `sink: ""`、函数、Symbol。
- `flushSink` 在原型上可枚举（`build.mjs:978` 直接赋值）；wasm-bindgen 类方法默认不可枚举，建议 `Object.defineProperty(..., enumerable:false)`。

### 独立验证数字

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **654 passed / 0 failed / 2 ignored**；`git diff --stat 45ef3d5..849923c -- crates` 空、`-- tests/golden` 空、无依赖 diff。
- `pnpm test` **45 files / 385 tests**；`node examples/*.js` **43/43**（`recorder_file_sink.js` 34/34 checks）；`check:budget` ✓ raw **1,430,347 B** / Node zlib gzip-9 **491,552 B**（gzip 余量 20,448 B ≈4.0%、raw 余量 142,517 B）；`site/guide` 内部词 0 命中；`dist/fea.js` 无 `node:fs`/`writeFileSync`/`node:`。
- 独立 scratch `review.mjs` **59/59 checks**：初文件覆盖写、UTF-8 无 BOM、相对路径与中文文件名、19 类非法 sink、失败不创建 recorder、未知顶层 option、`sink: undefined`、envelope 拒绝、向量/元素/every/text/多 sink、static/transient/`run(0)`、双模型隔离、同模型多 analysis、收敛失败与非法 `run(-1)` 不刷新、`ENOENT`/目录路径异常与恢复、`clear()/flushSink()`、快照无 sink、`fromJSON/loadBinary` 恢复不写入、浏览器入口动态 import 与运行时拦截。
- 未验证（只读约束）：未重建 dist/网站、未跑 E2E/docs:build/plugins/wasm32（「wasm 0 字节变化」依据当前 dist + budget + crates 零 diff，而非重新构建）；未在真实浏览器/Worker 中 `init()` 后执行；未运行 `tsc`（d.ts 静态核对）；未模拟 `EACCES`。

## 处理与修订记录（2026-12-22）

**处理：4 Minor + 3 Nit 全部处理（审查已通过，无 Major/Blocker）。**

1. **Minor 1（text 格式）**：维持契约（`format:"text"` 内容 == `toCSV()`；本库无独立 `toText()`）；spec/类型注释/文档已写明，验收接受该偏差。
2. **Minor 2（d.ts）**：`build.mjs` d.ts 模板新增 `RecorderBaseOptions`（node/element 标量）与 `EnvelopeRecorderOptions = RecorderBaseOptions`；`envelopeRecorder(opts: EnvelopeRecorderOptions)`；`Recorder.flushSink?()` 改为可选；重建 dist 并更新测试断言。
3. **Minor 3（旧文案）**：`docs/guide/getting-started.md`、`docs/guide/api-analysis.md`、`docs/00` §3w、`docs/MILESTONE-M7.md` 的 M7-12/M7-13 历史说明统一为「文件 sink 已于 M7-16 交付（Node 入口）；剩余仅快照压缩可选；浏览器端下载未提供」。
4. **Minor 4（数字）**：`MILESTONE-M7.md` raw 余量 143,385 → **142,517 B**；wasm 类数 51 → **52**（`MILESTONE-M7.md`、`docs/00`）；spec「两个 WeakMap」→ 三个。
5. **Nit 1**：全仓回填 `849923c` + 审查结论（README、`docs/00` §3z/头部/进度、`docs/MILESTONE-M7.md`、`docs/02`、spec）。
6. **Nit 2**：`tests/js/m7_recorder_file_sink.test.ts` 错误矩阵补 `sink: ""`、函数、Symbol；浏览器入口新增**动态 import（不 init）+ `Model.prototype.recorder.call({}, {sink})` 实际拦截**断言 `name === "FeaError"`、`code === "badArgs"`、消息。
7. **Nit 3**：`flushSink` 改用 `Object.defineProperty(Recorder_.prototype, "flushSink", { ..., enumerable: false })`。

### 修订后复验（父代理实测，2026-12-22）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **654 passed / 0 failed / 2 ignored** · `pnpm test` **45 files / 385 tests** · examples **43/43**（`recorder_file_sink.js` 34/34）· `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- wasm 未变：raw **1,430,347 B** / Node zlib gzip-9 **491,552 B**（gzip 余量 20,448 B ≈4.0%；raw 余量 142,517 B）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-16-2026-12-22.md`；审查修订提交紧随 `849923c`（见 `git log`）。
