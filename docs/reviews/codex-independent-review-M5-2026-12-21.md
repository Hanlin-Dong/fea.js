# M5 独立 codex 审查报告（2026-12-21）

- 审查对象：提交 `3fec497`（M5：WASM 绑定复核 + `apps/web` 前端模拟器 v0.1）
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），**只读约定**（不得改动仓库；禁止重写 dist/截图/文档站）
- 元信息：`PRE 3fec497 dirty=0` · `POST 3fec497 dirty=0` · `CODEX_EXIT=0` · tokens used 377,079
- prompt / 输出存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M5_{prompt.md,out.txt,meta.txt}`
- 审查范围：`packages/fea.js/scripts/build.mjs`（浏览器入口 `init` 重名修复 + node `init` no-op + d.ts）· `apps/web` 全部（`main.js` · `worker.js` · `viewer.js` · `style.css` · `examples/*` · `playwright.config.js` · `e2e/simulator.spec.js` · `scripts/check-budget.mjs` · `README.md` · `index.html` · `package.json`）· 根 `package.json`/`pnpm-lock.yaml`/`.gitignore` · `docs/images/m5-simulator.png` · `docs/specs/M5-wasm-web-simulator.md` · `docs/00` §3h · `README.md` · `docs/guide/*` · `site/*`

## 审查结论（codex 原文）

**基本正确，但有 2 处 major 需修订（高置信）**。0 blocker · 2 major · 12 minor · 3 nit。

### Major

1. **WebGL 不可用时降级路径丢弃数值结果**（`apps/web/src/main.js:305-307`、`:320`、`:445`）：`handleResult()` 在 `!viewer || !viewer.ok` 时直接 `showError({code:"noWebGL"})` 并 return，`renderSummary()` 位于其后永不执行；fallback 文案却称「脚本仍可运行并查看数值结果」，文档也如此承诺。建议：`renderSummary()`/`debug.lastRun`/成功状态与 `viewer.setScene()` 解耦，无 WebGL 时仅跳过 3D 绘制并保留降级提示；补无 WebGL 的 E2E。
2. **干净检出下 `pnpm test:e2e` 不能自举**（`apps/web/package.json:10`、`.gitignore:4`、`packages/fea.js/package.json:15-16`、spec `:242`）：`test:e2e` 只 `pnpm build && playwright test`（仅构建 `apps/web`）；`fea.js` 包 exports 指向 gitignore 的 `packages/fea.js/dist`，且无 prepare/postinstall 自动构建。建议：先检查/构建 `packages/fea.js` release dist，或缺失时给出明确构建前置命令并失败；同步修正 spec/README 的可复现性说明。

### Minor（12）
1. Worker 无超时/取消/重启：`main.js:72-78,347-360,450-483`、`worker.js:88-98`——死循环脚本永久锁住 UI；建议加超时 + `terminate()`/重建或取消按钮，至少写入已知限制。
2. E2E 动画断言部分恒真：`viewer.js:493-509` `tick()` 无场景也递增 `framesRendered`；`simulator.spec.js:28-30,112-126` 暂停断言只看 UI 属性；建议仅活动场景计数，并断言暂停冻结/恢复推进。
3. E2E 每次运行覆盖受跟踪的 `docs/images/m5-simulator.png`（`simulator.spec.js:9,130-132`、spec:187），文档未提示会变脏；建议默认写 `test-results/` 或经环境变量/单独脚本生成。
4. 覆盖审计「公开方法/getter 缺口 0」按字面不成立：wasm 原始 d.ts 仍有 `free()`、底层 `Model.add*` 等方法（spec:39,270）；建议改写为「facade 暴露 API 覆盖 0 缺口」并列出排除项。
5. Three 共享几何/材质被 `disposeObject()` 一并 dispose（`viewer.js:43-53,83-105,176-180,521-524`）；建议打共享标记跳过，并在页面卸载时 `viewer.dispose()`。
6. 场景校验遗漏 `z` 有限性、`frames[].u` 长度与有限性（`main.js:153-185`、`viewer.js:186-212,214-233`）；异常数据可流入相机/几何。
7. 相机退化包围盒与窄纵横比（`viewer.js:144-163,219`）：极小模型（尺寸 1e-6、相机距 ≥1）几乎不可见；未按水平 FOV 计算距离。
8. 调试状态/可访问性：零位移场景 `maxDisp` 报 `0.1*modelSize` 而非 0；`__feajsDebug.ready` 模块初始化即硬编码 true；`clearSceneView()` 未同步播放按钮；canvas 缺 `role="img"`。
9. 窄屏（≤640px）`.viewport-controls` 不换行，320–375px 会溢出裁切（`style.css:939-962,420-425,513-529`）。
10. 荷载箭头展示参考/组合荷载而非逐帧实际荷载（`example3_1.js:58-63,100-102`、`example3_3.js:58-66`），可能误导；建议 schema/UI 明确「参考荷载」。
11. 文档状态过期/不准确：spec:3/201、`docs/00:332,342` 仍写「待提交/改动未提交」（实际 `3fec497`）；`site/index.md:30` 称「3D 框架 pushover 动画」（实际 3.3 是 4 步 LinearSeries；pushover 是 3.1）；`site/guide/simulator.md:63` 类型列表等；spec:236 表述澄清。
12. E2E 硬编码 `channel: "msedge"`（`playwright.config.js:13`）；spec:241-242 虽提到 Windows 系统 Edge，但仍称「干净环境可重复」；建议可配置并明确前置。

### Nit（3）
- `vite.config.js` 未说明 `base`（`/assets/...` 绝对路径，仅根路径部署）。
- `worker.js` `toPlain()` 仅限递归深度 16，spec「防过大结构」宜改「防深层递归/循环」。
- `index.html` canvas 仅 `aria-label`，缺 `role`/键盘替代。

## 独立验证（codex 实测）

- `PRE/POST HEAD=3fec497 dirty=0`；`cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **283 passed / 0 failed**。
- `env -u NODE_OPTIONS pnpm test` **25 files / 156 tests passed**；examples **25/25**；`node --check dist/index.js`、`dist/fea.js` ✓。
- `pnpm --filter feajs-web check:budget`：wasm-web / wasm-node raw **979,093 B**、zlib gzip-9 **345,230 B** 通过；命令行 `gzip -9` **343,131 B**（与 spec 一致）。
- 绑定独立实验：Node 入口 50 个导出（41 wasm 类 + 7 facade 类 + `init` + `version`）；Node `init()` 返回 `undefined`；web 入口 `init()` 包装后可注册构造器。
- 只读核对 `apps/web/dist`：主 bundle `index-*.js` 3.39 MB、`editor.worker` 340,218 B、求解 worker 66,581 B、wasm 979,093 B、CSS 106,365 B；`index.html` 引用存在；`git ls-files` 未跟踪 dist/test-results/playwright-report；截图 PNG 1440×900、312,193 B（Example 3.3 第 4/5 帧 + 结果面板）。
- `grep -rn "codex|审查|M[0-9]-" site --include=*.md` 无匹配；`git show --check 3fec497` 无空白错误。
- 未验证（只读约束）：未重跑 `pnpm build:js` / `build:release` / `pnpm --filter feajs-web build` / `test:e2e` / `docs:build`；未在真实浏览器验证 WebGL 不可用、窄屏、OrbitControls、跨浏览器。

## 处理与修订记录（2026-12-21）

2 major + 12 minor + 3 nit 全部处理（详见 spec §12「审查修订」与 `docs/00` §3h；修订提交紧随 `3fec497`）：

1. **Major 1（WebGL 降级）**：`main.js` `handleResult()` 解耦——无论 viewer 是否可用，均 `renderSummary()`、`debug.lastRun`、成功状态；无 WebGL 仅在视口显示降级提示并跳过 3D；新增 E2E「无 WebGL 时结果面板仍显示数值且状态 ok」。
2. **Major 2（自举）**：新增 `apps/web/scripts/ensure-fea-dist.mjs`（检查 `packages/fea.js/dist` 必需文件；缺失则打印 `pnpm --filter fea.js build:release` / `pnpm build:js` 指引并退出 1）；`test:e2e = node scripts/ensure-fea-dist.mjs && pnpm build && playwright test`；根 `build:js:release` 脚本；spec/README 写清干净环境顺序（install → build:js:release → test:e2e）与 Windows+Edge 前置。
3. **Minor 1（超时）**：Worker 运行超时（默认 30 s，`window.__feajsTimeoutMs` 可覆盖）→ `terminate()` + 重建 worker（重新 ready 握手）→ 显示 `FeaError`（`code="timeout"`）→ UI 恢复；E2E 覆盖死循环超时恢复。
4. **Minor 2（动画断言）**：`framesRendered` 仅在活动场景渲染时递增；E2E 增加暂停冻结（500 ms 计数不变）/恢复增长断言。
5. **Minor 3（截图）**：默认写 `apps/web/test-results/m5-simulator.png`（gitignore）；仅 `FEAJS_DOCS_SCREENSHOT=1` 时写 `docs/images/m5-simulator.png`（本次已重新生成）；文档写清。
6. **Minor 4（审计口径）**：spec 改为「facade 暴露 API（`index.d.ts`）0 缺口；wasm 原始 d.ts 的 `free()`/底层 `Model.add*` 等不在审计范围（显式排除）」。
7. **Minor 5（Three 资源）**：共享 geometry/material 打标跳过 `disposeObject()`；`pagehide`/`beforeunload` 调 `viewer.dispose()`。
8. **Minor 6（场景校验）**：`validateScene()` 校验 `z` 有限（缺省 0）、`frames[].u` 长度 `nodes.length * ndf` 且全有限、`ndf` 正整数；非法场景 → `badArgs` 错误框且不崩。
9. **Minor 7（相机）**：极小/零尺寸模型用固定单位尺度与距离；按水平/垂直 FOV 较小者算相机距离。
10. **Minor 8（调试/可访问性）**：`__feajsDebug.ready` boot 完成才 true；零位移 `maxDisp=0`；`clearSceneView()` 同步播放按钮；canvas `role="img"`。
11. **Minor 9（窄屏）**：≤640px 控件换行/压缩，320–375px 不裁切。
12. **Minor 10（荷载箭头）**：图例/文档改为「参考荷载」；schema/guide 说明逐帧实际荷载可能随 `DisplacementControl`/序列变化。
13. **Minor 11（文档）**：spec 状态/提交/审查修订；`docs/00` §3h 记录 `3fec497` + 审查结果；`site/index.md` 示例描述改正；`site/guide/simulator.md` 类型列表同步；README 更新。
14. **Minor 12（msedge）**：`channel: process.env.PLAYWRIGHT_CHANNEL || "msedge"`；文档标注 Windows + 系统 Edge 前置与跨 OS 说明。
15. **Nit**：`vite.config.js` base 说明；`toPlain` 措辞改「防深层递归/循环」；canvas `role="img"`。

### 修订后复验

（见提交终报与 `docs/00` §3h：`pnpm --filter feajs-web build` ✓（主 JS 3,389.78 kB / gzip 868.69 kB）· `test:e2e` **10 passed / 0 failed（2.7–3.0 min）**（默认运行后 `docs/images/m5-simulator.png` 哈希不变；`FEAJS_DOCS_SCREENSHOT=1` 重新生成 1440×900 / 311,952 B）· `ensure-fea-dist.mjs` dist 存在 exit 0、缺失模拟 exit 1 · `check:budget` raw 979,093 B / zlib gzip 345,230 B ✓ · `pnpm test` 25 files/156 ✓ · examples 25/25 ✓ · `docs:build` ✓ · Rust 283 ✓ · `site/` 无内部字样 ✓。）
