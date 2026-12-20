# fea.js

> **状态：M5 完成（2026-12-21）** —— M1 ✅ · M2 ✅（`9160d8e` … `40c5321`；里程碑报告 [`docs/MILESTONE-M2.md`](docs/MILESTONE-M2.md)）· M3 ✅ 动力时程（里程碑报告 [`docs/MILESTONE-M3.md`](docs/MILESTONE-M3.md)）· M4 ✅ 连续体与壳（M4-01 2D 连续体 · M4-02 3D 实体 + SSP · M4-03 壳 `ShellMITC4` + `ElasticMembranePlateSection` + `rigidDiaphragm` + Example 7.1/壳剪力墙 · M4-04 收尾；里程碑报告 [`docs/MILESTONE-M4.md`](docs/MILESTONE-M4.md)；Rust **283** / vitest **25 files·156** / examples **25** / goldens **20**）· **M5 ✅ WASM 绑定复核 + 前端模拟器 v0.1**（`apps/web`：Worker wasm 求解 + Monaco 编辑器 + Three.js 变形动画 + 4 个内置示例 + Playwright E2E **10/10**（含无 WebGL 降级 / Worker 超时重启 / 暂停冻结）；wasm release raw **979,093 B** / Node zlib gzip-9 **345,230 B**（≤1.5 MiB / ≤512,000 B）；截图 [`docs/images/m5-simulator.png`](docs/images/m5-simulator.png)；规格 [`docs/specs/M5-wasm-web-simulator.md`](docs/specs/M5-wasm-web-simulator.md)；独立审查 2 major + 12 minor + 3 nit 已修订）；下一步 **M6 插件体系**。进度见 [`docs/00-开发路径.md`](docs/00-开发路径.md) §3h。
> **产品名：`fea.js`**（npm 包 `fea.js`，Rust crate 前缀 `feajs-`；内部代号 `OpenSeesRust` 已弃用）。
> **商业路线**：目标商用 → 内核 **clean-room 独立实现**（不复制、不逐行翻译 OpenSees 源码）。
> **只做 JS 直调类 API**：不做 OpenSeesPy 兼容层、不做命令解析器、不做 Python 绑定。

用 Rust 重写 OpenSees 的「可计算内核子集」→ 编译到 WASM → npm 包 **`fea.js`**：
**在浏览器里 `new Model()` 就能建模、求解、取结果的有限元库**。前端模拟器（`apps/web`）是它的第一个消费者。

```js
import { Model, Elastic, Truss } from "fea.js";

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 100, 0), n3 = m.addNode(3, 200, 0);
n1.fix("ux", "uy");
m.addElement(new Truss({ i: n1, j: n2, A: 10, material: new Elastic({ E: 29000 }) }));
m.addElement(new Truss({ i: n2, j: n3, A: 10, material: new Elastic({ E: 29000 }) }));
m.plainPattern().nodalLoad(n3, { fx: 10 });
const r = m.analysis("static").run(1);   // { ok: true, steps: 1 }
n3.disp();                                // Float64Array(2)
```

## 文档

| 文件 | 内容 |
|---|---|
| [`docs/00-开发路径.md`](docs/00-开发路径.md) | **交接/进度**：定案一览、文档地图、M0 checklist、环境备忘、下一步 |
| [`docs/01-OpenSees-仓库分析.md`](docs/01-OpenSees-仓库分析.md) | 上游 `OpenSees/OpenSees` @ v3.8.0 的结构分析：模块表、LOC 实测、类统计、核心抽象、命令层、数值库、测试资产、许可证 |
| [`docs/02-feajs-开发计划.md`](docs/02-feajs-开发计划.md) | **v0.2 开发计划**：目标/边界、总体架构（所有权模型、trait、分析主循环、JS 类 API、wasm-bindgen、插件体系、前端）、M0–M7 路线图、测试策略、风险、工时、第一周 checklist、频次选型 |
| [`docs/03-商用路线-CleanRoom与改名.md`](docs/03-商用路线-CleanRoom与改名.md) | 商用合规：许可证官方口径、clean-room 规则、改名决策（已定 `fea.js`）、增量工作清单 |
| [`docs/04-feajs-JS-API设计.md`](docs/04-feajs-JS-API设计.md) | JS 类 API 设计草案（ADR-0003）：10 条原则、类总览、三段可运行示例、与 OpenSeesPy 的术语对照、待定问题 |
| [`docs/05-GPU-WebGPU-加速路线.md`](docs/05-GPU-WebGPU-加速路线.md) | 能否用浏览器 GPU 加速：WebGPU 支持现状、WGSL 无 f64 → 混合精度方案、适合/不适合 GPU 的内核、量级估算、`gpuCg` 接入设计、M8 路线（spike 先行） |
| [`docs/06-Rust科学计算库与WebGPU对比.md`](docs/06-Rust科学计算库与WebGPU对比.md) | 成熟 Rust 科学计算库（faer / nalgebra / ndarray / sprs / diffsol…）盘点与 WebGPU 的对比：**v0.1 全用 faer（删掉自写 banded/skyline）**，GPU 仍是 M8 可选 |
| [`docs/roadmap.html`](docs/roadmap.html) | 一页纸可视化路线图（在预览窗格中打开） |
| [`docs/specs/M2-02-steel01-newton.md`](docs/specs/M2-02-steel01-newton.md) | **M2-02 spec**：Steel01 本构（随动硬化）+ Newton-Raphson / ModifiedNewton + 收敛判据 |
| [`docs/specs/M2-03-fiber-section-moment-curvature.md`](docs/specs/M2-03-fiber-section-moment-curvature.md) | **M2-03 spec**：Concrete01（Kent–Scott–Park + Karsan–Jirsa）+ 纤维截面 + ZeroLengthSection + DisplacementControl + MomentCurvature |
| [`docs/specs/M2-04-disp-beam-column-2d.md`](docs/specs/M2-04-disp-beam-column-2d.md) | **M2-04 spec**：DispBeamColumn2D 位移法纤维梁 + Legendre/Lobatto 积分 + CircPatch + pushover golden |
| [`docs/specs/M2-05a-materials-elasticpp-steel02.md`](docs/specs/M2-05a-materials-elasticpp-steel02.md) | **M2-05a spec**：ElasticPP + Steel02（Giuffré–Menegotto–Pinto） |
| [`docs/specs/M2-05b-force-beam-and-pdelta.md`](docs/specs/M2-05b-force-beam-and-pdelta.md) | **M2-05b spec**：ForceBeamColumn2D（力法纤维梁，状态确定内迭代）+ PDelta2D 几何变换 |
| [`docs/specs/M2-06-elastic-beam-3d.md`](docs/specs/M2-06-elastic-beam-3d.md) | **M2-06 spec**：ElasticBeamColumn3D + Linear3D（vecxz）3D 线弹性梁柱 |
| [`docs/specs/M2-05c-concrete02.md`](docs/specs/M2-05c-concrete02.md) | **M2-05c spec**：Concrete02（Kent–Scott–Park + 线性受拉软化 + 循环退化） |
| [`docs/specs/M2-01-elastic-beam-2d.md`](docs/specs/M2-01-elastic-beam-2d.md) | **M2-01 spec**：弹性梁柱 2D（Euler–Bernoulli + `Linear2D` 变换 + 基本系统） |
| [`docs/specs/M3-01-newmark-transient-core.md`](docs/specs/M3-01-newmark-transient-core.md) | **M3-01 spec**：Newmark 动力时程核心（节点质量 · Rayleigh 阻尼 · `analysis("transient")`） |
| [`docs/specs/M3-02-element-mass.md`](docs/specs/M3-02-element-mass.md) | **M3-02 spec**：单元质量（`Truss` / `ElasticBeamColumn2D` 的 `rho` + 集中/一致质量） |
| [`docs/specs/M3-03-excitation-and-time.md`](docs/specs/M3-03-excitation-and-time.md) | **M3-03 spec**：`UniformExcitation` + `Path` / `Trig` 时程序列 + `loadConst` / `setTime` |
| [`docs/specs/M3-04-diagnostics-recorder-export.md`](docs/specs/M3-04-diagnostics-recorder-export.md) | **M3-04 spec**：诊断（`a.iterations()` / `a.testNorms()` / `a.time`）· `recorder` · `massMatrix()` · 性能（带状 LU、`TransientContext`、合并装配；1000 dof × 1000 步基准） |
| [`docs/specs/M4-01-ndmaterial-2d-continuum.md`](docs/specs/M4-01-ndmaterial-2d-continuum.md) | **M4-01 spec**：`NDMaterial` + `ElasticIsotropic` + 2D 连续体（`FourNodeQuad` / `Tri31`）+ `eleLoad`（体/边）+ `stress()/strain()` + Example 6.1 |
| [`docs/specs/M4-02-3d-solid-ssp.md`](docs/specs/M4-02-3d-solid-ssp.md) | **M4-02 spec**：3D 实体（`Brick` / `SSPbrick`）+ `SSPquad` 单点稳定化 + 3D `eleLoad`（体/面）+ 3D `stress()/strain()` + Example 8.1 |
| [`docs/specs/M4-03-shell-mitc4-rigid-diaphragm.md`](docs/specs/M4-03-shell-mitc4-rigid-diaphragm.md) | **M4-03 spec**：`ShellMITC4` 平壳（MITC4 假定剪切 + 钻转稳定化）+ `ElasticMembranePlateSection` + `rigidDiaphragm`（静力主从变换）+ Example 7.1 / 壳剪力墙 golden + stress/strain 自定定义 |
| [`docs/specs/M5-wasm-web-simulator.md`](docs/specs/M5-wasm-web-simulator.md) | **M5 spec**：WASM 绑定复核（`init` 同构导出 + 浏览器入口重名修复 + 41 类/d.ts 审计）+ 前端模拟器 v0.1（Worker 协议/超时重启 · 场景 schema/校验 · 4 示例 · Three.js 动画/相机 · Monaco · WebGL 降级 · E2E 10 项 · wasm 体积预算实测 · 审查修订 · 偏差） |
| [`apps/web/`](apps/web/README.md) | **浏览器模拟器 v0.1**（Vite + Monaco + Three.js + Worker）：4 个示例脚本 · Playwright E2E 10 项（默认系统 Edge `msedge`，`PLAYWRIGHT_CHANNEL` 可覆盖）· `ensure-fea-dist` 前置检查 · wasm 体积预算脚本 |
| [`docs/images/m5-simulator.png`](docs/images/m5-simulator.png) | 模拟器截图（Example 3.3 3D 框架变形动画，1440×900，Playwright 实拍） |
| [`docs/specs/M1-01-truss-elastic-static.md`](docs/specs/M1-01-truss-elastic-static.md) | **第一份实现 spec**：Truss + Elastic + Static（公式/出处、符号约定、solver 映射、测试向量） |
| [`docs/MILESTONE-M1.md`](docs/MILESTONE-M1.md) | **M1 里程碑报告**：实现清单、对拍数字、OpenSees 语义对齐、已知缺口、复现命令 |
| [`docs/MILESTONE-M2.md`](docs/MILESTONE-M2.md) | **M2 里程碑报告**：8 片总览（材料 Concrete01/02·Steel01/02·ElasticPP / 纤维截面 / 位移法·力法纤维梁 / PDelta / 3D 弹性梁）、对拍数字汇总、语义对齐、缺口 backlog |
| [`docs/MILESTONE-M3.md`](docs/MILESTONE-M3.md) | **M3 里程碑报告**：4 片总览（Newmark 动力核心 / 单元质量 / 地震动激励+时序+loadConst / 诊断·recorder·矩阵导出·性能）、对拍汇总、OpenSees 不跟随项、性能实测（1000 dof×1000 步 wasm 1.2–1.8 s < 2 s）、缺口 backlog、独立审查修订 |
| [`docs/guide/`](docs/guide/README.md) | **用户文档**（将来做成文档站）：快速上手 · 概念 · `Model`/`Node` · `Elastic`/`ElasticIsotropic`/`ElasticMembranePlateSection` · `Truss`/`FourNodeQuad`/`Tri31`/`SSPquad`/`Brick`/`SSPbrick`/`ShellMITC4` · 分析（含 `rigidDiaphragm`）· 示例 |
| [`site/`](site) | **用户文档网站（VitePress）**：快速上手 · 概念 · API 参考（Model/材料/单元/分析）· 示例 · 关于 —— `pnpm docs:dev` 本地预览、`pnpm docs:build` 静态构建 |
| [`docs/adr/`](docs/adr) | ADR 0001 所有权（arena+Tag）· 0002 数值层（faer）· 0003 JS 类 API · 0004 wasm 绑定 |

## 一分钟版本

- **唯一的对外接口是 JS 类 API**：`new Model({ndm, ndf})` → `m.addNode(...)` → `m.addElement(new Truss({...}))` → `m.analysis("static", {...}).run(1)`。
  wasm-bindgen 导出类 + 薄 TS facade；`Float64Array` 返回值；`FeaError` 异常；无全局单例、无命令解析器、无 Python 绑定。
- **策略**：纵向切片 + 测试阶梯（L0–L6，自写）+ OpenSeesPy 数值对拍（golden，仅开发环境）+ trait 为轴 / 插件为翼。
- **里程碑**：M0 基建（1.5 周）→ M1 静力线弹性骨架（3）→ M2 梁/纤维截面（4）→ M3 动力时程（3）→ M4 连续体（4.5）→ M5 WASM + 前端 v0.1（4）→ M6 插件（3，+M6.5 save/restore）→ M7 扩展 backlog。
- **工期**：单人全职 ≈ **23 周**（含 20% 缓冲 ≈ 28 周）到 v0.1。
- **数值栈**：v0.1 全用成熟库——**faer 0.24**（sparse LU/LLT/LDLT + AMD、dense LU；纯 Rust、f64、可 wasm）+ 自写对角/CG 小核；自写 banded/skyline 原本删掉（06 文档），M3-04 为性能给 `bandGeneral` 加回自写**带状 LU** 快速路径（超带宽上限回退 faer sparse LU，见 ADR-0002 修订）。
- **GPU**：v0.1 不做（wasm SIMD128 + faer 纯 Rust 稀疏直接解）；**M8 后置**——WebGPU 混合精度（CPU f64 外层 + GPU f32 PCG/SpMV/显式动力学），spike 达标才立项，见 05 文档。
- **红线**：许可证是 UC Regents 非商业许可（内部使用可以、销售要 UC OTL 授权）→ **只能 clean-room 重写**、对外不叫 OpenSees；
  NaN 输入抛 `FeaError("nonFinite")` 而不是崩溃；未实现的选项/类型抛 `FeaError("badArgs")`，绝不静默忽略。

## 进度（M0 · 2026-12-18）

- ✅ 工具链：rustc/cargo **1.100.1**（x86_64-pc-windows-gnu）· `wasm32-unknown-unknown` · rustfmt/clippy · **wasm-pack 0.15.2** · **wasm-bindgen 0.2.130** · pnpm 12.15.0
- ✅ workspace：11 个 `feajs-*` crate（`feajs-core` 有 Tag/Vector/Matrix/FeaError/Response/LogSink）· CI 文件 · 4 篇 ADR · `CONTRIBUTING.md`
- ✅ npm 包 `fea.js`：`import { version } from "fea.js"` → `0.1.0-dev`（node 实测）· `apps/web` Vite hello（真实浏览器里 wasm 加载成功）
- ✅ oracle：Python 3.12 venv + openseespy **3.8.0** → `oracle/gen.py` + `L1_example1_1` → **`tests/golden/L1_example1_1.json`**
- ✅ 第一份 spec：`docs/specs/M1-01-truss-elastic-static.md`
- ✅ faer 0.24 wasm spike（+255 KB / 10k DOF 0.11 s / 100k DOF 1.5 s）→ `docs/adr/0002-numerics-faer.md`
- ✅ **M1 完成**：2D/3D `Truss` + `Elastic` + 线性静力（6 直接法过 golden）· 多步 LoadControl + `LinearSeries`/`ConstantSeries` · 查询 API（`isFixed` / `force` / `systemMatrix`）· `LoadControl`/`Linear` 对象 · **vitest 26** / Rust **37** tests · `examples/` 4 个 · `docs/guide/` 8 页 + `docs/MILESTONE-M1.md`；rcm 暂缓 → 下一步 M2
- ✅ **M2 完成（2026-12-19）**：M2-01 `ElasticBeamColumn2D` + `Linear2D` · M2-02 `Steel01` + `NewtonRaphson`/`ModifiedNewton` · M2-03 `Concrete01` + `FiberSection`/`RectPatch`/`StraightLayer` + `ZeroLengthSection` + `DisplacementControl` → MomentCurvature golden · M2-04 `DispBeamColumn2D` + `Legendre`/`Lobatto` + `CircPatch` → pushover golden · M2-05a `ElasticPP` + `Steel02` · M2-05b `ForceBeamColumn2D` + `PDelta2D` · M2-05c `Concrete02` · M2-06 `ElasticBeamColumn3D` + `Linear3D` → 3D golden · M2 收尾时 Rust **147** / vitest **14 files·74 tests** · `examples/` 12 个
- ✅ **M3 完成（动力时程）**：M3-01 ✅ Newmark 核心（`Node.mass` · `n.vel()/n.accel()` · `Model.rayleigh({ alphaM, betaK })` · `new Newmark({gamma,beta})` · `m.analysis("transient", { dt, … })`；golden `L3_newmark.json`）· M3-02 ✅ 单元质量（`Truss` / `ElasticBeamColumn2D` 的 `rho` + `consistent`；golden `L3_element_mass.json`）· M3-03 ✅ 地震动激励（`m.uniformExcitation({ direction, series })` · `Path` / `Trig` 时程序列 · `m.loadConst` / `m.setTime`；golden `L3_excitation.json`）· M3-04 ✅ 诊断 / 记录 / 导出 / 性能（`a.iterations()` · `a.testNorms()` · `a.time` · `m.recorder(...)`（节点 disp/vel/accel/reaction、单元 axialForce；`values()/times()/toCSV()/clear()`）· `m.massMatrix()` · `bandGeneral` 带状 LU 快速路径 · 1000 dof × 1000 步 Newmark 基准 wasm 实测 **1.2–1.6 s** < 2 s）· **M3 遗留清理完成（2026-12-20，§3f）**：M3-05 HHT-α / TRBDF2 积分器 + Rayleigh 4 项（`alphaM/betaK/betaKinit/betaKcomm`；golden `L3_integrators.json` 13 case）· M3-06 `EnvelopeRecorder`（`max/min/absMax` + 首次时刻、`m.envelopeRecorder(...)`）+ `systemMatrix`/`massMatrix` 二进制 COO 导出（`ArrayBuffer`）· M3-07 单元质量补全（`ElasticBeamColumn3D` / `DispBeamColumn2D` / `ForceBeamColumn2D` 的 `rho` + `consistent`；golden `L3_element_mass_completion.json` 7 case）· M3-08 wasm 时程性能优化（1000 dof × 1000 步 Newmark：truss 中位 **710 ms** / frame 中位 **649 ms**，< 1 s 目标达成）→ 现 **Rust 225 / vitest 21 files·118 tests** · `examples/` 19 个 · goldens 17 · `benches/perf_m3.mjs`
- ✅ **M4-01（2D 连续体）**：`NDMaterial` + `ElasticIsotropic` + `FourNodeQuad` / `Tri31` + `eleLoad`（`bodyForce` / `surfaceLoad`）+ `stress()/strain()` + Example 6.1 → golden `L4_continuum_2d.json`（9 case，rtol 1e-9）· patch test ≤1e-12 → 现 **Rust 245 / vitest 22 files·126 tests** · `examples/` 21 个 · goldens 18
- ✅ **M4-02（3D 实体 + SSP）**：`Brick`（2×2×2 Gauss）· `SSPbrick`（单点 + 增强假定应变稳定化）· `SSPquad`（2D 单点 + 沙漏稳定化）· 3D `eleLoad`（`bodyForce` / `surfaceLoad face 1..6`；`edge|face` 同义互斥）· 3D `stress()/strain()`（Brick 48 / SSPbrick 6 / SSPquad 3）· Example 8.1（3D 砖悬臂 2×2×6）→ 刚度提取对 OpenSees 3.8 逐元最大相对差 3.8e-16；golden `L4_continuum_3d.json`（9 case，rtol 1e-9）· patch test ≤1e-12 → 现 **Rust 264 / vitest 23 files·134 tests** · `examples/` 23 个 · goldens 19（已审查并修订，见 `docs/reviews/codex-independent-review-M4-02-2026-12-20.md`）
- ✅ **M4-03（壳 + 刚性隔板）**：`ElasticMembranePlateSection` · `ShellMITC4`（膜 + Mindlin–Reissner 板弯 + MITC4 假定横向剪切 + 钻转稳定化；2×2 Gauss；`stress()/strain()` 4 GP × 6 广义量）· 壳 `eleLoad`（`bodyForce` / 整面 `surfaceLoad`，可省略 `edge/face`）· `rigidDiaphragm`（`direction` 1/2/3 或 `"x"/"y"/"z"`，静力主从变换 `K_r=TᵀKT`；`transient` / `DisplacementControl` → `unimplemented`）· Example 7.1（3D 曲面壳屋顶 8×2，27 节点/16 单元，5 步）与壳剪力墙 → golden `L4_shell.json`（8 case，rtol 1e-9）· 探针 `systemMatrix()` vs OpenSees 提取 24×24 刚度逐元最大相对差 `1.676e-14` → 现 **Rust 283 / vitest 25 files·156 tests** · `examples/` 25 个 · goldens 20（已审查并修订，见 `docs/reviews/codex-independent-review-M4-03-2026-12-21.md`）
- ✅ **M5 完成（WASM 绑定复核 + 前端模拟器 v0.1，2026-12-21）**：
  - 绑定复核：`packages/fea.js` 浏览器入口 `init()` 与默认导入重名 → 默认导入改名 `__wasmInit`（`dist/fea.js` 变为可解析 ESM）；node 入口补同构 `export const init = async () => {}`；`index.d.ts` 补 `export declare function init(input?: any): Promise<any>`；审计 41 个 wasm 类全部在 node/web 入口 re-export 且在 `index.d.ts` 声明（+ 7 个 facade 规格类，共 48 类）；**facade 暴露 API（`index.d.ts`）0 缺口**（wasm 原始 d.ts 的 `free()`、底层 `Model.add*`、`Node.__fix` 等 53 个名称差异属生命周期/内部/底层分发，显式排除）。**未新建 `wasm-bindgen-test` 套件**：L1–L4 golden 由 `pnpm test` 的 vitest（node wasm）全绿覆盖。
  - 模拟器（`apps/web`）：Vite 8 + `three@0.187.0` + `monaco-editor@0.58.0` + `@playwright/test@1.66.1`；Worker（module，`import * as fea from "fea.js"; await init()`，`AsyncFunction("fea", code)` 执行脚本并结构化回传 + 过期 id 忽略；运行超时 30 s（`window.__feajsTimeoutMs` 可覆盖）→ `terminate()` + 重建；`toPlain` 深度上限 16 防深层递归/循环）；Monaco 暗色主题 + `Ctrl/⌘+Enter`；Three.js 视图（节点/梁柱圆柱/连续体线框/支座锥/荷载箭头（参考荷载）/网格坐标轴/OrbitControls/自动缩放 10%；共享几何/材质打标跳过清场 dispose；页面卸载 dispose；退化模型固定单位尺度 + 水平/垂直 FOV 较小者取景）；变形动画（播放暂停/帧计数/缩放滑杆 ×0–×3/ResizeObserver；`framesRendered` 仅活动场景递增，`sceneFramesRendered` 暂停冻结/恢复增长）；结果面板与错误框（`FeaError` name/code/message + 调用栈；场景校验 `badArgs`）；**无 WebGL 时仅跳过 3D，数值结果/成功状态照常**；`window.__feajsDebug`（`ready` boot 完成才 true、`sceneFramesRendered` 等）/ `window.__feajsEditor`；canvas `role="img"`。
  - 示例库 4 个：Example 1.1（2D 三杆桁架，4 节点/3 单元，节点 4 ux `0.5300927771322838`、uy `-0.17789363846931777`）· Example 3.1（2 层 2 跨钢框架 pushover，9 节点/10 单元，20 步 / 22 帧，顶点 ux `2.000000`，末步基底剪力 `1016.36`）· Example 3.3（3D 2 层 2 跨空间框架，27 节点/42 单元，4 步 / 5 帧，顶点节点 27 `[0.284899, 0, -0.032171]`，`|u|=0.286710`）· Example 6.1（2D 实体简支梁 8×2，27 节点/16 单元，节点 5 `[1.045290e-2, -3.235626e-2]`、节点 23 `[1.045290e-2, -3.235861e-2]`）。
  - E2E（`apps/web/e2e/simulator.spec.js`，10 tests）：**10 passed / 0 failed**（`pnpm --filter feajs-web test:e2e`，默认系统 Edge `msedge` headless + SwiftShader WebGL，约 2.7–3.0 min；可用 `PLAYWRIGHT_CHANNEL` 覆盖）。覆盖页面加载（含 375 px 窄屏控制条不溢出）、Example 1.1/3.1/3.3/6.1、错误处理与场景校验、无 WebGL 降级、Worker 超时重启、编辑器改脚本、快捷键+滑杆；Example 3.3 暂停 500 ms 断言 `sceneFramesRendered`/`frame` 冻结、恢复后继续增长。默认截图写 `apps/web/test-results/m5-simulator.png`（gitignore），仅 `FEAJS_DOCS_SCREENSHOT=1` 才更新 `docs/images/m5-simulator.png`（Example 3.3 变形动画第 4/5 帧，1440×900，本次已重新生成）。`test:e2e` 先运行 `scripts/ensure-fea-dist.mjs` 检查 `packages/fea.js/dist`（缺失时打印 `pnpm build:js:release` 等前置命令并退出 1）；`webServer` 需 `--host 127.0.0.1`（默认 `localhost` 在 Windows 仅 IPv6 会导致 Playwright 轮询超时）。
  - 体积预算（`pnpm check:budget`）：wasm-web / wasm-node raw **979,093 B**（≤1,572,864）· Node zlib gzip-9 **345,230 B**（≤512,000；命令行 `gzip -9` 343,131 B）；web 构建 wasm 979.09 kB（gzip 348.86 kB），主 JS chunk 3,389.78 kB（gzip 868.69 kB，Monaco+Three），editor worker 340.21 kB，求解 worker 66.58 kB，CSS 106.55 kB（gzip 17.86 kB）。`pnpm test` 仍 **25 files / 156** · examples **25/25** · Rust **283**。
  - 文档：`docs/specs/M5-wasm-web-simulator.md` · `docs/guide/simulator.md` + `site/guide/simulator.md`（VitePress 侧栏/首页入口）· `apps/web/README.md` · `docs/00` §3h。
- 详细 checklist 与踩坑：`docs/00-开发路径.md`
