# fea.js 用户文档（Guide）

> **面向用户的文档网站**已建在仓库 `site/`（VitePress，独立内容：`pnpm docs:dev` / `pnpm docs:build`）。本目录是仓库内的开发友好版用户文档；两套的用户级内容保持同步。

> 这是**给使用者**的文档（将来做成文档站点的主体）。开发计划 / 架构决策 / 内部 spec 在上一级 `docs/`：
> [`00-开发路径`](../00-开发路径.md) · [`02-开发计划`](../02-feajs-开发计划.md) · [`04-JS API 设计`](../04-feajs-JS-API设计.md)。

| 页面 | 内容 |
|---|---|
| [getting-started.md](getting-started.md) | 安装、import、第一个模型（跑通 Example 1.1） |
| [concepts.md](concepts.md) | 核心概念：`ndm`/`ndf`、dof、tag、状态提交、错误模型、数值约定 |
| [api-model.md](api-model.md) | `Model`（含 `eigen(numModes?)` 模态分析与 `responseSpectrum(opts)` 反应谱分析）· `Node`（含 `toJSON()/fromJSON()`、`saveBinary()/loadBinary()`、`node(tag)/element(tag)`） |
| [api-materials.md](api-materials.md) | `Elastic` · `ElasticIsotropic` · `ElasticMembranePlateSection` · `Steel01` · `Concrete01` |
| [api-elements.md](api-elements.md) | `Truss` · `ElasticBeamColumn2D` · `DispBeamColumn2D` · `ZeroLengthSection` · `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` / `ShellMITC4` · `FiberSection`/`RectPatch`/`CircPatch`/`StraightLayer` · `Legendre`/`Lobatto` · `ElementRef` |
| [api-analysis.md](api-analysis.md) | `analysis("static")` · `Analysis.run()` · solvers · 积分器（`LoadControl` / `DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` / `Newmark` / `HHT` / `TRBDF2`）· `eleLoad`（2D/3D 壳）· `rigidDiaphragm`（静力）· 结果读取 |
| [examples.md](examples.md) | 可运行示例与预期输出 |
| [simulator.md](simulator.md) | 浏览器模拟器（`apps/web`）：界面、5 个内置示例（含 WASM 插件示例）、脚本协议（返回场景对象）、变形动画、本地运行与已知限制 |
| [plugins.md](plugins.md) | 插件与自定义材料：JS class 注册 `registerUniaxialMaterial`、WASM 插件 `loadWasmPlugin`（单轴材料 / `Truss2` 自定义单元）、错误码与限制 |

**当前覆盖范围**：**M1 · M2 · M3 · M4 · M5 · M6 · M6.5 完成 · M7 首批（优先级 1–2）+ M7-03（BoucWen/Concrete04）+ M7-04（四种静力收敛算法）+ M7-05（`GeneralizedAlpha` / `ExplicitDifference` 时程积分器）+ M7-06（`responseSpectrum` 反应谱分析）完成**（`v0.1.0-dev`）—— 线弹性静力（2D/3D `Truss`、`ElasticBeamColumn2D`、`ElasticBeamColumn3D`）· 非线性静力（`Steel01`/`Steel02`/`ElasticPP`/`Concrete01`/`Concrete02` + 纤维截面 + `NewtonRaphson`/`ModifiedNewton`/`NewtonLineSearch`/`Broyden`/`BFGS`/`KrylovNewton` + `DisplacementControl` + `DispBeamColumn2D`/`ForceBeamColumn2D`/`ZeroLengthSection` + `PDelta2D`）· 2D/3D 连续体（`ElasticIsotropic` + `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` + `eleLoad` 体/边/面荷载 + `stress()/strain()`）· 壳（`ElasticMembranePlateSection` + `ShellMITC4` + `rigidDiaphragm` 静力约束；`eleLoad` 整面/体荷载；`stress()/strain()` 4 GP 膜/弯广义量）· 动力时程（`Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha`（Chung–Hulbert 广义-α，`rhoInf` 可调高频耗散）/ `ExplicitDifference`（中心差分显式，对角/集中质量、仅 `alphaM` 阻尼、条件稳定 `dt<2/ω_max`）、节点/单元质量、`rayleigh`（4 项）、`uniformExcitation`、`Path`/`Trig`、`loadConst`/`setTime`）· 诊断与记录（`a.iterations()`/`a.testNorms()`/`a.time`、`recorder`、`envelopeRecorder`、`massMatrix()`、二进制矩阵 `systemMatrix({binary:true})`/`massMatrix({binary:true})`）· **插件体系**（实例级注册表 + 内置/原生 dylib/WASM/JS class 四形态；`registerUniaxialMaterial`、`loadWasmPlugin`（`MyDamper` 单轴材料 / `Truss2` 自定义单元）、`feajs plugin new` 模板；四形态 Gate 差 0）· **save / restore**（`toJSON()/fromJSON()` + `saveBinary()/loadBinary()`；完整 committed + trial 状态；二进制快照含 type_name 路由与校验和；不支持对象明确 `unimplemented`；见 [api-model.md](api-model.md)）· **弧长法与自适应荷载步 / 模态与反应谱分析**（`ArcLength` 位移范数柱面弧长 `‖Δu‖₂=Δs` 越过软化极限点；`MinUnbalDispNorm` 自适应 `Δλ`；`m.eigen(numModes?)` 自写 Cholesky + 循环 Jacobi → `{ numModes, eigenvalues, frequencies, periods, modeShapes }`，当前切线 `K` + 质量 `M`；`m.responseSpectrum(opts)` 反应谱分析：`Sa(T)` 分段线性插值 + `Γ_i=φ_iᵀMr` / `M_eff=Γ_i²` / `Sd=Sa/ω²` / 模态基底剪力 + SRSS / CQC 组合、`modeCorrelation`，只读）· **四种静力收敛算法**（`NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`，可与 `LoadControl` / `DisplacementControl` / `MinUnbalDispNorm` 组合；`ArcLength` 仅支持 `NewtonRaphson` / `ModifiedNewton`，四新算法 + `ArcLength` → `badArgs`；`KrylovNewton` Anderson 加速实测 BoucWen n=10 迭代 9<10）· **浏览器模拟器**（`apps/web`：Monaco + Worker wasm 求解 + Three.js 变形动画 + 5 个内置示例含运行时 fetch WASM 插件 + Playwright E2E 11 项；见 [simulator.md](simulator.md)）。里程碑报告：[`../MILESTONE-M1.md`](../MILESTONE-M1.md) · [`../MILESTONE-M2.md`](../MILESTONE-M2.md) · [`../MILESTONE-M3.md`](../MILESTONE-M3.md) · [`../MILESTONE-M4.md`](../MILESTONE-M4.md) · [`../MILESTONE-M6.md`](../MILESTONE-M6.md) · [`../MILESTONE-M6.5.md`](../MILESTONE-M6.5.md) · [`../MILESTONE-M7.md`](../MILESTONE-M7.md)；规格见 [`../specs/`](../specs/)（M5 模拟器 [`M5-wasm-web-simulator.md`](../specs/M5-wasm-web-simulator.md)、M6 插件 [`M6-01`](../specs/M6-01-registry-js-materials.md) / [`M6-02`](../specs/M6-02-plugin-abi-dylib-sdk.md) / [`M6-03`](../specs/M6-03-wasm-plugins-and-gate.md)、M6.5 [`M6-5-save-restore.md`](../specs/M6-5-save-restore.md)、M7 首批 [`M7-01-integrators.md`](../specs/M7-01-integrators.md) / [`M7-02-eigen-modal.md`](../specs/M7-02-eigen-modal.md)、M7-03 [`M7-03-materials-boucwen-concrete04.md`](../specs/M7-03-materials-boucwen-concrete04.md)、M7-04 [`M7-04-solvers.md`](../specs/M7-04-solvers.md)、M7-05 [`M7-05-transient-integrators.md`](../specs/M7-05-transient-integrators.md)、M7-06 [`M7-06-response-spectrum.md`](../specs/M7-06-response-spectrum.md)）。
插件体系（M6）、save / restore（M6.5）、M7 首批（`ArcLength` / `MinUnbalDispNorm` / `eigen`）、M7-03（`BoucWen` / `Concrete04`）、M7-04（`NewtonLineSearch` / `Broyden` / `BFGS` / `KrylovNewton`）、M7-05（`GeneralizedAlpha` / `ExplicitDifference`）与 M7-06（`responseSpectrum` 反应谱分析，详见 [api-analysis.md](api-analysis.md) 与 [api-model.md](api-model.md)）已完成；`rigidDiaphragm` 目前仅支持静力（动力时程、`DisplacementControl` 与 `ArcLength` 返回 `unimplemented`；`MinUnbalDispNorm` 与 `eigen` 的支持情况见各自章节）。

**版本**：

```js
import { version } from "fea.js";
console.log(version()); // "0.1.0-dev"
```
