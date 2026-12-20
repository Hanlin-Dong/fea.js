# fea.js 用户文档（Guide）

> **面向用户的文档网站**已建在仓库 `site/`（VitePress，独立内容：`pnpm docs:dev` / `pnpm docs:build`）。本目录是仓库内的开发友好版用户文档；两套的用户级内容保持同步。

> 这是**给使用者**的文档（将来做成文档站点的主体）。开发计划 / 架构决策 / 内部 spec 在上一级 `docs/`：
> [`00-开发路径`](../00-开发路径.md) · [`02-开发计划`](../02-feajs-开发计划.md) · [`04-JS API 设计`](../04-feajs-JS-API设计.md)。

| 页面 | 内容 |
|---|---|
| [getting-started.md](getting-started.md) | 安装、import、第一个模型（跑通 Example 1.1） |
| [concepts.md](concepts.md) | 核心概念：`ndm`/`ndf`、dof、tag、状态提交、错误模型、数值约定 |
| [api-model.md](api-model.md) | `Model` · `Node` |
| [api-materials.md](api-materials.md) | `Elastic` · `ElasticIsotropic` · `ElasticMembranePlateSection` · `Steel01` · `Concrete01` |
| [api-elements.md](api-elements.md) | `Truss` · `ElasticBeamColumn2D` · `DispBeamColumn2D` · `ZeroLengthSection` · `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` / `ShellMITC4` · `FiberSection`/`RectPatch`/`CircPatch`/`StraightLayer` · `Legendre`/`Lobatto` · `ElementRef` |
| [api-analysis.md](api-analysis.md) | `analysis("static")` · `Analysis.run()` · solvers · `eleLoad`（2D/3D 壳）· `rigidDiaphragm`（静力）· 结果读取 |
| [examples.md](examples.md) | 可运行示例与预期输出 |
| [simulator.md](simulator.md) | 浏览器模拟器（`apps/web`）：界面、4 个内置示例、脚本协议（返回场景对象）、变形动画、本地运行与已知限制 |

**当前覆盖范围**：**M1 · M2 · M3 · M4 · M5 完成**（`v0.1.0-dev`）—— 线弹性静力（2D/3D `Truss`、`ElasticBeamColumn2D`、`ElasticBeamColumn3D`）· 非线性静力（`Steel01`/`Steel02`/`ElasticPP`/`Concrete01`/`Concrete02` + 纤维截面 + `NewtonRaphson`/`ModifiedNewton` + `DisplacementControl` + `DispBeamColumn2D`/`ForceBeamColumn2D`/`ZeroLengthSection` + `PDelta2D`）· 2D/3D 连续体（`ElasticIsotropic` + `FourNodeQuad` / `Tri31` / `SSPquad` / `Brick` / `SSPbrick` + `eleLoad` 体/边/面荷载 + `stress()/strain()`）· 壳（`ElasticMembranePlateSection` + `ShellMITC4` + `rigidDiaphragm` 静力约束；`eleLoad` 整面/体荷载；`stress()/strain()` 4 GP 膜/弯广义量）· 动力时程（`Newmark` / `HHT` / `TRBDF2`、节点/单元质量、`rayleigh`（4 项）、`uniformExcitation`、`Path`/`Trig`、`loadConst`/`setTime`）· 诊断与记录（`a.iterations()`/`a.testNorms()`/`a.time`、`recorder`、`envelopeRecorder`、`massMatrix()`、二进制矩阵 `systemMatrix({binary:true})`/`massMatrix({binary:true})`）· **浏览器模拟器 v0.1**（`apps/web`：Monaco + Worker wasm 求解 + Three.js 变形动画 + 4 个内置示例 + Playwright E2E；见 [simulator.md](simulator.md) 与 [`../specs/M5-wasm-web-simulator.md`](../specs/M5-wasm-web-simulator.md)）。里程碑报告：[`../MILESTONE-M1.md`](../MILESTONE-M1.md) · [`../MILESTONE-M2.md`](../MILESTONE-M2.md) · [`../MILESTONE-M3.md`](../MILESTONE-M3.md) · [`../MILESTONE-M4.md`](../MILESTONE-M4.md)；M5 规格与实测记录见 [`../specs/M5-wasm-web-simulator.md`](../specs/M5-wasm-web-simulator.md)。
插件 / JSON（M6）等在后续里程碑加入；`rigidDiaphragm` 目前仅支持静力（动力时程与 `DisplacementControl` 返回 `unimplemented`）。

**版本**：

```js
import { version } from "fea.js";
console.log(version()); // "0.1.0-dev"
```
