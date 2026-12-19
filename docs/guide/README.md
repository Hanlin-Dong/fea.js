# fea.js 用户文档（Guide）

> **面向用户的文档网站**已建在仓库 `site/`（VitePress，独立内容：`pnpm docs:dev` / `pnpm docs:build`）。本目录是仓库内的开发友好版用户文档；两套的用户级内容保持同步。

> 这是**给使用者**的文档（将来做成文档站点的主体）。开发计划 / 架构决策 / 内部 spec 在上一级 `docs/`：
> [`00-开发路径`](../00-开发路径.md) · [`02-开发计划`](../02-feajs-开发计划.md) · [`04-JS API 设计`](../04-feajs-JS-API设计.md)。

| 页面 | 内容 |
|---|---|
| [getting-started.md](getting-started.md) | 安装、import、第一个模型（跑通 Example 1.1） |
| [concepts.md](concepts.md) | 核心概念：`ndm`/`ndf`、dof、tag、状态提交、错误模型、数值约定 |
| [api-model.md](api-model.md) | `Model` · `Node` |
| [api-materials.md](api-materials.md) | `Elastic` · `Steel01` · `Concrete01` |
| [api-elements.md](api-elements.md) | `Truss` · `ElasticBeamColumn2D` · `DispBeamColumn2D` · `ZeroLengthSection` · `FiberSection`/`RectPatch`/`CircPatch`/`StraightLayer` · `Legendre`/`Lobatto` · `ElementRef` |
| [api-analysis.md](api-analysis.md) | `analysis("static")` · `Analysis.run()` · solvers · 结果读取 |
| [examples.md](examples.md) | 可运行示例与预期输出 |

**当前覆盖范围**：**M1 完成** · **M2 完成**（`v0.1.0-dev`）—— M1：2D/3D 线弹性桁架 + 线性静力（`LoadControl` / `Linear` / `LinearSeries` / `ConstantSeries`）+ 查询 API；M2-01：`ElasticBeamColumn2D` + `Linear2D`；M2-02：`Steel01` + `NewtonRaphson` / `ModifiedNewton`；M2-03：`Concrete01` + `FiberSection` / `RectPatch` / `StraightLayer` + `ZeroLengthSection` + `DisplacementControl`；M2-04：`DispBeamColumn2D`（位移法纤维梁）+ `Legendre`/`Lobatto` + `CircPatch`（pushover）；M2-05a：`ElasticPP` + `Steel02`（GMP）；M2-05b：`ForceBeamColumn2D`（力法纤维梁）+ `PDelta2D`；M2-06：`ElasticBeamColumn3D` + `Linear3D`（3D 刚架）。里程碑报告：[`../MILESTONE-M1.md`](../MILESTONE-M1.md) · [`../MILESTONE-M2.md`](../MILESTONE-M2.md)（M2 缺口 → backlog 见报告 §6）；M3-01：`Newmark` 时程核心（`Node.mass` · `n.vel()/n.accel()` · `Model.rayleigh` · `m.analysis("transient", { dt, … })`）；M3-02：`Truss` / `ElasticBeamColumn2D` 的 `rho` 质量（集中 / 一致）；M3-03：`uniformExcitation` 地震动激励 · `Path` / `Trig` 时程序列 · `loadConst` / `setTime`
别的类（纤维梁单元、`Concrete02`/`Steel02`、连续体、recorder、JSON、插件）在后续里程碑加入；文档里会标 `M2+` / `M3+`。

**版本**：

```js
import { version } from "fea.js";
console.log(version()); // "0.1.0-dev"
```
