# 关于 fea.js

**fea.js** 是一个面向 Web 的结构有限元库：数值内核用 Rust 编写并编译为 WebAssembly，对外只提供 JS 类 API（TypeScript 类型声明随包发布）。

## 当前状态

| 项 | 内容 |
|---|---|
| 版本 | `0.0.3-dev`（开发分支；最新发行 `0.0.2`；`import { version } from "fea.js"`） |
| 求解类型 | 静力（线性 + 材料/几何非线性）· 动力时程（Newmark / HHT / TRBDF2） |
| 单元 | `Truss` · `ElasticBeamColumn2D` · `ElasticBeamColumn3D` · `ZeroLengthSection` · `DispBeamColumn2D` · `ForceBeamColumn2D` · `FourNodeQuad` · `Tri31` · `SSPquad` · `Brick` · `SSPbrick` · `ShellMITC4` |
| 材料 / 截面 | `Elastic` · `ElasticIsotropic` · `ElasticMembranePlateSection` · `Steel01` · `Steel02` · `ElasticPP` · `Concrete01` · `Concrete02`；纤维截面：`RectPatch` · `CircPatch` · `StraightLayer`（`FiberSection`） |
| 分析 | `LoadControl` · `DisplacementControl`；`Linear` · `NewtonRaphson` · `ModifiedNewton`；7 种线性解法器；`rigidDiaphragm`（静力）· `eleLoad`（体/边/面/壳整面）· `stress()/strain()` |
| 数值 | 全程 f64；纯 Rust 直接法（`faer`）；wasm 包（Node / 浏览器） |

## 许可与来源声明

- 许可证：**MIT OR Apache-2.0**（任选其一）。
- fea.js 是 **clean-room 独立实现**：按公开教材、论文与手册中的公式重新编写，不包含任何第三方有限元软件的源代码。
- **Not affiliated with OpenSees, UC Berkeley or PEER.** 本项目与 OpenSees、加州大学伯克利分校及 PEER 无任何关联；所有 API 名称、包名与文档均属本项目自有命名。

## 文档

- 本站即 **用户文档**（源码在仓库 `site/`，VitePress 构建：`pnpm docs:dev` 本地预览、`pnpm docs:build` 生成静态站点）。
- 项目源码、示例与贡献指南见仓库根目录 `README.md` 与 `CONTRIBUTING.md`。
