# 商用路线：Clean-Room、改名与合规清单

> 决定（2026-12-18）：**项目目标是商用**。因此对外名称与 OpenSees 切割，实现不照抄 OpenSees 的写法。
> 配套：[`01-OpenSees-仓库分析.md`](./01-OpenSees-仓库分析.md) §9（许可证原文与解读）· [`02-feajs-开发计划.md`](./02-feajs-开发计划.md) · [`04-feajs-JS-API设计.md`](./04-feajs-JS-API设计.md)

> **已定名（2026-12-18）**：**fea.js**（npm 包 `fea.js`；Rust crate 前缀 `feajs-`）。同时决定**不再保留 OpenSeesPy 兼容接口与 Python 绑定** → 只做 JS 直调类 API（见 `04-feajs-JS-API设计.md`）。下面 §3 的候选表保留作决策记录（`✅ 已选 fea.js`）。

---

## 0. 一句话结论

**能实现，而且不需要 UC 的许可 —— 前提是「独立实现」。**
著作权只保护「表达」（代码文本），不保护「方法/公式」。有限元算法、本构方程都是公开几十年的文献 → 可以按公式重新写成 Rust。
但三件事必须做对：**① 真的 clean（不是逐行翻译）；② 名字与商标切割；③ 测试、示例、依赖不夹带受限内容。**
若要用 OpenSees 的代码（或它的 C++ 派生）→ 必须向 UC OTL 买商业许可 —— **我们不走这条路**。

---

## 1. 法律位置（不是法律意见）

### 1.1 OpenSees 官方口径（两层文本）

| 文本 | 说什么 |
|---|---|
| 仓库 `COPYRIGHT` | 教育/科研/非营利：可非商业地使用、复制、修改、**分发**；(b) 其他机构：**仅内部**使用、复制、修改；商业分发要联系 UC OTL；不授予任何专利许可；as-is |
| 官方文档 `developer/license.html` 的白话摘要 | **Free to use**：任何人可为自己的内部目的使用/修改，含「商业性的工程或科研活动」；**Not free to sell**：不得把 OpenSees 源码或由它构建的应用用进**出售**的产品（下载版应用、**付费 Web 服务**都算），要商业许可；No warranty |
| 同页引用的 license 正文 | 在 Regents 段后**多附了一段 BSD-3-Clause 式再分发条款**，而 `COPYRIGHT` 文件里没有这段 —— 文本有出入 |

**稳妥解读**：不要依赖那段 BSD 条款；按「**销售**需要 UC OTL 许可，**内部使用**（含商业性工程/科研）可以」处理。
（对我们的含义：装 `openseespy` 在开发机里做数值对拍 = 内部使用 ✓；把它或它的代码打包进产品 ✗。）

### 1.2 为什么独立重写不受它约束

- 著作权保护「表达」，不保护「思想、方法、数学公式」。
- 依公开论文/教科书公式（例如 Steel01 的 Giuffré–Menegotto–Pinto、Concrete01/02 的 Kent–Park/Scott、Newmark-β、Newton–Raphson、等参元形函数）重新实现 = **新作品**，不是 OpenSees 的派生。
- 照抄代码 = 复制（受许可约束）；**逐行翻译**成 Rust = 派生作品（仍受限）。两条都不做。
- 接口（命令名、参数顺序）在美国法下属功能性、兼容用途一般无妨（Google v. Oracle, 2021）；但**不要**把 OpenSees 用作自家商标/产品名，也不要用相似 logo、不要暗示背书。

### 1.3 仍然存在的风险 → 缓解

| 风险 | 说明 | 缓解 |
|---|---|---|
| **Clean-room 纯度** | 我们为做分析**读过** OpenSees 源码（`Element.h`、`StaticAnalysis.cpp`、`NewtonRaphson.cpp`…）。严格 clean-room 要求实现者没接触过原码。 | ① 以 `docs/specs/*.md` 为唯一实现依据（公式 + 出处 + 测试向量）；② 实现只照 spec 写，不复制注释/魔数/变量名/文件结构；③ 关键模块用「未读过原码」的独立上下文（新会话/其他人）按 spec 重写；④ 记 provenance（每个文件头注明公式来源）；⑤ 发布前律师 review |
| **专利** | 许可明确「不授予任何专利许可」；少数近年算法可能被专利覆盖 | 只用经典、公开多年的模型（Elastic、Steel01/02、Concrete01/02、Hysteretic、Newmark、Newton 家族、Lobatto 积分…）；避开近 20 年论文的新模型；商用前做 FTO 检索 |
| **商标** | 「OpenSees」是 UC/PEER 的标识 | 产品名 / crate / npm / PyPI / 域名 / logo 全部换；文档只做描述性引用（"works with models written for OpenSeesPy"，并写 **not affiliated with UC Berkeley / PEER**）；不用近似名（Opsees、OpenSeis…） |
| **测试与示例** | 上游 `tests/`、`EXAMPLES/` 是 Regents 版权 | 不随产品分发；只作本机对照；**对外发的是自写的等价测试**；golden 数值（事实数据）可以用 |
| **内部对拍** | 用 `openseespy` 当 oracle | 许可允许 internal use（含商业性工程/科研）✓；只在开发环境，不进发布物；文档里写 "validated against published benchmarks" |
| **依赖许可** | 必须全兼容商用 | 只用 MIT / Apache-2.0 / BSD：`faer`(MIT)、`nalgebra`(Apache-2.0)、`wasm-bindgen`(MIT/Apache)、`pyo3`(MIT/Apache)、`three.js`(MIT)、`vite`(MIT)…；CI 里跑 `cargo-deny` |
| **文档文本** | OpenSees 文档也是 Regents 版权 | 不复制它的文档原文；自己的文档自己写、公式引论文 |

---

## 2. 「不按 OpenSees 的写法」怎么落地（v0.2 最终版）

| 层 | 我们的做法 | 是否还像 OpenSees |
|---|---|---|
| 内部数据结构 | `arena（slotmap）+ Tag + 上下文视图`；`enum` 的 SOE 家族；`Result<_, FeaError>` | 不像（Rust 惯用） |
| 核心 trait | **概念保留**（trial/commit/revert、tangent/resisting force、convergence test）——这是数学过程 | 概念同、签名不同 |
| **对外接口** | **JS 类 API**：`new Model({ndm, ndf})` → `m.addNode(...)` → `m.addElement(new Truss({…}))` → `m.analysis("static", {…}).run(1)`（wasm-bindgen 类 + 薄 TS facade）。**OpenSeesPy 兼容接口不做；Python 绑定不做。** | 不像 |
| 文件组织 | 按 `feajs-core` / `feajs-numerics` / `feajs-materials`… 的 crate 划分 | 不像 `SRC/element/...` |
| 名字 | **fea.js**（npm `fea.js`；crate 前缀 `feajs-`） | — |

> 保留「概念/数学」是必须的（Newton 迭代、一致切线、Gauss 积分、纤维截面…），这不是「表达」。

---

## 3. 改名（✅ 已定：**fea.js**）

> **2026-12-18 第二次决定**：名字**不突出地震**（主打结构分析），并且要**明确是「前端 JS 库」**——让人一看就知道和 SAP2000 / ETABS 那一类桌面 FEM 软件不是一路。

### 3.1 参照：主流 FEM / 结构软件 + JS 前端库怎么起名

| 类型 | 例子 | 特点 |
|---|---|---|
| **功能缩写** | ADINA = Automatic Dynamic Incremental Nonlinear Analysis · SAP = Structural Analysis Program · ETABS = Extended Three-dimensional Analysis of Building Systems · STAAD = Structural Analysis and Design · NASTRAN = NASA Structural Analysis · SAFE = Slab Analysis by the Finite Element Method | 名字 = 功能全称的缩写；行内人一看就懂，但缩写本身不直观 |
| **方法 + 领域复合** | FEM-Design · OpenFEM · FreeFEM · FEniCS · FEMAP · SfePy | 直接把 FEM/FEA 写进名字 → 最直观 |
| **造词** | Abaqus · Ansys · Kratos · CalculiX · Elmer | 不表意，靠品牌积累 |
| **✦ JS 前端库命名法** | three.js · chart.js · d3.js · p5.js · matter.js · paper.js · pixi.js · deck.gl | **小写 + `.js` 后缀 = "我是浏览器里的库"**；一眼与桌面 FEM 软件区分开 |

目标：**「结构分析」+「前端库」两个信号都要有** → 走最后一类：**结构/FEM 词根 + `.js`**。

### 3.2 候选（2026-12-18 实测；crates.io / npm / PyPI / .com 全为 404 = 未占）

> **第三次修正**：`fem.js` 作废 —— npm 上 `femjs` 已有主，两个名字只差一个点，容易搞混。
> 新规则：**带点与不带点两种写法都要空**（否则就是下一个 `fem.js`/`femjs` 陷阱）。

**A. `xxx.js` 直白型（three.js / chart.js 同款命名法）**

| 名字 | 读感 | 带点 | 不带点 | .com | 点评 |
|---|---|---|---|---|---|
| **fea.js** | FEA + .js（有限元分析.js） | 空 ✓ | `feajs` 空 ✓ | `feajs.com` 空 ✓ | FEA 是工程界最常用缩写；与 femjs 不撞 |
| **structfe.js** | 结构 + FE + .js | 空 ✓ | `structfejs` 空 ✓ | `structfejs.com` 空 ✓ | 把"结构"写进名字；最完整 |
| **structfem.js** | 结构 + FEM + .js | 空 ✓ | `structfemjs` 空 ✓ | 空 ✓ | 同上，用 FEM 拼写 |
| **structfea.js** | 结构 + FEA + .js | 空 ✓ | `structfeajs` 空 ✓ | 空 ✓ | 同上，用 FEA 拼写 |
| ~~fem.js~~ | — | 空 | **`femjs` 已占** | — | ❌ 太像，弃 |

**B. 不用点号、用「前端组件 / 工具箱」后缀**

| 名字 | 读感 | 占用 | 点评 |
|---|---|---|---|
| **fea-kit** | FEA 工具箱 | 全空 ✓ | 带连字符的形态（`feakit` 的 .com 已占，所以用 `fea-kit`） |
| **fea-engine** / `feaengine` | FEA 引擎 | 全空 ✓ | |
| **fea-deck** / `feadeck` | deck.gl 风 | 全空 ✓ | 前端数据 viz 的气质 |
| **fea-canvas** / `feacanvas` | FEA 画布 | 全空 ✓ | canvas → 浏览器 |
| **fea-widget** / `feawidget` | 可嵌入组件 | 全空 ✓ | "嵌进你页面的 FEA" |
| **feagl** | FEA + GL | 全空 ✓ | WebGL 气质；可能被当成渲染库 |

**（已弃）** `structjs` / `struct.js` / `femjs`（npm 占）· `fejs`（.com 占）· `structkit` · `webstruct` · `structui` · `structura` · `fem.js`

### 3.3 我的三个推荐

1. **`fea.js`** —— 「有限元分析.js」，最直白；`fea.js` 与 `feajs` 两个 npm 名都空，不再有 fem.js/femjs 那种混淆。
2. **`structfe.js`** —— 想把"结构 + 有限元"都写进名字就选它（`structfejs` 也空）。
3. **`fea-kit`** —— 不想用点号的话：FEA 工具箱，完全独立（无同名近亲）。

**定名后**：把带点和不带点的 npm 名**都注册**（例如 `fea.js` + `feajs`，或 `structfe.js` + `structfejs`），`.com` 一并拿下，杜绝被抢注/混淆。
## 4. 落地清单（增量工作）

| 项 | 工作量 | 何时 |
|---|---|---|
| ✅ 定名 **fea.js**（已查重 crates/npm/pypi/.com 全空）→ 待办：crates.io / npm / PyPI 占位注册 + 域名 + 商标检索 | 0.5 天 | M0 |
| `docs/specs/`：每个 milestone 的 spec（公式 + 出处论文 + 测试向量） | 跟着里程碑写（已计入原工期） | M1 起 |
| `CONTRIBUTING.md`：clean-room 五条（下 §5） | 0.5 h | M0 |
| CI：`cargo-deny`（依赖许可）+ 每个源文件 `// SPDX-License-Identifier: MIT OR Apache-2.0` | 0.5 天 | M0 |
| README 声明：「Not affiliated with OpenSees, UC Berkeley or PEER」 | 10 min | M0 |
| 自写测试（不拷上游 tests；golden 数值可入库） | 已计入 | 全程 |
| 商用前律师 review + FTO 检索（可选） | 一次性费用 | M7 之后 / 上线前 |
| 商标注册（可选，中/美） | 一次性费用 | 上线前 |

**对计划的影响**：砍掉 OpenSeesPy 兼容层 + 命令解析器 + Python 绑定后，M6「Python 兼容层（2.5 周）」取消 → 总工期 25.5 → **23 周**（含缓冲 ≈28 周）。详见 `02-feajs-开发计划.md`（v0.2）。

---

## 5. `CONTRIBUTING.md` 的 clean-room 五条（直接可用）

1. **不复制、不逐行翻译** OpenSees 的源码（含注释、变量名、魔数、文件结构、文档原文）。
2. 每个材料/单元的实现文件头写明**公式出处**（论文/规范/教科书），不引用 OpenSees 的 `.cpp`。
3. 实现以 `docs/specs/` 为唯一依据；有疑问查论文，不查 OpenSees 源码。
4. 上游 `tests/` / `EXAMPLES/` 只做本机行为对照，**不提交、不随产物分发**；对外测试全部自写。
5. 对外名称、包名、域名、logo 不与 OpenSees / UC Berkeley / PEER 混淆；文档加 "not affiliated" 声明。

---

## 6. 若哪天想走「买 UC 许可」这条路（备选）

- 联系 UC Office of Technology Licensing（2150 Shattuck Ave #510, Berkeley, CA 94720-1620，(510) 643-7201）。
- 拿到商业许可后：可基于 OpenSees 源码（C++）做衍生 —— 但那是另一条技术路线（C++ → WASM 走 Emscripten、或 FFI 包一层），**与「Rust 重写」不兼容**，而且仍有专利不授予、审计、地域/期限等授权条款问题。
- 我们当前的选择：**不走这条路**（不依赖 UC 的代码，就不需要它的许可）。
