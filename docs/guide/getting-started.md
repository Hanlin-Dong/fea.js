# 快速上手（Getting started）

fea.js 是一个**在浏览器 / Node 里直接 `import` 的有限元库**：Rust 内核编译成 WASM，对外只暴露 JS 类 API。

```js
import { Model, Elastic, Truss } from "fea.js";
```

## 1. 安装

> npm 发布前（v0.1-dev）：在本仓库里用。

```bash
# 一次性：JS 依赖 + 构建 wasm 包（需要 ~/.cargo/bin 在 PATH）
pnpm install
pnpm build:js          # → packages/fea.js/dist（node + browser 两个入口）

# 现在 `import "fea.js"` 在仓库根目录的 node 里可用（workspace 链接）
node examples/example1_1.js
```

浏览器里（Vite 等打包器）：

```js
import { init, Model, Elastic, Truss } from "fea.js";
await init();          // 加载 wasm（浏览器入口需要先 init；Node 入口的 init 为异步 no-op）
```

## 2. 第一个模型：Example 1.1（2D 三杆桁架）

```js
import { Model, Elastic, Truss } from "fea.js";

// ① 模型：4 个节点，每节点 2 个自由度 (ux, uy)
const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 144, 0);
const n3 = m.addNode(3, 168, 0);
const n4 = m.addNode(4, 72, 96);

// ② 支座：固定 1、2、3 号节点的 ux, uy
n1.fix("ux", "uy");
n2.fix("ux", "uy");
n3.fix("ux", "uy");

// ③ 材料（可复用规格对象）+ 三个桁架单元
const steel = new Elastic({ E: 3000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5,  material: steel }));
const e3 = m.addElement(new Truss({ i: n3, j: n4, A: 5,  material: steel }));

// ④ 荷载：Plain 模式，节点 4 上 (Fx, Fy) = (100, −50)
const p = m.plainPattern();
p.nodalLoad(n4, { fx: 100, fy: -50 });

// ⑤ 静力分析：LoadControl(1) + Linear + sparse LLT
const a = m.analysis("static", { solver: "bandSPD" });
const res = a.run(1);            // { ok: true, steps: 1, iterations: [1], time: 0 }

// ⑥ 结果
n4.disp();          // Float64Array [0.5300927771322838, -0.1778936384693177]
m.reactions();      // Float64Array（节点 tag 升序 × ndf）
e1.axialForce();    // 43.93518887597903（受拉为正）
```

预期输出（`node examples/example1_1.js`）：

```text
run(1): ok=true steps=1 iterations=[1]
node 4 disp  : [0.530093, -0.177894]
reactions    : [-26.361113, -35.148151, -34.527793, 46.037058, -39.111093, 39.111093]  ...
axial forces : [43.935189, -57.546322, -55.311439]  (tension +)
```

数值与 OpenSeesPy 3.8.0 对拍（`tests/golden/L1_example1_1.json`，rtol 1e-10）。

## 3. 3D 同样直接

```js
const m = new Model({ ndm: 3, ndf: 3 });
const n1 = m.addNode(1, 0, 0, 0);
...
n1.fix("all");                     // 三个平动全固定
m.addElement(new Truss({ i: n1, j: n4, A: 2, material: new Elastic({ E: 29000 }) }));
```

完整示例见 [`examples/truss_3d.js`](../../examples/truss_3d.js)。

## 4. 跑测试

```bash
cargo test --workspace            # Rust 单测 + golden 对拍
pnpm build:js                     # 重建 wasm 包（改了 Rust 之后）
pnpm test                         # vitest：tests/js/*.test.ts（读同一批 golden）
```

## 5. 现在能做什么 / 还不能做什么

| 能做 | 不能（后续里程碑） |
|---|---|
| 2D/3D `Truss` + `Elastic` 线性静力；`ElasticBeamColumn2D` / `DispBeamColumn2D` / `ForceBeamColumn2D` / `ElasticBeamColumn3D` / `ZeroLengthSection` | 连续体（M4） |
| 非线性材料：`Steel01`/`Steel02`/`ElasticPP`/`Concrete01`/`Concrete02` + 纤维截面 + `NewtonRaphson`/`ModifiedNewton` + `DisplacementControl` | 插件 / JSON（M6）、save/restore |
| 动力时程：`Newmark` / `HHT` / `TRBDF2` + 质量（节点 + 单元 `rho`：`Truss` / 2D·3D 弹性梁 / 纤维梁，集中或一致；`ZeroLengthSection` 零长度无分布质量）+ `rayleigh` 阻尼（4 项）+ `uniformExcitation` + `Path` / `Trig` + `loadConst` / `setTime` | 多线程、GPU（M8） |
| 诊断与记录：`a.iterations()` / `a.testNorms()` / `a.time` · `recorder` / `envelopeRecorder`（节点 disp/vel/accel/reaction、单元 axialForce、多节点向量 `nodes × dofs`、`every` 采样、Node 入口文件 `sink`）· `massMatrix()` / `systemMatrix({ binary: true })` | 浏览器端下载 / File System Access；快照压缩（可选） |
| 7 种 `solver`、反力 / 位移 / 轴力查询、`FeaError` 错误码、NaN 守卫 | — |

下一站：[概念](concepts.md) · [API](api-model.md) · [示例](examples.md)
