# 快速上手

fea.js 是一个**在浏览器 / Node 里直接 `import` 的有限元库**：Rust 内核编译成 WebAssembly，对外只暴露 JS 类 API。

```js
import { Model, Elastic, Truss } from "fea.js";
```

## 1. 安装

> 当前开发版本 `0.0.2-dev`（最新发行 `0.0.1`）。

```bash
# 在 fea.js 仓库里：安装 JS 依赖并构建 wasm 包
pnpm install
pnpm build:js          # → packages/fea.js/dist（node + browser 两个入口）

# 然后就可以在仓库根目录的 node 里 import "fea.js"
node examples/example1_1.js
```

在浏览器里（Vite 等打包器）：

```js
import { init, Model, Elastic, Truss } from "fea.js";
await init();          // 浏览器入口需要先初始化 wasm（Node 入口的 init 为异步 no-op）
```

## 2. 第一个模型：二维三杆桁架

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

// ③ 材料（可复用）+ 三个桁架单元
const steel = new Elastic({ E: 3000 });
const e1 = m.addElement(new Truss({ i: n1, j: n4, A: 10, material: steel }));
const e2 = m.addElement(new Truss({ i: n2, j: n4, A: 5,  material: steel }));
const e3 = m.addElement(new Truss({ i: n3, j: n4, A: 5,  material: steel }));

// ④ 荷载：Plain 模式，节点 4 上 (Fx, Fy) = (100, −50)
const p = m.plainPattern();
p.nodalLoad(n4, { fx: 100, fy: -50 });

// ⑤ 静力分析：默认 LoadControl(1) + Linear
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
reactions    : [-26.361113, -35.148151, -34.527793, 46.037058, -39.111093, 39.111093] ...
axial forces : [43.935189, -57.546322, -55.311439]  (tension +)
```

## 3. 3D 同样直接

```js
const m = new Model({ ndm: 3, ndf: 3 });
const n1 = m.addNode(1, 0, 0, 0);
const n2 = m.addNode(2, 100, 0, 0);
n1.fix("all");                     // 三个平动全固定
const el = m.addElement(new Truss({ i: n1, j: n2, A: 2, material: new Elastic({ E: 29000 }) }));
```

## 4. 壳与刚性隔板（3D 平壳）

```js
import { Model, ElasticMembranePlateSection, ShellMITC4, ConstantSeries } from "fea.js";

const m = new Model({ ndm: 3, ndf: 6 });          // 每节点 [ux, uy, uz, rx, ry, rz]
const n1 = m.addNode(1, 0, 0, 0);
const n2 = m.addNode(2, 1, 0, 0);
const n3 = m.addNode(3, 1, 1, 0);
const n4 = m.addNode(4, 0, 1, 0);
const sec = new ElasticMembranePlateSection({ E: 1000, nu: 0.3, h: 0.1 });
const sh = m.addElement(new ShellMITC4({ nodes: [n1, n2, n3, n4], section: sec }));
n1.fix("all"); n4.fix("all");                      // 左边固支

// 刚性隔板（仅静力）：xy 平面顶层节点约束从节点 n3 的 ux / uy / rz
m.rigidDiaphragm({ direction: 3, master: n2, nodes: [n3] });

const p = m.plainPattern(new ConstantSeries());
p.nodalLoad(n3, { fx: 0.2 });
const a = m.analysis("static", { solver: "bandGeneral" });
const res = a.run(1);
sh.stress();   // Float64Array(24)：4 GP × [N11, N22, N12, M11, M22, M12]
```

## 5. 现在能做什么

| 方面 | 支持 |
|---|---|
| 模型维度 | 2D / 3D；`ndm` 1–3、`ndf` 1–6（按单元要求选择） |
| 单元 | `Truss` · `ElasticBeamColumn2D` · `ElasticBeamColumn3D` · `ZeroLengthSection` · `DispBeamColumn2D` · `ForceBeamColumn2D` · `FourNodeQuad` · `Tri31` · `SSPquad` · `Brick` · `SSPbrick` · `ShellMITC4` |
| 材料 | `Elastic` · `ElasticIsotropic` · `Steel01` · `Steel02` · `ElasticPP` · `Concrete01` · `Concrete02` |
| 截面 | `FiberSection` + `RectPatch` / `CircPatch` / `StraightLayer`；壳截面 `ElasticMembranePlateSection`；积分 `Legendre` / `Lobatto` |
| 分析 | 静力：`LoadControl` / `DisplacementControl`；`Linear` / `NewtonRaphson` / `ModifiedNewton`；单元荷载 `eleLoad`（体/边/面）；刚性隔板 `rigidDiaphragm`（仅静力） |
| 结果 | `node.disp()` · `m.reactions()` · `m.systemMatrix()` · `ElementRef` 查询（`axialForce` / `force` / `basicForce` / `basicDeformation` / `sectionForce` / `sectionDeformation` / `stress` / `strain`） |

下一步：[核心概念](concepts.md) · [API 参考](model.md) · [示例集合](examples.md)
