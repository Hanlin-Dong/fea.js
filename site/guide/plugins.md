# 插件与自定义材料

fea.js 支持用自己的材料或单元扩展分析能力：可以**零构建注册一个 JS 类材料**，也可以在浏览器 / Node
里**运行时加载 `.wasm` 插件**（单轴材料或自定义单元）。内置材料与插件进入同一套注册表/单元路径，
用法一致。

## 1. JS class 单轴材料（`registerUniaxialMaterial`）

```js
import {
  registerUniaxialMaterial,
  Model,
  Truss,
  DisplacementControl,
  NewtonRaphson,
} from "fea.js";

const MyDamperProto = {
  eps: 0, sig: 0, commitStrain: 0, commitSig: 0,
  setTrialStrain(strain) {
    this.eps = strain;
    this.sig = this.E * strain; // 规格对象里的 E 会浅拷贝到实例
  },
  stress() { return this.sig; },
  tangent() { return this.E; },
  commit() { this.commitStrain = this.eps; this.commitSig = this.sig; },
  revert() { this.eps = this.commitStrain; this.sig = this.commitSig; },
  clone() {
    const c = Object.create(MyDamperProto);
    Object.assign(c, this);
    return c;
  },
};
registerUniaxialMaterial("MyDamper", MyDamperProto);

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(
  new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper", E: 1000 } }),
);
m.plainPattern().nodalLoad(n2, { fx: 1 });
m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
  algorithm: new NewtonRaphson({ tol: 1e-9, maxIter: 30 }),
}).run(1);
```

- **必需方法**：`setTrialStrain(strain, rate)` · `stress()` · `tangent()` · `commit()` · `revert()`；
  **可选**：`getStrain()` · `initialTangent()` · `revertToStart()` · `clone()`。
- 每个材料实例由 `Object.create(proto)` 创建，规格对象中除 `kind` 外的自有属性浅拷贝到实例。
  状态要写在 `this` 的自有属性上（不要放在共享原型上）。
- 注册名非空且不得与内置或其他已注册材料重名；缺方法 → `FeaError`（`code = "badArgs"`）。
- 材料可用于 `Truss`、`FiberSection`（`RectPatch` / `StraightLayer` / `CircPatch`）等任何单轴材料位置。
- 每次材料调用跨 wasm↔JS 边界，教学与原型合适；性能敏感模型建议使用内置材料或编译为 WASM 插件。

## 2. WASM 插件（`loadWasmPlugin`）

`loadWasmPlugin(source, opts)` 在 Node、浏览器与 Worker 中都可用：传入 URL 字符串（浏览器/Worker 内
`fetch`）、`ArrayBuffer` / `Uint8Array`（Node `Buffer`）或 `WebAssembly.Module`，加载一个自包含的
`.wasm` 插件（ABI 版本 1）。返回 `{ name, kind, materials | elements, abiVersion }`。

### 2.1 单轴材料插件

```js
import { readFileSync } from "node:fs";
import { loadWasmPlugin, Model, Truss, DisplacementControl, NewtonRaphson } from "fea.js";

const info = await loadWasmPlugin(
  readFileSync("apps/web/public/plugins/my-damper/plugin.wasm"),
  {
    manifest: {
      name: "my-damper",
      abi_version: 1,
      kind: "uniaxial",
      materials: [{ name: "MyDamper", kind: "uniaxial" }],
    },
  },
);
// { name: "MyDamper", kind: "uniaxial", materials: ["MyDamper"], abiVersion: 1 }

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper" } }));
m.plainPattern().nodalLoad(n2, { fx: 1 });
m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
  algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }),
}).run(1);
el.axialForce(); // 0.9952736318407962
```

- 浏览器 / Worker 中：先 `await init()`，再 `await loadWasmPlugin("/plugins/my-damper/plugin.wasm", { manifest })`
  （浏览器模拟器的「WASM 插件 · MyDamper 悬臂梁」示例即如此）。
- `opts`：`manifest`（描述名称/kind/材料或单元列表）、`manifestUrl`（未传 manifest 时 `fetch` 该 URL）、
  `name`、`kind`（`"uniaxial"` 或 `"element"`）。不传 manifest 时使用插件导出的材料名。
- 名称不一致、ABI 版本不是 1、缺少必需导出、wasm 有 imports、坏字节 → `FeaError`，`code = "abiMismatch"`。
- 同一进程重复加载同一插件（相同 kind + name + source）幂等：返回同一 `info`，不重复注册/不抛错；
  同名首次注册为准。插件材料规格里的 `__h` / `__proto__` 等保留键会被忽略。
- 插件材料使用插件内固定参数；句柄不自动销毁（实例存活期间保留，页面卸载回收）。

### 2.2 自定义单元插件（示例 `Truss2`）

`Truss2` 是 2 节点 2D 弹簧单元（模型须 `ndm = 2, ndf = 2`），同时有轴向刚度 `ka` 与横向刚度 `kt`：

```js
import { readFileSync } from "node:fs";
import { loadWasmPlugin, Model } from "fea.js";

await loadWasmPlugin(readFileSync("apps/web/public/plugins/truss2/plugin.wasm"), {
  manifest: {
    name: "truss2",
    abi_version: 1,
    kind: "element",
    elements: [{ name: "Truss2", kind: "element", nnodes: 2, ndm: 2, ndf: 2 }],
  },
});

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 3, 4);
n1.fix("all");
const el = m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: 100, kt: 40 });
m.plainPattern().nodalLoad(n2, { fx: 2, fy: 1 });
m.analysis("static", { solver: "bandGeneral" }).run(1);
el.force();       // Float64Array(4) = 全局节点力 [f1x, f1y, f2x, f2y] = K·u
m.systemMatrix(); // 含该单元刚度贡献
```

- `nodes` 必须是两个不同的节点句柄；`ka`、`kt` 必须是有限数；模型必须 `ndm = 2, ndf = 2`，否则
  `FeaError("badArgs")`。
- 公式：`e = (dx/L, dy/L)`、`t = (−e_y, e_x)`、`A = ka·e·eᵀ + kt·t·tᵀ`、`K = [[A, −A], [−A, A]]`；
  节点力 `f = ka(e·u_rel)e + kt(t·u_rel)t`，抗力向量 `[−f, +f]`。
- `kt = 0` 等价普通 2D 两力杆（轴向刚度 `ka = E·A/L`）；`kt > 0` 时具有横向刚度。
- 插件单元无质量、不支持 `eleLoad`，也不提供轴力/截面内力查询。

## 3. 错误与限制

| 情形 | 错误码 |
|---|---|
| ABI 版本不匹配 / 缺少必需导出 / wasm 有 imports / 坏 wasm / 名称或 manifest 不一致 | `abiMismatch` |
| 未知选项 / 非法 `source` / 插件材料或单元规格不合法（节点、维度、`ka/kt`、零长度等） | `badArgs` |
| `fetch` 失败 / HTTP 非 2xx | `io` |
| 插件方法返回失败 / 创建句柄失败 | `other` |

- 一个 `.wasm` 提供一个单轴材料或一个 2 节点 2D 单元；单线程；无 imports；ABI 版本 1。
- 插件不是安全沙箱：只加载可信来源的 `.wasm` 或 JS 代码。
- 浏览器示例：打开浏览器模拟器，选择「WASM 插件 · MyDamper 悬臂梁」，运行时 `fetch`
  `/plugins/my-damper/plugin.wasm` 并求 10 步悬臂梁；同一页面可连续再次点击运行（结果一致，不重复 fetch）。

原生动态库插件（Rust）与 SDK 的完整说明见仓库 `docs/plugins.md`。
