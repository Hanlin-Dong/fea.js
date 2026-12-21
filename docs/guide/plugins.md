# 插件与自定义材料（用户指南）

> 面向使用者的概览。完整 ABI / SDK / 错误码 / Gate 数字见 [`docs/plugins.md`](../plugins.md)；
> 教程式示例见 [`examples/js_material_damper.js`](../../examples/js_material_damper.js) 与浏览器模拟器
> 第 5 个示例（`apps/web`）。

fea.js 支持四种「自带材料/单元」的方式：**Rust 内置**、**原生动态库插件**（C ABI v1）、
**WASM 插件**（浏览器 / Node 运行时加载 `.wasm`）和 **JS class**（`registerUniaxialMaterial`）。
它们进入同一个材料注册表/单元集合，内置与插件走同一条路。

## 1. JS class：注册一个单轴材料（零构建）

```js
import {
  registerUniaxialMaterial,
  Model,
  Truss,
  DisplacementControl,
  NewtonRaphson,
} from "fea.js";

// 材料原型：必需 setTrialStrain / stress / tangent / commit / revert
const MyDamperProto = {
  eps: 0, sig: 0, commitStrain: 0, commitSig: 0,
  setTrialStrain(strain) {
    this.eps = strain;
    this.sig = this.E * strain; // E 由材料规格 { kind, E } 浅拷贝到实例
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
- 实例由 `Object.create(proto)` 创建，材料规格里除 `kind` 外的自有属性会浅拷贝到实例；**状态必须写在
  `this` 的自有属性上**（不要放共享原型里），否则多纤维/多单元会串状态。
- 注册名不得与内置或其他已注册材料重名；缺方法 → `FeaError`（`code = "badArgs"`）。
- 材料可进入 `Truss`、`FiberSection`（`RectPatch` / `StraightLayer` / `CircPatch`）等任何单轴材料位置。
- 每次调用跨越 wasm↔JS 边界：教学/原型合适，性能敏感建议内置或编译为 WASM 插件。

## 2. WASM 插件（浏览器 / Node 运行时加载 `.wasm`）

`fea.loadWasmPlugin(source, opts)` 加载一个自包含的 `.wasm` 插件（ABI 版本 1），并注册它提供的
**单轴材料**或**自定义单元**。`source` 可以是 URL 字符串（浏览器 / Worker 内 `fetch`）、Node 的
`Buffer` / `Uint8Array` / `ArrayBuffer`、`Response` 或 `WebAssembly.Module`。

### 2.1 单轴材料插件（`MyDamper`）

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
// info = { name: "MyDamper", kind: "uniaxial", materials: ["MyDamper"], abiVersion: 1 }

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0), n2 = m.addNode(2, 1, 0);
n1.fix("all"); n2.fix("uy");
const el = m.addElement(new Truss({ i: n1, j: n2, A: 1, material: { kind: "MyDamper" } }));
m.plainPattern().nodalLoad(n2, { fx: 1 });
m.analysis("static", {
  integrator: new DisplacementControl({ node: n2, dof: "ux", step: 0.01 }),
  algorithm: new NewtonRaphson({ tol: 1e-12, maxIter: 30 }),
}).run(1);
el.axialForce(); // 0.9952736318407962（MyDamper 的 stress(0.01) × A）
```

- 浏览器 / Worker：`await fea.loadWasmPlugin("/plugins/my-damper/plugin.wasm", { manifest })`
  （先 `await fea.init()`；见浏览器模拟器第 5 个示例）。
- 材料名必须与插件导出的名字一致（也可以不传 `manifest`，直接用插件导出名）。同一进程重复加载同一
  插件（相同 `kind + name + source`）是幂等的：返回同一 `info`，不重复注册、不抛错；同名首次注册为准
  （内置 / JS class / 插件）。同一 wasm 但请求不同 name（与导出名不一致）仍报 `abiMismatch`。
- **ABI 不匹配**（例如插件的 `feajs_abi_version()` 不是 1）→ `FeaError`，`err.name === "FeaError"`、
  `err.code === "abiMismatch"`，消息含 `got <实际>, want 1`。
- 坏字节 / 非 wasm / 需要 imports 的模块 / 缺少必需导出 → 同样 `abiMismatch`（消息说明原因）。
- 插件材料规格里的 `__h` / `__proto__` 等保留键会被忽略；内部句柄不可通过材料规格覆盖。
- 插件材料使用插件内固定常量（无参数）；材料句柄不做自动释放（实例生命周期内保留，页面卸载回收）。

### 2.2 自定义单元插件（`Truss2`）

`plugins/truss2` 是一个 2 节点 2D（`ndm = 2, ndf = 2`）线性弹簧单元插件，同时有轴向刚度 `ka`
与横向刚度 `kt`：

```js
import { readFileSync } from "node:fs";
import { loadWasmPlugin, Model } from "fea.js";

const info = await loadWasmPlugin(
  readFileSync("apps/web/public/plugins/truss2/plugin.wasm"),
  {
    manifest: {
      name: "truss2",
      abi_version: 1,
      kind: "element",
      elements: [{ name: "Truss2", kind: "element", nnodes: 2, ndm: 2, ndf: 2 }],
    },
  },
);
// info = { name: "Truss2", kind: "element", elements: ["Truss2"], abiVersion: 1 }

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 3, 4);
n1.fix("all");
const el = m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: 100, kt: 40 });
m.plainPattern().nodalLoad(n2, { fx: 2, fy: 1 });
m.analysis("static", { solver: "bandGeneral" }).run(1);
el.force();       // Float64Array(4)：全局节点力 [f1x, f1y, f2x, f2y] = K·u
m.systemMatrix(); // 含该单元 4×4 刚度块
```

- 要求模型 `ndm = 2, ndf = 2`；`nodes` 是两个不同节点；`ka`、`kt` 为有限数；否则 `FeaError("badArgs")`。
- `kt = 0` 退化为普通 2D 两力杆线性弹簧（轴向刚度 `ka`，等价内置 `Truss` 的 `E·A/L`）；`kt > 0`
  使单元具有横向刚度（2D 下无需额外横向约束即可承受任意平面节点力）。
- 单元仅有刚度/抗力（无质量；`ElementRef.axialForce()/basicForce()/stress()/strain()` 等不适用 →
  `unimplemented`；不支持 `eleLoad`）。
- 加载时校验插件导出的 `feajs_elem_nnodes = 2`、`feajs_elem_ndm = 2`、`feajs_elem_ndf = 2`，否则
  `abiMismatch`。

## 3. 原生动态库插件（Rust，桌面/服务器）

Rust 侧可用 C ABI v1 动态库（`crate-type = ["cdylib"]`）：`feajs-plugin-host::LoadedPlugin::load(path)`
→ `install(&mut registry)`，或 `feajs plugin new <dir>` 生成模板（模板自带独立 `[workspace]`，
生成到仓库 `plugins/<name>/` 后用 `cargo build --manifest-path plugins/<name>/Cargo.toml`）。详见
[`docs/plugins.md`](../plugins.md) 的「原生动态库插件」与 SDK 章节。

## 4. 错误码与限制摘要

| 情形 | 错误码 |
|---|---|
| ABI 版本不匹配 / 缺导出 / wasm 有 imports / 坏 wasm / manifest 名称或版本不一致 | `abiMismatch` |
| 未知选项 / 非法 `source` / 多材料或多单元 manifest / 规格校验失败（节点数、维度、`ka/kt`、零长度等） | `badArgs` |
| `fetch` 失败 / HTTP 非 2xx | `io` |
| 插件方法返回失败 / 创建句柄失败 | `other` |

- 一个 `.wasm` 只导出一个单轴材料或一个 2 节点 2D 单元；单线程；无 imports；ABI 版本必须为 1。
- 插件不是安全沙箱：只加载可信来源的 `.wasm` / JS 代码。
- 更多示例：浏览器模拟器「WASM 插件 · MyDamper 悬臂梁」示例（运行时 `fetch` 插件并解 10 步悬臂梁）。
