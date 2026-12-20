# truss2 — fea.js 示例自定义单元 WASM 插件（`Truss2`）

fea.js WASM 插件 ABI v1 的**自定义单元**示例：2 节点 2D（`ndm = 2, ndf = 2`）线性弹簧单元
`Truss2`，同时具有轴向刚度 `ka` 与横向（剪切）刚度 `kt`。纯 `extern "C"` 导出，不依赖
`feajs-plugin-sdk` 的单轴材料宏（材料宏面向单轴材料；单元插件导出约定见 `docs/plugins.md`）。

## 数学定义

节点坐标 `(x1, y1)`、`(x2, y2)`；`dx = x2 − x1`、`dy = y2 − y1`，`L = sqrt(dx² + dy²)`（要求 `L > 0`；
JS 桥接层要求 `L > 1e-12` 与有限输入，否则以 `FeaError("badArgs")` 拒绝）。

- 单位向量：`e = (dx/L, dy/L)`（轴向）、`t = (−e_y, e_x)`（横向）。
- 局部（材料）2×2 刚度：`A = ka·e·eᵀ + kt·t·tᵀ`。
- 全局 4×4 切线刚度（dof 顺序 `[u1x, u1y, u2x, u2y]`）：
  `K = [[A, −A], [−A, A]]`（行主序 16 个 `f64`）。
- 节点相对位移：`u_rel = (u2x − u1x, u2y − u1y)`；
  内力 `f = ka·(e·u_rel)·e + kt·(t·u_rel)·t`；
  抗力向量（全局节点力）= `[−f, +f]`（节点 1 = `−f`，节点 2 = `+f`；等于 `K·u`）。

`kt = 0` 时退化为普通 2D 两力杆线性弹簧（轴向刚度 `ka = E·A/L`，等价内置 `Truss`）。
`t` 的正交方向取左旋 90°（`(−e_y, e_x)`）。

## WASM 导出（ABI v1）

| 导出 | 签名（C） | 说明 |
|---|---|---|
| `feajs_abi_version` | `uint32_t feajs_abi_version(void)` | 返回 `1` |
| `feajs_elem_nnodes` | `uint32_t feajs_elem_nnodes(void)` | 返回 `2` |
| `feajs_elem_ndm` | `uint32_t feajs_elem_ndm(void)` | 返回 `2` |
| `feajs_elem_ndf` | `uint32_t feajs_elem_ndf(void)` | 返回 `2` |
| `feajs_elem_name_ptr` | `const uint8_t *feajs_elem_name_ptr(void)` | 单元名 `Truss2` 的静态 UTF-8 指针（可选导出） |
| `feajs_elem_name_len` | `size_t feajs_elem_name_len(void)` | 单元名字节长度（可选导出） |
| `feajs_elem_stiffness` | `const double *feajs_elem_stiffness(double x1, double y1, double x2, double y2, double ka, double kt)` | 写静态 `[f64;16]`（行主序 4×4），返回其指针 |
| `feajs_elem_force` | `const double *feajs_elem_force(double x1, double y1, double x2, double y2, double ka, double kt, double u1, double u2, double u3, double u4)` | 写静态 `[f64;4]`（`[f1x, f1y, f2x, f2y]`），返回其指针 |

- 输出缓冲为插件内**静态** `[f64; N]`（wasm 单线程；下一次调用覆盖前一次结果）。宿主每次调用后
  用**重新取得的** `memory.buffer` 视图拷贝 16 / 4 个 `f64`（小端）。输出零分量归一化
  `-0.0 → +0.0`（与内置 `Truss` 一致）。
- 非法输入（非有限参数、`L = 0`）原生函数保持简单：输出缓冲填 `NaN` 并返回指针；正常路径由
  JS 桥接层在调用前校验（`Number.isFinite`、`L > 1e-12`）并抛 `FeaError("badArgs")`。
- 无 imports（自包含 wasm 模块）。

## 构建与产物

```bash
# 仓库根（D:/OpenSeesRust）
cargo build -p truss2 --target wasm32-unknown-unknown --release
# 产物：target/wasm32-unknown-unknown/release/truss2.wasm

# 一次构建全部示例插件并复制到 web 静态目录 / 测试资产：
pnpm build:plugins        # = node scripts/build-plugins.mjs
```

`manifest.json`（`pnpm build:plugins` 复制到 `apps/web/public/plugins/truss2/manifest.json`）：

```json
{
  "name": "truss2",
  "version": "0.1.0",
  "abi_version": 1,
  "kind": "element",
  "elements": [
    { "name": "Truss2", "kind": "element", "nnodes": 2, "ndm": 2, "ndf": 2 }
  ]
}
```

## 宿主用法（JS）

```js
import { Model, loadWasmPlugin } from "fea.js";

const info = await loadWasmPlugin("/plugins/truss2/plugin.wasm", {
  manifest: { name: "truss2", abi_version: 1, kind: "element",
              elements: [{ name: "Truss2", nnodes: 2, ndm: 2, ndf: 2 }] },
});
// info = { name: "Truss2", kind: "element", elements: ["Truss2"], abiVersion: 1 }

const m = new Model({ ndm: 2, ndf: 2 });
const n1 = m.addNode(1, 0, 0);
const n2 = m.addNode(2, 3, 4);
n1.fix("all");
const el = m.addElement({ kind: "Truss2", nodes: [n1, n2], ka: 100, kt: 10 });
m.plainPattern().nodalLoad(n2, { fx: 2, fy: 1 });
m.analysis("static", { solver: "bandGeneral" }).run(1);
console.log(el.force()); // 全局节点力 [f1x, f1y, f2x, f2y]
```

`addElement({ kind: "Truss2", nodes: [i, j], ka, kt })` 仅在 `loadWasmPlugin` 已注册 `Truss2`
后可用；要求模型 `ndm = 2, ndf = 2`、`nodes` 为两个不同节点句柄、`ka / kt` 有限数，否则
`FeaError("badArgs")`。
