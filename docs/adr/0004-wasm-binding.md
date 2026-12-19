# ADR-0004 · wasm 绑定：wasm-bindgen 类 + 薄 TS facade，单线程

- 状态：**Accepted**（2026-12-18）
- 相关：[`../02-feajs-开发计划.md`](../02-feajs-开发计划.md) §3.10

## 决策

- `#[wasm_bindgen]` 导出类：`Model`、`Node`、`Element` 句柄、材料/截面类、`FeaError`。
- 句柄内部：`Rc<RefCell<Session>>` + `Tag`；每个方法 `borrow()` 一次，不持借回调 JS。
- 选项对象经 `serde-wasm-bindgen`；错误 `Result<T, FeaError>` → JS 异常（`js_sys::Error` + `name="FeaError"` + `code`）。
- `Vec<f64>` → `Float64Array`（复制）；批量读接口减少跨界。
- wasm-bindgen 不支持类继承 → 一个类型一个类；TS facade 保留精确类型。
- 单线程 wasm（无 COOP/COEP）；求解放 Web Worker。
- 体积预算：`opt-level="z"` + lto + `wasm-opt -Oz` + `panic="abort"`；raw ≤1.5 MB / gz ≤500 KB（M5 门槛）。

## M1 落地补充（2026-12-18）

- 句柄类：`Model/Node/PlainPattern/Analysis/ElementRef` 持 `Rc<RefCell<Session>>`（`ElementRef` 另带 tag）；`Elastic/Truss` 是无状态的规格对象。
- wasm-bindgen 0.2.130 **导出函数不支持变参 `&[JsValue]`** → 变参由 JS facade 收成数组（`Node.__fix`、`Model.addNode(tag, arr)`）。
- `&Truss` / `&Node` 作为方法参数可用（不需要 clone 句柄）。
- 错误：`to_js_err` 造 `js_sys::Error`，`name="FeaError"`、`code=err.code()`。

## M1 落地补充 2（2026-12-19）

- 新导出类：`LinearSeries` / `ConstantSeries`（TimeSeries）· `LoadControl`（integrator）· `Linear`（algorithm）；均带 `kind` getter，供 Rust 侧用 `Reflect::get(..,"kind")` 判别。
- 删除 M0 探针 `spike_llt`（wasm 体积/速度 spike 已定稿，见 ADR-0002）；基准保留为 `crates/feajs-numerics/examples/bench_sparse.rs`。
- JS 测试改用 **vitest**：`tests/js/*.test.ts`（`pnpm test`，root `vitest.config.ts`）；旧 `node tests/js/*.mjs` 脚本已删。

## M2 落地补充（2026-12-19，M2-01）

- **`m.addElement(spec)` 变成 JS facade 分派**：wasm 侧导出类型化方法 `addTruss(el: &Truss)`、`addBeam2D(el: &ElasticBeamColumn2D)`；
  `packages/fea.js/src` shim 里的 `Model.prototype.addElement` 读 `spec.kind` 分派（未知 kind → 抛 `FeaError{code:"badArgs"}`）。
  新增单元类型 = wasm 加一个类型化 `add*` 方法 + facade 的 `switch` 加一行（Rust 侧保持强类型，不做 Reflect 拆包）。
- **dof 名称表按 `ndm/ndf` 生成**：`dof_names(ndm, ndf)`：`ndm=2, ndf=3` → `[ux, uy, rz]`；`ndm=3, ndf=6` → `[ux, uy, uz, rx, ry, rz]`；
  `single_dof`（`fix` / `isFixed`）与 `nodalLoad` 的 `fx/fy/fz/mx/my/mz` 都走这张表（旧实现写死 `mz → 5` 在 2D 框架模型里会越界）。
- `Element` trait 增可选查询 `basic_force()` / `basic_deformation()`（默认 `None`）→ `ElementRef.basicForce()/basicDeformation()`；
  Truss 上调用 → `FeaError("unimplemented")`。

## M2 落地补充 2（2026-12-19，M2-02 / M2-03）

- 算法类 `NewtonRaphson` / `ModifiedNewton`（`{tol?, maxIter?}`，带 `kind` getter）随 `analysis({algorithm})` 传入；
  `Steel01` / `Concrete01` 为 wasm 类（getter 回读参数 + `kind`）。
- **嵌套规格对象走 JS facade 数据类**：`RectPatch` / `StraightLayer` / `FiberSection` / `ZeroLengthSection` 是 `build.mjs` shim 里的
  纯数据类（构造器只 `Object.assign` + 设 `kind`），wasm 侧不导出对应结构体；`m.addElement(spec)` facade 分派到
  `wasm addZeroLengthSection(i: &Node, j: &Node, section: JsValue)`，由 Rust 用 `Reflect` 读字段并校验/构造
  `FiberSection2D`（材料对象同样按 `kind` 经 `MatSpec::from_js`）。好处：wasm-bindgen 不用导出嵌套结构体与数组桥；
  代价：这些规格对象的参数错误在 `addElement` 时才抛（不是 `new` 时）。
- `DisplacementControl` 是 wasm 类（`{node: &Node, dof: string|number, step}`），`Analysis` 保存 `Integrator` 枚举
  （`LoadControl{step} | DisplacementControl{node,dof,step}`）；`Session::run_with(solver, steps, integrator, algorithm)`
  统一 `a.run(n)` 分派。
- 注意 wasm-bindgen 允许 `#[wasm_bindgen(getter)] fn dof(&self) -> JsValue`（按存储类型返回 string / number）。

## M2 落地补充 3（2026-12-19，M2-04）

- 新增 wasm 类 `Legendre` / `Lobatto`（`{points?}`，getter `points`/`kind`；构造器用 `IntegrationRule::points_weights()` 校验）。
- `Model.addDispBeam2D(i: &Node, j: &Node, section: JsValue, integration: JsValue)`（`js_name = addDispBeam2D`）：
  `integration` 为 `null` 时在 Rust 侧默认 `Legendre{3}`；`section` 仍走 `parse_fiber_section`（新增 `CircPatch` 分支）。
- facade 数据类 `CircPatch` / `DispBeamColumn2D`；`addElement` 的 `DispBeamColumn2D` 分支在调用 wasm 前检查
  `o.i/o.j instanceof Node_`（wasm-bindgen 对 `&Node` 参数给的是原生 `TypeError`，不是 `FeaError`——要 `badArgs` 就在 facade 挡）
  以及 `transform.kind`（仅 `Linear2D`；`PDelta2D` → `unimplemented`）。
- `ElementRef.sectionForce()/sectionDeformation()` → `Float64Array(2·nIP)`；`Session::{section_force, section_deformation}`；
  `Element` trait 增默认 `None` 的 `section_force()/section_deformation()`。
- 元素自身持有 `Vec<Box<dyn Section2D>>`（构造时 `clone_box` 出 n 份）——「元素内多份截面」用 trait 对象数组，wasm 侧不暴露。

## M2 落地补充 4（2026-12-19，M2-05a）

- 新 wasm 材料类 `ElasticPP`（`{E, epsyP, epsyN, eps0?}`）· `Steel02`（`{Fy, E, b, R0?, cR1?, cR2?}`，默认 15/0.925/0.15）。
- `MatSpec` 增 `ElasticPP` / `Steel02` 变体（`from_js` 读同名字段；缺省参数用 `opt_f64(...).unwrap_or(默认)`）——`Truss` 与
  `RectPatch`/`StraightLayer` 的 `material` 自动可用。
- `ElasticPP` 的 `epsyN` 在构造器里若 `> 0` 取相反数（与 OpenSees 行为一致）；getter 回读取反后的值。

## M2 落地补充 5（2026-12-19，M2-05b）

- 新 wasm 类 `PDelta2D`（`kind = "PDelta2D"`）；`parse_pdelta(transform)` 统一解析：`null/undefined`/`Linear2D` → `false`，`PDelta2D` → `true`，其他 → `badArgs`。
- `ElasticBeamColumn2D` wasm 规格对象增 `pdelta: bool`（构造器读 `transform.kind`）；`Model.addBeam2D` 改调
  `Session::add_beam2d_with(..., el.pdelta)`。
- `Model.addDispBeam2D(i, j, section, integration, transform)` 增第 5 参 `transform`；新 `Model.addForceBeam2D(i, j, section, integration, transform)`
  （`integration` 为 `null` → `Lobatto{3}`）。facade `addElement` 透传 `o.transform ?? null` / `o.integration ?? null`。
- facade 数据类 `ForceBeamColumn2D`（`opts` + `kind`）；`addElement` 分支校验 `i, j instanceof Node` 后调用 wasm `addForceBeam2D`。
- 旧行为变更：`DispBeamColumn2D` / `ElasticBeamColumn2D` 的 `transform: new PDelta2D()` 不再抛 `unimplemented`（现已实现）。

## M2 落地补充 6（2026-12-19，M2-06）

- 新 wasm 类 `Linear3D { vecxz }`（`new Linear3D(opts?)`：`vecxz` 缺省 `[0,0,1]`，接受 JS Array 或 Float64Array → `to_f64_array` 辅助；
  getters `kind` / `vecxz: Float64Array`）。
- 新 wasm 规格类 `ElasticBeamColumn3D { i, j, a, e, g, jt, iy, iz, vecxz }`（`kind = "ElasticBeamColumn3D"`；构造器校验 6 参数
  `>0` / 有限、`transform.kind == "Linear3D"` 并读其 `vecxz`）；`Model.addBeam3D(el) → ElementRef`。
- `feajs-api` 复导出 `Linear3D`（此前只导出 `IntegrationRule`）。
- facade `addElement`：`kind === "ElasticBeamColumn3D"` → 直接透传 wasm 类（无需 facade 数据类）；导出列表加 `Linear3D` / `ElasticBeamColumn3D`。
- 3D 单元沿用现有 `ElementRef` 查询（`basicForce/basicDeformation/force/axialForce`，12 元）；核心 `Domain`/`Session`/`dof_names(3,6)` 无需改动。

## M2 落地补充 7（2026-12-19，M2-05c）

- 新 wasm 材料类 `Concrete02`（`{fpc, epsc0, fpcu, epsU, lambda?, ft?, Ets?}`；缺省 `lambda=0.1`、`ft=0.1·|fpc|`、`Ets=0.1·|fpc|/|epsc0|`；
  getters `fpc epsc0 fpcu epsU lambda ft Ets kind`；`#[allow(non_snake_case)]` 用于 `epsU` / `Ets` getter）。
- `MatSpec` 增 `Concrete02` 变体（`from_js` 用 `opt_f64(...).unwrap_or(缺省)` 读可选参数）——`Truss` 与 patch/layer 自动可用。
- `feajs-materials` 增 dev-dependency `serde_json = "1"`（`concrete02` 单测直接读 `tests/golden/L2_concrete02.json` 的 41 点材料路径）。
- 错误模型不变；`Concrete02` 结构字段较多，`new(...)` 7 参数 → `#[allow(clippy::too_many_arguments)]`。

