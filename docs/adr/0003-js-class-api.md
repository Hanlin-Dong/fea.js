# ADR-0003 · 对外接口：JS 类 API（唯一接口）

- 状态：**Accepted**（原则）；具体签名 M1 前冻结
- 设计草案：[`../04-feajs-JS-API设计.md`](../04-feajs-JS-API设计.md)

## 决策

- **唯一对外接口 = JS 类 API**：`new Model({ndm, ndf})` → `m.addNode(1,0,0)` → `m.addElement(new Truss({i, j, A, material}))` → `m.analysis("static", {...}).run(1)`。
- 类 + 选项对象；不解析命令字符串；**不做 OpenSeesPy 兼容层**；**不做 Python 绑定**。
- 数值出入 `Float64Array` / number｜矩阵行主序；错误抛 `FeaError`（`name="FeaError"`, `code`）；无错误码返回。
- 无全局单例：多 `Model` 互不影响；`model.dispose()` 后句柄失效（`FeaError("disposed")`）。
- 材料/截面/变换是可复用规格对象（`clone_box` 按需克隆），不消耗、不绑 tag。
- TS 类型：wasm-bindgen 自动生成 `.d.ts` + 薄 TS facade 精修。

## 待定

见 `04` §6 的 Q1–Q6（`addNode` 变参 vs 对象；`fix` 的 dof 名；收敛判据位置；单元节点引用方式；eleLoad 入口；TimeSeries 形态）。

## M1 落地补充（2026-12-18）

- `m.addElement(new Truss({...}))` 返回 **`ElementRef`**（`tag` / `axialForce()`），不返回同一个 Truss 对象。
- `n.fix("ux", "uy")`、`m.addNode(1, 0, 0)` 的变参由 JS facade 收成数组（wasm 侧 `__fix` / `addNode(tag, array)`）。
- `m.analysis("static", { solver })`：M1 只认 `solver`；其余选项对象 → `unimplemented`。

## M1 落地补充 2（2026-12-19）：TimeSeries 命名 + integrator / algorithm 对象

- **命名冲突**：`Linear` 同时是时间序列名与算法名（OpenSees 亦如此），JS 一个命名空间放不下。0.1-dev 阶段定为：
  - 时间序列：**`LinearSeries`** / **`ConstantSeries`**（`Linear` / `Constant` 是 M1 中段用过的临时名，未发布，已全量改名）
  - 算法：**`Linear`**（M2 起 `NewtonRaphson` / `ModifiedNewton` …）
  - 积分器：**`LoadControl({ stepSize? })`**（默认 `stepSize = 1`）
- `m.analysis("static", { solver?, integrator?: LoadControl, algorithm?: Linear })`；`numberer` / `constraints` 仍未实现 → `unimplemented`。
- 每个对象类都有 `kind` getter（`"Linear"` / `"Constant"` / `"LoadControl"`），`plainPattern(series)` 与 `analysis` 用它判别（不依赖 `instanceof`，跨 wasm 副本也稳）。
- `LoadControl.stepSize` 作用：每步 `t += stepSize`（OpenSees 实测 `LoadControl 0.5` × 3 → t = 0.5, 1.0, 1.5）。
