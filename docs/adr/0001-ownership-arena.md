# ADR-0001 · 所有权模型：arena + Tag + 上下文视图

- 状态：**Accepted**（2026-12-18）
- 相关：[`../../02-feajs-开发计划.md`](../02-feajs-开发计划.md) §3.3

## 背景

OpenSees 里 `Element` 持有 `Node*` / `UniaxialMaterial*` 裸指针，`Domain` 又统一拥有它们。这种「共享可变图」直接照搬到 Rust 会卡在借用检查器上。

## 决策

- `Model` 用 **arena（`slotmap::SlotMap<Tag, …>`）** 拥有所有对象（nodes / elements / materials / sections / transforms / patterns …）。
- 元素、截面等**只存 `Tag`**，不存引用。
- 分析遍历时把 `Model` 的**不相交字段**拆开借出，组成 `ElemCtx<'a>`（`&mut` 上下文）/ `ElemView<'a>`（只读）传给元素方法（`out: &mut Matrix` 填缓冲）。
- JS 侧的对象句柄 = `Rc<RefCell<Session>>` + `Tag`（见 ADR-0004）。
- 所有 crate `#![forbid(unsafe_code)]`。

## 放弃的备选

| 方案 | 为何不用 |
|---|---|
| `Rc<RefCell<dyn Element>>` 图 | 运行时 `BorrowMutError` 风险、非 `Send`、慢 |
| `unsafe` 裸指针（照抄 C++） | 违背重写初衷 |

## 后果

- 无 unsafe、Send；多 Model 天然隔离。
- 深拷贝元素 = `clone_box`（对应 OpenSees `getCopy`）。
