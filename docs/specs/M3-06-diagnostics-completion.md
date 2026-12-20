# M3-06 · 诊断补全：`EnvelopeRecorder` + 二进制矩阵导出

> 状态：**实现完成（2026-12-20）** —— M3 遗留清理第 2 片（M3-04 的 `EnvelopeRecorder` / `ArrayBuffer` 导出缺口）。
> 依赖：M3-04（`recorder` / `recorders` 钩子 / `massMatrix` / `systemMatrix`）。

## 1. 目标 / 非目标

**目标**

- `m.envelopeRecorder(opts) → EnvelopeRecorder`：节点标量响应或单元轴力（选项形状/校验同 `recorder`），每个成功步更新极值 `max / min / absMax` 与**首次**达到时刻；不保存逐 step 历史。
- `m.systemMatrix({ binary: true })` / `m.massMatrix({ binary: true })` → `ArrayBuffer`（little-endian COO 字节布局）；无参 / `{}` / `{ binary: false }` 仍返回原 COO 对象（向后兼容）。
- Rust API：`Session::add_envelope_recorder`、`Envelope`、`coo_to_bytes`、`Session::system_matrix_binary`、`Session::mass_matrix_binary`；wasm 类 `EnvelopeRecorder` + 导出/d.ts；单测 + JS 测试 + example。

**非目标**

- 不新增 recorder 字段（`basicForce` / `sectionForce` …）、不多 dof 单记录器、不做文件 sink、不做压缩/稀疏其它格式（CSR/MatrixMarket）；`writeSystemMatrix` 文件写仍不做（浏览器无 FS）。

## 2. API

```js
const env = m.envelopeRecorder({ node: n2, dof: "ux", response: "disp" });  // 或 { element: el, field: "axialForce" }
env.max(); env.maxTime(); env.min(); env.minTime(); env.absMax(); env.absMaxTime();
env.length; env.clear();

const buf = m.systemMatrix({ binary: true });  // ArrayBuffer
const mbuf = m.massMatrix({ binary: true });
```

| 入口 | 说明 |
|---|---|
| `m.envelopeRecorder({ node, dof, response? })` | 节点包络记录器；`dof` 名或 1-based；`response` = `"disp"`（默认）/`"vel"`/`"accel"`/`"reaction"` |
| `m.envelopeRecorder({ element, field })` | 单元包络记录器；当前仅 `field: "axialForce"` |
| `env.max()` / `env.min()` / `env.absMax()` | 最大 / 最小 / `|v|` 最大（返回样本值本身，带符号）；无有限样本 → `NaN` |
| `env.maxTime()` / `env.minTime()` / `env.absMaxTime()` | **首次**达到对应极值的时刻；并列保留首次；无有限样本 → `NaN` |
| `env.length`（getter） | 已记录成功步样本数（含 NaN 样本） |
| `env.clear()` | 清空（`length = 0`、全部 → `NaN`）；记录器仍挂在模型上，后续成功步继续记录 |
| `m.systemMatrix(opts?)` / `m.massMatrix(opts?)` | 无参 / `{}` / `{ binary: false }` → COO 对象 `{ n, values, rowIndices, colIndices }`；`{ binary: true }` → `ArrayBuffer` |

**校验 / 错误码**

- `envelopeRecorder`：与 `recorder` 同契约 —— `node`/`element` 二选一（否则 `badArgs`）、`dof` 仅节点、`field` 仅单元、未知键/未知 `response`/未知 `field`/错类型句柄 → `badArgs`；节点或单元不存在 → `notFound`；节点 dof 越界 → `badArgs`；单元不支持 `axialForce` → 同 `axialForce()` 的错误。
- 矩阵导出选项：`opts` 缺省 / `undefined` / `null` / `{}` → 默认 COO 对象；`opts` 非对象/数组（如 `3`、`"binary"`、`[]`）→ `badArgs`；未知键 → `badArgs`；`binary` 非布尔（`"yes"` / `1` / `null`）→ `badArgs`（`{ binary: undefined }` 视为缺省）。

## 3. 语义细节

- **包络更新时机**：与 `recorder` 相同 —— 每个**成功步**（commit 与 `time` 更新之后）；失败步/回滚步不计。`record_step()` 先采样一次当前已提交状态（节点 disp/vel/accel/reaction 或单元 `axialForce`），同一样本同时喂给 `recorders` 与 `envelopes`。
- **样本为 `NaN`**（如单元缺 `axialForce`）：计入 `length`（样本数），不参与 `max/min/absMax` 比较；若全部样本为 `NaN` → 三个极值与时刻保持 `NaN`。
- **并列**：`>` / `<` 严格比较，并列保留首次出现的 `(值, 时刻)`；`absMax` 并列（如 `-3` 先于 `3`）保留首次的带符号值。
- **清空**：`Envelope::clear()` 重置 `count = 0` 与全部极值/时刻为 `NaN`（保留 spec）。
- **二进制布局**（`coo_to_bytes`，little-endian）：

```text
offset 0        : u32 n
offset 4        : u32 nnz
offset 8        : f64 values[nnz]     （8 字节对齐）
offset 8+8·nnz  : u32 rows[nnz]
offset 8+12·nnz : u32 cols[nnz]
total           : 8 + 16·nnz bytes
```

  - 与 COO 对象一一对应（同序三元组，逐字节相等）；`system_matrix_binary()` = `system_matrix()` 后编码，`mass_matrix_binary()` = `mass_matrix()`（含有限性校验 → `nonFinite`）后编码。
  - `n` / `nnz` 超出 `u32::MAX` → `badArgs`（`matrix too large ...`）。
  - JS 端零拷贝视图：`new Float64Array(buf, 8, nnz)`、`new Uint32Array(buf, 8 + 8*nnz, nnz)`、`new Uint32Array(buf, 8 + 12*nnz, nnz)`。

## 4. 实现位置

| 位置 | 内容 |
|---|---|
| `crates/feajs-api/src/session.rs` | `Envelope`（`new/update/clear`）· `Session.envelopes` · `validate_recorder_spec` / `sample_value`（`recorder`/`envelopeRecorder` 共用）· `add_envelope_recorder` · `record_step` 更新两套记录器 · `coo_to_bytes` · `system_matrix_binary` / `mass_matrix_binary` |
| `crates/feajs-api/src/lib.rs` | 导出 `Envelope`、`coo_to_bytes` |
| `crates/feajs-wasm/src/classes.rs` | `EnvelopeRecorder` wasm 类 · `Model.envelopeRecorder` · `Model.recorder` 的选项解析抽到共用 `parse_recorder_spec` · `parse_binary_flag` · `systemMatrix(opts?)` / `massMatrix(opts?)` 返回 `ArrayBuffer` |
| `crates/feajs-wasm/src/lib.rs` · `packages/fea.js/scripts/build.mjs` | 导出 `EnvelopeRecorder`；d.ts：`EnvelopeRecorder`、`MatrixCOO` 接口、`systemMatrix`/`massMatrix` 重载、`Model.envelopeRecorder` |
| `crates/feajs-api/tests/l3_envelope_export.rs` | 5 测试：包络对拍 recorder 历史 · 并列/NaN/clear 单元 · 校验 + 单元轴力包络 · 二进制 K 字节布局对齐 · 二进制 M + 溢出 `nonFinite` + `u32` 越界 `badArgs` |
| `tests/js/l3_envelope_export.test.ts` | 4 测试：节点包络（与 recorder 逐值一致 + clear/续记）· 单元轴力包络 + 选项契约 · `systemMatrix({binary:true})` 解码对照 · `massMatrix` 二进制 + 选项校验 |
| `examples/envelope_export.js` · `examples/README.md` | 示例（包络 + 二进制矩阵） |

## 5. 与 OpenSees 的关系

- fea.js 自有对象式 API（非 OpenSees `EnvelopeNodeRecorder` 命令）；`maxTime/minTime` 语义（首次达到，并列保留首次）为本项目定义并文档化。
- 二进制布局为本项目定义（目的：浏览器/Node 零拷贝解析与确定性字节序），不依赖 OpenSees `writeSystemMatrix` 文本格式。

## 6. 测试与验证

- Rust：`cargo test -p feajs-api --test l3_envelope_export` 5/5；`cargo test --workspace` 全过（计数见 `docs/00` §3f）。
- JS：`pnpm test`（新增 `tests/js/l3_envelope_export.test.ts` 4 测试）；`node examples/envelope_export.js`；`pnpm docs:build` ✓。
- 无新 golden（纯 fea.js 语义 / 字节布局自洽 + 与既有 recorder、COO 对象交叉对照）。

## 7. 已知缺口（剩余）

- recorder 更多单元字段 / 多 dof / 采样定时器 / 文件 sink；
- 二进制矩阵的其它稀疏格式（CSR / dense）与文本导出；
- 其它 M3 遗留见 `docs/00` §3f / `docs/MILESTONE-M3.md` §10。
