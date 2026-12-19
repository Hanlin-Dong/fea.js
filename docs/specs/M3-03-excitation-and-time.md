# Spec M3-03 · 地震动激励 `UniformExcitation` · 时程序列 `Path` / `Trig` · `loadConst` / `setTime`

> 状态：**已实现（2026-12-19）** —— M3 第三片；clean-room（结构动力学教材等效惯性力 + OpenSeesPy 3.8.0 黑盒探针）
> 公式出处：Chopra, *Dynamics of Structures*, 4th ed. (2012) §13.1（支座激励 → 等效荷载 `P_eff = −M ι ü_g`）；Clough & Penzien (1993) §26；`Path` / `Trig` / `loadConst` / `setTime` 语义由 OpenSees 3.8.0.0 探针实测（`scratch/probe_m3_03_*.py`）。
> 验证：`tests/golden/L3_excitation.json`（oracle openseespy 3.8.0，dev-only；6 个 case）。

---

## 1. 新增 API

| 入口 | 说明 |
|---|---|
| `new Path({ dt, values, factor?, startTime?, useLast? })` | 分段线性时程序列（M3-03）。`values`：`number[]`/`Float64Array`（非空）；`dt > 0`；`factor` 缺省 1；`startTime` 缺省 0；`useLast` 缺省 `false`。getters `dt` · `values`(Float64Array) · `factor` · `startTime` · `useLast` · `kind="Path"`。未知键/缺 `dt`/缺 `values`/`dt ≤ 0`/空 values/`useLast` 非布尔 → `badArgs`；非有限 → `nonFinite` |
| `new Trig({ tStart, tEnd, period, factor?, shift?, zeroShift? })` | 正弦时程序列。`tStart/tEnd/period` 必填；`factor` 缺省 1，`shift`/`zeroShift` 缺省 0。校验：`period > 0`、`tEnd ≥ tStart`、`factor ≠ 0`、`|zeroShift| ≤ |factor|` → 否则 `badArgs`；非有限 `nonFinite`。getters `tStart` · `tEnd` · `period` · `factor` · `shift` · `zeroShift` · `kind="Trig"` |
| `m.uniformExcitation({ direction, series })` | 地震动激励（可多次调用叠加）。`direction`：`1..=ndm` 且 `< ndf`（1 = x）或平动 dof 名 `"ux"`/`"uy"`/`"uz"`；`series`：`LinearSeries`/`ConstantSeries`/`Path`/`Trig`（其 `factor_at(t)` 视作地面加速度 `a_g(t)`）。未知键、越界、非平动 dof 名、缺 `series` → `badArgs`；`direction` 非有限 → `nonFinite` |
| `m.loadConst(opts?)` | `m.loadConst()`：冻结**调用时已存在**的 Plain / UniformExcitation 模式（按当前 `time` 求值；已冻结的保持原冻结时刻），`time` 不变。`m.loadConst({ time })`：先冻结再令 `time = time`（如 `{time: 0}` 重置时间轴、荷载保持）。**之后新增的模式不冻结**（与 OpenSees 一致）。冻结的模式 `dP/dt = 0`。未知键 → `badArgs`；`time` 非有限 → `nonFinite` |
| `m.setTime(t)` | 直接设 `time = t`（`setTime(0)` 重置时间轴）；不改变已冻结的荷载。非数字 → `badArgs`；非有限 → `nonFinite` |
| `plainPattern(series?)` | 序列参数现接受 `LinearSeries` / `ConstantSeries` / `Path` / `Trig`（此前仅前两种） |

Rust 面：`feajs_core::{Path, Trig}`（`TimeSeries` 实现；`Path::new(dt, values, factor, start_time, use_last)`、`Trig::new(t_start, t_end, period, factor, shift, zero_shift)`）；
`feajs_api::{Path, Trig, UniformExcitation}` 重导出；`Session::{add_uniform_excitation(dir, series), load_const(time: Option<f64>), set_time(t)}`；
`Session` 字段 `uniform_excitations: Vec<UniformExcitation>`；**冻结状态按模式存**：`PlainPattern.frozen: Option<f64>` 与 `UniformExcitation.frozen: Option<f64>`（`None` = 未冻结）；自由函数 `load_vectors(patterns, uniform_terms, ndf, order, pos, t) -> (P, dP/dt)`（`uniform_terms` 项为 `(series, w=M·r_dir, frozen)`）。
> 约定：选项值显式 `null` 视同缺省（`get_prop` 约定）；`opts` 为数组 → `badArgs`（`check_opts_keys` 拒数组）。

## 2. 公式

### 2.1 `Path`（factor_at(t)）

`n = values.len()`，`t_last = startTime + (n−1)·dt`，`factor_at(t) = factor · v(t)`：

- `t < startTime` → 0（`NaN` 也 → 0）；
- `startTime ≤ t < t_last` → 线性插值：`x = (t − startTime)/dt`，`i = ⌊x⌋`（≤ n−2），`v = values[i] + (values[i+1] − values[i])·(x − i)`；
- `t ≥ t_last` → `useLast ? values[n−1] : 0`（**`useLast=false` 时端点 `t_last` 本身也为 0**，OpenSees 实测）；
- `n = 1`：`t < startTime` → 0；否则 `useLast ? values[0] : 0`。

`factor_rate(t)`：区间内 `factor·(values[i+1]−values[i])/dt`，其余 0。

### 2.2 `Trig`（factor_at(t)）

`φ = shift − (period/2π)·arcsin(zeroShift / factor)`；`tStart ≤ t ≤ tEnd` 时

```
factor_at(t) = zeroShift + factor · sin( 2π(t − tStart)/period + φ )
```

窗口外 → 0。`factor_rate(t) = factor·(2π/period)·cos(2π(t − tStart)/period + φ)`（窗口内）。

> ⚠ 实测修正：OpenSees 3.8.0 的 `Trig` 在 `zeroShift ≠ 0` 时是 **`zeroShift + factor·sin(…)`**（常数偏移 `zeroShift` 叠在正弦上），
> 与文档页只写 `factor·sin(…)` 不同；`scratch/probe_m3_03_c.py` 实测差恒为 `+0.5 = zeroShift`。fea.js 按实测行为实现。

### 2.3 `UniformExcitation`（等效地震荷载）

对方向 `dir`（0-based 平动 dof）定义影响向量 `r_dir`：每个节点 `dof == dir` 的分量为 1，其余 0。地面加速度 `a_g(t) = series.factor_at(t)`。

```
P_eff(t) = − a_g(t) · (M · r_dir)        （M = 节点对角质量 + 单元质量，assemble_mass_matrix）
dP_eff/dt = − factor_rate(t) · (M · r_dir)
```

`Session::uniform_terms()` 预乘 `w = M·r_dir`（`w[i] = Σ_j M[i,j]·r[j]`，COO 三元组乘向量），`load_vectors` 中累加 `p[g] −= a_g·w[g]`、`dp[g] −= rate·w[g]`。
与普通 `Plain` 荷载叠加；`load_and_rate` / `assemble_load_vector` / 位移控制闭包统一走 `load_vectors`。

### 2.4 `loadConst` / `setTime`

- `load_const(time)`：对**调用时已存在**的每个模式（`PlainPattern` 与 `UniformExcitation`）：若 `frozen` 为 `None` 则置 `Some(当前 time)`（已冻结的保持原冻结时刻）；若给 `time` 则再令 `self.time = time`。
  冻结的模式按 `frozen` 时刻求值且 `rate = 0`；未冻结模式（含之后新增的）照常随 `t` 变；`time` 仍可继续推进（静力 LoadControl / 时程 t+=dt）。
- 再次 `loadConst`：已冻结模式不变；上次冻结之后新增的模式在这次被冻结（取当时的 `time`）。
- `set_time(t)`：`self.time = t`；冻结状态不变（实测：`loadConst` 后 `setTime(2.0)`，下一静力步 `t=2.5`、荷载仍是冻结值）。

## 3. Oracle 探针（OpenSees 3.8.0.0）

| 探针 | 结论 |
|---|---|
| `timeSeries Path dt=0.5 values=[1,2,4]` | t=0.125→1.25、0.5→2.0、0.875→3.5、**t=1.0→0**；`t<startTime`→0；`startTime=0.5`：0.5→1.0、1.0→2.0、1.25→3.0、1.5→0 |
| `Path -useLast` | t=1.0→4.0、之后保持 4.0 |
| `Path -factor 2` | 全部 ×2 |
| `timeSeries Trig 0 2 1 -factor 2 -shift 0.25` | t=0.125→1.720131、1.0→0.494808、**2.0→0.494808**（含端点）、2.125→0 |
| `Trig … -zeroShift 0.5 -shift 0.3 -factor 2`、tEnd=0.5、period=0.4 | 实测 = `0.5 + 2·sin(2πt/0.4 + φ)`，`φ = 0.3 − (0.4/2π)·asin(0.25)`；t=0.55→0 |
| `pattern UniformExcitation tag dir -accel ts` | `P = −a_g·M_node·r_dir`（节点质量 factor 1；SDOF m=1, a_g=1 → `u₁ = −1/1700`）；仅 `-accel` 实现；dir 须在 `1..ndm` |
| **梁单元质量 + UniformExcitation** | OpenSees 3.8 给 **`−2·M_el·r`**（集中/一致、dir 1/2 都是 2×，`scratch/probe_m3_03_uniform3.py`）；Truss 单元质量是 1×。**fea.js 不跟随**（统一用物理一致的 `−(M_node+M_el)·r`）；golden 的单元质量 case 用 Truss，梁 case 只用节点质量 |
| `loadConst('-time', 0)`（t=1.5 → f=1.5） | `getTime()=0`；之后步 t=0.5,1.0,1.5 但 f 恒 1.5（冻结调用前因子） |
| `loadConst()`（t=1.5） | `getTime()=1.5`；之后 t=2.0,2.5、f 恒 1.5 |
| `setTime(2.0)`（t=0.5 → f=0.5） | 下一步 t=2.5、f=2.5（时间改、荷载按新 t） |

## 4. Golden `L3_excitation.json`（rtol 1e-9 / atol 1e-12）

| case | 模型 / 激励 | 记录 |
|---|---|---|
| `sdof_path` | SDOF（Truss A=1 E=100 → k=100，节点质量 m=1 ux）；`UniformExcitation` dir 1（ux）+ `Path(dt=0.05, values=[0,1,2,1,0,−1], factor=2)`；Newmark dt=0.05，12 步 | 每步 `t` + 节点 2 `[ux,uy,vx,vy,ax,ay]`；首步 `u₁ = −1/850` |
| `sdof_trig` | 同上 + `Trig(tStart=0, tEnd=0.5, period=0.4, factor=2, shift=0.3, zeroShift=0.5)` | 同上；`u₁ = −a_g(0.05)/1700` |
| `beam_nodal_dir2` | 悬臂梁（A=1 E=100 I=0.01，无单元质量）+ 节点质量 `uy=0.1`；dir 2（uy）+ `Path(dt=0.05, values=[1]×50)`；10 步 | 每步 `t` + 9 元 `[ux,uy,rz, vx,vy,vrz, ax,ay,arz]` |
| `truss_elem_dir1` | Truss A=2 E=100 `rho_os=0.04`（≡ fea.js `A=2, rho=0.02` → m=0.04）；dir 1（ux）+ 同上 Path；10 步 | 6 元；首步 `u₁ = −0.02/232 = −8.62069e-5`（`F=−M₂₂=−0.02`） |
| `static_loadconst` | SDOF 静力 `LinearSeries` F=1、`LoadControl 0.5`：2 步 → `loadConst({time:0})` → 2 步 | `t = [0.5, 1.0, 0.5, 1.0]`、`f = 100·u = [0.5, 1.0, 1.0, 1.0]` |
| `static_settime` | 1 步 → `setTime(2.0)` → 1 步 | `t = [0.5, 2.5]`、`f = [0.5, 2.5]` |

## 5. 测试与验收

| 层 | 内容 |
|---|---|
| `feajs-core::timeseries::tests` | +2：`path_matches_opensees_probe` · `trig_matches_opensees_probe` |
| `crates/feajs-api/tests/l3_excitation.rs` | 6：`sdof_uniform_excitation_path_and_trig_match_golden` · `beam_nodal_and_truss_element_mass_uniform_match_golden` · `static_loadconst_and_settime_match_golden` · `beam_element_mass_uniform_excitation_uses_full_m`（`uy=−1/1900, rz=−3/3800` 闭式，锁定 `−(M·r)` 语义）· `excitation_and_time_api_validation` · `loadconst_new_patterns_and_uniform_combos`（新增模式不冻结 · 多激励 + Rayleigh Linear≡Newton · DC + 激励 `t=−1`） |
| `tests/js/l3_excitation.test.ts` | 8：sdof Path（`u1=−1/850`）· sdof Trig · beam nodal dir2 · truss elem dir1（`−0.02/232`）· loadConst · setTime · 组合（新增模式不冻结 · 多激励 + Rayleigh Linear≡Newton）· 选项契约（Path/Trig/uniformExcitation/loadConst/setTime 非法输入） |
| Example | `examples/uniform_excitation.js`（Path / Trig 两段 12 步表） |

## 6. 实现落点

- `crates/feajs-core/src/timeseries.rs`：`Path` · `Trig`（`TimeSeries`）＋ 单测；`lib.rs` 重导出
- `crates/feajs-api/src/session.rs`：`UniformExcitation` 结构、`Session::{add_uniform_excitation, load_const, set_time, uniform_terms}`、`load_vectors` 自由函数；`load_and_rate` 改 `&mut self`、位移控制闭包改用 `load_vectors`；`lib.rs` 重导出
- `crates/feajs-analysis/src/lib.rs`：重导出 `assemble_mass_matrix`
- `crates/feajs-wasm/src/classes.rs`：`Path` / `Trig` wasm 类（构造器白名单 + getters）、`series_from_js`（`plainPattern` 与 `uniformExcitation` 共用）、`Model::{uniformExcitation, loadConst, setTime}`；`lib.rs` 导出
- `packages/fea.js/scripts/build.mjs`：导出 `Path` / `Trig`；d.ts 增类声明与 `Model` 三方法、`plainPattern` 序列联合
- oracle：`oracle/cases/L3_excitation.py` → `tests/golden/L3_excitation.json`

## 7. 已知边界（诚实）

- `Path` 的 `time` 数组 / `filePath` / `fileTime` / `-prependZero` 未实现（未知键 → `badArgs`）；`Trig` 全部参数已实现。
- `UniformExcitation` 只实现 `-accel`（速度/位移型激励 `-vel`/`-disp` 未实现）；`-fact` 缩放未暴露（需要时乘进 `series.factor`）。
- **OpenSees 3.8 梁单元质量在 `UniformExcitation` 下是 `−2·M_el·r`**（探针实测，成因未查，疑为其 `addInertiaLoadToUnbalance` 行为）——fea.js 不跟随，按 `−(M_node+M_el)·r` 的物理一致形式实现；golden 中梁 case 只用节点质量、Truss 单元质量 case 两边一致（1×）。
- `loadConst` 冻结后没有“解冻”API（与 OpenSees 一致：只能继续用冻结荷载或新建模型）；`setTime` 不改变冻结状态（实测一致）。`loadConst` 只冻结调用时已存在的模式，之后新增的模式不冻结（与 OpenSees 实测一致）。
- **位移控制（DC）与冻结 / 激励的边界**：DC + `loadConst` 冻结后 `dP/dt = 0` → 增广方程最后一列全零 → fea.js 返回 `singular`（OpenSees 3.8 仍能推进反力，语义不同，未跟随）；DC + 仅 `UniformExcitation`：fea.js 按 `dP/dt` 求解（`Linear` 序列有解析解），OpenSees 3.8 报 `zero reference load`。
- 静力 `LoadControl` + `UniformExcitation`：fea.js 按 `P_eff(t)` 求（等价于跟时间变化的等效静力），OpenSees 3.8 静力分析不接受仅 UniformExcitation 的模型（未对拍）。
- 自由 dof 上的 `UniformExcitation` 残差同样计入 `reaction`（`reaction = f_int + M a + C v − P`）。
- 可选属性显式 `null` 视同缺省（`useLast: null` → `false`，`factor: null` → 1，`loadConst({time: null})` → 不改 time）；`opts` 为数组 → `badArgs`。方向索引须 `< ndm` 且 `< ndf`（`dir < ndf`，否则 `badArgs`）。
