# M7-06 · `responseSpectrum` 反应谱分析

> 日期：2026-12-21 · 状态：**M7-06（`docs/02` §M7 优先级 9 前半）实现完成（提交 `86834be`；独立审查结论 通过 0 Blocker / 0 Major / 2 Minor → 2 Minor 已修订：`numModes=0` 两层文案注明、单点谱说明）**。clean-room、无新外部依赖；未硬编码 OpenSees 对拍（按标准结构动力学教材公式自写，见 §8 文献）。
> 位置：`crates/feajs-analysis/src/response_spectrum.rs`（新模块）·
> `crates/feajs-api/src/session.rs`（`Session::response_spectrum`）·
> `crates/feajs-wasm/src/classes.rs`（`Model.responseSpectrum` + 选项解析）·
> `packages/fea.js/scripts/build.mjs`（`index.d.ts`：`ResponseSpectrumOptions` / `ResponseSpectrumMode` / `ResponseSpectrumCombined` / `ResponseSpectrumResult`）。
> 测试：`crates/feajs-api/tests/m7_response_spectrum.rs` **9 tests** · `tests/js/m7_response_spectrum.test.ts` **7 tests** ·
> 示例：`examples/response_spectrum.js`（11/11 checks）。

---

## 1. 目标与范围

- 在既有 `eigen`（M7-02：自由 dof 上 `K φ = λ M φ`，M-归一 `φᵀMφ = 1`，全 dof 振型）之上做**反应谱分析**：
  1. 设计反应谱 `Sa(T)` 点列校验 + **分段线性插值**（范围外端点常值外推）；
  2. 影响向量 `r`（每节点 `direction` dof = 1；固定 dof 不参与自由子空间）；
  3. 模态参与系数 `Γ_i`、有效模态质量 `M_eff_i`、总质量 `M_tot`、质量比；
  4. 谱位移 `Sd_i = Sa_i/ω_i²`、谱速度 `Sv_i = Sa_i/ω_i`、模态位移向量 `u_i = Γ_i φ_i Sd_i`、模态基底剪力 `V_i = M_eff_i Sa_i`；
  5. **SRSS** 与 **CQC**（Der Kiureghian 1981，等阻尼）组合：逐 dof 组合位移、组合基底剪力、`massRatioSum`、模态相关矩阵 `ρ`。
- 只读语义：与 `eigen` 相同——在 `Domain::clone()` 上装配，不 commit、不改 `time` / 位移 / 反力 / 材料 trial 状态 / 单元查询缓存；调用前后 `toJSON()` 逐位一致（冷启动与预热均验证）。
- **不在本片**：`modalDamping`（振型阻尼，优先级 9 剩余）、`rigidDiaphragm` 的 `eigen` 投影（透传 `unimplemented`）、多方向 / 双向组合（`direction` 单方向；`r` 仅一个 dof 索引）、多点激励（`r` 每节点同方向为 1）、扭转分量单独组合、非线性时程 / 弹塑性反应谱、复模态 / 非比例阻尼、OpenSees `responseSpectrumAnalysis` 黑盒对拍（clean-room 按教材公式，不自称与 OpenSees 同实现对拍）。

---

## 2. API

### 2.1 Rust（`feajs-analysis` 新模块 `response_spectrum`，`feajs-api` 重导出）

```rust
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpectrumCombine { Srss, Cqc } // as_str(): "SRSS" | "CQC"

#[derive(Clone, Debug)]
pub struct ResponseSpectrumOptions {
    pub spectrum: Vec<(f64, f64)>,       // (T [s], Sa [m/s²])
    pub direction: usize,                // 0-based 每节点 dof 索引（< ndf）
    pub num_modes: Option<usize>,        // None → min(n_free, 6)；1..=n_free
    pub combine: Option<SpectrumCombine>,// None → SRSS
    pub damping: Option<f64>,            // None → 0.05；0 < ζ < 1（CQC 用；SRSS 下校验后忽略）
}

pub struct ResponseSpectrumMode {
    pub mode: usize,                  // 1-based
    pub eigenvalue: f64,              // λ_i = ω_i²
    pub omega: f64,                   // ω_i = √λ_i (rad/s)
    pub frequency: f64,               // f_i = ω_i/(2π) (Hz)
    pub period: f64,                  // T_i = 1/f_i (s)
    pub participation_factor: f64,    // Γ_i = φ_iᵀ M r（M-归一振型；符号随振型约定）
    pub effective_modal_mass: f64,    // M_eff_i = Γ_i²
    pub mass_ratio: f64,              // M_eff_i / M_tot
    pub spectral_accel: f64,          // Sa(T_i) (m/s²)
    pub spectral_disp: f64,           // Sd_i = Sa_i / ω_i² (m)
    pub spectral_vel: f64,            // Sv_i = Sa_i / ω_i (m/s)
    pub base_shear: f64,              // V_i = M_eff_i · Sa_i = Γ_i² Sa_i
}

pub struct ResponseSpectrumCombined {
    pub displacements: Vec<f64>,      // 全 dof（节点 tag 升序 × ndf；固定 dof = 0）
    pub base_shear: f64,
    pub mass_ratio_sum: f64,          // Σ M_eff_i / M_tot
    pub combine: SpectrumCombine,
}

pub struct ResponseSpectrumResult {
    pub num_modes: usize,
    pub direction: usize,
    pub combine: SpectrumCombine,
    pub damping: f64,
    pub total_mass: f64,              // M_tot = rᵀ M r
    pub modes: Vec<ResponseSpectrumMode>,
    pub combined: ResponseSpectrumCombined,
    pub mode_correlation: Vec<Vec<f64>>, // CQC: ρ；SRSS: 单位阵
}

// feajs-analysis 导出
pub fn validate_spectrum(spectrum: &[(f64, f64)]) -> Result<(), FeaError>;
pub fn interpolate_spectrum(spectrum: &[(f64, f64)], period: f64) -> f64;
pub fn cqc_correlation(omega_i: f64, omega_j: f64, damping: f64) -> f64;
pub fn solve_response_spectrum(domain: &Domain, opts: &ResponseSpectrumOptions)
    -> Result<ResponseSpectrumResult, FeaError>;

// feajs-api
impl Session {
    pub fn response_spectrum(&mut self, opts: &ResponseSpectrumOptions)
        -> Result<ResponseSpectrumResult, FeaError>;
}
```

- `Session::response_spectrum` 取 `&mut self`（与 `Session::eigen` 签名风格一致），内部仅在克隆上装配，**不改任何模型状态**；Rust 侧 `opt` 的 `num_modes/combine/damping` 为 `None` 时取默认（见 §2.3）。
- 公开辅助函数：`validate_spectrum`（校验点列）、`interpolate_spectrum`（端点常值外推 + 分段线性；要求已校验非空，未校验/空/非有限 → `NaN`）、`cqc_correlation`（Der Kiureghian 公式，`ρ_ii = 1`；要求 ω>0）。

### 2.2 JS / wasm / d.ts

```ts
export type ResponseSpectrumCombine = "SRSS" | "CQC";
export interface ResponseSpectrumOptions {
  spectrum: Array<[number, number]>;  // [T (s), Sa (m/s²)]；仅支持 number[][] 点列（见下）
  direction: number;                  // 必填；0-based 每节点 dof 索引（ux=0, uy=1, rz=2；< ndf）
  numModes?: number | null;           // 缺省/null/undefined → min(自由 dof 数, 6)
  combine?: ResponseSpectrumCombine | null; // 缺省/null/undefined → "SRSS"
  damping?: number | null;            // 缺省/null/undefined → 0.05；0 < ζ < 1
}
export interface ResponseSpectrumMode {
  mode: number; eigenvalue: number; omega: number; frequency: number; period: number;
  participationFactor: number; effectiveModalMass: number; massRatio: number;
  spectralAccel: number; spectralDisp: number; spectralVel: number; baseShear: number;
}
export interface ResponseSpectrumCombined {
  displacements: Float64Array; baseShear: number; massRatioSum: number; combine: ResponseSpectrumCombine;
}
export interface ResponseSpectrumResult {
  numModes: number; direction: number; combine: ResponseSpectrumCombine; damping: number;
  totalMass: number; modes: ResponseSpectrumMode[]; combined: ResponseSpectrumCombined;
  modeCorrelation: number[][];       // CQC: ρ 矩阵；SRSS: 单位阵
}
export declare class Model {
  responseSpectrum(opts: ResponseSpectrumOptions): ResponseSpectrumResult;
}
```

```js
import { Model, Truss, Elastic } from "fea.js";
const m = new Model({ ndm: 2, ndf: 2 });
// ... 节点 / 单元 / node.mass(...) ...
const res = m.responseSpectrum({
  spectrum: [[0, 0.3], [0.1, 0.8], [0.5, 0.5], [2.0, 0.1]],
  direction: 0,               // 0-based：ux=0, uy=1, rz=2
  numModes: 3,                // 可省（默认 min(n_free, 6)）
  combine: "CQC",             // 可省（默认 "SRSS"）
  damping: 0.05,              // 可省（默认 0.05）
});
res.modes[0];                   // { mode: 1, eigenvalue, omega, frequency, period, participationFactor,
                                //   effectiveModalMass, massRatio, spectralAccel, spectralDisp,
                                //   spectralVel, baseShear }
res.combined.displacements;     // Float64Array(节点数 × ndf)，节点 tag 升序 × ndf，固定 dof = 0
res.combined.baseShear;         // 组合基底剪力
res.combined.massRatioSum;      // Σ M_eff / M_tot
res.combined.combine;           // "SRSS" | "CQC"
res.modeCorrelation;            // number[][]（SRSS 为单位阵；CQC 为 ρ）
```

**JS 选项形态与 `null`/`undefined` 规则（与既有 `convert.rs` / `eigen` 风格一致）**：

- `spectrum` **仅支持** 非空 `Array` 的 `[T, Sa]` 点列，每项必须是长度 2 的 `Array`，元素为 number。**不支持** `Float64Array` 扁平偶长数组、`{ T: [...], Sa: [...] }` 对象或 TypedArray 点（传入 → `badArgs`，不静默猜测）。
- `direction` **必填**（`missing`/`null`/`undefined` → `badArgs`），必须是非负整数（有限；`NaN`/`±Infinity` → `nonFinite`；小数/负数/字符串/越界 → `badArgs`；`direction >= ndf` → `badArgs`「out of range」）。**注意：与 `fix` / `nodalLoad` 的 1-based 或 dof 名不同，`responseSpectrum.direction` 是 0-based 每节点 dof 索引（`ux=0, uy=1, rz=2`）。**
- `numModes`、`combine`、`damping` 可省略；`null` / `undefined` 视同缺省取默认（与 `eigen`/`analysis` 一致）。`numModes`：有限正整数（`NaN`/`±Inf` → `nonFinite`；`0`/负/小数/字符串 → `badArgs`；`> n_free` → `badArgs`）。`combine`：大小写敏感 `"SRSS"` / `"CQC"`（其它 → `badArgs`）。`damping`：number（非数 → `badArgs`；非有限 → `nonFinite`；`<= 0` 或 `>= 1` → `badArgs`）。
- 选项必须是普通对象（`null`/`undefined`/数组/原始值/缺参 → `badArgs`）；**未知键拒绝**（`badArgs`，消息含 `unknown option` 与支持键列表）。
- 返回对象字段名严格为上面列出的 camelCase 键；`combined.displacements` 是 `Float64Array`；`modeCorrelation` 是 `number[][]`（行 = i、列 = k，`n_modes × n_modes`）。

### 2.3 默认值与校验汇总

| 选项 | 必填 | 默认 | 约束 | 非法 |
|---|---|---|---|---|
| `spectrum` | 是 | — | 非空；每点有限；`T >= 0`；`T` **严格递增**（重复 T 拒绝）；`Sa >= 0` | 空 / `T<0` / `Sa<0` / 非递增 / 重复 T → `badArgs`；`T`/`Sa` 非有限 → `nonFinite`；非数组/点长度≠2/元素非数 → `badArgs` |
| `direction` | 是 | — | 0-based 每节点 dof 索引；整数；`0 <= direction < ndf` | 缺失/非数/负数/小数/越界 → `badArgs`；`NaN`/`±Inf` → `nonFinite` |
| `numModes` | 否 | `min(n_free, 6)` | `1..=n_free`（`n_free` = 自由 dof 数） | `0` / 小数 / 负数 / `> n_free` → `badArgs`；非有限 → `nonFinite`；请求数超过 `eigen` 可用正特征值数（`M` 奇异 / 无质量自由度）→ `eigen` 错误透传 `badArgs` |
| `combine` | 否 | `"SRSS"` | `"SRSS"` 或 `"CQC"` | 未知字符串 / 非字符串 → `badArgs` |
| `damping` | 否 | `0.05` | `0 < ζ < 1`；**无论 SRSS/CQC 都校验**；仅 CQC 参与组合（SRSS 结果与 ζ 无关） | `<= 0` / `>= 1` → `badArgs`；非有限 → `nonFinite` |

**校验顺序**（错误优先级）：spectrum → direction 范围 → combine（JS 解析层）→ damping 有限/范围 → 自由 dof / `numModes` 范围 → `eigen`（`rigidDiaphragm` → `unimplemented`；`K` 非 SPD / `M` 全零 / 可用正特征值不足 → `badArgs` 透传）→ `M_tot = rᵀ M r <= 0`（`badArgs`，消息含 `no mass in direction`）→ 数值有限性检查（`nonFinite`）。

---

## 3. 算法（clean-room，按标准结构动力学教材公式自写）

### 3.1 模态与质量矩阵（只读）

```
work = domain.clone()
eig  = solve_eigen(&mut work, num_modes)        // K φ_i = λ_i M φ_i，λ 升序，φ_iᵀ M φ_i = 1，固定 dof = 0
m_trip = assemble_mass_matrix(&mut work)        // 与 eigen 同源：节点对角质量 + 单元质量
M      = assemble_dense(m_trip, free_of, n_free, "responseSpectrum M")   // 自由 dof 子矩阵，对称化 A←(A+Aᵀ)/2
```

- `K` = 当前切线刚度（非线性状态下与 `eigen` 一致，取当前状态切线；`K` 非 SPD / 机构 → `badArgs`）。
- `M` 与 `eigen` 使用**同一** `assemble_mass_matrix` 和同一对称化 `assemble_dense`（复用 `eigen.rs::assemble_dense`，仅把可见性提升为 `pub(crate)`，**未改 `eigen` 行为**），因此 `φ_iᵀ M φ_i = 1` 与 `Γ_i = φ_iᵀ M r` 严格一致。
- 外层 `domain.clone()` 之后再调 `solve_eigen`（其内部另克隆一次）与 `assemble_mass_matrix` → 原 `Domain` 完全不被 `update` / `mass_matrix` 触及 → `toJSON()` 逐位不变。

### 3.2 影响向量 `r` 与质量量

```
r_free[k] = 1   若全局 dof g = i·ndf + direction 自由（free_of[g] = Some(k)），i = 节点 tag 升序序号
          = 0   其余（固定 dof 不在自由子空间）
mr    = M r_free
M_tot = r_freeᵀ mr = rᵀ M r          // 自由 dof 子空间；<= 0 → badArgs("no mass in direction")；非有限 → nonFinite
Γ_i   = φ_iᵀ M r = Σ_{g free} φ_i[g]·mr[k(g)]
M_eff_i = Γ_i²
mass_ratio_i = M_eff_i / M_tot
mass_ratio_sum = Σ_i M_eff_i / M_tot   // 取全部 n_free 个模态且 M 满秩时 = 1（数值 ≈1）
```

- `r` 在**每节点** `direction` dof 置 1（含固定节点，但固定 dof 被自由子空间排除，故不参与）。
- `M_tot` 是**自由 dof 子空间**的 `rᵀMr`：固定端节点上的质量份额不计入（例如悬臂梁一致质量单元在固定端的分量被排除；测试用手算 `massMatrix` 独立核对 `total_mass`）。
- 1-DOF 说明：M-归一 `φ = 1/√m`，故 `Γ = √m`（不是 1）；`M_eff = Γ² = m`、`mass_ratio = 1`；物理位移 `u = Γ φ Sd = Sd` 与质量无关。

### 3.3 反应谱插值

```
spectrum = [(T_0, Sa_0), ..., (T_{n-1}, Sa_{n-1})]，T 严格递增
interp(T):
  T <= T_0            → Sa_0                  （T = T_0 精确）
  T >= T_{n-1}        → Sa_{n-1}              （T = T_{n-1} 精确）
  否则找到 k: T_k < T <= T_{k+1}：
    若 T == T_{k+1}   → Sa_{k+1}（精确返回，不经过浮点插值）
    否则               → Sa_k + (T − T_k)/(T_{k+1} − T_k) · (Sa_{k+1} − Sa_k)
```

- **范围外约定：端点常值外推**（`T < T_min → Sa(T_min)`、`T > T_max → Sa(T_max)`），不报错、不隐藏；`T = 0` 点允许（PGA），`Sa = 0` 允许；**单点谱**（仅一点 `(T0,Sa0)`）时任意 `T` 均取该点 `Sa0`（常数外推，已由测试锁定）；`T_i = 2π/ω_i > 0`。
- `interpolate_spectrum` 公开辅助：空谱 / 非有限 `period` → `NaN`（调用方先 `validate_spectrum`）。

### 3.4 模态量

```
Sa_i = interp(T_i)            // T_i = 2π/ω_i = 1/f_i
Sd_i = Sa_i / ω_i² = Sa_i / λ_i
Sv_i = Sa_i / ω_i
u_i[g] = Γ_i · φ_i[g] · Sd_i    （g free；固定 dof = 0）
V_i    = Γ_i² · Sa_i = M_eff_i · Sa_i   （模态基底剪力，非负幅值；符号 Γ_i 抵消）
```

- 模态位移向量 `u_i = Γ_i φ_i Sd_i`（全 dof，固定 dof = 0）；模态基底剪力取 `Γ_i² Sa_i`（恒 ≥ 0，不随振型符号变化）；参与系数 `Γ_i` 的符号取决于 `eigen` 的振型符号约定（最大幅值分量取正），`M_eff_i = Γ_i²`、`u_i` 与 `V_i` 对整体变号不变。
- 每模态的 `eigenvalue/omega/frequency/period` 与 `eigen` 逐位一致（直接取自 `EigenResult`）。
- 非有限检查：任一模态量或位移分量非有限（如极端 `Sa` 导致平方溢出）→ `nonFinite`（消息含 `responseSpectrum`）。

### 3.5 SRSS 组合

```
u[j] = sqrt( Σ_i u_i[j]² )         （逐 dof，j = 0..ndof-1；固定 dof = 0）
V    = sqrt( Σ_i V_i² )
```

### 3.6 CQC 组合（Der Kiureghian 1981，等阻尼）

```
ρ_ik = 8 ζ² (1 + r) r^{3/2} / ( (1 − r²)² + 4 ζ² r (1 + r)² ),   r = ω_i / ω_k
ρ_ii = 1（直接置 1；r = 1 时公式亦为 16ζ² / 16ζ² = 1）
ρ_ki = ρ_ik（实现只算上三角并镜像 → 矩阵**逐位对称**）
u[j] = sqrt( max(0, Σ_i Σ_k ρ_ik u_i[j] u_k[j]) )
V    = sqrt( max(0, Σ_i Σ_k ρ_ik V_i V_k) )
```

- 实现（`cqc_correlation`）：`num = 8 ζ² (1+r) r √r`，`den = (1−r²)² + 4 ζ² r (1+r)²`；`ω_i == ω_j → 1.0`；`den <= 0` 或非有限 → `0.0`。组合二次型按 `q = Σ_i v_i² + 2 Σ_{i<k} ρ_ik v_i v_k` 计算（与全双和数学等价、减少舍入）；`!q.is_finite() → nonFinite`；`q <= 0` → 截 0（理论 `ρ` 正定 ⇒ `q >= 0`，仅数值微小负值被截断）。
- **性质与验证**：`ρ_ik = ρ_ki`（`r → 1/r` 代入同值；测试用独立公式交换 `ω_i/ω_k` 验证 ≤`1e-14`，矩阵存储逐位对称）；`ρ_ii = 1`；`|ρ_ik| <= 1`；`ζ > 0` 时相关矩阵**正定**（测试对 2×2 / 3×3 做 Cholesky 主元 > 0 验证）；`r` 远离 1 或 `ζ→0`（`r≠1`）时 `ρ→0` ⇒ CQC 退化为 SRSS（`ζ=1e-8` 实测与 SRSS 位移/基底剪力差 ≤`1e-10` 断言）；`ρ >= 0` 且 `V_i >= 0` ⇒ **CQC 基底剪力 ≥ SRSS**。位移的 CQC 与 SRSS 无固定大小关系：当某 dof 上模态贡献同号 → CQC 偏大；反号 → CQC 偏小（3-DOF 链顶层实测 `CQC 0.01826671 < SRSS 0.01827489`，底层 `CQC 0.00824663 > SRSS 0.00823308`）。
- **⚠ 任务书公式笔误说明**：任务书（与提示）写作 `((1 + r²)² + 4ζ²r(1+r)²)`；该写法在 `r = 1` 时 `ρ_ii = 16ζ²/(4+16ζ²) = 4ζ²/(1+4ζ²) ≠ 1`（`ζ=0.05` 时 ≈0.0099），既违反任务书自身要求的 `ρ_ii = 1` / 相关矩阵正定 / CQC→SRSS 退化，也与 Der Kiureghian (1981) 等阻尼退化式不符。**本实现采用正确公式 `(1 − r²)²`**（`r=1` → 分母 `16ζ²` = 分子 → `ρ_ii=1`；`ζ→0`（r≠1）→ 0）。请见 §7 偏差记录。
- SRSS 的 `mode_correlation` 返回单位阵 `δ_ik`（与 SRSS 的独立模态假设一致）。

### 3.7 状态语义（真正只读）

- `solve_response_spectrum` 仅接收 `&Domain`；克隆后在其上 `solve_eigen` / `assemble_mass_matrix`；原模型不 commit、不改 `time`、节点 disp/vel/accel/reaction、材料 trial/committed 状态、单元查询缓存（Truss `length/dir`）。
- 测试：冷启动（未调用 `systemMatrix`，Truss `length=0`）与预热（先 `systemMatrix`，`length=10`）两种情形调用前后 `toJSON()` **逐位一致**；失败（如 `M_tot<=0` / 溢出）同样不触及原模型；调用后 `eigen` 仍返回相同特征值，可继续 `analysis(...).run()`。不新增 M6.5 快照字段（无分析状态）。

---

## 4. 错误码

| 情形 | 错误码 | 消息要点 |
|---|---|---|
| 未知选项键 / 非对象（`null`/数组/原始值/缺参） / 缺 `spectrum` 或 `direction` / 点非 `[T,Sa]` 数组 / 长度≠2 / 元素非数 / `combine` 非字符串或未知 / `damping` 非数 / `direction` 或 `numModes` 非数或非正整数或负数 | `badArgs` | 选项校验（JS 层） |
| 谱点 `T`/`Sa` 非有限；`direction` / `damping` / `numModes` 为 `NaN`/`±Inf` | `nonFinite` | 参数非有限 |
| 谱为空 / `T<0` / `Sa<0` / `T` 非严格递增（含重复 `T`） | `badArgs` | `spectrum ...` / `strictly increasing` |
| `numModes = 0` | `badArgs` | Rust：`numModes must be >= 1`；JS 解析层：`responseSpectrum: numModes must be a positive integer, got 0` |
| `numModes > n_free` | `badArgs` | `exceeds number of free dofs` |
| 全固定（无自由 dof） | `badArgs` | `no free dofs (all dofs are fixed)` |
| `direction >= ndf` | `badArgs` | `direction ... out of range (must be < ndf)` |
| `damping <= 0` 或 `>= 1`（SRSS 与 CQC 均校验） | `badArgs` | `damping must satisfy 0 < damping < 1` |
| `K` 非 SPD / 奇异（机构 / 未约束刚体 / 软化负切线） | `badArgs` | `eigen` 透传：`K not positive definite` |
| `M` 全零（无节点质量且无单元 `rho`） | `badArgs` | `eigen` 透传：`mass matrix is zero` |
| 可用正特征值不足 `numModes`（如集中质量梁转动 dof 无质量） | `badArgs` | `eigen` 透传：`only N positive generalized eigenvalues available` |
| Jacobi 未收敛（`eigen` 内部） | `convergence` | `eigen` 透传：`test="Jacobi"` |
| `rigidDiaphragm` 非空 | `unimplemented` | `eigen` 透传：`eigen with rigidDiaphragm is not supported` |
| `M_tot = rᵀMr <= 0`（该方向无质量：如转动 dof 且无转动惯量 / 该方向 dof 全固定） | `badArgs` | `no mass in direction {dir} (rᵀ M r = ...)` |
| 组合/模态量溢出为非有限 | `nonFinite` | `responseSpectrum: non-finite ...` |

`eigen` 错误码与消息**原样透传**（消息前缀 `eigen:`），不吞掉、不改写；`responseSpectrum` 自身的选项错误消息前缀为 `responseSpectrum:`。

---

## 5. 测试与关键数字（2026-12-21 实测）

### 5.1 1-DOF 弹簧-质量（`k = EA/L = 100, m = 2`，常量谱 `Sa = 0.3`）

| 量 | 实测 | 解析 |
|---|---|---|
| λ | `50.000000000000` | 50 |
| ω | `7.071067811865` | √50 |
| T | `0.888576587632` | 2π/√50 |
| Γ | `1.414213562373` | √2（= √m；M-归一） |
| M_eff | `2.000000000000` | m |
| M_tot / massRatio / massRatioSum | `2.0 / 1.0 / 1.0` | m / 1 / 1 |
| Sa / Sd / Sv | `0.300000000000 / 0.006000000000 / 0.042426406871` | Sa / Sa/ω² / Sa/ω |
| u (ux) | `0.006000000000` | `Sa/ω²`（差 ≤1e-12，实测 JS `|Δ|=1.73e-18`） |
| V | `0.600000000000` | `m·Sa`（JS `|Δ|=1.11e-16`） |

斜谱 `[[0,0.2],[1.0,1.0]]`：`T1=0.888577` 段内线性 → `Sa=0.910861270105`、`u=0.018217225402`（手算 `0.2+0.8·T1` ≤1e-12）。

### 5.2 2-DOF 固定-自由链（`k=100, m=1`；`λ = 100(3∓√5)/2`）

手算振型 `[1, (1+√5)/2]` 与 `[1, −2/(1+√5)]` 归一（独立于 `eigen`）；谱 `[[0,0.3],[0.1,1.0],[0.5,0.6],[2.0,0.1]]`：

- λ `[38.19660112501051, 261.8033988749895]`；Γ `[1.3763819204711736, 0.3249196962329063]`；M_eff `[1.894427190999916, 0.10557280900008409]`；`massRatioSum = 1.0000000000000000`；`M_tot = 2`。
- 手算 vs 实现 max diff：模态量 **`1.110e-16`**；SRSS 位移+基底剪力 **`5.204e-18`**；CQC（ζ=0.05）**`5.204e-18`**（均 ≤1e-12 断言）。
- `ρ12(0.05) = 8.855714762375e-3`；独立公式交换 `ω_i/ω_k` 得 `ρ12 − ρ21 = -1.735e-18`（≤1e-15）；存储矩阵逐位对称、对角 `1.0`、正定。
- SRSS `V = 0.813885635340`；CQC `V = 0.814547888418`（> SRSS）；`ζ=1e-8` 时 CQC ≈ SRSS（≤1e-10）；`ζ=0.05 > 0.02` 的 `ρ12` 与 CQC 基底剪力均更大。

### 5.3 3-DOF 固定-自由链（`k=100, m=1`；解析 `λ_j = 400 sin²((2j−1)π/14)`，`φ_j(r) = sin((2j−1)πr/7)` 归一）

- λ `[19.806226419516175, 155.49581320873708, 324.6979603717467]`；Γ `[1.6559705552113635, 0.47395245819915666, -0.18201809701220634]`；M_eff `[2.7422384797270314, 0.22463093263302333, 0.033130587639944954]`；`massRatioSum = 1.0000000000000002`（≈1）。
- 手算 vs 实现 max diff：模态量 **`5.684e-14`**；SRSS **`5.551e-16`**；CQC **`5.551e-16`**（≤1e-10 断言）。
- `ρ(0.05)` = `[[1, 7.533582466544e-3, 3.456696873395e-3], [·, 1, 6.686201902822e-2], [·, ·, 1]]`；逐位对称、对角 1、Cholesky 正定；独立公式反向比差 ≤`1e-14`。
- SRSS `V = 0.823308320289`；CQC `V = 0.824663017666`（> SRSS）；顶层 u SRSS `0.018274886504` > CQC `0.018266705558`；底层 u CQC > SRSS。
- 2 模态（`numModes=2`）：SRSS `V = 0.822931960826`、CQC `V = 0.823930913909`、`massRatioSum = 0.988956470787`（= `(M_eff1+M_eff2)/M_tot`，手算一致）；CQC > SRSS。

### 5.4 2D 悬臂梁（2 单元 `ElasticBeamColumn2D` 一致质量 `rho=1` + 端节点质量 `ux=uy=1`；`L=10, E=1000, A=1, I=0.01`）

| 量 | direction=0（ux） | direction=1（uy） |
|---|---|---|
| `M_tot = rᵀMr`（自由子空间，手算 `massMatrix` 核对） | `7.666666666667`（`23/3`） | `7.857142857143`（`55/7`） |
| `massRatioSum`（全 6 模态 = n_free） | `1.000000000000` | `1.000000000000` |
| `max |ΔΓ|`（两方向） | `2.735954` | — |
| SRSS 基底剪力 | `2.014556203176` | `0.662617201028` |
| 顶层位移 | ux `0.015244345989` | uy `15.572857618907` |

- 同一 `eigen` 特征值（≤`1e-12`）；轴向/弯曲解耦：`direction=0` 仅 `ux` 分量非零，`direction=1` 仅 `uy`/`rz` 分量非零；方向不同结果不同（`M_tot`、Γ、基底剪力、位移）。
- `direction=3`（`>= ndf=3`）→ `badArgs`「out of range」。
- 集中质量 2 单元梁（`rank(M)=4`）：`numModes=2` 成功、`M_tot_y = 7.5`（自由子空间）；`direction=2`（rz 无质量）→ `badArgs`「no mass in direction」；不传 `numModes`（默认 `min(n_free=6,6)=6`）→ `eigen` 透传 `badArgs`「positive generalized eigenvalues」。
- 一致质量 4 单元梁（`n_free=12`）：默认 `numModes=6`；`massRatioSum = 0.998925155437`（<1）；`M_tot_y = 8.428571428571`（`59/7`）。
- 1 单元/多阶 Euler–Bernoulli 频率对照见 M7-02 spec（本片未改 `eigen`）。

### 5.5 插值边界与校验（Rust + JS）

- 直接 `interpolate_spectrum`：点值精确（`0.0→0.2`、`0.5→0.7`、`2.0→0.1`）；段内 `0.25→0.45`、`1.25→0.4`；范围外 `-1.0→0.2`、`100.0→0.1`；空谱 / `NaN` / `Inf` → `NaN`。
- 模型级（`T1=0.8885765876`）：谱点恰为 `T1` → `spectralAccel == 0.25` 精确；`T1 < T_min=1.0` → `0.9`、`u=0.9/50`；`T1 > T_max=0.2` → `0.1`、`u=0.1/50`；单点谱 `[(0.4,0.33)]` → `0.33`。
- `validate_spectrum`：空 / 重复 T / 递减 T / 负 T / 负 Sa → `badArgs`；`NaN`/`Inf`（T 或 Sa）→ `nonFinite`；消息含 `strictly increasing` / `Sa`；模型级透传同码。

### 5.6 错误路径（Rust + JS）

`numModes=0` / 越界 / 全固定 / 机构 `K` 奇异 / `M=0` / Concrete01 软化后 `K` 非正定 / 集中质量正特征值不足 / `rigidDiaphragm` / `direction` 越界 / 方向无质量 / `damping` 0、1、负、>1（`badArgs`）与 NaN/±Inf（`nonFinite`）/ JS 未知键、非对象、谱形状/类型、NaN/Inf、未知 combine、`direction` 缺省/字符串/负数/小数/NaN、`numModes` 0/2/1.5/字符串/NaN、`damping` 字符串、`Sa=1e308` 溢出（`nonFinite`）→ 全部按 §4 报错，不 panic。

### 5.7 测试清单

- Rust `crates/feajs-api/tests/m7_response_spectrum.rs` **9 tests**：`sdof_response_spectrum_matches_analytic_and_defaults` · `spectrum_interpolation_boundaries_and_extrapolation` · `spectrum_validation_errors` · `cqc_correlation_symmetry_diagonal_and_limits` · `two_dof_chain_srss_cqc_matches_hand_calc` · `three_dof_chain_srss_cqc_matches_independent_hand_calc` · `cantilever_direction_effects_and_default_num_modes` · `response_spectrum_error_paths_and_eigen_passthrough` · `response_spectrum_is_read_only_to_json_bitwise_and_eigen_unchanged`。
- JS `tests/js/m7_response_spectrum.test.ts` **7 tests**：1-DOF 解析与字段/类型映射 · 默认值（`null`/`undefined`/显式）与插值边界 · 3-DOF 链手算（SRSS/CQC/ρ/正定/2 模态/ζ 影响）· 悬臂梁方向 0/1 与错误路径 · 选项校验（未知键/非对象/谱/方向/numModes/combine/damping）· eigen 透传错误（无质量/机构/隔板/溢出）· `toJSON()` 逐位只读（冷/暖）+ `eigen` 仍可用。
- 既有测试/行为未改：`eigen` 的 `m7_eigen.rs`（6）与 `feajs-analysis` 单测 3 原样通过；既有 golden 23 未改；Rust 总计 **467 passed / 0 failed / 2 ignored**（458 + 9）；vitest **35 files / 246 tests**（34·239 + 7）。
- 示例 `examples/response_spectrum.js`：3 层剪切型链条（`k=1000, m=1`，Truss 等效）`numModes=3` + 设计谱 `[[0,0.3],[0.1,0.8],[0.5,0.5],[2.0,0.1]]`；打印模态表与 SRSS/CQC 顶层位移/基底剪力/`massRatioSum`，独立手算对照（模态量 max `|Δ|=1.11e-16`、SRSS `0.00e+0`、CQC `4.44e-16`；解析 λ 相对误差 `4.39e-16`）；1-DOF 解析 `u=Sd`（`|Δu|=1.73e-18`）、`V=m·Sa`（`1.11e-16`）；**11/11 checks**，末行 `OK: M7-06 responseSpectrum example complete (11/11 checks).`。

---

## 6. 已知限制

1. **仅线弹性当前切线 `K`**：`eigen` 的 `K` 是当前状态切线（弹性/硬化可用；软化/负切线/机构 → `badArgs`）；本片不做弹塑性 / 强度折减 / 非线性时程反应谱。
2. **继承 `eigen` 限制**：`K` 必须 SPD；`M` 半正定（集中质量梁转动 dof 零质量）时可用正特征值数受限，请求超过 → `badArgs`（默认 `numModes = min(n_free, 6)` 在无质量 dof 模型上可能直接触发，需显式给较小 `numModes`）；稠密 `O(n³)`；无 `rigidDiaphragm` 投影（`unimplemented`）；Jacobi 100 轮上限；Cholesky 相对主元阈值 `1e-12·max_diag`（高对比度 ≥1e12 合法 SPD 可能被拒，见 M7-02 spec）。
3. **仅单方向、单点激励**：`direction` 是一个 0-based dof 索引，`r` 在每节点该 dof 为 1；不做双向组合 / 扭转组合 / 多点激励 / 行波 / 多分量 SRSS；`direction` 必填（无默认 0）；`direction` 与 `eigen`/`fix` 的 dof 命名/1-based 风格不同（0-based 索引），使用需注意。
4. **质量矩阵来源**：`assemble_mass_matrix`（节点对角质量 + 单元质量）；`M_tot` 为自由 dof 子空间的 `rᵀMr`（固定端节点质量份额不计入），与「结构总质量」可能不同（集中/一致质量分配与固定端有关）；无附加模态质量 / 静力凝聚 / 残余模态（`massRatioSum < 1` 表示未计入的残余模态质量，可用 `numModes` 调整或查看 `massRatioSum`）。
5. **CQC 仅等阻尼**：`ρ` 用单一 `damping`（默认 0.05）；不支持模态各自阻尼比（`modalDamping` 为优先级 9 剩余 backlog）；CQC 仅对位移逐分量与基底剪力做组合（不组合内力/层间位移/截面力；需要时可从位移或另做后处理）；负二次型仅截 0（理论 PSD）。
6. **振型符号**：`participationFactor` 随 `eigen` 最大幅值分量取正约定而带符号；`effectiveModalMass`、`baseShear`、组合结果对符号不变；`u_i` 内部符号一致，组合结果与符号无关。
7. **谱点列**：JS 仅支持 `number[][]` `[T,Sa]` 对（不支持扁平数组/对象/TypedArray）；T 严格递增；端点常值外推（不报错）；`T` 范围外静默取端点值是有意约定并已文档/测试。
8. **性能**：每次调用 2 次 `Domain` 克隆（外层 + `eigen` 内部），与 `eigen` 同阶 `O(n³)`（稠密 Jacobi）；`n ≤ 300` 可接受；不做稀疏 Lanczos/子空间迭代。
9. **无 OpenSees 对拍**：clean-room 按 Chopra / Der Kiureghian 教材公式自写；未与 OpenSees `responseSpectrumAnalysis` 做黑盒对拍，不声称数值逐位一致（不同软件谱插值/外推、质量归一、CQC 实现细节可能不同）。
10. **`modalDamping` 未做**：优先级 9 剩余。

---

## 7. 偏差与说明（相对任务书）

- **CQC 公式**：任务书 `(1 + r²)²` 为笔误，正确为 `(1 − r²)²`（理由见 §3.6；`r=1` 时 `ρ=1` 与 `ρ_ii=1`、正定、CQC→SRSS 一致）。
- **`direction` 采用必填**（任务书「必填或默认 0 二选一」）：更不易误用；0-based 每节点 dof 索引，错误消息与 d.ts/guide 明确标注。
- **`damping` 在 SRSS 下校验后忽略**（任务书允许「忽略/不校验或校验同值」）：保持选项校验一致（`ζ<=0`/`>=1`/非有限一律拒绝），SRSS 结果与 ζ 无关（测试逐位一致）。
- **JS `spectrum` 仅支持 `number[][]`**（任务书要求至少支持 `number[][]`；未做 flat/`{T,Sa}` 形态，文档写明）。
- **默认 `numModes = min(n_free, 6)`**（任务书推荐）：在只有集中质量、转动 dof 无质量的模型上默认值可能超过可用正特征值数 → `eigen` 透传 `badArgs`（已在 spec/guide/测试说明；需显式 `numModes` 或加质量）。
- **额外返回 `modeCorrelation`**（任务书可选）：CQC 为 `ρ` 矩阵、SRSS 为单位阵，便于验证/文档。
- **`baseShear` 定义**：模态基底剪力 `V_i = M_eff_i Sa_i = Γ_i² Sa_i`（非负）；不返回带符号 `Γ_i Sa_i (φ_iᵀMr)`（二者差符号，`Γ_i²` 为物理幅值）。
- **不新增 golden**：本片用解析/独立手算（Rust + JS 测试、示例）验证；未新增 `tests/golden/*.json`（goldens 保持 23）。
- **不改 `eigen` 行为**：仅在 `eigen.rs` 把 `assemble_dense` 可见性改为 `pub(crate)` 复用装配/对称化，无逻辑改动；既有 `m7_eigen.rs` 6 tests 与 `feajs-analysis` 单测 3 原样通过。

---

## 8. 文献（clean-room）

- A. K. Chopra, *Dynamics of Structures: Theory and Applications to Earthquake Engineering* — 反应谱概念（`Sa/Sv/Sd` 伪谱关系）、模态参与系数与有效模态质量、模态组合（SRSS 与 CQC）。
- A. Der Kiureghian (1981), "A Response Spectrum Method for Random Vibration Analysis of MDF Systems", *Earthquake Engineering & Structural Dynamics* 9(5), 419–435 — CQC 相关系数（等阻尼退化式 `ρ_ij = 8ζ²(1+r)r^{3/2}/((1−r²)² + 4ζ²r(1+r)²)`，`r=ω_i/ω_j`）。
- R. W. Clough & J. Penzien, *Dynamics of Structures* — 模态参与系数/有效质量与反应谱组合的教材推导（参考）。
- 实现与测试均为自写；未复制/翻译 OpenSees 源码。

---

## 9. 验证记录

见 `docs/MILESTONE-M7.md` §4（fmt / clippy / cargo test / wasm release / vitest / examples / budget / web build + E2E / docs / site grep 实测数字）与 `docs/00-开发路径.md` §3p。
