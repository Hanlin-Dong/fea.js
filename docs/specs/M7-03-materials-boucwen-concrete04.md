# M7-03 · `BoucWen` 与 `Concrete04` 单轴材料（优先级 3 第一批）

> 状态：**完成 + 独立审查修订完成**（2026-12-21，M7 优先级 3 第一批）。原实现已入库 `66157e2`；独立审查报告
> `docs/reviews/codex-independent-review-M7-03-2026-12-21.md` 结论 **不通过：0 Blocker / 3 Major / 2 Minor / 2 Nit**
> → **本轮修订完成**（修订提交占位 `<待父代理提交>`；工作树未 `git add/commit/push/reset`，`docs/reviews/` 未改动）。
> 修订记录：**M1** Concrete04 卸载刚度 `E_un = min(σ_min/(ε_min−ε_p), Ec0)` 与有效 `ε_p` 重算（峰前早期卸载）；
> **M2** BoucWen Newton 每步固定初值 `z=0.01`（对齐 OpenSees 3.8，`n=10` 多根同根）+ 未收敛/奇异/非有限 → 回滚
> trial 并返回 `convergence`/`nonFinite`；**M3** BoucWen `initial_tangent` / 构造初值 / `revert_to_start` 的
> `Ao` 项 `α·ko+(1−α)·ko·Ao`；**m1/m2/n1/n2** 文档差异与计数回填、回归/golden 扩充、`|Δε| < f64::EPSILON`
> 零增量判据。未改既有 golden 数值（旧 21 个 golden 未改；M7 两个 golden 的旧协议数值逐位未变，新增协议追加）。
> clean-room：公式取自公开文献（Baber & Noori 1985；Haukaas & Der Kiureghian 2003；Popovics 1973；
> Karsan & Jirsa 1969；OpenSees 3.8.0 手册参数定义），具体增量离散/切线/零应变分支与参数校验边界经
> OpenSeesPy 3.8.0 黑盒实测。
> 代码：`crates/feajs-materials/src/{boucwen.rs,concrete04.rs}`、`{registry.rs,lib.rs}`、`crates/feajs-api/src/model_io.rs`、
> `crates/feajs-wasm/src/{classes.rs,lib.rs}`、`packages/fea.js/scripts/build.mjs`；探针/用例：
> `oracle/cases/M7_materials_{boucwen,concrete04}.py`、`oracle/probes/probe_{boucwen,concrete04}.py`；
> golden：`tests/golden/M7_materials_{boucwen,concrete04}.json`；测试：`crates/feajs-api/tests/m7_materials.rs`、
> `tests/js/m7_materials.test.ts`；示例：`examples/materials_boucwen_concrete04.js`。

## 1. 目标与不变量

1. `BoucWen`（Bouc–Wen–Baber–Noori 光滑滞回，含退化/捏缩参数）与 `Concrete04`（Popovics 受压 + Karsan–Jirsa
   卸载/再加载 + 指数受拉软化）完整实现 `UniaxialMaterial` 语义：`type_name`、`set_trial_strain(strain, rate)`、
   `strain/stress/tangent/initial_tangent`、`commit_state`、`revert_to_last_commit`、`revert_to_start`、
   `clone_box`、`snapshot/restore_state`（M6.5）。
2. 参数校验：所有参数有限（NaN/Inf → `nonFinite`）；物理域违规 → `FeaError::bad_args`（消息格式与
   `Steel01`/`Concrete02` 一致）；OpenSees 3.8 的行为差异逐条列出（§5）。
3. 与 OpenSees 3.8.0 黑盒对拍：**17 组协议 / 252 点**（BoucWen 8 组 114 点、Concrete04 9 组 138 点）应力/切线最大误差见 §4；
   收敛协议上无未解释偏差（应力/切线差在浮点舍入量级）；行为差异（参数域拒绝、BoucWen 未收敛处理、
   `DBL_EPSILON` 零增量边界等）逐条列于 §5；修订后独立 OpenSees 扫描（Concrete04 24 组 1152 点、BoucWen 26 组 740 点）见 §4.2。
4. 两种材料均可经 registry / `Params`、`new BoucWen({...})` / `new Concrete04({...})`、`{ kind: "..." }` 规格
   进入 `Truss` / `FiberSection`；M6.5 快照保存恢复续算与连续路径 ≤1e-12（实测 0 或浮点舍入）。
5. 不改变既有 6 种单轴材料、既有 golden（21 个不变；新增 2 个 → 23）、既有 Rust/JS 测试与 release dist 预算。

## 2. `BoucWen`

### 2.1 参数（9 个必填，无默认值；OpenSees 3.8 同）

| Rust 构造参数 | JS / Params / 快照键 | 含义 | fea.js 校验（`badArgs` 除注明外） |
|---|---|---|---|
| `alpha` | `alpha` | 屈服后/初始刚度比（`0 ≤ α < 1`） | `[0, 1)`；`NaN/Inf → nonFinite` |
| `ko` | `ko` | 初始弹性刚度 | `> 0` |
| `n` | `n` | 光滑过渡指数 | `> 0` |
| `gamma` | `gamma` | 滞回环形状参数 | 有限（不限制符号；支持软化/硬化组合） |
| `beta` | `beta` | 滞回环形状参数 | 有限（不限制符号） |
| `Ao` | `Ao` | `A(0)`（切线/强度控制） | `> 0` |
| `deltaA` | `deltaA` | `A` 随滞回耗能退化率 | `≥ 0` |
| `deltaNu` | `deltaNu` | 强度退化率 `ν` | `≥ 0` |
| `deltaEta` | `deltaEta` | 刚度退化率 `η` | `≥ 0` |

> OpenSees 3.8 `uniaxialMaterial BoucWen tag alpha ko n gamma beta Ao deltaA deltaNu deltaEta`
> 要求 9 个数值全部给出（1–8 个 → `Insufficient arguments`）；对数值范围**不做校验**（负/零/任意有限值均接受）。
> 另有可选 `tol`（默认 `1e-8`）与 `maxNumIter`（默认 `20`）；fea.js 固定采用这两个默认值（不暴露，见 §5）。

### 2.2 本构与离散（clean-room）

恢复力与滞回变量 `z`（Bouc–Wen–Baber–Noori）：

```text
F(ε) = α·ko·ε + (1-α)·ko·z
dz/dε = [ A - ν·( β·|dε|·|z|^{n-1}·z + γ·dε·|z|^n ) ] / η
A = Ao - δA·e,   ν = 1 + δNu·e,   η = 1 + δEta·e
```

其中滞回耗能 `e` 按增量 `e = e_commit + (1-α)·ko·Δε·z` 更新（`Δε = ε - ε_commit`）。
把上式按本步增量 `Δε` 写成等价形式（`Ψ = γ + β·sign(Δε·z)`）：

```text
Φ(z) = A - |z|^n·Ψ·ν
f(z) = z - z_commit - Δε·Φ(z)/η(z) = 0
```

每步以隐式后向 Euler 建立 `f(z)=0`，Newton 迭代（**每步固定初值 `z = 0.01`**，与 OpenSees 3.8 一致，多根/强非线性
方程由此选取与 OpenSees 相同的根；收敛 `|Δz| ≤ 1e-8` 或最多 20 次；`z=0` 时 `|z|^n` 及其导数按 0 处理）。
迭代后检查残差 `|f| ≤ 1e-8`、所有中间量有限性与 `|f_z| ≥ 1e-12`：未收敛 / `f_z≈0` →
`FeaError::Convergence { test: "BoucWen Newton" | "BoucWen Newton (f_z≈0)", iter, norm=|f| }`；非有限 →
`FeaError::NonFinite("BoucWen: ... strain=..., iter=...")`。两种失败均由 `set_trial_strain` **回滚 trial 到 committed
等价状态**（后续合法调用不受污染；`revert_to_last_commit` 保持该状态）。OpenSees 3.8 对未收敛仅打印 warning 并返回
最后迭代值（继续 commit）——这是与 fea.js 的显式差异（§5）。符号函数采用 OpenSees 3.8 实测约定：
`signum(x) = +1 (x>0)，否则 -1`（`x=0` 为 `-1`）。因此：

- 单调正向：`Ψ = β + γ`，`f = z - z_c - Δε·(A - (β+γ)ν|z|^n)/η`；无退化、`n=1、Ao=1` 且单步从零开始时
  退化为 `z = ε/(1 + (β+γ)ε)`（`β+γ=1` 时 `z=ε/(1+ε)`）。
- 反向/卸载：`Δε·z < 0` 时 `Ψ = γ - β`，形成光滑捏缩滞回环。
- 零增量（`ε == ε_commit`）：`z` 与应力保持不变；切线按公式重算（`z=0` 时 `ko`；`z≠0` 时用
  `Ψ = γ - β`，与 OpenSees 3.8 实测一致，而非沿用 committed 切线）。

切线：由隐函数 `f(z, ε)=0` 解析微分：

```text
de/dz = (1-α)ko·Δε, de/dε = (1-α)ko·z
A_z = -δA·de/dz, A_ε = -δA·de/dε；ν_z = δNu·de/dz，…；η_z = δEta·de/dz，…
d(|z|^n)/dz = n·|z|^{n-1}·sign(z)（z=0 时为 0）
Φ_z = A_z - [d(|z|^n)/dz·Ψ·ν + |z|^n·Ψ·ν_z]
Φ_ε = A_ε - |z|^n·Ψ·ν_ε
f_z = 1 - Δε·(Φ_z·η - Φ·η_z)/η²
f_ε = -Φ/η - Δε·(Φ_ε·η - Φ·η_ε)/η²
dz/dε = -f_ε/f_z；  E_t = dF/dε = α·ko + (1-α)·ko·dz/dε
```

`initial_tangent()` = `α·ko + (1−α)·ko·Ao`（OpenSees `getInitialTangent` / fresh `getTangent()` 实测：
`alpha=0, ko=1000, Ao=0.01 → 10`；`alpha=0.02, Ao=2 → 1980`；`alpha=0.3, Ao=2 → 1700`）。构造初值（committed/trial
切线）与 `revert_to_start()` 同此式。`set_trial_strain(0)` 处 `z=0`，切线按 `z=0` 分支返回 `ko`（OpenSees 实测
`setStrain(0)` 后 `getTangent()=ko`，即使 `Ao≠1`；commit 后保持 `ko`）。`rate` 参数不参与（实测 0/1/1000 结果逐位一致）。

### 2.3 状态与 M6.5

- `snapshot()`：`{ type:"BoucWen", alpha, ko, n, gamma, beta, Ao, deltaA, deltaNu, deltaEta,
  state:{ commit:{strain, stress, tangent, z, e}, trial:{strain, stress, tangent, z, e} } }`。
- `restore_state()`：严格校验已知键（未知键 → `badArgs`）并回填 committed/trial 全字段；恢复后续算与
  连续路径一致（实测见 §4；JSON 与二进制快照均覆盖）。
- `revert_to_last_commit` 从 committed 同步 trial（失败回滚也用同一 helper）；`revert_to_start` 归零（`strain=0, stress=0, z=0, e=0`，`tangent = α·ko + (1−α)·ko·Ao`；`Ao=1` 时即 `ko`）。
- 失败路径：`set_trial_strain` 在 Newton 未收敛/奇异/非有限时回滚 trial 到 committed 等价状态并返回 `convergence`/`nonFinite`；不同应变下的失败不污染后续调用（`snapshot` 与 committed 一致）。

## 3. `Concrete04`

### 3.1 参数

| Rust 构造参数 | JS / Params / 快照键 | 含义/默认值（OpenSees 3.8 实测） | fea.js 校验（`badArgs`） |
|---|---|---|---|
| `fpc` | `fpc` | 28 天抗压强度（压为负） | `< 0` |
| `epsc0` | `epsc0` | 峰值应变（负） | `< 0` |
| `epscu` | `epscu` | 压碎应变（负） | `< epsc0` |
| `ec0` | `Ec0` | 初始弹性模量 | `> 0` 且 `> fpc/epsc0`（保证 `r>0`） |
| `ft` | `ft` | 抗拉强度（可选；默认 `0`） | `≥ 0` |
| `etu` | `etu` | 极限拉应变（可选；默认 `0`） | `≥ 0` |
| `beta` | `beta` | `etu` 处残余拉应力比（可选；默认 `0.1`） | `(0, 1]` |

**可选参数语义（OpenSees 3.8 实测）**：

- 4 参数：`ft=0, etu=0, beta=0.1`，受拉恒 0。
- 5 参数（仅给 `ft`、缺 `etu`）：**受拉被忽略**（等效 `ft=etu=0`；与 6 参数显式 `etu=0` 不同）。
  fea.js 在 registry 与 JS 类构造器中按该规则处理（§5 记录为对齐项）。
- 6 参数（`ft, etu` 给全）：`beta=0.1`；显式 `etu=0` 且 `ft>0` 时，`λ` 线性受拉到 `ε_cr=ft/Ec0`
  后，`ε>ε_cr` 立即受拉失效（`ε>etu=0`）。
- 7 参数：显式 `beta`。`ft<0` 在 OpenSees 打印 warning 并关闭受拉；fea.js `badArgs`；
  `beta≤0` 在 OpenSees 指数计算产生 NaN；fea.js `badArgs`。

### 3.2 本构（clean-room）

记 `secant = fpc/epsc0`，`r = Ec0/(Ec0 - secant)`，`ε_cr = ft/Ec0`。

- **受压包络（Popovics 1973）**，`x = ε/epsc0 > 0`：

  ```text
  σ_c(ε) = fpc·r·x / (r - 1 + x^r)
  E_c(ε) = (fpc/epsc0)·r·(r-1)·(1 - x^r) / (r - 1 + x^r)^2
  ```

- **受压卸载/再加载（Karsan–Jirsa 1969）**：以历史最小受压应变 `ε_min`（含 `σ_min = σ_c(ε_min)`）计算残余应变

  ```text
  η = ε_min/epsc0
  ρ = 0.145·η² + 0.13·η        (η < 2)
  ρ = 0.707·(η - 2) + 0.834    (η ≥ 2)
  ε_p0 = ρ·epsc0,   E_un = min(σ_min/(ε_min - ε_p0), Ec0)
  若 E_un 被 Ec0 截断： ε_p = ε_min - σ_min/Ec0（有效 ε_p，存入状态 epsP）
  否则：             ε_p = ε_p0
  ```

  当前受压分支（`ε<0`）：`ε ≤ ε_min` 走包络（**更新 `ε_min, σ_min` 时即计算并封顶 `E_un`、同步有效 `ε_p`**）；
  `ε_p < ε < 0` 之间为间隙（σ=0, E=0）；`ε < ε_p` 沿卸载线 `σ = E_un(ε - ε_p)`（再加载沿同一直线返回旧峰值；
  `E_un` 由 `(min_stress, min_strain, eps_p)` 推出）。峰前早期卸载（如 `0→-0.001→-0.0005`，`E_un` 被 `Ec0`
  截断）OpenSees 实测 `σ=-1.2, E_t=4000`（`ε_p=-0.0002`）；`epsP` 快照字段语义即有效 `ε_p`。

- **受拉包络（指数衰减）**：`ε>0` 且未失效、`ft>0`：

  ```text
  ε ≤ ε_cr:      σ = Ec0·ε,        E = Ec0
  ε_cr < ε ≤ etu: σ = ft·beta^((ε-ε_cr)/(etu-ε_cr)),
                  E = σ·ln(beta)/(etu - ε_cr)
  ε > etu:       受拉失效（tfailed=true），此后受拉 σ=0, E=0
  ```

  受拉卸载/再加载：过原点的割线 `σ = (σ_tmax/ε_tmax)·ε`（`0 < ε < ε_tmax`），
  `ε ≥ ε_tmax` 回到受拉包络（`ε == ε_tmax` 用包络切线）。压抑历史（`min_strain` 等）与受拉历史
  （`tmax_*`）独立保留，可交替出现。

- **压碎**：`ε < epscu`（严格小于；`ε == epscu` 仍在包络）→ `crushed=true`，此后受压恒 σ=0, E=0；
  受拉仍可工作（若未失效）。压碎/受拉失效互相独立。

- **`ε == 0` 的切线规则（OpenSees 3.8 实测）**：应力恒 0；切线按到达方向与历史：
  - 从正侧到达（`ε_commit > 0`）：若有受压历史（`crushed` 或 `min_strain<0`）→ `0`，否则 `Ec0`；
  - 从负侧到达（`ε_commit < 0`）：受拉已失效 → `0`；否则若有受拉历史（`tmax_strain>0`）→
    `σ_tmax/ε_tmax`（割线斜率），否则 `Ec0`；
  - 零增量（`|ε − ε_commit| < f64::EPSILON`，含重复 `0`；`f64::EPSILON = DBL_EPSILON = 2.220446049250313e-16`）：
    保持 committed 状态与切线，trial 应变/切线也不更新（与 OpenSees `|Δε| < DBL_EPSILON` 实测一致；
    旧实现仅判 `ε == ε_commit`，现已对齐）。
  - 注：`ε == ε_p` 时按间隙（σ=0,E=0）；`ε == ε_min` 按包络切线；`ε == εtu` 按指数包络切线。

`initial_tangent()` = `Ec0`；`rate` 不参与（实测逐位一致）。

### 3.3 状态与 M6.5

- `snapshot()`：`{ type:"Concrete04", fpc, epsc0, epscu, Ec0, ft, etu, beta,
  state:{ commit:{strain, stress, tangent, minStrain, minStress, epsP, crushed, tmaxStrain, tmaxStress, tfailed},
          trial:{ 同字段 } } }`。
- `restore_state()` 严格键校验并回填全部 committed/trial 状态；恢复续算与连续一致（§4）。
- `revert_to_last_commit` 同步 committed；`revert_to_start` 归零到初始（`tangent=Ec0`、各标志 false/0）。

## 4. OpenSees 3.8 黑盒对拍与实测

协议文件：

- `oracle/cases/M7_materials_boucwen.py`：8 组参数（`base_n1` 28 点、`n2_softening` 16 点、
  `degradation` 21 点、`hard_gamma_neg` 17 点、`hardening` 12 点、`ao_lt1_initial` 7 点、
  `multiroot_n10` 7 点、`big_reverse` 6 点），共 **114 点**；每组含起始 0 点，逐点 `setStrain`
  （等价 trial+commit）记录 `[ε, σ, E_t]`；新增协议覆盖 `Ao=0.01`、`n=10` 多根/重复点（零增量重算切线）、
  n=1 大步长反向。
- `oracle/cases/M7_materials_concrete04.py`：9 组参数（`base_cyclic` 42 点、`defaults_ft0` 16 点、
  `ft_only_5args` 7 点、`beta_default_6args` 13 点、`Ec3000_beta05` 17 点、`etu0_explicit` 9 点、
  `crush_tension` 13 点、`prepeak_ec0_cap` 10 点、`prepeak_ec0_cap_Ec3000` 11 点），共 **138 点**；
  覆盖受压包络、卸载/再加载、峰前早期卸载（`E_un` 被 `Ec0` 截断）、受拉线性/指数/割线、受拉失效、
  压碎、零应变切换、默认参数与 5 参数 quirk。
- 探针：`oracle/probes/probe_boucwen.py` / `probe_concrete04.py`（实跑复现 golden 并额外验证
  `rate` 无关、fresh 切线、`Ao≠1` 初始切线 `α·ko+(1−α)·ko·Ao`（α=0/Ao=0.01→10 等）、`setStrain(0)` 后切线=ko、
  n=10 多根、极端 `n=0.5, ε=1000` 告警行为、峰前卸载 `Ec0` 截断、`DBL_EPSILON` 零增量、参数个数/正值取负/5 参数行为）。
  实跑结果：

```text
probe_boucwen:    BoucWen golden reproduction: max|dsig|=0.000e+00 max|dtan|=0.000e+00
                  base_n1 n=28 sig=[-99.27,+94.26] tan=[+860.7,+1000]
                  n2_softening n=16 sig=[-32,+31.98] tan=[+798.3,+800]
                  degradation n=21 sig=[-28.26,+28.66] tan=[+833.4,+1000]
                  hard_gamma_neg n=17 sig=[-19.68,+19.83] tan=[+500,+999.9]
                  hardening n=12 sig=[-0.8,+0.8] tan=[+200,+200]
                  ao_lt1_initial n=7 sig=[-0.023,+0.1968] tan=[+9.658,+1000]
                  multiroot_n10 n=7 sig=[-850.9,+850.9] tan=[+377.7,+2000]
                  big_reverse n=6 sig=[-252,+327.8] tan=[+377.9,+1000]
                  8 numeric params rejected; rate-independent; fresh tangent (Ao=1) = ko = 1000.0
                  initial tangent Ao!=1: fresh=10/29.8/307/2000/1980/1700 (alpha=0/0.02/0.3, Ao=0.01/2), setStrain(0)=1000
                  multi-root n=10 eps=-0.5: sig=-850.853987289 tan=377.670912306
                  extreme n=0.5 eps=1000: OpenSees warns & returns last iterate sig=938693.108036119 tan=-999.999988538
                  (fea.js: convergence error + rollback)
probe_concrete04: Concrete04 golden reproduction: max|dsig|=0.000e+00 max|dtan|=0.000e+00
                  base_cyclic n=42 sig=[-4,+0.4] tan=[-480,+4000]
                  defaults_ft0 n=16 sig=[-4,0] tan=[-473.4,+4000]
                  ft_only_5args n=7 sig=[-4,0] tan=[0,+4000]
                  beta_default_6args n=13 sig=[-4,+0.4] tan=[-792.4,+4000]
                  Ec3000_beta05 n=17 sig=[-4,+0.3792] tan=[-986.5,+3000]
                  etu0_explicit n=9 sig=[-4,+0.4] tan=[0,+4000]
                  crush_tension n=13 sig=[-2.759,+0.4] tan=[-399.5,+4000]
                  prepeak_ec0_cap n=10 sig=[-3.84,0] tan=[0,+4000]
                  prepeak_ec0_cap_Ec3000 n=11 sig=[-4,0] tan=[0,+3000]
                  5-arg ft only: tensile disabled; explicit etu=0: linear to eps_cr then 0;
                  positive fpc/epsc0/epscu silently negated; rate-independent; fresh tangent = Ec0 = 4000.0
                  prepeak unload Ec0 cap: -0.001 -> sig=-3.2 tan=1920; -0.0005 -> sig=-1.2 tan=4000
                  zero increment |deps|<DBL_EPSILON: state kept (getStrain=-0.001, sig=-3.2, tan=1920)
```

- golden 容差：`{"rtol": 1e-8, "atol": 1e-8}`；生成器 `oracle/gen.py M7_materials_boucwen M7_materials_concrete04`。
- 独立 Python 参考模型（clean-room 公式实现，见 §2/§3）对 golden：BoucWen 应力最大差 `1.5e-14`、
  切线 `2.3e-13`；Concrete04 应力最大差 `2.2e-16`、切线 `4.6e-13`（浮点舍入级）。
- Rust `crates/feajs-api/tests/m7_materials.rs` 实跑（`--nocapture` 输出数字见终报）：
  - `boucwen_golden_matches_opensees`：114 点全过，max `|Δσ|` / `|ΔE_t|` 见下表；
  - `concrete04_golden_matches_opensees`：138 点全过，max `|Δσ|` / `|ΔE_t|` 见下表；
  - 期望逐点容差 `rtol=atol=1e-8`；断言更严 `max|Δσ| ≤1e-10`、`max|ΔE_t| ≤1e-9`。
- Rust `m7_materials.rs --nocapture` 实跑最大误差（golden 容差 `1e-8`，断言更严 `≤1e-10` / `≤1e-9`）：
  - BoucWen：`max|Δσ| = 1.421e-14`，`max|ΔE_t| = 3.411e-13`；
  - Concrete04：`max|Δσ| = 4.441e-16`，`max|ΔE_t| = 4.547e-13`。
- JS `tests/js/m7_materials.test.ts`：114/138 点用 1 杆桁架（A=1,L=1→N=σ）+ `DisplacementControl` 逐点
  复现（golden 中重复应变点不动位移控制、直接核对应力），施加位移误差 <1e-9、应力与 golden 差 ≤1e-8
  （实测 ≤1e-10 量级）。JS 另断言 `Ao≠1` 快照初始切线、零外力步后切线=`ko`、Concrete04 峰前卸载切线=4000。

### 4.1 端到端求解 / 快照续算实测

- `examples/materials_boucwen_concrete04.js`（实跑）：BoucWen 40 步闭环 `peak σ=46.945879`、
  `min σ=-47.125582`、闭环耗能 `0.095365`；Concrete04 18 步 `受压峰值 -4.000000`（ε=-0.002）、
  受拉峰值 `0.400000`、耗能 `0.009177`；纤维截面压弯（`RectPatch Concrete04 + 2×StraightLayer BoucWen` +
  `DispBeamColumn2D` Lobatto3）6 步位移控制收敛（末步 `ux=0.300000, base Rx=32.0174, N=-1188.5572,
  M=-3207.7215`；修订后实跑，BoucWen 固定初值 `z=0.01` 使纤维截面 Newton 末位略变，历史文档数字已回填）。
- Rust `m7_materials.rs` 快照：`check_snapshot_cycle` 在步 4（BoucWen）/ 步 3（Concrete04）保存
  `to_json_string` + `to_binary`，恢复后继续剩余步与连续路径逐标量（time/ux/axialForce/reactions）
  max diff **0.000e0**（BoucWen 与 Concrete04 均实测 0；JSON/二进制 `toJSON()` 逐字节一致）。
- JS `tests/js/m7_materials.test.ts`：同样两材料 JSON + 二进制快照恢复续算，max diff ≤1e-12 断言通过
  （实测 0）；`m6_5_save_restore.rs` 的“全部内置单轴材料往返”扩展到 8 种（新增 Concrete04 load -1.0、
  BoucWen load 1.0），24 tests 全部通过。

### 4.2 修订后独立 OpenSees 扫描与失败回滚实测（2026-12-21，scratch）

- **Concrete04 独立扫描**（新建 24 组随机参数/路径 × 48 点 = **1152 点**，含峰前早期卸载、重复点、受拉/压碎）：
  0 组失败、0 点超 `1e-8`；`max|Δσ| = 1.776e-15`、`max|ΔE_t| = 1.819e-12`（|E_t|≈9e3 的 1 ulp 级）。
- **审查报告同一 24 组 / 1152 点扫描复跑**（`os_fuzz` Concrete04 协议）：修订前 5 组失败（`max|Δσ|=0.6447`、
  `max|ΔE_t|=1144.0`）→ 修订后 **0 组失败、0 点超差**；`max|Δσ| = 2.665e-15`、`max|ΔE_t| = 1.819e-12`。
- **BoucWen 独立扫描**：26 组 / **740 点**（16 组随机新参数/退化/零增量 + `multiroot_n10` + `big_reverse` +
  7 组 `Ao≠1` + 极端 `bw_extreme`）；除 `bw_extreme` 按设计返回 `convergence` 外，25 组 **738 点**
  0 失败/0 超差，`max|Δσ| = 1.137e-13`、`max|ΔE_t| = 1.364e-12`；`multiroot_n10` `max|Δσ|=0`、
  `max|ΔE_t|=1.137e-13`（`ε=-0.5`: σ=-850.853987289、E_t=377.670912306，OpenSees 同值）；`big_reverse` 一致。
- **`Ao≠1` 初始切线**（7 组 `α∈{0,0.02,0.3}`、`Ao∈{0.01,1,2}`）：Rust `initial_tangent()` 与构造后 `tangent()`
  对 OpenSees fresh `getTangent()` 差 **0**（10/29.8/307/2000/1980/1700/1000）；`set_trial_strain(0)` 后均为
  `ko=1000`（与 OpenSees `setStrain(0)` 一致）；`revert_to_start()` 恢复初始公式值。
- **极端/失败路径实测**：`bw_extreme`（`n=0.5, ε=1000`）OpenSees 告警并返回 σ=938693.108036119 /
  E_t=-999.999988538；fea.js 返回 `convergence`（`iter=20, norm=1.938693e3`）并回滚 trial（单测断言
  `snapshot()` 与 committed 一致、后续合法应变与新鲜材料一致）。`f_z=0`（`n=2, 0→50→-50`）首步即
  `convergence iter=1`；`ε=1e308` 溢出 → `nonFinite`（消息含 `BoucWen`/`strain=`/`iter=`）；非有限输入
  同样回滚。失败后 `revert_to_last_commit()` 幂等。
- **审查 90 组 `n>1` 强非线性扫描**（`os_near` 360 点）：72 组 / 312 前缀点全部收敛且与 OpenSees 一致
  （0 超差，`max|Δσ|=1.819e-12`、`max|ΔE_t|=2.274e-13`）；18 组在首个未收敛点 fea.js 返回 `convergence`
  并回滚（OpenSees 仅告警返回最后迭代值并继续 commit，故其后点不再可比——见 §5 差异）。

## 5. 参数校验与 OpenSees 3.8 行为差异（如实列出）

| 行为 | OpenSees 3.8.0（黑盒实测） | fea.js（本实现） |
|---|---|---|
| `BoucWen` 参数个数 | 9 个数值必填；1–8 个 → `Insufficient arguments`；多给（10 个）忽略多余 | registry/构造器要求 9 个键；缺 → `badArgs`（`missing parameter ...`）；多余 JS 属性忽略 |
| `BoucWen` 数值域 | 全部有限/非有限均接受（不校验 alpha/ko/n/γ/β/Ao/δ*；NaN 会传播） | `ko>0, 0≤alpha<1, n>0, Ao>0, δ*≥0`，`gamma/beta` 有限；非有限 → `nonFinite` |
| `BoucWen` 可选 `tol/maxNumIter` | 第 10/11 个数值参数可覆盖 Newton `tol`(1e-8)/`maxNumIter`(20) | 固定默认 `tol=1e-8, maxNumIter=20`；不暴露（超出 9 参数按忽略处理） |
| `BoucWen` Newton 初值 | 每步固定从 `z=0.01` 起算（多根方程由此选根） | 同左（`Z_INIT = 0.01`；`n=10` 多根与 OpenSees 同根；旧实现从 committed `z` 起算已修） |
| `BoucWen` 未收敛/奇异/非有限 | 未收敛仅打印 warning、返回最后迭代值并继续 commit；极端 `n=0.5, ε=1000` 返回 σ≈938693.108 | `|Δz|≤1e-8` 且残差 `|f|≤1e-8`、有限、`|f_z|≥1e-12` 才算成功；否则 `convergence`（`test="BoucWen Newton"`/`"BoucWen Newton (f_z≈0)"`，`iter`/`norm=残差`）或 `nonFinite`（消息含 `BoucWen`/`strain=`/`iter=`），并回滚 trial 到 committed；**显式差异**（不静默返回值） |
| `BoucWen` 零增量切线 | 应力不变；切线按公式重算（`z=0`: ko；`z≠0`: `Ψ=γ−β`，`signum(0)=−1`） | 与 OpenSees 一致（固定初值 `z=0.01` 在 `Δε=0` 时收敛到 committed `z` 后按公式重算；Rust/JS 测试锁定） |
| `Concrete04` 可选参数 | 4 参数 `ft=etu=0,beta=0.1`；5 参数（仅 ft）忽略受拉；6 参数 `beta=0.1`（显式 etu=0 时线性到 `ε_cr` 后失效） | 同左（registry/JS 类复现 5 参数 quirk；Rust 构造器接收显式 7 参数） |
| `Concrete04` 正值 `fpc/epsc0/epscu` | **静默取负**（`fpc=4` 与 `-4` 响应一致） | `badArgs`（要求压为负；错误消息说明 `must be < 0`） |
| `Concrete04` 数值域 | `Ec0` 任意（含 0/负值 → 非物理 `r`）；`ft<0` warning 并关闭受拉；`beta≤0` 或 `>1` 接受（`beta=0/负` 产生 NaN，`beta>1` 递增受拉） | `Ec0>0 且 >fpc/epsc0`、`ft≥0`、`etu≥0`、`0<beta≤1`；越界 `badArgs`，NaN/Inf `nonFinite` |
| `rate` 参数 | 两材料均不参与（0/1/1000 逐位一致） | 校验有限但不参与（同） |
| `Concrete04` 卸载刚度 `E_un` 截断 | `E_un = min(σ_min/(ε_min−ε_p), Ec0)`；若被截断则有效 `ε_p = ε_min−σ_min/Ec0`（峰前早期卸载 `0→-0.001→-0.0005`: σ=-1.2, E_t=4000） | 同左（在更新受压包络/历史时计算并封顶、同步有效 `epsP`；旧实现缺截断已修；独立扫描 1152 点 0 超差） |
| `Concrete04` 零增量边界 | `|Δε| < DBL_EPSILON`（=2.220446049250313e-16）直接保持状态（trial 应变/切线不更新） | `< f64::EPSILON`（与 `DBL_EPSILON` 等值）；旧实现仅判 `ε == ε_commit` 已对齐（微差 <1e-16 边界见 §3.2） |
| `initialTangent`（fresh `getTangent`） | BoucWen = `α·ko + (1−α)·ko·Ao`（`setStrain(0)` 后因 `z=0` 返回 `ko`）；Concrete04 = `Ec0` | 同左（BoucWen 构造初值/`initial_tangent`/`revert_to_start` 同式；`set_trial_strain(0)` 后 `ko`） |
| `ε==0` 切线（Concrete04） | 历史/方向相关（§3.2 规则；由探针实测反推） | 与实测规则一致（Rust/JS 测试锁定零应变切换） |
| 压碎/受拉失效 | `ε<epscu` 触发压碎（受压此后恒 0，受拉仍可）；`ε>etu` 触发受拉失效（受拉此后恒 0，受压仍可）；均不可逆 | 同左 |
| 数值积分（BoucWen `z`） | 隐式后向 Euler + Newton（默认 tol 1e-8/20 次；每步固定初值 `z=0.01`），未收敛告警并返回最后迭代值 | 同方案同初值/默认；未收敛或 `f_z≈0` 报 `convergence`、非有限报 `nonFinite` 并回滚 trial（显式差异，见上） |

**偏差汇总（如实）**：在全部**收敛** golden 协议（17 组 252 点）与独立扫描上，应力/切线匹配到浮点舍入量级
（golden max `|Δσ| ≤ 4.441e-16`、`|ΔE_t| ≤ 4.547e-13`；scratch 扫描 max `|Δσ| ≤ 1.137e-13`、`|ΔE_t| ≤ 1.819e-12`）。
与 OpenSees 3.8 的已知/有意差异只有上表列出的行为项：①参数域/可选参数暴露策略（`badArgs`/`nonFinite` 拒绝、
`tol/maxNumIter` 固定默认）；②BoucWen 未收敛/奇异/非有限由「告警 + 返回最后迭代值」改为「报错 + 回滚 trial」
（`n>1` 90 组扫描中 18 组触发；极端 `n=0.5, ε=1000` 是典型）；③Concrete04 正值压缩参数自动取负改为 `badArgs`。
`Ec0` 卸载截断、Newton 固定初值 `z=0.01`、`Ao` 初始切线、`DBL_EPSILON` 零增量边界均已对齐，但**不宣称与 OpenSees 完全一致**。

## 6. 工程集成

- `feajs-materials`：新增 `boucwen.rs`/`concrete04.rs`（含单测），`lib.rs` 导出 `BoucWen`、`Concrete04`；
  `registry.rs` 注册两内置工厂（参数键/默认值/5 参数 quirk；`README`/模块文档计数更新）。
- `feajs-api::model_io`：`UNIAXIAL_TYPE_NAMES` 扩展为 8 种（新增 `Concrete04`、`BoucWen`），
  `uniaxial_from_state` 按 `type` 路由并读取参数 + `restore_state`；模块文档支持矩阵更新。
- `feajs-wasm`：`classes.rs` 新增 `BoucWen`/`Concrete04` 类构造器+getters（`kind` 返回类型名）；
  `MatSpec::from_js` 支持两种 `kind` 与可选参数键；错误消息列出新 kind；`lib.rs` 导出两类型。
- `packages/fea.js/scripts/build.mjs`：node/web 入口具名导出 `Concrete04`、`BoucWen`；`index.d.ts`
  新增两类声明并并入 `UniaxialMaterialSpec`；release 双目标重构建。
- 状态序列化：两材料 `snapshot/restore_state` 字段见 §2.3/§3.3；`docs/specs/M6-5-save-restore.md`
  支持矩阵（2 材料 → 8 材料）同步；既有快照/未知 type 错误行为不变。
- 测试/示例：`crates/feajs-api/tests/m7_materials.rs`（**7 tests**：两 golden、registry/校验、两快照续算、
  支持矩阵/未知类型、`review_regressions_prepeak_ao_initial_tangent_and_multiroot`（M1/M3/M2 回归））；
  `tests/js/m7_materials.test.ts`（**10 tests**：两 golden 桁架、构造/校验、`Ao≠1` 初始切线/零应变步、
  Concrete04 峰前卸载切线、FiberSection `{kind}` 路径、两快照续算）；`crates/feajs-materials` 单测
  **BoucWen 9 + Concrete04 8**（新增 5：Concrete04 峰前 `Ec0` 截断/`DBL_EPSILON` 零增量阈值；
  BoucWen `Ao≠1` 初始切线/n=10 多根+大步长反向+零增量/失败回滚+非有限回归）；
  `m6_5_save_restore.rs` 全内置材料列表扩展为 8 种；示例
  `examples/materials_boucwen_concrete04.js`（30/30）。
- 探针：`probe_boucwen.py` 增 `Ao≠1` 初始切线（6 组 α/Ao）、n=10 多根、极端告警检查；`probe_concrete04.py`
  增峰前 `Ec0` 截断复现与 `DBL_EPSILON` 零增量保持状态检查。

## 7. 限制与说明

- **BoucWen** 是速率无关光滑滞回；不模拟捏缩滑移段（pinching 通过 `gamma/beta` 间接影响）、不提供
  刚度/强度退化的分段可调；`alpha=1` 在 fea.js 被拒（OpenSees 接受为线性响应，可用 `Elastic` 替代）。
  `delta*` 负值（强度增强）在 fea.js 被拒（OpenSees 接受）。`n` 取非整数（>0）可用，但 `z=0` 处
  导数按 OpenSees 约定取 0。
- **Concrete04** 采用 Popovics 受压 + Karsan–Jirsa 线性卸载/再加载 + 指数受拉（`beta` 残余比）；
  不包含受压-受拉损伤耦合（实测 OpenSees 同样不耦合：受压历史不降低后续受拉强度；压碎后受拉仍可）。
  正参数自动取负（OpenSees）在 fea.js 改为 `badArgs`。`eta ≤ 0`/`beta` 越界不禁用（改为 `badArgs`）。
- **5 参数 quirk**（仅 `ft` 无 `etu`）在 fea.js registry 与 JS 类中按 OpenSees 忽略受拉；Rust 直接
  构造器始终接收显式 `ft, etu`（用户可显式 `etu=0` 得到 6 参数语义）。文档已写明，避免误解。
- **快照**：两材料均支持 committed + trial 全字段；`BoucWen` 的 Newton 迭代配置（tol/maxNumIter）未
  序列化（固定默认，初值固定 `z=0.01`）；`Concrete04` 的 `epsP` 存有效 `ε_p`（含 `Ec0` 截断重算）；
  跨版本仅 `version=1`。`model_io` 对未知字段严格拒绝（含新材料的 snapshot）。
- **BoucWen 失败策略差异**：OpenSees 3.8 对未收敛只告警并返回最后迭代值（继续 commit）；fea.js 返回
  `convergence`/`nonFinite` 并回滚 trial 到 committed 等价状态（后续调用可继续，`revert_to_last_commit`
  幂等）。这是有意行为差异，不应宣称完全相同；收敛协议上的数值（含多根、初值、初始切线、零增量）与
  OpenSees 对齐到浮点舍入。`FeaError::Convergence` 现有变体只携带 `test/iter/norm`，材料级消息含类型与
  迭代/残差；非有限消息含材料/应变/迭代/中间量（材料自身无 tag，tag 由调用方/单元上下文提供）。
- **Concrete04 边界**：`E_un` 已在包络更新时按 `min(·, Ec0)` 封顶并重算有效 `ε_p`；零增量按
  `|Δε| < f64::EPSILON`（= `DBL_EPSILON`）保持状态且不更新 trial 应变；`ε==0` 切线方向规则与 OpenSees
  黑盒实测一致。正值压缩参数、`Ec0≤fpc/epsc0`、`beta` 越界在 fea.js 以 `badArgs` 拒绝（OpenSees 不校验）。
- **状态与提交**：原实现入库 `66157e2`；审查结论（不通过 0 Blocker/3 Major/2 Minor/2 Nit）+ 本轮修订见
  `docs/reviews/codex-independent-review-M7-03-2026-12-21.md` 与 `docs/MILESTONE-M7.md`（修订提交占位
  `<待父代理提交>`）。本实现未修改 `docs/reviews/`、未 `git add/commit/push/reset`；release dist 已重建（数字见 §8）。

## 8. 验证数字（2026-12-21 实测，最终复验）

> 完整实跑数字（fmt/clippy/cargo test/vitest/examples/budget/web build+E2E/docs/site grep/探针）见父代理终报
> 与 `docs/00-开发路径.md` §3m/§4、`docs/MILESTONE-M7.md`；下表为与本次 M7-03 相关项。

| 项 | 结果 |
|---|---|
| `cargo fmt --all -- --check` / `cargo clippy --workspace --all-targets -- -D warnings` | ✓ / ✓ |
| `cargo test --workspace` | **416 passed / 0 failed / 2 ignored**（410 → 416：`feajs-materials` 62→67（+5：BoucWen 6→9 + Concrete04 6→8）· `feajs-api` `m7_materials.rs` 6→7；`m6_5_save_restore` 24 含 8 材料；2 ignored = 既有 doctest + CLI 冒烟） |
| `cargo test -p feajs-api --test m7_materials` | **7 passed**；golden `1.421e-14 / 3.411e-13`（BoucWen 8 组 114 点）、`4.441e-16 / 4.547e-13`（Concrete04 9 组 138 点）；快照续算 max diff `0.000e0` |
| `pnpm test` | **32 files / 215 tests passed**（213 + 2：`m7_materials.test.ts` 8→10 tests） |
| `node examples/*.js` | **30/30** |
| goldens | **23**（旧 21 未改；`M7_materials_boucwen.json` 94→114 点/15,174 B、`M7_materials_concrete04.json` 117→138 点/15,280 B，旧协议数值逐位未变） |
| `pnpm --filter fea.js build:release` | ✓ wasm raw **1,380,581 B** / Node zlib gzip-9 **479,837 B**（较 410 基线 +1,852 / +659 B；≤1,572,864 / ≤512,000 ✓）；最终为 release 构建 |
| 探针 | `probe_boucwen.py` / `probe_concrete04.py` 实跑 OK，golden reproduction max diff 0；含 `Ao≠1` 初始切线/多根/极端告警/峰前截断/`DBL_EPSILON` 检查 |
| 独立 OpenSees 扫描（scratch） | Concrete04 24 组 1152 点：0 失败/0 超差，max `|Δσ|=1.776e-15`、`|ΔE_t|=1.819e-12`（审查同集：修复前 5 组失败 max 0.6447/1144 → 修复后 0 组，2.665e-15/1.819e-12）；BoucWen 26 组 740 点：25 组 738 点 0 失败/0 超差 max `1.137e-13`/`1.364e-12`，extreme 报 `convergence` 回滚；`Ao≠1` 初始切线差 0；90 组 `os_near`：72 组 312 点匹配、18 组报 `convergence` 回滚 |
| `pnpm --filter feajs-web build` + `test:e2e` | ✓ / **11 passed**（2.6 min） |
| `pnpm docs:build` + site 内部词 grep | ✓（12.22 s 末次复跑）/ 空 |
