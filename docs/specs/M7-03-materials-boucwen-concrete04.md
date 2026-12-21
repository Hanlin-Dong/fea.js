# M7-03 · `BoucWen` 与 `Concrete04` 单轴材料（优先级 3 第一批）

> 状态：**完成**（2026-12-21，M7 优先级 3 第一批；工作树待父代理提交）。未改既有 golden/既有材料行为；clean-room：
> 公式取自公开文献（Baber & Noori 1985；Haukaas & Der Kiureghian 2003；Popovics 1973；Karsan & Jirsa 1969；
> OpenSees 3.8.0 手册参数定义），具体增量离散/切线/零应变分支与参数校验边界经 OpenSeesPy 3.8.0 黑盒实测。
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
3. 与 OpenSees 3.8.0 黑盒对拍：12 组协议 / 211 点（BoucWen 5 组 94 点、Concrete04 7 组 117 点）应力/切线最大误差见 §4；
   若存在算法差异必须量化并列为偏差——本次**无未解释偏差**（应力/切线差在浮点舍入量级）。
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

每步以隐式后向 Euler 建立 `f(z)=0`，Newton 迭代（初值 `z = z_commit`，收敛 `|Δz| ≤ 1e-8` 或最多 20 次；
与 OpenSees 3.8 默认一致；`z=0` 时 `|z|^n` 及其导数按 0 处理）。符号函数采用 OpenSees 3.8 实测约定：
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

`initial_tangent()` = `ko`（OpenSees fresh `getTangent()` 实测 = `ko`；`z=0` 亦返回 `ko`，即使 `Ao≠1`）。
`rate` 参数不参与（实测 0/1/1000 结果逐位一致）。

### 2.3 状态与 M6.5

- `snapshot()`：`{ type:"BoucWen", alpha, ko, n, gamma, beta, Ao, deltaA, deltaNu, deltaEta,
  state:{ commit:{strain, stress, tangent, z, e}, trial:{strain, stress, tangent, z, e} } }`。
- `restore_state()`：严格校验已知键（未知键 → `badArgs`）并回填 committed/trial 全字段；恢复后续算与
  连续路径一致（实测见 §4；JSON 与二进制快照均覆盖）。
- `revert_to_last_commit` 从 committed 同步 trial；`revert_to_start` 归零（`stress=0, tangent=ko, z=0, e=0`）。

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
  ε_p = ρ·epsc0,   E_un = σ_min/(ε_min - ε_p)
  ```

  当前受压分支（`ε<0`）：`ε ≤ ε_min` 走包络（并更新 `ε_min, σ_min, ε_p`）；`ε_p < ε < 0` 之间
  为间隙（σ=0, E=0）；`ε < ε_p` 沿卸载线 `σ = E_un(ε - ε_p)`（再加载沿同一直线返回旧峰值）。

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
  - 零增量（`ε == ε_commit`，含重复 `0`）：保持 committed 状态与切线。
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

- `oracle/cases/M7_materials_boucwen.py`：5 组参数（`base_n1` 28 点、`n2_softening` 16 点、
  `degradation` 21 点、`hard_gamma_neg` 17 点、`hardening` 12 点），共 **94 点**；每组含起始 0 点，
  逐点 `setStrain`（等价 trial+commit）记录 `[ε, σ, E_t]`。
- `oracle/cases/M7_materials_concrete04.py`：7 组参数（`base_cyclic` 42 点、`defaults_ft0` 16 点、
  `ft_only_5args` 7 点、`beta_default_6args` 13 点、`Ec3000_beta05` 17 点、`etu0_explicit` 9 点、
  `crush_tension` 13 点），共 **117 点**；覆盖受压包络、卸载/再加载、受拉线性/指数/割线、受拉失效、
  压碎、零应变切换、默认参数与 5 参数 quirk。
- 探针：`oracle/probes/probe_boucwen.py` / `probe_concrete04.py`（实跑复现 golden 并额外验证
  `rate` 无关、fresh 切线、参数个数/正值取负/5 参数行为）。实跑结果：

```text
probe_boucwen:    BoucWen golden reproduction: max|dsig|=0.000e+00 max|dtan|=0.000e+00
                  base_n1 n=28 sig=[-99.27,+94.26] tan=[+860.7,+1000]
                  n2_softening n=16 sig=[-32,+31.98] tan=[+798.3,+800]
                  degradation n=21 sig=[-28.26,+28.66] tan=[+833.4,+1000]
                  hard_gamma_neg n=17 sig=[-19.68,+19.83] tan=[+500,+999.9]
                  hardening n=12 sig=[-0.8,+0.8] tan=[+200,+200]
                  8 numeric params rejected; rate-independent; fresh tangent = ko = 1000.0
probe_concrete04: Concrete04 golden reproduction: max|dsig|=0.000e+00 max|dtan|=0.000e+00
                  base_cyclic n=42 sig=[-4,+0.4] tan=[-480,+4000]
                  defaults_ft0 n=16 sig=[-4,0] tan=[-473.4,+4000]
                  ft_only_5args n=7 sig=[-4,0] tan=[0,+4000]
                  beta_default_6args n=13 sig=[-4,+0.4] tan=[-792.4,+4000]
                  Ec3000_beta05 n=17 sig=[-4,+0.3792] tan=[-986.5,+3000]
                  etu0_explicit n=9 sig=[-4,+0.4] tan=[0,+4000]
                  crush_tension n=13 sig=[-2.759,+0.4] tan=[-399.5,+4000]
                  5-arg ft only: tensile disabled; explicit etu=0: linear to eps_cr then 0;
                  positive fpc/epsc0/epscu silently negated; rate-independent; fresh tangent = Ec0 = 4000.0
```

- golden 容差：`{"rtol": 1e-8, "atol": 1e-8}`；生成器 `oracle/gen.py M7_materials_boucwen M7_materials_concrete04`。
- 独立 Python 参考模型（clean-room 公式实现，见 §2/§3）对 golden：BoucWen 应力最大差 `1.5e-14`、
  切线 `2.3e-13`；Concrete04 应力最大差 `2.2e-16`、切线 `4.6e-13`（浮点舍入级）。
- Rust `crates/feajs-api/tests/m7_materials.rs` 实跑（`--nocapture` 输出数字见终报）：
  - `boucwen_golden_matches_opensees`：94 点全过，max `|Δσ|` / `|ΔE_t|` 见下表；
  - `concrete04_golden_matches_opensees`：117 点全过，max `|Δσ|` / `|ΔE_t|` 见下表；
  - 期望逐点容差 `rtol=atol=1e-8`；断言更严 `max|Δσ| ≤1e-10`、`max|ΔE_t| ≤1e-9`。
- Rust `m7_materials.rs --nocapture` 实跑最大误差（golden 容差 `1e-8`，断言更严 `≤1e-10` / `≤1e-9`）：
  - BoucWen：`max|Δσ| = 1.421e-14`，`max|ΔE_t| = 3.411e-13`；
  - Concrete04：`max|Δσ| = 4.441e-16`，`max|ΔE_t| = 4.547e-13`。
- JS `tests/js/m7_materials.test.ts`：94/117 点用 1 杆桁架（A=1,L=1→N=σ）+ `DisplacementControl` 逐点
  复现，施加位移误差 <1e-9、应力与 golden 差 ≤1e-8（实测 ≤1e-10 量级）。

### 4.1 端到端求解 / 快照续算实测

- `examples/materials_boucwen_concrete04.js`（实跑）：BoucWen 40 步闭环 `peak σ=46.945879`、
  `min σ=-47.125582`、闭环耗能 `0.095365`；Concrete04 18 步 `受压峰值 -4.000000`（ε=-0.002）、
  受拉峰值 `0.400000`、耗能 `0.009177`；纤维截面压弯（`RectPatch Concrete04 + 2×StraightLayer BoucWen` +
  `DispBeamColumn2D` Lobatto3）6 步位移控制收敛（末步 `ux=0.300000, base Rx=32.0321, N=-1188.5363,
  M=-3211.8000`）。
- Rust `m7_materials.rs` 快照：`check_snapshot_cycle` 在步 4（BoucWen）/ 步 3（Concrete04）保存
  `to_json_string` + `to_binary`，恢复后继续剩余步与连续路径逐标量（time/ux/axialForce/reactions）
  max diff **0.000e0**（BoucWen 与 Concrete04 均实测 0；JSON/二进制 `toJSON()` 逐字节一致）。
- JS `tests/js/m7_materials.test.ts`：同样两材料 JSON + 二进制快照恢复续算，max diff ≤1e-12 断言通过
  （实测 0）；`m6_5_save_restore.rs` 的“全部内置单轴材料往返”扩展到 8 种（新增 Concrete04 load -1.0、
  BoucWen load 1.0），24 tests 全部通过。

## 5. 参数校验与 OpenSees 3.8 行为差异（如实列出）

| 行为 | OpenSees 3.8.0（黑盒实测） | fea.js（本实现） |
|---|---|---|
| `BoucWen` 参数个数 | 9 个数值必填；1–8 个 → `Insufficient arguments`；多给（10 个）忽略多余 | registry/构造器要求 9 个键；缺 → `badArgs`（`missing parameter ...`）；多余 JS 属性忽略 |
| `BoucWen` 数值域 | 全部有限/非有限均接受（不校验 alpha/ko/n/γ/β/Ao/δ*；NaN 会传播） | `ko>0, 0≤alpha<1, n>0, Ao>0, δ*≥0`，`gamma/beta` 有限；非有限 → `nonFinite` |
| `BoucWen` 可选 `tol/maxNumIter` | 第 10/11 个数值参数可覆盖 Newton `tol`(1e-8)/`maxNumIter`(20) | 固定默认 `tol=1e-8, maxNumIter=20`；不暴露（超出 9 参数按忽略处理） |
| `BoucWen` 零增量切线 | 应力不变；切线按公式重算（`z=0`: ko；`z≠0`: `Ψ=γ−β`，`signum(0)=−1`） | 与 OpenSees 一致（按公式重算；Rust/JS 测试锁定） |
| `Concrete04` 可选参数 | 4 参数 `ft=etu=0,beta=0.1`；5 参数（仅 ft）忽略受拉；6 参数 `beta=0.1`（显式 etu=0 时线性到 `ε_cr` 后失效） | 同左（registry/JS 类复现 5 参数 quirk；Rust 构造器接收显式 7 参数） |
| `Concrete04` 正值 `fpc/epsc0/epscu` | **静默取负**（`fpc=4` 与 `-4` 响应一致） | `badArgs`（要求压为负；错误消息说明 `must be < 0`） |
| `Concrete04` 数值域 | `Ec0` 任意（含 0/负值 → 非物理 `r`）；`ft<0` warning 并关闭受拉；`beta≤0` 或 `>1` 接受（`beta=0/负` 产生 NaN，`beta>1` 递增受拉） | `Ec0>0 且 >fpc/epsc0`、`ft≥0`、`etu≥0`、`0<beta≤1`；越界 `badArgs`，NaN/Inf `nonFinite` |
| `rate` 参数 | 两材料均不参与（0/1/1000 逐位一致） | 校验有限但不参与（同） |
| `initialTangent`（fresh `getTangent`） | BoucWen = `ko`（即使 `Ao≠1`）；Concrete04 = `Ec0` | 同左 |
| `ε==0` 切线（Concrete04） | 历史/方向相关（§3.2 规则；由探针实测反推） | 与实测规则一致（Rust/JS 测试锁定零应变切换） |
| 压碎/受拉失效 | `ε<epscu` 触发压碎（受压此后恒 0，受拉仍可）；`ε>etu` 触发受拉失效（受拉此后恒 0，受压仍可）；均不可逆 | 同左 |
| 数值积分（BoucWen `z`） | 隐式后向 Euler + Newton（默认 tol 1e-8/20 次），未收敛静默使用当前迭代值 | 同方案同默认；不收敛静默返回当前迭代值（与 OpenSees 一致；本报告协议均迭代收敛） |

**未发现需要放宽 golden 的算法偏差**：在 §4 全部协议上应力/切线均匹配到浮点舍入量级（≤5e-13）。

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
- 测试/示例：`crates/feajs-api/tests/m7_materials.rs`（6 tests：两 golden、registry/校验、两快照续算、
  支持矩阵/未知类型）；`tests/js/m7_materials.test.ts`（8 tests：两 golden 桁架、构造/校验、
  FiberSection `{kind}` 路径、两快照续算）；`crates/feajs-materials` 单测新增 BoucWen 7 + Concrete04 6；
  `m6_5_save_restore.rs` 全内置材料列表扩展为 8 种；示例
  `examples/materials_boucwen_concrete04.js`（30/30）。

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
  序列化（固定默认）；跨版本仅 `version=1`。`model_io` 对未知字段严格拒绝（含新材料的 snapshot）。
- 本实现未修改 `docs/reviews/`、未 `git add/commit/push/reset`；release dist 已重建（数字见 §8/终报）。
- 与 OpenSees 的唯一“行为差异”是 §5 列出的参数域拒绝策略与未暴露 `tol/maxNumIter`；响应（应力/切线/
  路径依赖/零应变/边界）在全部协议上一致到浮点舍入。

## 8. 验证数字（2026-12-21 实测，最终复验）

> 完整实跑数字（fmt/clippy/cargo test/vitest/examples/budget/web build+E2E/docs/site grep/探针）见父代理终报
> 与 `docs/00-开发路径.md` §3m/§4、`docs/MILESTONE-M7.md`；下表为与本次 M7-03 相关项。

| 项 | 结果 |
|---|---|
| `cargo test --workspace` | **410 passed / 0 failed / 2 ignored**（392 → 410：`feajs-materials` 50→62（+12：BoucWen 6 + Concrete04 6）· `feajs-api` `m7_materials.rs` +6；`m6_5_save_restore` 24 含 8 材料；2 ignored = 既有 doctest + CLI 冒烟） |
| `cargo test -p feajs-api --test m7_materials` | 6 passed；golden `1.421e-14/3.411e-13`（BoucWen）、`4.441e-16/4.547e-13`（Concrete04）；快照续算 max diff `0.000e0` |
| `pnpm test` | **32 files / 213 tests passed**（31·205 基线 + `tests/js/m7_materials.test.ts` 8 tests） |
| `node examples/*.js` | **30/30**（新增 `materials_boucwen_concrete04.js`） |
| goldens | 21 → **23**（新增 `M7_materials_boucwen.json` 12,090 B、`M7_materials_concrete04.json` 12,695 B；既有 21 未改） |
| `pnpm --filter fea.js build:release` | ✓ wasm raw **1,378,729 B** / Node zlib gzip-9 **479,178 B**（+23,590 / +7,558 B vs 392 基线；≤1,572,864 / ≤512,000 ✓） |
| 探针 | `probe_boucwen.py` / `probe_concrete04.py` 实跑 OK，golden reproduction max diff 0 |
