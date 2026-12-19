# Spec M2-05c · `Concrete02`（Kent–Scott–Park + 线性受拉软化 + 循环退化）

> 状态：**已实现（2026-12-19）** —— M2 最后一片材料；clean-room（公开文献 + OpenSeesPy 3.8.0 黑盒路径实测）
> 文献：Yassin (1994) PhD, UC Berkeley（受压包络、卸载/再加载退化、残余应变、受拉线性软化、`λ` = `epsU` 处卸载斜率/初始斜率）；
> OpenSees 手册 *Concrete02 — Linear Tension Softening*（参数含义与缺省值：`λ=0.1`、`ft=0.1|fpc|`、`Ets=0.1|fpc|/|epsc0|`）。
> 本 spec 中的**分段线性规则与闭式**（`a(x), b(x)`、`ε_p`、折点、再加载割线、平移受拉包络）是由 OpenSeesPy 黑盒路径实测反推的
> 行为描述（未参考、未复制任何 OpenSees 源码）；验证数据：
> `tests/golden/L2_concrete02.json`（oracle openseespy 3.8.0，dev-only：`material_path` 41 点 + `truss_cycle` 76 步）。

---

## 1. 接口与参数

```js
new Concrete02({ fpc, epsc0, fpcu, epsU, lambda?, ft?, Ets? })
```

| 参数 | 约束 | 说明 |
|---|---|---|
| `fpc` | `< 0` | 受压峰值强度 |
| `epsc0` | `< 0` | 峰值应变 |
| `fpcu` | `≤ 0` | 残余（crushing）强度 |
| `epsU` | `< epsc0` | 残余强度对应应变 |
| `lambda` | `(0, 1]`，缺省 0.1 | `epsU` 处卸载斜率与初始斜率之比 |
| `ft` | `> 0`，缺省 `0.1·|fpc|` | 抗拉强度 |
| `Ets` | `> 0`，缺省 `0.1·|fpc|/|epsc0|` | 受拉软化刚度（斜率绝对值） |

全部有限：NaN/Inf → `nonFinite`；越界 → `badArgs`。派生量：`E0 = 2fpc/epsc0`（初始切线）、
`r_e = epsU/epsc0`（>1）、`r_f = fpcu/fpc`（∈[0,1)）、`ε_cr = ft/E0`、`ε_tu = ε_cr + ft/Ets`。

getters：`fpc epsc0 fpcu epsU lambda ft Ets kind="Concrete02"`。

## 2. 受压包络（Kent–Scott–Park，与 `Concrete01` 同形）

`x = ε/epsc0（≥0）`：
- `x ≥ 1`：抛物线 `σ = fpc·(2x − x²)`，`E_t = E0(1−x)`（`x` 为正值约定：`ε∈[epsc0,0]` 时 `0≤x≤1`，写成 `|ε/epsc0|`）
- `1 < x < r_e`：下降直线，斜率 `(fpc−fpcu)/(epsc0−epsU)`，从 `(epsc0,fpc)` 到 `(epsU,fpcu)`
- `x ≥ r_e`：平台 `σ = fpcu`，`E_t = 0`

（实现按有符号应变：`ε ≥ epsc0` → 抛物线；`epsU < ε < epsc0` → 下降段；`ε ≤ epsU` → 平台。）

## 3. 卸载 / 再加载（由受压极值点 `(ε_c, σ_c)` 参数化）

记 `x = ε_c/epsc0 ∈ (0, r_e]` 为极值点（可能落在抛物线或下降段），`(ε_c,σ_c)` 在包络上：

```
0 < x ≤ 1 :   a = (2x − r_f)/x²,                b = 2(r_e − x)/x²
1 ≤ x ≤ r_e:  β = (2r_e − 1 − r_f)/(1 − r_f)
              c = 2(r_e − x)/(β(2x − 1) − 1)
              a = 1 + c,    b = c · 2(r_e − 1)/(1 − r_f)
x ≥ r_e   :   a = 1,        b = −(x − r_e)/(x − r_f/2)          （crushing 平台）
r = 1 − (1 − λ)/(a + b·λ)    （0 < r ≤ 1，E0 相对卸载割线）
E_sec = E0·r        （再加载割线斜率：过 (ε_p, 0) 与 (ε_c, σ_c) 的直线）
E2    = E_sec/2     （卸载第二段斜率）
ε_p   = ε_c − σ_c/E_sec         （残余应变：零应力点）
ε_k   = (E0·ε_c − E2·ε_p − σ_c)/(E0 − E2)   （E0 段与 E2 段的折点）
```

- 三个分段在 `x=1` 与 `x=r_e` 处连续（`x=1`: `a→2−r_f`、`b→2(r_e−1)`；`x=r_e`: `a=1, b=0` → `r=λ` ✓）。
- `x ≥ r_e`（进入平台后）：`a=1`、`b<0`，`r→λ` 附近（实测 `x=11, r_e=10, r_f=0.125`: `b=−1/10.9375` → `r=0.0917`）。
- `x→0`：`a,b ~ 1/x²` → `r→1`（`E_sec→E0`、`ε_p→0`）。

**卸载（应变增大方向，从 `(ε_c,σ_c)`）**：
1. `ε_c ≤ ε ≤ ε_k`：`σ = σ_c + E0(ε − ε_c)`（斜率 `E0`）
2. `ε_k ≤ ε ≤ ε_p`：`σ = E2(ε − ε_p)`（斜率 `E2`，过 `(ε_p,0)`）
3. `ε > ε_p`：进入受拉（见 §4）

**反向（从卸载段折返回压，应变减小）**：`σ = max(σ_0 + E0(ε − ε_0), E_sec(ε − ε_p))`
（先以 `E0` 斜率返回，遇到再加载线后沿 `σ = E_sec(ε − ε_p)` 回到 `(ε_c,σ_c)`；`ε ≤ ε_c` → 包络并更新 `ε_c`）。
从卸载段任意点折返至包络时均连续（折返点在 E0 段时沿 E0 线直达；在 E2 段时经上述 `max`）。再次向外时取
`min(σ_0 + E0(ε − ε_0), 卸载路径)`（沿原路返回）。

**再加载（从受拉侧回到受压，`ε` 减小）**：过 `ε_p` 后 `σ = E_sec(ε − ε_p)` 直到 `(ε_c, σ_c)`，再进入包络。
`ε_c` 更新（应变 `< ε_c`，严格小于；`ε == ε_c` 仍按原线给切线 → 切线为 `E_sec`，与 OpenSees 一致）时重算 `ε_p, E_sec, E2, ε_k`。

## 4. 受拉（线性上升 → 线性软化 → 耗尽；整体随 `ε_p` 平移）

设 `ε' = ε − ε_p`（当前残余应变坐标系）：
```
受拉包络 f(ε'):  E0·ε'                        0 ≤ ε' ≤ ε_cr
                 ft − Ets·(ε' − ε_cr)         ε_cr < ε' < ε_tu
                 0                            ε' ≥ ε_tu   （此后“拉死”：受拉恒 0，直至新的受压极值更新 ε_p 亦不恢复）
```
- 进入受拉（从 ε_p 沿卸载线越过 0）或受拉再加载：`σ = min(f(ε'), E_tu·ε')`，其中 `E_tu` = 上次受拉点的卸载线斜率
  `= σ_t/ε'_t`（初始 `E0`；每个受拉 commit 点更新为 `σ/ε'`）。越过上次受拉极值后 `f(ε')` 成为较小者 → 沿受拉包络继续。
- 受拉卸载（应变减小）：过 `(ε_p, 0)` 的直线，斜率 `E_tu = σ_t/ε'_t`；到 `ε = ε_p` 后接 §3 再加载割线（压缩侧）。
- 受拉再加载（从受拉卸载线往回）：沿卸载线（`E_tu`）回到极值点，然后回到包络。
- `ε' ≥ ε_tu` → 置 `dead`（受拉耗尽，之后受拉区 `σ=0, E_t=0`）；`dead` 在后续受压循环中保持（实测 `H`、`J`、`K` 路径）。
- 受拉历史 `E_tu` 跨受压循环保留（实测 `J`：`E_tu=500` 在压到 −0.005 后、新 `ε_p` 下仍以斜率 500 重现受拉线）。

## 5. 状态与分支机（实现 `crates/feajs-materials/src/concrete02.rs`）

committed 状态：`strain, stress, tangent`；`ε_c, σ_c, ε_p, E_sec, E2, ε_k`；`zone_t ∈ {Compression, Tension}`；
`t_eps', t_sig`（受拉点，平移坐标）；`dead`。trial 从 committed 复制后按 `(zone, 方向)` 取值（对称/纯函数，
`clone_box` 独立、commit/revert 全量）。零应变增量 → 保持 committed 应力/切线。

## 6. Oracle golden `L2_concrete02.json`（rtol 1e-6 / atol 1e-9）

参数：`Concrete02(−4, −0.002, −0.5, −0.02, 0.1, 0.4, 200)`。

| value group | 内容 | 覆盖 |
|---|---|---|
| `material_path`（41 点） | `testUniaxialMaterial` + `setStrain` → `[ε, σ, E_t]`：`0.00005, 0.0001, 0.0002, 0.0005, 0.001, 0.0008, 0.0004, 0.0001, 0, −0.0001, −0.0002, −0.0005, −0.001, −0.002, −0.003, −0.005, −0.004, −0.003, −0.002, −0.001, 0, …, 0.001, 0.0022, 0.0005, 0, −0.0005, −0.001, −0.002, −0.0025, −0.004, −0.006, −0.004, −0.002, 0, 0.00005, 0.0001, 0.0002` | 受拉上升/软化/卸载/再加载；压缩包络抛物线段/下降段/平台；卸载两段；受拉平移包络；再加载割线；`ε'≥ε_tu` 拉死 |
| `truss_cycle`（76 步） | 单杆桁架（A=1,L=1，竖向 Elastic(1000) 撑）+ DC 路径：`+0.0001×5 → −0.0001×15 → −0.00025×4 → −0.0005×6 → +0.0006×10 → −0.0006×10 → +0.0004×5 → −0.0004×5 → +0.0005×16`；每步 `{u, N, t}` | API 端到端（桁架 + DC + 回滚/收敛；`t` = 荷载因子 = N） |

代表值（golden）：受拉 `ε=0.0008 → σ=0.176 (E_t=220)`；压缩 `ε=−0.001 → −3.0`、`−0.002 → −4.0 (E_t=0)`、`−0.003 → −3.8055556`、`−0.005 → −3.4166667`；
从 −0.005 卸载 `−0.004 → −0.87892157 (E_t=829.4118)`、`−0.003 → −0.04950980`、`−0.002 → +0.23193853`（平移受拉软化，`ε_p=−0.00294032`）；
`truss_cycle` step 24 `u=−0.002, N=−4`；step 30 `u=−0.005, N=−3.416667`；step 50 同 → 与 oracle 全 76 步全字段一致（`u, N, t`）。

**已知 oracle 怪异点（不作断言）**：应力为 0 的过渡点（如受拉卸载回原点 `ε=0`）OpenSees 报的切线为内部过渡值（`2000`）；
本实现给卸载线斜率（`220`）——只比应力；其余点切线按 `1e−4` 相对容差比对。

## 7. 实现落点

- `crates/feajs-materials/src/concrete02.rs`（`Concrete02` + 8 单测：参数校验 · 包络/受拉原值 · P5/C 受拉循环 ·
  F1/F2/P1/P4 压缩卸载循环 · A/B 部分卸载折返 · D/H/J 平台 crushing & 拉死 · golden `material_path` 41 点 · commit/revert/clone）
  · `lib.rs` 导出；`Cargo.toml` 增 dev-dependency `serde_json`（读 golden）
- `crates/feajs-wasm/src/classes.rs`：wasm 类 `Concrete02`（`lambda/ft/Ets` 可缺省）· `MatSpec::Concrete02`（Truss 与 patch/layer 通用）· `lib.rs` 导出
- `packages/fea.js/scripts/build.mjs`：导出 `Concrete02`；d.ts 类声明 + 材料联合类型
- oracle：`oracle/cases/L2_concrete02.py` → `tests/golden/L2_concrete02.json`

## 8. 测试与验收

| 层 | 内容 |
|---|---|
| Rust `feajs-materials::concrete02` | 8 单测（含 golden `material_path` 41 点：应力 `1e−6`、切线 `1e−4` 相对） |
| Rust `crates/feajs-api/tests/l2_concrete02.rs` | 2：`truss_cycle` 76 步 golden · 添加/参数失败 + 弹性步 `N=0.4` |
| JS `tests/js/l2_concrete02.test.ts` | 2：76 步 truss cycle golden · 构造缺省/getter/校验 |
| Example | `examples/concrete02_cycle.js` |
| 文档 | 本 spec · `guide/api-materials.md` · `guide/examples.md` · `examples/README.md` · `docs/00` · `docs/MILESTONE-M2.md` · `README.md` · ADR-0004 |

**Gate**（含 2026-12-19 独立审查修订后）：fmt/clippy 干净 · `cargo test --workspace` **147 passed** · `pnpm test` **14 files / 74 tests** · `pnpm build:js` · 12 examples 全过。

**未做**：`Hysteretic`（三线性骨架 + 捏缩/损伤）——按 `docs/00` M2-05c 括号约定**记入 backlog**（`docs/MILESTONE-M2.md` §6）。
