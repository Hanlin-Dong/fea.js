# Spec M2-06 · `ElasticBeamColumn3D` · `Linear3D`（3D 线弹性梁柱 + 3D 几何变换）

> 状态：**已实现（2026-12-19）** —— M2 最后一片代码；clean-room（教科书 3D Euler–Bernoulli 刚度 + OpenSeesPy 黑盒实测）
> 文献：Przemieniecki (1968), *Theory of Matrix Structural Analysis*；McGuire, Gallagher & Ziemian (2000), *Matrix Structural Analysis*（3D 梁单元刚度与坐标变换）；
> OpenSees 文档 *Geometric Transformation*（`Linear` 3D：`vecxz` 定义局部 x-z 平面，局部 z = `vecxz` 对杆轴正交化、局部 y = z × x）。
> 验收数据：`tests/golden/L2_beam3d.json`（oracle：openseespy 3.8.0，dev-only）

---

## 1. 范围与模型维度

`ndm = 3, ndf = 6` → 每节点 dof 序 `[ux, uy, uz, rx, ry, rz]`（全局坐标）。`Session::new(3, 6)` 已支持（`dof_names(3,6)`、
`nodalLoad` 的 `{fx, fy, fz, mx, my, rz}` 映射、`fix("all")` = 6 dof 均通用，无新核心改动）。

## 2. `Linear3D` 几何变换

```js
new Linear3D()                     // vecxz 缺省 [0, 0, 1]
new Linear3D({ vecxz: [1, 2, 3] }) // 非零有限；不许与杆轴平行
```
- `x = (p_j − p_i)/L`
- `z = normalize(vecxz − (vecxz·x) x)`（`|z| ≤ 1e−10·|vecxz|` → `badArgs` "vecxz is parallel to the member axis"）
- `y = z × x`（右手系，`x × y = z`）
- `R` = 3×3（行 = 局部轴 `x, y, z` 在全局的分量）；`T = diag(R, R, R, R)`（12×12，平移与转动同旋转）
- `d_local = T d_global`，`f_global = Tᵀ f_local`，`K_global = Tᵀ k_local T`

与 OpenSees `geomTransf('Linear', tag, vecxz_x, vecxz_y, vecxz_z)` 语义一致（golden 用 `vecxz=[0,0,1]`、`[1,2,3]`、`[1,0,0]` 三种）。

## 3. `ElasticBeamColumn3D` 单元

```js
new ElasticBeamColumn3D({ i, j, A, E, G, J, Iy, Iz, transform? })   // transform 省略 → Linear3D 缺省 vecxz
```
| 选项 | 说明 |
|---|---|
| `i` / `j` | `Node` 句柄（不可重合） |
| `A, E, G, J, Iy, Iz` | 面积、弹性模量、剪切模量、扭转常数、绕局部 y / 绕局部 z 惯性矩（有限且 `> 0`） |
| `transform` | `Linear3D`（`kind="Linear3D"`，带 `vecxz` getter） |

**局部 12×12 刚度**，局部 dof 序 `[u1, v1, w1, θx1, θy1, θz1, u2, v2, w2, θx2, θy2, θz2]`：
```
轴向 (u1,u2):  EA/L·[[1,−1],[−1,1]]            扭转 (θx1,θx2): GJ/L·[[1,−1],[−1,1]]
绕 z 弯曲 (v,θz)（EIz）:  EIz/L³·[[12, 6L, −12, 6L],[6L, 4L², −6L, 2L²],[−12, −6L, 12, −6L],[6L, 2L², −6L, 4L²]]
绕 y 弯曲 (w,θy)（EIy）:  EIy/L³·[[12, −6L, −12, −6L],[−6L, 4L², 6L, 2L²],[−12, 6L, 12, 6L],[−6L, 2L², 6L, 4L²]]
```
（绕 y 块的交叉项符号与绕 z 块相反：θy 正方向按右手定则绕 +y，与 w 位移反号。）

**查询**：`el.basicForce()` = 局部杆端力 `f_local = k_local d_local`（12 元，与 OpenSees `localForce` 一致；`[0]` = −N）；
`el.basicDeformation()` = 局部变形（12 元）；`el.force()` = 全局杆端力（12 元）；`el.axialForce()` = −`f_local[0]`（拉正）。
**错误**：`ndm≠3 ∨ ndf≠6` / 零长度 / `i==j` / 参数 `≤0` / `vecxz` 零向量或平行杆轴 / 未知 transform kind → `badArgs`；
`NaN/Inf`（参数或 `vecxz`）→ `nonFinite`；缺节点 → `notFound`。

## 4. Oracle golden `L2_beam3d.json`（rtol 1e-9 / atol 1e-9）

`elasticBeamColumn` + `geomTransf('Linear', tag, vecxz)`，`algorithm Linear`，`LoadControl 1.0`，一步；截面 `A=10, E=30000, G=12000, J=50, Iy=60, Iz=100`：

| case | 几何 / vecxz | 荷载 | 记录 |
|---|---|---|---|
| `cantilever` | (0,0,0)–(100,0,0)，vecxz=[0,0,1] | 节点 2：Fx=2 Fy=5 Fz=−3 Mx=7 My=11 Mz=−13 | disp2(6) · R1(6) · force(12) · localForce(12) |
| `inclined` | (0,0,0)–(30,40,50)，vecxz=[1,2,3] | 同上 | 同上 |
| `frame3d` | 柱 1–2 (0,0,0)→(0,0,100) vecxz=[1,0,0]；梁 2–3 →(120,0,100)、2–4 →(0,−80,100) vecxz=[0,0,1] | 节点 3：Fy=5 Fz=−2 Mx=3；节点 4：Fx=4 My=−6 | disp2/3/4(各 6) · R1(6) · localForce1/2/3(各 12) |

代表值：
- `cantilever` disp2 = `[6.666667e−4, 0.5338889, −0.5861111, 1.166667e−3, 8.944444e−3, 7.9e−3]`；R1 = `[−2, −5, 3, −7, −311, −487]`
- `inclined` disp2 = `[0.1536457, 0.165941, −0.2244217, −5.1593e−3, 4.426e−3, −4.452e−4]`
- `frame3d` disp3 = `[1.3907407, 19.9105556, −3.534, −7.6333e−3, 0.0321111, 0.1653333]`；R1 = `[−4, −5, 2, 497, −634, −920]`
- 本实现：三 case 全字段对上（残差 ~1e−12 量级）；`frame3d` 全局平衡（ΣF=0、对原点 ΣM=0）断言通过

## 5. 实现落点

- `crates/feajs-elements/src/beam3d.rs`：`Linear3D` + `ElasticBeamColumn3D`（6 单测：悬臂闭式 4 荷载 · 对称性/刚体模态 · 斜杆正交阵 · 探针杆端力=K·d 一致 · 错误 · clone）
- `crates/feajs-elements/src/lib.rs` 导出；`crates/feajs-api/src/lib.rs` re-export `Linear3D`
- `crates/feajs-api/src/session.rs`：`add_beam3d(i, j, a, e, g, jt, iy, iz, vecxz)`（早校验：维度/节点/零长/vecxz）
- `crates/feajs-wasm/src/classes.rs`：`Linear3D` 类（`vecxz` getter）· `ElasticBeamColumn3D` 类（`kind="ElasticBeamColumn3D"`）· `Model.addBeam3D(el)` · `to_f64_array` 辅助
- `packages/fea.js/scripts/build.mjs`：导出 `Linear3D` / `ElasticBeamColumn3D`；`addElement` 分派 `ElasticBeamColumn3D`；d.ts
- oracle `oracle/cases/L2_beam3d.py` → `tests/golden/L2_beam3d.json`

## 6. 测试与验收

| 层 | 内容 |
|---|---|
| Rust `feajs-elements::beam3d` | 6 单测 |
| Rust `crates/feajs-api/tests/l2_beam3d.rs` | 4：cantilever golden · inclined golden · frame3d golden + 全局平衡 · 错误码 |
| JS `tests/js/l2_beam3d.test.ts` | 4：cantilever · inclined · frame3d + 平衡 · Linear3D 默认/校验 |
| Example | `examples/beam3d_frame.js` |
| 文档 | 本 spec · `guide/api-elements.md` · `guide/examples.md` · `examples/README.md` · `docs/00` · `README.md` · ADR-0004 |

**Gate**：fmt/clippy 干净 · `cargo test --workspace` **132 passed** · `pnpm test` **12 files / 66 tests** · `pnpm build:js` · 11 examples 全过。

---

## 7. 本片范围之外（→ 明确 backlog，未实现）

原 §3d 草案里 M2-06 还提到 `constraints: "transformation"|"penalty"` 与 `ZeroLength` / `TwoNodeLink`；M2-05c 的 `Concrete02` / `Hysteretic`。
经评估在 M2 收尾时**移入 backlog（记入 `docs/MILESTONE-M2.md` §缺口 与 `docs/00` backlog 列表）**：

- `Concrete02` / `Hysteretic`：Yassin 卸载规则与 Hysteretic 捏缩/损伤需要逐式对拍，工作量 ≥ 1 个独立切片；M2 的「L2 纵向切片」目标
  （纤维截面 + 混凝土/钢非线性 + pushover/滞回）已由 `Concrete01`/`Steel01`/`Steel02`/`ElasticPP` 覆盖。
- `constraints: "penalty"`：当前 `fix` 走 dof 消元（等价 transformation 处理器）；penalty 需要一个约束处理器抽象层 —— 计划放到 M3
  与 `equalDOF` 等 MPC 一起做。
- `ZeroLength`（弹簧类）· `TwoNodeLink`：M3 单元扩展。
