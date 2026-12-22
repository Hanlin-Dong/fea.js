# M7-11（`TwoNodeLink` 两节点连接单元）独立 codex 审查报告（2026-12-22）

- 审查对象：M7-11（`docs/02` §M7 优先级 11 第一批），基线 `024cfb3`（`a9adf8f` → `024cfb3`）。
- 审查员：codex-cli（`codex exec --skip-git-repo-check -s danger-full-access -C D:/OpenSeesRust -m auto/deepseek-v4.1-flash - < prompt`），只读约定。
- 元信息：`PRE HEAD=024cfb3 dirty=0` · `POST HEAD=024cfb3 dirty=0` · `CODEX_EXIT=0`
- 存档：`$HOME/AppData/Local/hermes/profiles/coder/cache/scratch/codex_review_M7_11_{prompt.md,out.txt,meta.txt}`、`M7_11_review_final.md`
- 范围：`crates/feajs-elements/src/two_node_link.rs` · `crates/feajs-api/src/{session.rs,model_io.rs,lib.rs}` · `crates/feajs-wasm/src/{classes.rs,js_element.rs}` · `packages/fea.js` facade/d.ts/dist（release，raw 1,386,442 B / gzip-9 475,366 B）· `crates/feajs-api/tests/m7_two_node_link.rs` · `tests/js/m7_two_node_link.test.ts` · `examples/two_node_link.js` · `oracle/{probes/probe_two_node_link.py,cases/M7_two_node_link.py}` · `tests/golden/M7_two_node_link.json` · `docs/specs/{M7-11-two-node-link.md,M6-5-save-restore.md}` · `docs/MILESTONE-M7.md`、`docs/00` §3u、`docs/02`、`README.md`、guide/site。

## 审查结论（codex 原文）

不通过（需修订）：**0 Blocker / 2 Major / 8 Minor / 3 Nit**。核心数值实现、OpenSees 对拍和全量测试质量较好，但存在两个必须修订的契约问题：非重合节点的转动槽与 OpenSees 默认行为不一致且未记录偏差；3D 缺省方向下 `vecxz` 平行校验不完整，导致无效模型创建成功或畸形快照被恢复入口接受。`PRE HEAD=024cfb3 dirty=0`；`POST HEAD=024cfb3 dirty=0`。

### Major（2）

1. **非重合节点的转动槽与 OpenSees 默认行为不一致，且 spec/探针未记录偏差**（`two_node_link.rs:326,351,357`、spec `:11,:198`）：始终零长度弹簧 `t·(u_j−u_i)`、`rz_j−rz_i`、`t·(θ_j−θ_i)`，无刚体臂。OpenSeesPy 3.8.0 独立探针：2D `ndf=3`、节点 `(0,0)-(1,0)`、全 Elastic `[100,200,300]` 时默认 `bd=[0,0.005,0.001666666667]`、`bf=[0,1,0.5]`；加 `-shearDist 1.0` 得 `bd=[0,0.005,0]`、`bf=[0,1,0]`，与 fea.js 一致。3D 同样：默认 `bf=[0,1,0,0,0,0.5]`，`-shearDist 1.0 1.0` 与 fea.js `[0,1,0,0,0,0]`。即 fea.js 等价于 `-shearDist 1.0`，不是 OpenSees 默认刚体臂耦合；spec §7 未列偏差、探针注释反而写「节点不重合不引入长度修正」、golden 全用重合节点。建议明确写成 `-shearDist 1.0` 等价并修正探针、补非重合 2D/3D 回归。
2. **3D 缺省方向 + `vecxz` 平行校验缺口**（`two_node_link.rs:160`、`session.rs:859`、`model_io.rs:1105`）：只在 `orientation=Some`/`vecxz=Some` 时校验；3D 节点 `(0,0,0)-(0,0,2)` 省略 orientation/vecxz 时 `addElement` 成功，`systemMatrix()` 才报 `badArgs: vecxz is parallel to the local x axis`；JSON 把 `vecxz` 改 `[0,0,1]`、二进制同（重算 FNV-1a-32）均被接受，后续才失败。违反 spec `:62,:71,:145`。

### Minor（8）

1. **`basicDeformation` 空槽语义文档矛盾**：实现所有槽位都写几何投影，只把空槽 `basicForce` 置 0；spec `:23`、`packages/fea.js/README.md:28`、`site/guide/elements.md:325` 写空槽 0，而 spec `:47,:98` 又写几何投影。
2. **JS `axialForce` 显式 `component:0` 错误码与文档不一致**（`classes.rs:1676`）：`component==0` 归入旧 `ElementAxial` 路径，槽 0 null 时 `unimplemented`；`component:1` 才 `badArgs`；spec `:120,:196`、guide `:501` 声称显式 component 新路径统一 `badArgs`；JS 测试只测了 `component:1`。
3. **畸形快照引用不存在节点返回 `notFound` 而非 `badArgs`**（`model_io.rs:1879`）：把 `elements[0].i` 改 `99` 后 `fromJSON` 拒绝但 code `notFound`；spec `:55` 创建校验表写 `notFound`；需明确快照契约。
4. **快照 null 槽位 state 未强制为 0**（`two_node_link.rs:568,590`）：`materials[0]=null` 且 `state.force[0]=7`、`tangent[0]=9`、`cForce[0]=7`、`cTangent[0]=9` 被接受，恢复后 `basicForce()[0]=7`。
5. **状态回填未完成**：spec `:3`、`README.md:3`、`docs/00:4,12,701`、`docs/MILESTONE-M7.md:535`、`docs/02:748` 仍写「未提交/待父代理验收后提交」，§3u 未回填 `024cfb3`。
6. **技术文档多处漂移**：axes 在 `update` 重算（非构造时）；`set_trial_strain` 在 `update` 中（非每次 tangent/force 前）；commit 先提交材料后写 `c_*`；state 还含 `cDeformation/cForce/cTangent`（spec `:143`、M6.5 `:27,:218,:300`、guide `:503`）；spec `:166` golden 协议名与实际 6 个不符、无 `3d_default_orient`；引用不存在的 `probe_tnl6.py`；`:197` `mass_matrix` 说 None/0 而 trait 默认是不动 `out`；`vecxz`（z 参考）与 OpenSees `-orient`（y 参考）映射未写清。
7. **大有限数 `orientation`/`vecxz` 范数平方溢出**（`two_node_link.rs:153,161`）：2D `[1e308,1e308]` 创建成功但刚度全 0；3D `[1e308,1e308,0]` 错误刚度；3D `vecxz=[1e308,1e308,0]` 误判平行。
8. **gzip 预算余量偏紧（风险提示）**：raw 1,386,442/1,572,864 B、gzip 475,366/512,000 B（余 36,634 B ≈7.2%）；建议每批硬门禁 `check:budget` 并预留优化空间。

### Nit（3）

- `oracle/probes/probe_two_node_link.py:109` 的 `[ops.eleResponse(1, "basicDeformation")]` 被 `out[:4]` 丢弃，无效构造。
- `examples/two_node_link.js:245` 循环轴力序列只断言 `Number.isFinite(x)`，未逐项断言 `[1, 2, 2.05, 1.05, -0.95, -1.95, -0.95, 1.05, 2.15]`。
- `oracle/cases/M7_two_node_link.py:32` 跳过 `None` 槽但 `:38` 原样传 `dirs`；建议按 `(tag, dir)` 成对构造或加断言。

### 独立验证数字

- `cargo fmt --all -- --check` ✓；`cargo clippy --workspace --all-targets -- -D warnings` ✓；`cargo test --workspace` **570 passed / 0 failed / 2 ignored**（新测试：`two_node_link.rs` 单元 3 + `m7_two_node_link.rs` 集成 19 + `m7_two_node_link.test.ts` 9）；`cargo test -p feajs-api --test m7_two_node_link -- --nocapture` **19 passed**（linear 5 protocols `max|diff| = 4.441e-16`；Steel01 12 steps `2.220e-16`；transient max error Newmark `1.003e-3`、HHT `1.258e-3`、TRBDF2 `2.008e-3`、GA `1.003e-3`、Explicit `8.024e-5`）；`pnpm test` **40 files / 310 tests**；`node examples/*.js` **38/38**（`two_node_link.js` 31/31 checks）；`check:budget` ✓ raw **1,386,442 B** / gzip **475,366 B**（余量 36,634 B）；site 内部词 0；golden 24 个（仅新增 `M7_two_node_link.json`，既有 23 未改）；golden reproduction 6 protocols `max|diff| = 0.000e+00`；独立 OpenSeesPy 探针 9 项 OK；独立 JS 复算 6 protocols `max|diff| = 4.440892e-16`、Steel01 `2.220446e-16`。
- 独立语义实验通过：2D/3D 解析矩阵、45° 解耦、Steel01 循环、8 类内置单轴材料作槽材料、JS 自定义材料求解及快照 `unimplemented`、部分 null 槽位、eigen 当前切线（Steel01 初始 `λ=100`，屈服后 `λ=5`）、Newmark 100 步误差 `0.0010026414`、失败步回滚、多槽材料独立状态、`equalDOF`/`rigidLink`/`imposedMotion` 与 link 共存。
- 未验证（只读约束）：未重建 wasm/dist、未跑 docs:build/Web build/E2E/plugins；未做 wasm32 构建注入测试；OpenSees 省略 `-mat`/`-dir` 默认 dirs 未另行实测；`rigidDiaphragm` 与 TwoNodeLink 组合未实测；直接 Rust `restore_state` 不匹配 payload 未单独测；`mass_matrix` 预置非零 `out` 未测；OpenSees `-shearDist` 全参数组合/几何非线性未做完整矩阵对拍。

## 处理与修订记录（2026-12-22）

**处理：2 Major + 8 Minor + 3 Nit 全部处理（Major 1 按「零长度弹簧 = OpenSees `-shearDist 1.0` 等价 + 明确偏差」方案；其余见下）。**

1. **Major 1**：保持零长度弹簧语义；spec §7 明确「等价 OpenSees `twoNodeLink -shearDist 1.0`；与 OpenSees 默认 `shearDist=0.5` 的刚体臂耦合不同」并记录差异数字；探针注释纠正；`oracle/cases/M7_two_node_link.py` 增加非重合 2D ndf=3 / 3D ndf=6（显式 `-shearDist 1.0`）协议并重生成 golden（旧协议保留、既有 23 个 golden 不动）；Rust/JS golden 测试覆盖新协议。
2. **Major 2**：节点坐标可用时统一解析局部轴（缺省 x = j−i / `[1,0,0]`；有效 `vecxz` 缺省 `[0,0,1]` 等按实现）并在创建、JSON、二进制恢复入口校验非零/有限/非平行 → `badArgs`；新增创建/JSON/二进制畸形回归。
3. **Minor 1**：统一文档「`basicForce` 空槽恒 0；`basicDeformation` 保留几何投影」；补旋转 orientation + null 槽测试。
4. **Minor 2**：文档改为「`component:0` 仍走旧路径（无轴向力 → `unimplemented`）；`component≥1` 新路径 `badArgs`」；补 JS 测试 `component:0`。
5. **Minor 3**：快照恢复路径将引用不存在节点的 `NotFound` 包装为 `badArgs`（创建 API 仍 `notFound`）；补 `fromJSON`/`loadBinary` 测试；文档写明契约。
6. **Minor 4**：`restore_state` 对 `null` 槽位要求 `force/tangent/c*` 全 0，否则 `badArgs`；补畸形快照回归。
7. **Minor 5**：全仓回填 `024cfb3` + 审查结论。
8. **Minor 6**：修正 axes/`set_trial_strain`/commit 顺序、state 字段（含 `c*`）、golden 协议名与数量、删 `probe_tnl6.py`、`mass_matrix` 说明、`vecxz`/`-orient` 映射说明。
9. **Minor 7**：`orientation`/`vecxz` 用缩放范数（hypot）归一化并检查归一化后有限；补 `1e308` 回归。
10. **Minor 8**：文档记录 gzip 余量风险与每批 `check:budget` 硬门禁。
11. **Nit 1–3**：探针无效构造删除；示例轴力序列逐项断言；oracle case `(tag, dir)` 成对构造/断言。

### 修订后复验（父代理实测，2026-12-22）

- `cargo fmt --all -- --check` ✓ · `cargo clippy --workspace --all-targets -- -D warnings` ✓ · `cargo test --workspace` **575 passed / 0 failed / 2 ignored**（`two_node_link.rs` 单元 5 + `m7_two_node_link.rs` 集成 + 既有）· `pnpm test` **40 files / 313 tests**（`m7_two_node_link.test.ts` 12）· examples **38/38**（`two_node_link.js` 31/31）· `pnpm docs:build` ✓ · `site/` 无 `codex`/`审查`/`M[0-9]-`。
- 宿主 release wasm raw **1,388,308 B** / gzip-9 **475,823 B**（预算 1,572,864 / 512,000 B；gzip 余量 36,177 B ≈7.1%，风险已在 spec/MILESTONE 记录）；`pnpm --filter feajs-web build` + `test:e2e` **11 passed**（3.1 min）。
- 说明：首次并发跑 `pnpm test` 时既有 `m6_5_save_restore.test.ts` 的 `saveBinary/loadBinary` 用例出现一次 5000 ms 超时（机器负载），单独复跑通过（40·313），与该修订无关。
- 审查报告入库 `docs/reviews/codex-independent-review-M7-11-2026-12-22.md`；审查修订提交 `de41cab`（`M7-11 审查修订`，紧随 `024cfb3`）。
