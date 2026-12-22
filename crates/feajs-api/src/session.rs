// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Session` — 引擎门面（typed 方法）；`feajs-wasm` 与未来的 CLI 共用。
//!
//! M1 第一片：`new` · `add_node` · `fix_node` · `add_truss` · `plain_pattern` ·
//! `nodal_load` · `run_static` · 结果读取（位移 / 反力 / 轴力）。

use feajs_analysis::{
    assemble_mass_matrix, assemble_tangent, run_arc_length_step, run_disp_ctrl_step,
    run_min_unbal_step, run_newton_step_prescribed, run_static_step_prescribed, solve_eigen,
    solve_modal_damping, solve_response_spectrum, validate_arc_length_algorithm,
    validate_nonlinear_algorithm, Algorithm, DampingK, EigenResult, Hht, Integrator, ModalDamping,
    Newmark, Rayleigh, ResponseSpectrumOptions, ResponseSpectrumResult, RunStats, TransientContext,
    TransientIntegrator, Trbdf2State,
};
use feajs_core::{
    ConstraintMethod, Domain, ElemCtx, Element, FeaError, FxHashMap, Linear, NDMaterial, Params,
    Registry, RigidLinkKind, Section2D, StressForm, Tag, TimeSeries, UniaxialMaterial, Vector,
};
use feajs_elements::{
    check_brick_geometry, check_quad_geometry, check_shell_geometry, check_ssp_brick_geometry,
    check_tri_geometry, Brick, CorotationalBeam2D, DispBeamColumn2D, ElasticBeamColumn2D,
    ElasticBeamColumn3D, ElasticMembranePlateSection, ForceBeamColumn2D, FourNodeQuad,
    IntegrationRule, Linear3D, ShellMitc4, SspBrick, SspQuad, Tri31, Truss, TwoNodeLink,
    ZeroLengthSection,
};
use feajs_numerics::SolverKind;

/// 坐标格式的稀疏矩阵：`(n, [(row, col, value)])`（0-based；同一位置可多条，相加）。
pub type SystemMatrix = (usize, Vec<(usize, usize, f64)>);

/// COO 三元组 → 二进制布局（M3-06，little-endian）：
/// `u32 n | u32 nnz | f64 values[nnz] | u32 rows[nnz] | u32 cols[nnz]`（总长 `8 + 16·nnz`，`values`
/// 起始偏移 8 = 8 字节对齐；`rows`/`cols` 各 4 字节对齐）。`n` 或 `nnz` 超出 `u32` → `badArgs`。
pub fn coo_to_bytes(n: usize, trip: &[(usize, usize, f64)]) -> Result<Vec<u8>, FeaError> {
    let nnz = trip.len();
    if n > u32::MAX as usize || nnz > u32::MAX as usize {
        return Err(FeaError::bad_args(
            "matrix too large for binary COO export (n / nnz must fit in u32)",
        ));
    }
    let mut out = Vec::with_capacity(8 + 16 * nnz);
    out.extend_from_slice(&(n as u32).to_le_bytes());
    out.extend_from_slice(&(nnz as u32).to_le_bytes());
    for &(_, _, v) in trip {
        out.extend_from_slice(&v.to_le_bytes());
    }
    for &(r, _, _) in trip {
        out.extend_from_slice(&(r as u32).to_le_bytes());
    }
    for &(_, c, _) in trip {
        out.extend_from_slice(&(c as u32).to_le_bytes());
    }
    Ok(out)
}

/// 节点荷载（`values` 长度 = ndf）。
#[derive(Clone, Debug, PartialEq)]
pub struct NodalLoad {
    pub node: Tag,
    pub values: Vec<f64>,
}

/// 单元荷载（M4）：`EleLoad` 在调用时换算为等价节点荷载并追加到所属 Plain 模式的 `loads`
/// （因此自动参与 `load_factor · series.factor_at(t)`、`loadConst` 冻结、`load_p_into` 等全部路径）。
#[derive(Clone, Debug, PartialEq)]
pub enum EleLoad {
    /// 体荷载：`values = [bx, by]`（2D）或 `[bx, by, bz]`（3D；单位体积力）。
    BodyForce { values: Vec<f64> },
    /// 边/面荷载：`edge` = 1-based 边/面号（2D 边 1..=4 / 1..=3；3D 面 1..=6）；
    /// `values` 为全局面力（2D 乘厚度；3D 单位面积力）。
    SurfaceLoad { edge: usize, values: Vec<f64> },
}

/// Plain 荷载模式：`P(t) = load_factor · series.factor_at(t) · p_load`。
pub struct PlainPattern {
    /// 模式因子（`-fact`，默认 1）。
    pub load_factor: f64,
    /// 时间序列（`Linear` 默认：factor(t) = t）。
    pub series: Box<dyn TimeSeries>,
    pub loads: Vec<NodalLoad>,
    /// `loadConst` 冻结的荷载求值时间（`None` = 未冻结，随 `t` 变；M3-03）。
    pub frozen: Option<f64>,
}

impl Clone for PlainPattern {
    fn clone(&self) -> Self {
        Self {
            load_factor: self.load_factor,
            series: self.series.clone_box(),
            loads: self.loads.clone(),
            frozen: self.frozen,
        }
    }
}

/// `UniformExcitation` 地震动激励（M3-03）：`P_eff(t) = −a_g(t)·(M·r_dir)`，`a_g(t) = series.factor_at(t)`；
/// `dir` = 0-based 平动 dof 序号（`< ndm`）；`r_dir` = 该方向所有节点平动 dof 上的单位向量。
pub struct UniformExcitation {
    pub dir: usize,
    pub series: Box<dyn TimeSeries>,
    /// `loadConst` 冻结的荷载求值时间（`None` = 未冻结；M3-03）。
    pub frozen: Option<f64>,
}

/// 规定节点位移时程（M7-10，`imposedMotion`）：静力 `LoadControl` 每步末时间 `t_new` 把节点
/// `node` 的 0-based `dof` 位移置为 `series.factor_at(t_new)`（等效规定位移 / 支座沉降）；
/// 其余自由 dof 正常求解平衡；反力 `R = f_int − P` 在全部 dof 上含规定位移贡献。
pub struct ImposedMotion {
    pub node: Tag,
    pub dof: usize,
    pub series: Box<dyn TimeSeries>,
}

/// UniformExcitation 预乘项：`(series, w = M·r_dir, frozen)`。
type UniformTerm = (Box<dyn TimeSeries>, Vec<f64>, Option<f64>);

/// 装配 `(P, dP/dt)`：Plain 模式（`lf·factor_at(t)·p`）+ UniformExcitation（`−factor_at(t)·w`，`w = M·r_dir`）。
/// 每个模式自带 `frozen: Option<f64>`（`loadConst` 冻结的求值时间）→ 冻结的模式按它求值且 `dP/dt = 0`；
/// `loadConst` 只冻结调用时已存在的模式（之后新增的模式不冻结，与 OpenSees 一致）。
#[allow(clippy::too_many_arguments)]
fn load_vectors(
    patterns: &[PlainPattern],
    uniform: &[UniformTerm],
    ndf: usize,
    order: &[Tag],
    pos: &FxHashMap<Tag, usize>,
    t: f64,
) -> (Vec<f64>, Vec<f64>) {
    let ndof = order.len() * ndf;
    let mut p = vec![0.0f64; ndof];
    let mut dp = vec![0.0f64; ndof];
    for pat in patterns {
        let te = pat.frozen.unwrap_or(t);
        let f = pat.load_factor * pat.series.factor_at(te);
        let fr = if pat.frozen.is_some() {
            0.0
        } else {
            pat.load_factor * pat.series.factor_rate(te)
        };
        for ld in &pat.loads {
            let idx = pos[&ld.node];
            for d in 0..ndf {
                p[idx * ndf + d] += f * ld.values[d];
                dp[idx * ndf + d] += fr * ld.values[d];
            }
        }
    }
    for (series, w, frozen) in uniform {
        let te = frozen.unwrap_or(t);
        let ag = series.factor_at(te);
        let agr = if frozen.is_some() {
            0.0
        } else {
            series.factor_rate(te)
        };
        for g in 0..ndof {
            p[g] -= ag * w[g];
            dp[g] -= agr * w[g];
        }
    }
    (p, dp)
}

/// 只装配 `P(t)`（transient 热路径用；不分配 `dP/dt`），写入复用缓冲 `p`。
/// 算术与 [`load_vectors`] 的 `p` 部分逐位一致（同一模式 / 条目 / dof 顺序）。
#[allow(clippy::too_many_arguments)]
fn load_p_into(
    patterns: &[PlainPattern],
    uniform: &[UniformTerm],
    ndf: usize,
    order: &[Tag],
    pos: &FxHashMap<Tag, usize>,
    t: f64,
    p: &mut Vec<f64>,
) {
    let ndof = order.len() * ndf;
    p.clear();
    p.resize(ndof, 0.0);
    for pat in patterns {
        let te = pat.frozen.unwrap_or(t);
        let f = pat.load_factor * pat.series.factor_at(te);
        for ld in &pat.loads {
            let idx = pos[&ld.node];
            for d in 0..ndf {
                p[idx * ndf + d] += f * ld.values[d];
            }
        }
    }
    for (series, w, frozen) in uniform {
        let te = frozen.unwrap_or(t);
        let ag = series.factor_at(te);
        for g in 0..ndof {
            p[g] -= ag * w[g];
        }
    }
}

/// 节点标量响应类型（M3-04 记录器）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeResponse {
    Disp,
    Vel,
    Accel,
    Reaction,
}

/// 单元记录字段（M7-07）：对应 [`Element`] trait 的响应查询（`Option` 语义）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ElementField {
    /// 轴向力（标量；`Element::axial_force()`；`component` 仅 0 合法）。
    AxialForce,
    /// 基本系统力（2D 梁 `[N, M_i, M_j]`；3D 梁 12 维局部杆端力）。
    BasicForce,
    /// 基本系统变形（2D 梁 `[δ, θ_i', θ_j']`；3D 梁 12 维局部变形）。
    BasicDeformation,
    /// 截面力（纤维梁各积分点 `[N, M]` 展平）。
    SectionForce,
    /// 截面变形（纤维梁各积分点 `[ε0, κ]` 展平）。
    SectionDeformation,
    /// 连续体/壳单元各积分点应力展平（2D 每点 3 元、3D 每点 6 元）。
    Stress,
    /// 连续体/壳单元各积分点应变展平。
    Strain,
}

impl ElementField {
    /// 与 Rust/JS/快照一致的字段名（camelCase）。
    pub fn as_str(self) -> &'static str {
        match self {
            ElementField::AxialForce => "axialForce",
            ElementField::BasicForce => "basicForce",
            ElementField::BasicDeformation => "basicDeformation",
            ElementField::SectionForce => "sectionForce",
            ElementField::SectionDeformation => "sectionDeformation",
            ElementField::Stress => "stress",
            ElementField::Strain => "strain",
        }
    }

    /// 由字段名解析（未知 → `None`）。
    pub fn parse(name: &str) -> Option<Self> {
        match name {
            "axialForce" => Some(ElementField::AxialForce),
            "basicForce" => Some(ElementField::BasicForce),
            "basicDeformation" => Some(ElementField::BasicDeformation),
            "sectionForce" => Some(ElementField::SectionForce),
            "sectionDeformation" => Some(ElementField::SectionDeformation),
            "stress" => Some(ElementField::Stress),
            "strain" => Some(ElementField::Strain),
            _ => None,
        }
    }
}

/// 记录器规格（M3-04；M7-07 泛化单元字段；M7-13 多节点/多自由度向量 `NodeSet`）：
/// 节点标量响应、节点集合 × 自由度集合向量响应，或单元响应字段 + 分量。
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum RecorderSpec {
    Node {
        node: Tag,
        dof: usize,
        response: NodeResponse,
    },
    /// 多节点/多 dof 向量记录器（M7-13）：每次采样按 `nodes` 外层、`dofs` 内层读取
    /// `response`；通道宽度 `width = nodes.len() * dofs.len()`（第 c 通道 = 节点
    /// `nodes[c / dofs.len()]` 的 `dofs[c % dofs.len()]`）；`values` 扁平存储
    /// （第 s 个样本第 c 通道 = `values[s * width + c]`）。`every` 在 `Recorder` 外层（同 M7-12）。
    NodeSet {
        nodes: Vec<Tag>,
        dofs: Vec<usize>,
        response: NodeResponse,
    },
    /// 旧版单元轴力规格（兼容保留；等价 `Element { field: AxialForce, component: 0 }`）。
    ElementAxial { element: Tag },
    /// 泛化单元记录器（M7-07）：`field` 须由该单元支持，`component` 为 0-based 分量索引。
    Element {
        element: Tag,
        field: ElementField,
        component: usize,
    },
}

impl RecorderSpec {
    /// 通道宽度（M7-13）：标量规格（`Node`/`ElementAxial`/`Element`）为 1；
    /// `NodeSet` 为 `nodes.len() * dofs.len()`。`Recorder.values.len() == samples * width`。
    pub fn width(&self) -> usize {
        match self {
            RecorderSpec::NodeSet { nodes, dofs, .. } => nodes.len() * dofs.len(),
            _ => 1,
        }
    }
}

/// 单元字段完整响应（校验用）：`AxialForce` 包装为长度 1；其余字段直接取 `Option<Vec<f64>>`。
fn element_field_values(el: &dyn Element, field: ElementField) -> Option<Vec<f64>> {
    match field {
        ElementField::AxialForce => el.axial_force().map(|v| vec![v]),
        ElementField::BasicForce => el.basic_force(),
        ElementField::BasicDeformation => el.basic_deformation(),
        ElementField::SectionForce => el.section_force(),
        ElementField::SectionDeformation => el.section_deformation(),
        ElementField::Stress => el.stress(),
        ElementField::Strain => el.strain(),
    }
}

/// 单元字段单分量样本（记录用）：`None` / 分量越界 → `NaN`（不分配向量）。
fn element_field_sample(el: &dyn Element, field: ElementField, component: usize) -> f64 {
    match field {
        ElementField::AxialForce => {
            if component == 0 {
                el.axial_force().unwrap_or(f64::NAN)
            } else {
                f64::NAN
            }
        }
        ElementField::BasicForce => el
            .basic_force()
            .and_then(|v| v.get(component).copied())
            .unwrap_or(f64::NAN),
        ElementField::BasicDeformation => el
            .basic_deformation()
            .and_then(|v| v.get(component).copied())
            .unwrap_or(f64::NAN),
        ElementField::SectionForce => el
            .section_force()
            .and_then(|v| v.get(component).copied())
            .unwrap_or(f64::NAN),
        ElementField::SectionDeformation => el
            .section_deformation()
            .and_then(|v| v.get(component).copied())
            .unwrap_or(f64::NAN),
        ElementField::Stress => el
            .stress()
            .and_then(|v| v.get(component).copied())
            .unwrap_or(f64::NAN),
        ElementField::Strain => el
            .strain()
            .and_then(|v| v.get(component).copied())
            .unwrap_or(f64::NAN),
    }
}

/// 记录器采样间隔上限（M7-12）：`every` 须为 `1..=MAX_RECORDER_EVERY` 的整数。
/// 取 `u32::MAX` 使 wasm32 / 原生 64 位上限一致且二进制/JSON 快照整数编码不溢出。
pub const MAX_RECORDER_EVERY: usize = u32::MAX as usize;

/// 校验采样间隔 `every`（M7-12）：`1..=MAX_RECORDER_EVERY` 的整数，否则 `badArgs`（消息含 `every`）。
pub(crate) fn validate_recorder_every(every: usize, label: &str) -> Result<(), FeaError> {
    if !(1..=MAX_RECORDER_EVERY).contains(&every) {
        return Err(FeaError::bad_args(format!(
            "{label}: every must be an integer >= 1 and <= {MAX_RECORDER_EVERY}, got {every}"
        )));
    }
    Ok(())
}

/// 记录器（M3-04；M7-12 采样定时器）：每 `every` 个成功步（`steps_since_record` 从 0 起，每成功步
/// `+1`，达 `every` 时记录 `(time, value)` 并归零）追加一条样本；默认 `every = 1` 即每个成功步记录。
pub struct Recorder {
    pub spec: RecorderSpec,
    /// 采样间隔（正整数，默认 1；M7-12）。
    pub every: usize,
    /// 距上次采样已过的成功步数（`0 <= steps_since_record < every`；M7-12）。
    pub steps_since_record: usize,
    pub times: Vec<f64>,
    pub values: Vec<f64>,
}

impl Recorder {
    /// 通道宽度（M7-13）：标量记录器 1，`NodeSet` 向量 `nodes.len() * dofs.len()`。
    pub fn width(&self) -> usize {
        self.spec.width()
    }
}

/// 包络记录器（M3-06；M7-12 采样定时器）：每 `every` 个成功步更新一次极值（`max` / `min` /
/// `absMax` 及**首次**达到时刻）。未记录到任何有限样本时各 getter 为 `f64::NAN`；`NaN` 样本计入
/// `count` 但不参与极值比较。`count` = 采样样本数（M7-12 起）。
#[derive(Clone, Debug)]
pub struct Envelope {
    pub spec: RecorderSpec,
    /// 采样间隔（正整数，默认 1；M7-12）。
    pub every: usize,
    /// 距上次采样已过的成功步数（`0 <= steps_since_record < every`；M7-12）。
    pub steps_since_record: usize,
    /// 成功步采样样本数（含 NaN 样本）。
    pub count: usize,
    pub max: f64,
    pub max_time: f64,
    pub min: f64,
    pub min_time: f64,
    /// `|v|` 最大的样本值本身（带符号）；并列保留首次。
    pub abs_max: f64,
    pub abs_max_time: f64,
}

impl Envelope {
    /// 空包络（所有 getter 为 NaN；`every = 1`）。
    pub fn new(spec: RecorderSpec) -> Self {
        Self::with_every(spec, 1)
    }

    /// 指定采样间隔 `every` 的空包络（M7-12；`every` 须合法，调用方已校验或以 `new` 取默认 1）。
    pub fn with_every(spec: RecorderSpec, every: usize) -> Self {
        Self {
            spec,
            every,
            steps_since_record: 0,
            count: 0,
            max: f64::NAN,
            max_time: f64::NAN,
            min: f64::NAN,
            min_time: f64::NAN,
            abs_max: f64::NAN,
            abs_max_time: f64::NAN,
        }
    }

    /// 记一个样本 `(t, v)`：`count += 1`；`v.is_nan()` 不参与极值比较；并列保留首次时刻。
    pub fn update(&mut self, t: f64, v: f64) {
        self.count += 1;
        if v.is_nan() {
            return;
        }
        if self.max.is_nan() || v > self.max {
            self.max = v;
            self.max_time = t;
        }
        if self.min.is_nan() || v < self.min {
            self.min = v;
            self.min_time = t;
        }
        if self.abs_max.is_nan() || v.abs() > self.abs_max.abs() {
            self.abs_max = v;
            self.abs_max_time = t;
        }
    }

    /// 清空（`count = 0`，全部 getter 回到 NaN，采样相位 `steps_since_record` 归零；`every` 保持不变；
    /// 记录器仍挂在模型上）。
    pub fn clear(&mut self) {
        let (spec, every) = (self.spec.clone(), self.every);
        *self = Self::with_every(spec, every);
    }
}

/// 引擎会话：模型 + 荷载模式 + 分析参数。
pub struct Session {
    pub domain: Domain,
    pub patterns: Vec<PlainPattern>,
    /// UniformExcitation 模式（M3-03；可多个）。
    pub uniform_excitations: Vec<UniformExcitation>,
    /// 规定节点位移时程（M7-10；静力 LoadControl；与主从约束互斥）。
    pub imposed_motions: Vec<ImposedMotion>,
    /// 记录器（M3-04）。
    pub recorders: Vec<Recorder>,
    /// 包络记录器（M3-06）。
    pub envelopes: Vec<Envelope>,
    /// 伪时间 t（LoadControl 每步 +stepSize；时程为物理时间）。
    pub time: f64,
    /// Rayleigh 阻尼 `C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c`（M3-01/M3-05；默认 0）。
    pub rayleigh: Rayleigh,
    /// TRBDF2 跨步状态（M3-05；交替梯形 / BDF2 的奇偶与 `n−1` 状态；非 TRBDF2 步自动作废）。
    pub trbdf2: Trbdf2State,
    /// Rayleigh `betaKinit` 的 `K_0` 缓存（M3-05）：本段段首切线；`None` = 下一时程步前装配。
    /// `set_rayleigh` / `set_rayleigh_full` 重置（开启新段）。
    pub rayleigh_k0: Option<Vec<(usize, usize, f64)>>,
    /// Rayleigh `betaKcomm` 的 `K_c` 缓存（M3-05）：上一收敛步（或段首）切线；`None` = 步前装配。
    /// 每成功时程步后刷新；`set_rayleigh` / `set_rayleigh_full` 重置。
    pub rayleigh_kc: Option<Vec<(usize, usize, f64)>>,
    /// 模态阻尼（M7-08）：`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`（按振型阻尼比，`Φ`/`ω` 取自调用
    /// `set_modal_damping` 时刻的切线 `K` 与质量 `M`；不自动更新）。`None` = 未启用（默认，走既有
    /// Rayleigh 路径）。与 Rayleigh **互斥**：`set_modal_damping` 清空 Rayleigh，`set_rayleigh[_full]`
    /// 清空模态阻尼（后设置者生效）；启用期间 `toJSON()` / `saveBinary()` 快照 → `unimplemented`。
    pub modal_damping: Option<ModalDamping>,
    /// 实例级材料注册表（M6-01）：`new` 默认装入全部内置材料；可经 `registry_mut` 追加/替换。
    pub registry: Registry,
    /// ArcLength 跨步方向延续（M7-01）：上一步收敛的位移增量（自由 dof 缩减向量）。
    /// 非 ArcLength 运行会重置；失败步不覆盖（保留上一成功步方向）。
    /// M6.5 快照序列化为 `arcLengthPrevDu`（JSON + 二进制；长度 = 自由 dof 数）；恢复后
    /// ArcLength 续算沿原分支前进（峰后恢复不再回弹到上升支）。
    pub arc_length_prev_du: Option<Vec<f64>>,
    /// MinUnbalDispNorm 跨 `run` 调用的自适应步长状态（M7-01）：
    /// `(dlambda1, jd, min_lambda, max_lambda, next_dlambda)`；参数不匹配时以 `dlambda1` 重新开始。
    pub min_unbal_state: Option<(f64, usize, f64, f64, f64)>,
    pub(crate) next_elem_tag: Tag,
}

impl Session {
    /// 新建模型（`ndm` 1..=3，`ndf` 1..=6）；材料注册表默认含全部内置材料。
    pub fn new(ndm: usize, ndf: usize) -> Result<Self, FeaError> {
        Self::with_registry(ndm, ndf, feajs_materials::builtin_registry())
    }

    /// 新建模型并指定材料注册表（测试/插件场景：可先注册自定义材料再交给会话）。
    pub fn with_registry(ndm: usize, ndf: usize, registry: Registry) -> Result<Self, FeaError> {
        Ok(Self {
            domain: Domain::new(ndm, ndf)?,
            patterns: Vec::new(),
            uniform_excitations: Vec::new(),
            imposed_motions: Vec::new(),
            recorders: Vec::new(),
            envelopes: Vec::new(),
            time: 0.0,
            rayleigh: Rayleigh::default(),
            trbdf2: Trbdf2State::default(),
            rayleigh_k0: None,
            rayleigh_kc: None,
            modal_damping: None,
            registry,
            arc_length_prev_du: None,
            min_unbal_state: None,
            next_elem_tag: 1,
        })
    }

    /// 材料注册表只读视图（M6-01）。
    pub fn registry(&self) -> &Registry {
        &self.registry
    }

    /// 材料注册表可变视图（M6-01：运行时追加自定义材料工厂）。
    pub fn registry_mut(&mut self) -> &mut Registry {
        &mut self.registry
    }

    /// 按注册表名称 + 参数创建单轴材料（M6-01）。错误语义见 `Registry::create_uniaxial`。
    pub fn make_uniaxial(
        &self,
        name: &str,
        params: &Params,
    ) -> Result<Box<dyn UniaxialMaterial>, FeaError> {
        self.registry.create_uniaxial(name, params)
    }

    /// 按注册表名称 + 参数创建连续体（ND）材料（M6-01）。
    pub fn make_nd(&self, name: &str, params: &Params) -> Result<Box<dyn NDMaterial>, FeaError> {
        self.registry.create_nd(name, params)
    }

    /// `addNode(tag, ...coords)`。
    pub fn add_node(&mut self, tag: Tag, coords: &[f64]) -> Result<(), FeaError> {
        self.domain.add_node(tag, coords.to_vec())
    }

    /// 固定节点的若干 dof（0-based）。
    pub fn fix_node(&mut self, tag: Tag, dofs: &[usize]) -> Result<(), FeaError> {
        let node = self.domain.node_mut(tag)?;
        for &d in dofs {
            if d >= node.ndf {
                return Err(FeaError::bad_args(format!(
                    "node {tag}: dof index {d} out of range (ndf = {})",
                    node.ndf
                )));
            }
            node.fixed[d] = true;
        }
        Ok(())
    }

    /// 添加 `Truss` 单元（自动分配 tag：1, 2, 3…）；材料按 `clone_box` 归单元所有。
    pub fn add_truss(
        &mut self,
        i: Tag,
        j: Tag,
        a: f64,
        material: Box<dyn UniaxialMaterial>,
    ) -> Result<Tag, FeaError> {
        let tag = self.next_elem_tag;
        let ndm = self.domain.ndm;
        let ndf = self.domain.ndf;
        let truss = Truss::new(tag, i, j, a, ndm, ndf, material)?;
        self.domain.add_element(Box::new(truss))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 带质量的 `Truss`（M3-02）：`rho` = 质量密度，`consistent` = 一致质量（`false` = 集中，默认）。
    pub fn add_truss_with_mass(
        &mut self,
        i: Tag,
        j: Tag,
        a: f64,
        material: Box<dyn UniaxialMaterial>,
        rho: f64,
        consistent: bool,
    ) -> Result<Tag, FeaError> {
        let tag = self.next_elem_tag;
        let ndm = self.domain.ndm;
        let ndf = self.domain.ndf;
        let truss = Truss::new(tag, i, j, a, ndm, ndf, material)?.with_mass(rho, consistent)?;
        self.domain.add_element(Box::new(truss))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 下一个自动分配的单元 tag（不修改计数器；M6-03：外部/插件单元构造时写入
    /// `Element::tag()`，随后交 [`Session::add_boxed_element`]）。
    pub fn next_elem_tag(&self) -> Tag {
        self.next_elem_tag
    }

    /// 添加已装箱的外部（插件）单元（M6-03）。
    ///
    /// 约定：`el.tag()` 必须等于 [`Session::next_elem_tag`]（由调用方在构造单元时取得）；
    /// 成功时经 `Domain::add_element` 校验（重复 tag / 节点不存在）并令 `next_elem_tag += 1`；
    /// 任何失败都不推进计数器。`el` 的节点/材料所有权随单元，drop 时释放。
    pub fn add_boxed_element(&mut self, el: Box<dyn Element>) -> Result<Tag, FeaError> {
        let tag = el.tag();
        if tag != self.next_elem_tag {
            return Err(FeaError::bad_args(format!(
                "add_boxed_element: element tag {tag} must equal the next element tag {}",
                self.next_elem_tag
            )));
        }
        self.domain.add_element(el)?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `ElasticBeamColumn2D` 单元（2D 弹性梁柱，Linear2D 变换；自动分配 tag）。
    ///
    /// 要求模型 `ndm = 2, ndf = 3`；`A/E/I` 有限且 > 0；节点存在；零长度 → `badArgs`。
    pub fn add_beam2d(&mut self, i: Tag, j: Tag, a: f64, e: f64, iz: f64) -> Result<Tag, FeaError> {
        self.add_beam2d_with(i, j, a, e, iz, false)
    }

    /// 添加 `ElasticBeamColumn2D`；`pdelta = true` → `PDelta2D` 几何变换（P-Δ，M2-05b）。
    pub fn add_beam2d_with(
        &mut self,
        i: Tag,
        j: Tag,
        a: f64,
        e: f64,
        iz: f64,
        pdelta: bool,
    ) -> Result<Tag, FeaError> {
        self.add_beam2d_with_mass(i, j, a, e, iz, pdelta, 0.0, false)
    }

    /// 带质量的 `ElasticBeamColumn2D`（M3-02）：`rho` = 质量密度（质量/体积），
    /// `consistent` = 一致质量（`false` = 集中：每节点平动 `m/2`、转动 0）。
    #[allow(clippy::too_many_arguments)]
    pub fn add_beam2d_with_mass(
        &mut self,
        i: Tag,
        j: Tag,
        a: f64,
        e: f64,
        iz: f64,
        pdelta: bool,
        rho: f64,
        consistent: bool,
    ) -> Result<Tag, FeaError> {
        if self.domain.ndm != 2 || self.domain.ndf != 3 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn2D requires ndm=2, ndf=3 (model has ndm={}, ndf={})",
                self.domain.ndm, self.domain.ndf
            )));
        }
        let tag = self.next_elem_tag;
        let beam = ElasticBeamColumn2D::new(tag, i, j, a, e, iz)?
            .with_pdelta(pdelta)
            .with_mass(rho, consistent)?;
        // 提前校验：节点存在 + 非零长度
        let ci = self.domain.node(i)?.coords.clone();
        let cj = self.domain.node(j)?.coords.clone();
        let (dx, dy) = (cj[0] - ci[0], cj[1] - ci[1]);
        if dx * dx + dy * dy <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn2D {tag}: zero length (nodes {i} and {j} at the same point)"
            )));
        }
        self.domain.add_element(Box::new(beam))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `CorotationalBeam2D` 共旋弹性梁单元（M7-14；2D 有限转动几何非线性；自动分配 tag）。
    ///
    /// 要求模型 `ndm = 2, ndf = 3`；`i != j`、`A/E/I` 有限且 `> 0`；节点存在且初始长度 `> 0`；
    /// 节点重合 / 零长度 → `badArgs`；失败不改状态。
    pub fn add_corot_beam2d(
        &mut self,
        i: Tag,
        j: Tag,
        a: f64,
        e: f64,
        iz: f64,
    ) -> Result<Tag, FeaError> {
        self.add_corot_beam2d_with_mass(i, j, a, e, iz, 0.0, false)
    }

    /// 带质量的 `CorotationalBeam2D`（M7-14）：`rho` = 质量密度（`m = rho·A·L_0`），
    /// `consistent` = 一致质量（`false` = 集中，默认）；质量矩阵基于初始构型（参考构型）。
    #[allow(clippy::too_many_arguments)]
    pub fn add_corot_beam2d_with_mass(
        &mut self,
        i: Tag,
        j: Tag,
        a: f64,
        e: f64,
        iz: f64,
        rho: f64,
        consistent: bool,
    ) -> Result<Tag, FeaError> {
        if self.domain.ndm != 2 || self.domain.ndf != 3 {
            return Err(FeaError::bad_args(format!(
                "CorotationalBeam2D requires ndm=2, ndf=3 (model has ndm={}, ndf={})",
                self.domain.ndm, self.domain.ndf
            )));
        }
        let tag = self.next_elem_tag;
        let beam = CorotationalBeam2D::new(tag, i, j, a, e, iz)?.with_mass(rho, consistent)?;
        // 提前校验：节点存在 + 非零初始长度
        let ci = self.domain.node(i)?.coords.clone();
        let cj = self.domain.node(j)?.coords.clone();
        let (dx, dy) = (cj[0] - ci[0], cj[1] - ci[1]);
        let l2 = dx * dx + dy * dy;
        if !l2.is_finite() || l2 <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "CorotationalBeam2D {tag}: zero length (nodes {i} and {j} at the same point)"
            )));
        }
        self.domain.add_element(Box::new(beam))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `ElasticBeamColumn3D` 3D 弹性梁柱单元（M2-06；`ndm = 3, ndf = 6`；`Linear3D` 变换；自动分配 tag）。
    ///
    /// `a, e, g, jt, iy, iz`：`A, E, G, J, Iy, Iz`（有限且 `> 0`）；`vecxz`：定义局部 x-z 平面的全局向量
    /// （非零有限、不与杆轴平行）。
    #[allow(clippy::too_many_arguments)]
    pub fn add_beam3d(
        &mut self,
        i: Tag,
        j: Tag,
        a: f64,
        e: f64,
        g: f64,
        jt: f64,
        iy: f64,
        iz: f64,
        vecxz: [f64; 3],
    ) -> Result<Tag, FeaError> {
        self.add_beam3d_with_mass(i, j, a, e, g, jt, iy, iz, vecxz, 0.0, false)
    }

    /// 带质量的 `ElasticBeamColumn3D`（M3-07）：`rho` = 质量密度（质量/体积，`m = rho·A·L`），
    /// `consistent` = 一致质量（`false` = 集中：每节点平动 `m/2`、转动 0）。
    #[allow(clippy::too_many_arguments)]
    pub fn add_beam3d_with_mass(
        &mut self,
        i: Tag,
        j: Tag,
        a: f64,
        e: f64,
        g: f64,
        jt: f64,
        iy: f64,
        iz: f64,
        vecxz: [f64; 3],
        rho: f64,
        consistent: bool,
    ) -> Result<Tag, FeaError> {
        if self.domain.ndm != 3 || self.domain.ndf != 6 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D requires ndm=3, ndf=6 (model has ndm={}, ndf={})",
                self.domain.ndm, self.domain.ndf
            )));
        }
        let tag = self.next_elem_tag;
        let transf = Linear3D::new(vecxz)?;
        let el = ElasticBeamColumn3D::new(tag, i, j, a, e, g, jt, iy, iz, transf)?
            .with_mass(rho, consistent)?;
        // 提前校验：节点存在 + 非零长度 + vecxz 不平行于杆轴
        let ci = self.domain.node(i)?.coords.clone();
        let cj = self.domain.node(j)?.coords.clone();
        let (dx, dy, dz) = (cj[0] - ci[0], cj[1] - ci[1], cj[2] - ci[2]);
        let l = (dx * dx + dy * dy + dz * dz).sqrt();
        if l <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D {tag}: zero length (nodes {i} and {j} at the same point)"
            )));
        }
        let ex = [dx / l, dy / l, dz / l];
        let vx = vecxz[0] * ex[0] + vecxz[1] * ex[1] + vecxz[2] * ex[2];
        let zt = [
            vecxz[0] - vx * ex[0],
            vecxz[1] - vx * ex[1],
            vecxz[2] - vx * ex[2],
        ];
        let zn = (zt[0] * zt[0] + zt[1] * zt[1] + zt[2] * zt[2]).sqrt();
        let vn = (vecxz[0] * vecxz[0] + vecxz[1] * vecxz[1] + vecxz[2] * vecxz[2]).sqrt();
        if zn <= 1e-10 * vn {
            return Err(FeaError::bad_args(format!(
                "ElasticBeamColumn3D {tag}: vecxz is parallel to the member axis"
            )));
        }
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `DispBeamColumn2D` 纤维梁柱单元（M2-04；位移法，`ndm = 2, ndf = 3`；自动分配 tag）。
    ///
    /// `section` 为截面原型（按积分点数克隆，每点独立状态）；`rule` 见 `IntegrationRule`。
    pub fn add_disp_beam2d(
        &mut self,
        i: Tag,
        j: Tag,
        section: Box<dyn Section2D>,
        rule: IntegrationRule,
    ) -> Result<Tag, FeaError> {
        self.add_disp_beam2d_with(i, j, section, rule, false)
    }

    /// 添加 `DispBeamColumn2D`；`pdelta = true` → `PDelta2D` 几何变换（M2-05b）。
    pub fn add_disp_beam2d_with(
        &mut self,
        i: Tag,
        j: Tag,
        section: Box<dyn Section2D>,
        rule: IntegrationRule,
        pdelta: bool,
    ) -> Result<Tag, FeaError> {
        self.add_disp_beam2d_with_mass(i, j, section, rule, pdelta, 0.0, false)
    }

    /// 带质量的 `DispBeamColumn2D`（M3-07）：`rho` = 质量密度（`m = rho·area·L`，
    /// `area = Σ 纤维 A`），`consistent` = 一致质量（`false` = 集中）。
    #[allow(clippy::too_many_arguments)]
    pub fn add_disp_beam2d_with_mass(
        &mut self,
        i: Tag,
        j: Tag,
        section: Box<dyn Section2D>,
        rule: IntegrationRule,
        pdelta: bool,
        rho: f64,
        consistent: bool,
    ) -> Result<Tag, FeaError> {
        if self.domain.ndm != 2 || self.domain.ndf != 3 {
            return Err(FeaError::bad_args(format!(
                "DispBeamColumn2D requires ndm=2, ndf=3 (model has ndm={}, ndf={})",
                self.domain.ndm, self.domain.ndf
            )));
        }
        let tag = self.next_elem_tag;
        let el = DispBeamColumn2D::new(tag, i, j, section, rule)?
            .with_pdelta(pdelta)
            .with_mass(rho, consistent)?;
        let ci = self.domain.node(i)?.coords.clone();
        let cj = self.domain.node(j)?.coords.clone();
        let (dx, dy) = (cj[0] - ci[0], cj[1] - ci[1]);
        if dx * dx + dy * dy <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "DispBeamColumn2D {tag}: zero length (nodes {i} and {j} at the same point)"
            )));
        }
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `ForceBeamColumn2D` 力法纤维梁柱单元（M2-05b；`ndm = 2, ndf = 3`；自动分配 tag）。
    ///
    /// `section` 为截面原型（按积分点数克隆，每点独立状态）；`rule` 见 `IntegrationRule`；
    /// `pdelta = true` → `PDelta2D` 几何变换。
    pub fn add_force_beam2d(
        &mut self,
        i: Tag,
        j: Tag,
        section: Box<dyn Section2D>,
        rule: IntegrationRule,
        pdelta: bool,
    ) -> Result<Tag, FeaError> {
        self.add_force_beam2d_with_mass(i, j, section, rule, pdelta, 0.0, false)
    }

    /// 带质量的 `ForceBeamColumn2D`（M3-07）：`rho` = 质量密度（`m = rho·area·L`，
    /// `area = Σ 纤维 A`），`consistent` = 一致质量（`false` = 集中）。
    #[allow(clippy::too_many_arguments)]
    pub fn add_force_beam2d_with_mass(
        &mut self,
        i: Tag,
        j: Tag,
        section: Box<dyn Section2D>,
        rule: IntegrationRule,
        pdelta: bool,
        rho: f64,
        consistent: bool,
    ) -> Result<Tag, FeaError> {
        if self.domain.ndm != 2 || self.domain.ndf != 3 {
            return Err(FeaError::bad_args(format!(
                "ForceBeamColumn2D requires ndm=2, ndf=3 (model has ndm={}, ndf={})",
                self.domain.ndm, self.domain.ndf
            )));
        }
        let tag = self.next_elem_tag;
        let el = ForceBeamColumn2D::new(tag, i, j, section, rule)?
            .with_pdelta(pdelta)
            .with_mass(rho, consistent)?;
        let ci = self.domain.node(i)?.coords.clone();
        let cj = self.domain.node(j)?.coords.clone();
        let (dx, dy) = (cj[0] - ci[0], cj[1] - ci[1]);
        if dx * dx + dy * dy <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ForceBeamColumn2D {tag}: zero length (nodes {i} and {j} at the same point)"
            )));
        }
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `ZeroLengthSection` 单元（2D：要求 `ndm=2, ndf=3`；自动分配 tag）。
    pub fn add_zero_length_section(
        &mut self,
        i: Tag,
        j: Tag,
        section: Box<dyn Section2D>,
    ) -> Result<Tag, FeaError> {
        if self.domain.ndm != 2 || self.domain.ndf != 3 {
            return Err(FeaError::bad_args(format!(
                "ZeroLengthSection requires ndm=2, ndf=3 (model has ndm={}, ndf={})",
                self.domain.ndm, self.domain.ndf
            )));
        }
        let tag = self.next_elem_tag;
        let el = ZeroLengthSection::new(tag, i, j, section)?;
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `TwoNodeLink` 两节点连接单元（M7-11；自动分配 tag）。
    ///
    /// `materials` 每项 `Some` 或 `None`（该方向不耦合）；`orientation` 局部 x 向量（`[ux, uy]` 或
    /// `[ux, uy, uz]`；缺省取节点 `j − i` 方向，长度 0 时 `[1, 0]` / `[1, 0, 0]`）；
    /// `vecxz` 仅 3D（默认 `[0, 0, 1]`；与解析出的局部 x 平行 → `badArgs`，含缺省方向沿 z 的
    /// 3D 模型）。节点不存在 → `notFound`。校验失败不改状态。
    pub fn add_two_node_link(
        &mut self,
        i: Tag,
        j: Tag,
        materials: Vec<Option<Box<dyn UniaxialMaterial>>>,
        orientation: Option<&[f64]>,
        vecxz: Option<[f64; 3]>,
    ) -> Result<Tag, FeaError> {
        let (ndm, ndf) = (self.domain.ndm, self.domain.ndf);
        let orient = match orientation {
            None => None,
            Some(v) => {
                if v.len() != ndm {
                    return Err(FeaError::bad_args(format!(
                        "TwoNodeLink: orientation must have {ndm} components, got {}",
                        v.len()
                    )));
                }
                let mut o = [0.0f64; 3];
                for (k, &x) in v.iter().enumerate() {
                    o[k] = x;
                }
                Some(o)
            }
        };
        let tag = self.next_elem_tag;
        let el = TwoNodeLink::new(tag, i, j, ndm, ndf, materials, orient, vecxz)?;
        // 节点存在性（创建 API 保持 notFound）与解析局部轴校验（3D 缺省方向 + 有效 vecxz 平行 → badArgs）
        {
            let pi = self.domain.nodes.get(&i).ok_or(FeaError::NotFound {
                kind: "node",
                tag: i,
            })?;
            let pj = self.domain.nodes.get(&j).ok_or(FeaError::NotFound {
                kind: "node",
                tag: j,
            })?;
            el.validate_axes(&pi.coords, &pj.coords)?;
        }
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `FourNodeQuad` 4 节点平面连续体单元（M4-01；要求 `ndm = 2, ndf ≥ 2`；自动分配 tag）。
    ///
    /// `thickness > 0`；`form = PlaneStress | PlaneStrain`（`ThreeD` → `badArgs`）；`material` 为母本
    /// （如 `ElasticIsotropic`），单元按 `clone_for_form(form)` 克隆并按 4 个 Gauss 点各持一份独立状态。
    /// 节点须存在且按逆时针（CCW）编号（`detJ > 0` 于全部 Gauss 点），否则 `badArgs`。
    pub fn add_four_node_quad(
        &mut self,
        nodes: [Tag; 4],
        thickness: f64,
        form: StressForm,
        material: Box<dyn NDMaterial>,
    ) -> Result<Tag, FeaError> {
        let (ndm, ndf) = (self.domain.ndm, self.domain.ndf);
        if ndm != 2 || !(2..=6).contains(&ndf) {
            return Err(FeaError::bad_args(format!(
                "FourNodeQuad requires ndm=2 and ndf in 2..=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        let tag = self.next_elem_tag;
        let mut coords = [[0.0f64; 2]; 4];
        for (i, &nt) in nodes.iter().enumerate() {
            let n = self.domain.node(nt)?;
            coords[i] = [n.coords[0], n.coords[1]];
        }
        check_quad_geometry(tag, &coords)?;
        let el = FourNodeQuad::new(tag, nodes, thickness, form, material, ndm, ndf)?;
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `Tri31` 3 节点常应变三角形连续体单元（M4-01；要求 `ndm = 2, ndf ≥ 2`；自动分配 tag）。
    ///
    /// `thickness > 0`；`form = PlaneStress | PlaneStrain`；`material` 为母本；节点须按逆时针 CCW
    /// 编号（有向面积 `> 0`），否则 `badArgs`；单积分点一份独立材料状态。
    pub fn add_tri31(
        &mut self,
        nodes: [Tag; 3],
        thickness: f64,
        form: StressForm,
        material: Box<dyn NDMaterial>,
    ) -> Result<Tag, FeaError> {
        let (ndm, ndf) = (self.domain.ndm, self.domain.ndf);
        if ndm != 2 || !(2..=6).contains(&ndf) {
            return Err(FeaError::bad_args(format!(
                "Tri31 requires ndm=2 and ndf in 2..=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        let tag = self.next_elem_tag;
        let mut coords = [[0.0f64; 2]; 3];
        for (i, &nt) in nodes.iter().enumerate() {
            let n = self.domain.node(nt)?;
            coords[i] = [n.coords[0], n.coords[1]];
        }
        check_tri_geometry(tag, &coords)?;
        let el = Tri31::new(tag, nodes, thickness, form, material, ndm, ndf)?;
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `SSPquad` 4 节点单点稳定化平面连续体单元（M4-02；要求 `ndm = 2, ndf ≥ 2`；自动分配 tag）。
    ///
    /// `thickness > 0`；`form = PlaneStress | PlaneStrain`（`ThreeD` → `badArgs`）；`material` 为母本
    /// （如 `ElasticIsotropic`），单积分点一份独立状态。节点须存在且按逆时针（CCW）编号
    ///（`detJ > 0` 于全部 4 个 Gauss 点与 4 个角点），否则 `badArgs`。稳定化格式与 OpenSees 3.8
    /// `SSPquad` 一致（见 `docs/specs/M4-02-3d-solid-ssp.md`）。
    pub fn add_ssp_quad(
        &mut self,
        nodes: [Tag; 4],
        thickness: f64,
        form: StressForm,
        material: Box<dyn NDMaterial>,
    ) -> Result<Tag, FeaError> {
        let (ndm, ndf) = (self.domain.ndm, self.domain.ndf);
        if ndm != 2 || !(2..=6).contains(&ndf) {
            return Err(FeaError::bad_args(format!(
                "SSPquad requires ndm=2 and ndf in 2..=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        let tag = self.next_elem_tag;
        let mut coords = [[0.0f64; 2]; 4];
        for (i, &nt) in nodes.iter().enumerate() {
            let n = self.domain.node(nt)?;
            if n.coords.len() < 2 {
                return Err(FeaError::bad_args(format!(
                    "SSPquad requires 2D nodes (node {nt} has {} coords)",
                    n.coords.len()
                )));
            }
            coords[i] = [n.coords[0], n.coords[1]];
        }
        check_quad_geometry(tag, &coords)?;
        let el = SspQuad::new(tag, nodes, thickness, form, material, ndm, ndf)?;
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `Brick` 8 节点全积分六面体单元（M4-02；要求 `ndm = 3, ndf ∈ 3..=6`；自动分配 tag）。
    ///
    /// 节点顺序：底面 1-2-3-4 从 +z 俯视为逆时针，顶面 5-6-7-8 位于正上方（标准 hex8）；
    /// 几何须 27 点规则格 + 8 个 Gauss 点 `detJ > 0`（否则 `badArgs`）；材料按 `ThreeD` 形式
    /// 克隆为 8 个 GP 各一份独立状态。
    pub fn add_brick(
        &mut self,
        nodes: [Tag; 8],
        material: Box<dyn NDMaterial>,
    ) -> Result<Tag, FeaError> {
        let (ndm, ndf) = (self.domain.ndm, self.domain.ndf);
        if ndm != 3 || !(3..=6).contains(&ndf) {
            return Err(FeaError::bad_args(format!(
                "Brick requires ndm=3 and ndf in 3..=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        let tag = self.next_elem_tag;
        let mut coords = [[0.0f64; 3]; 8];
        for (i, &nt) in nodes.iter().enumerate() {
            let n = self.domain.node(nt)?;
            if n.coords.len() < 3 {
                return Err(FeaError::bad_args(format!(
                    "Brick requires 3D nodes (node {nt} has {} coords)",
                    n.coords.len()
                )));
            }
            coords[i] = [n.coords[0], n.coords[1], n.coords[2]];
        }
        check_brick_geometry(tag, &coords)?;
        let el = Brick::new(tag, nodes, material, ndm, ndf)?;
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `SSPbrick` 8 节点单点稳定化六面体单元（M4-02；要求 `ndm = 3, ndf ∈ 3..=6`；自动分配 tag）。
    ///
    /// 节点顺序与 `Brick` 相同；几何校验同 `Brick`；材料按 `ThreeD` 形式克隆（单积分点一份状态）；
    /// 稳定化格式与 OpenSees 3.8 `SSPbrick` 一致（见 `docs/specs/M4-02-3d-solid-ssp.md`）。
    pub fn add_ssp_brick(
        &mut self,
        nodes: [Tag; 8],
        material: Box<dyn NDMaterial>,
    ) -> Result<Tag, FeaError> {
        let (ndm, ndf) = (self.domain.ndm, self.domain.ndf);
        if ndm != 3 || !(3..=6).contains(&ndf) {
            return Err(FeaError::bad_args(format!(
                "SSPbrick requires ndm=3 and ndf in 3..=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        let tag = self.next_elem_tag;
        let mut coords = [[0.0f64; 3]; 8];
        for (i, &nt) in nodes.iter().enumerate() {
            let n = self.domain.node(nt)?;
            if n.coords.len() < 3 {
                return Err(FeaError::bad_args(format!(
                    "SSPbrick requires 3D nodes (node {nt} has {} coords)",
                    n.coords.len()
                )));
            }
            coords[i] = [n.coords[0], n.coords[1], n.coords[2]];
        }
        check_ssp_brick_geometry(tag, &coords)?;
        let el = SspBrick::new(tag, nodes, material, ndm, ndf)?;
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 添加 `ShellMITC4` 4 节点平壳单元（M4-03；要求 `ndm = 3, ndf = 6`；自动分配 tag）。
    ///
    /// 节点顺序：局部 `+z`（由 `ez = normalize(d13 × d24)` 定义）俯视逆时针 1-2-3-4；
    /// 顺时针凸四边形等价翻面接受（法向自动定向，与 OpenSees 一致）；仅凹/自交/退化 → `badArgs`。
    /// 4 节点投影几何须 4 角点与 4 高斯点 `detJ > 0`。
    /// `section` = `ElasticMembranePlateSection { E, nu, h }`。
    pub fn add_shell_mitc4(
        &mut self,
        nodes: [Tag; 4],
        section: ElasticMembranePlateSection,
    ) -> Result<Tag, FeaError> {
        let (ndm, ndf) = (self.domain.ndm, self.domain.ndf);
        if ndm != 3 || ndf != 6 {
            return Err(FeaError::bad_args(format!(
                "ShellMITC4 requires ndm=3, ndf=6 (model has ndm={ndm}, ndf={ndf})"
            )));
        }
        let tag = self.next_elem_tag;
        let mut coords = [[0.0f64; 3]; 4];
        for (i, &nt) in nodes.iter().enumerate() {
            let n = self.domain.node(nt)?;
            if n.coords.len() < 3 {
                return Err(FeaError::bad_args(format!(
                    "ShellMITC4 requires 3D nodes (node {nt} has {} coords)",
                    n.coords.len()
                )));
            }
            coords[i] = [n.coords[0], n.coords[1], n.coords[2]];
        }
        check_shell_geometry(tag, &coords)?;
        let el = ShellMitc4::new(tag, nodes, section, ndm, ndf)?;
        self.domain.add_element(Box::new(el))?;
        self.next_elem_tag += 1;
        Ok(tag)
    }

    /// 刚性隔板约束（M4-03，静力）：`direction` = 1|2|3（平面法向轴：1=x / yz 平面、
    /// 2=y / xz 平面、3=z / xy 平面）；`master` 为主节点；`nodes` 为同平面从节点列表。
    /// 校验见 [`Domain::add_diaphragm`]；要求模型 `ndm = 3, ndf = 6`（否则 `badArgs`）。
    pub fn rigid_diaphragm(
        &mut self,
        direction: usize,
        master: Tag,
        nodes: &[Tag],
    ) -> Result<(), FeaError> {
        self.reject_constraint_with_imposed_motion("rigidDiaphragm")?;
        if !(1..=3).contains(&direction) {
            return Err(FeaError::bad_args(format!(
                "rigidDiaphragm: direction must be 1..=3 (x/y/z normal axis), got {direction}"
            )));
        }
        self.domain.add_diaphragm(direction - 1, master, nodes)
    }

    /// 等自由度约束（M7-09，静力）：从节点 `slave` 的 `dofs`（**0-based** 内部 dof 索引）
    /// 与主节点 `master` 的同号 dof 相等（`u_slave[d] = u_master[d]`）。等价于
    /// `equal_dof_with(..., ConstraintMethod::Transformation)`。
    pub fn equal_dof(&mut self, master: Tag, slave: Tag, dofs: &[usize]) -> Result<(), FeaError> {
        self.equal_dof_with(master, slave, dofs, ConstraintMethod::Transformation)
    }

    /// 等自由度约束 + 方法选择（M7-15）：`method` = `Transformation`（主从变换）或
    /// `Penalty { alpha }`（罚函数法）。校验见 [`Domain::add_equal_dof_with`]（全部 `badArgs`、
    /// 失败不改状态）：节点存在、`master != slave`、`dofs` 非空 / 每项 `< ndf` / 不重复、同一从 dof
    /// 未被既有约束占用、`alpha` 有限且 `> 0`、不可与不同 method / 隔板混用。
    /// 变换法支持范围同 M7-09；罚函数支持静力全部路径（`LoadControl` 全算法 / `DisplacementControl` /
    /// `ArcLength` / `MinUnbalDispNorm`），时程 / `eigen` / `modalDamping` / `responseSpectrum` → `unimplemented`。
    pub fn equal_dof_with(
        &mut self,
        master: Tag,
        slave: Tag,
        dofs: &[usize],
        method: ConstraintMethod,
    ) -> Result<(), FeaError> {
        self.reject_constraint_with_imposed_motion("equalDOF")?;
        self.domain.add_equal_dof_with(master, slave, dofs, method)
    }

    /// 刚性连接约束（M7-09，静力）：`kind` = `RigidLinkKind::Bar`（从节点平动 = 主节点，转动自由）
    /// 或 `RigidLinkKind::Beam`（从节点全部 dof 按主节点刚体运动学：2D `ndm=2, ndf=3` /
    /// 3D `ndm=3, ndf=6`）。校验见 [`Domain::add_rigid_link`]（全部 `badArgs`、失败不改状态）。
    /// 支持范围与 `equal_dof` 相同。
    pub fn rigid_link(
        &mut self,
        kind: RigidLinkKind,
        master: Tag,
        slave: Tag,
    ) -> Result<(), FeaError> {
        self.rigid_link_with(kind, master, slave, ConstraintMethod::Transformation)
    }

    /// 刚性连接约束 + 方法选择（M7-15）：`method` = `Transformation` 或 `Penalty { alpha }`。
    /// 校验 / 支持范围同 [`Session::equal_dof_with`]。
    pub fn rigid_link_with(
        &mut self,
        kind: RigidLinkKind,
        master: Tag,
        slave: Tag,
        method: ConstraintMethod,
    ) -> Result<(), FeaError> {
        self.reject_constraint_with_imposed_motion("rigidLink")?;
        self.domain.add_rigid_link_with(kind, master, slave, method)
    }

    /// 已创建的 `equalDOF` 约束条数（M7-09；测试/查询用）。
    pub fn equal_dof_count(&self) -> usize {
        self.domain.equal_dofs.len()
    }

    /// 已创建的 `rigidLink` 约束条数（M7-09；测试/查询用）。
    pub fn rigid_link_count(&self) -> usize {
        self.domain.rigid_links.len()
    }

    /// 已创建的 `imposedMotion` 条数（M7-10；测试/查询用）。
    pub fn imposed_motion_count(&self) -> usize {
        self.imposed_motions.len()
    }

    /// 约束 ↔ imposedMotion 互斥（M7-10）：模型有 imposedMotion 时创建约束 → `unimplemented`
    /// （消息含 imposedMotion；不改变状态）。
    fn reject_constraint_with_imposed_motion(&self, what: &str) -> Result<(), FeaError> {
        if !self.imposed_motions.is_empty() {
            return Err(FeaError::Unimplemented(format!(
                "{what} with imposedMotion is not supported (imposedMotion requires a model without rigidDiaphragm/equalDOF/rigidLink constraints; remove imposedMotion first)"
            )));
        }
        Ok(())
    }

    /// 非 LoadControl 路径 / 特征值 / 模态阻尼 / 反应谱拒绝 imposedMotion（M7-10）：
    /// 模型有 imposedMotion → `unimplemented`（消息含 `imposedMotion`；`run(0)` 也校验）。
    fn reject_imposed_motion_path(&self, what: &str) -> Result<(), FeaError> {
        if !self.imposed_motions.is_empty() {
            return Err(FeaError::Unimplemented(format!(
                "{what} with imposedMotion is not supported (imposedMotion supports static LoadControl only; use LoadControl or remove imposedMotion)"
            )));
        }
        Ok(())
    }

    /// 创建期校验（M7-10；全部 `badArgs`/`unimplemented`，失败不改状态）：
    /// 节点存在、`dof < ndf`、同一 `(node, dof)` 不重复、该 dof 未被 `rigidDiaphragm`/`equalDOF`/
    /// `rigidLink` 约束（`badArgs` 含冲突原因）；模型存在主从约束 → `unimplemented`。
    fn validate_imposed_motion(&self, node: Tag, dof: usize) -> Result<(), FeaError> {
        if !self.domain.nodes.contains_key(&node) {
            return Err(FeaError::bad_args(format!(
                "imposedMotion: node {node} does not exist"
            )));
        }
        if dof >= self.domain.ndf {
            return Err(FeaError::bad_args(format!(
                "imposedMotion: dof {dof} (0-based) out of range for ndf={}",
                self.domain.ndf
            )));
        }
        if self
            .imposed_motions
            .iter()
            .any(|m| m.node == node && m.dof == dof)
        {
            return Err(FeaError::bad_args(format!(
                "imposedMotion: node {node} dof {dof} (0-based) already has an imposedMotion"
            )));
        }
        if self.domain.constrained_slave_dofs(node).contains(&dof) {
            return Err(FeaError::bad_args(format!(
                "imposedMotion: node {node} dof {dof} (0-based) is already constrained by rigidDiaphragm/equalDOF/rigidLink"
            )));
        }
        if self.domain.has_constraints() {
            return Err(FeaError::Unimplemented(
                "imposedMotion with rigidDiaphragm/equalDOF/rigidLink/penalty constraints is not supported (remove the master-slave constraints or the imposedMotion)"
                    .to_string(),
            ));
        }
        Ok(())
    }

    /// 规定节点位移时程（M7-10）：`node` 的 `dof`（**0-based**；JS 为 1-based）在静力 `LoadControl`
    /// 每步末 `t_new` 取 `series.factor_at(t_new)`（等效支座沉降 / 规定位移；固定与未固定 dof 均可）。
    ///
    /// - 创建校验（失败不改状态）：节点存在；`dof < ndf`；同一 `(node, dof)` 不重复；该 dof 未被
    ///   `rigidDiaphragm`/`equalDOF`/`rigidLink` 约束；模型存在主从约束 → `unimplemented`；
    ///   `series.factor_at(self.time)` 非有限 → `nonFinite`。
    /// - **t=0 初始状态**：创建成功时把该 dof 的 `disp` 与 `disp_commit` 置为 `series.factor_at(self.time)`
    ///   （新模型 `t = 0`：`PathSeries` 首值 / `ConstantSeries` 常数即生效，`LinearSeries` 为 0）；
    ///   不触发平衡求解、不更新单元状态。
    /// - 每步：写入 `series.factor_at(t_new)` 并作为约束 dof 求解其余自由 dof（`Linear` / `NewtonRaphson` /
    ///   `ModifiedNewton` / 四新算法）；收敛后 `disp == disp_commit == series(t_new)`；反力 `f_int − P` 含贡献。
    /// - 不支持：`DisplacementControl` / `ArcLength` / `MinUnbalDispNorm` / 全部时程积分器 / `eigen` /
    ///   `modalDamping` / `responseSpectrum` → `unimplemented`（`run(0)` 也校验）。
    /// - M6.5 快照 JSON `imposedMotions: [{node, dof, series}]`（`dof` 0-based）；二进制 `ImposedMotion` 记录。
    pub fn imposed_motion(
        &mut self,
        node: Tag,
        dof: usize,
        series: Box<dyn TimeSeries>,
    ) -> Result<(), FeaError> {
        self.validate_imposed_motion(node, dof)?;
        let v0 = series.factor_at(self.time);
        if !v0.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "imposedMotion: node {node} dof {dof} value at t = {} is {v0}",
                self.time
            )));
        }
        self.imposed_motions
            .push(ImposedMotion { node, dof, series });
        let n = self.domain.node_mut(node)?;
        n.disp[dof] = v0;
        n.disp_commit[dof] = v0;
        Ok(())
    }

    /// 快照恢复用（M7-10）：同 [`Session::imposed_motion`] 的创建校验，但**不改写**已恢复的节点位移
    /// （快照逐字节往返：节点 `disp`/`dispCommit` 原样保留）。
    pub(crate) fn restore_imposed_motion(
        &mut self,
        node: Tag,
        dof: usize,
        series: Box<dyn TimeSeries>,
    ) -> Result<(), FeaError> {
        self.validate_imposed_motion(node, dof)?;
        self.imposed_motions
            .push(ImposedMotion { node, dof, series });
        Ok(())
    }

    /// 新建一个 Plain 荷载模式（默认时间序列 `Linear{factor:1}`），返回其下标。
    pub fn plain_pattern(&mut self) -> usize {
        self.plain_pattern_with(Box::new(Linear::default()))
    }

    /// 新建一个 Plain 荷载模式，指定时间序列（`Linear` / `Constant`）。
    pub fn plain_pattern_with(&mut self, series: Box<dyn TimeSeries>) -> usize {
        self.patterns.push(PlainPattern {
            load_factor: 1.0,
            series,
            loads: Vec::new(),
            frozen: None,
        });
        self.patterns.len() - 1
    }

    /// 添加 `UniformExcitation`（M3-03）：`dir` = 0-based 平动 dof（`0..ndm`）；可多次添加。
    pub fn add_uniform_excitation(
        &mut self,
        dir: usize,
        series: Box<dyn TimeSeries>,
    ) -> Result<(), FeaError> {
        let ndm = self.domain.ndm;
        let ndf = self.domain.ndf;
        if dir >= ndm || dir >= ndf {
            return Err(FeaError::bad_args(format!(
                "uniformExcitation: direction index {dir} out of range (0..{ndm}, and < ndf {ndf})"
            )));
        }
        self.uniform_excitations.push(UniformExcitation {
            dir,
            series,
            frozen: None,
        });
        Ok(())
    }

    /// `loadConst`（M3-03）：冻结**调用时已存在**的 Plain / UniformExcitation 模式（已经冻结的保持原冻结时刻，
    /// 否则取当前 `time`；之后新增的模式不冻结，与 OpenSees 一致）；若给 `time` 则同时把 `time` 设为它
    /// （否则 `time` 不变）。冻结后该模式荷载不随 `t` 变（`dP/dt = 0`）。
    pub fn load_const(&mut self, time: Option<f64>) -> Result<(), FeaError> {
        if let Some(t) = time {
            if !t.is_finite() {
                return Err(FeaError::NonFinite(format!("loadConst: time = {t}")));
            }
        }
        let t_now = self.time;
        for pat in &mut self.patterns {
            if pat.frozen.is_none() {
                pat.frozen = Some(t_now);
            }
        }
        for ue in &mut self.uniform_excitations {
            if ue.frozen.is_none() {
                ue.frozen = Some(t_now);
            }
        }
        if let Some(t) = time {
            self.time = t;
        }
        Ok(())
    }

    /// `setTime(t)`（M3-03）：直接设当前时间（有限；否则 `nonFinite`）；不改变已冻结的荷载。
    pub fn set_time(&mut self, t: f64) -> Result<(), FeaError> {
        if !t.is_finite() {
            return Err(FeaError::NonFinite(format!("setTime: t = {t}")));
        }
        self.time = t;
        Ok(())
    }

    /// UniformExcitation 的预乘向量 `w = M·r_dir`（`M` = 节点 + 单元质量；`r_dir` 该方向平动 dof = 1）。
    fn uniform_terms(&mut self) -> Result<Vec<UniformTerm>, FeaError> {
        if self.uniform_excitations.is_empty() {
            return Ok(Vec::new());
        }
        let ndf = self.domain.ndf;
        let order = self.domain.node_order();
        let ndof = order.len() * ndf;
        let m_trip = assemble_mass_matrix(&mut self.domain)?;
        let mut out = Vec::with_capacity(self.uniform_excitations.len());
        for ue in &self.uniform_excitations {
            let mut r = vec![0.0f64; ndof];
            for (g, rv) in r.iter_mut().enumerate() {
                if g % ndf == ue.dir {
                    *rv = 1.0;
                }
            }
            let mut w = vec![0.0f64; ndof];
            for &(i, j, v) in &m_trip {
                w[i] += v * r[j];
            }
            out.push((ue.series.clone_box(), w, ue.frozen));
        }
        Ok(out)
    }

    /// 在某个 Plain 模式上加节点荷载。`values` 长度必须 = ndf。
    pub fn nodal_load(
        &mut self,
        pattern: usize,
        node: Tag,
        values: Vec<f64>,
    ) -> Result<(), FeaError> {
        let ndf = self.domain.ndf;
        if values.len() != ndf {
            return Err(FeaError::bad_args(format!(
                "nodal_load: expected {ndf} values, got {}",
                values.len()
            )));
        }
        if values.iter().any(|v| !v.is_finite()) {
            return Err(FeaError::NonFinite("nodal load".to_string()));
        }
        self.domain.node(node)?; // 节点必须存在
        self.patterns
            .get_mut(pattern)
            .ok_or_else(|| FeaError::bad_args(format!("unknown pattern {pattern}")))?
            .loads
            .push(NodalLoad { node, values });
        Ok(())
    }

    /// 在某个 Plain 模式上加单元荷载（M4-01 `eleLoad`）：`EleLoad::BodyForce` / `SurfaceLoad`。
    ///
    /// 等价节点荷载由单元换算（`∫Nᵀ f dV` / `∫Nᵀ t dS`，2D 已乘厚度）并立即追加为该模式下的节点荷载
    /// 条目（每个单元节点一条 `NodalLoad`），因此与 `nodal_load` 完全同路：`load_factor · series.factor_at(t)`、
    /// `loadConst` 冻结、`loadAndRate` / `load_p_into` / 位移控制全部一致生效。
    /// 模式不存在 → `badArgs`；单元不存在 → `notFound`；值长度 ≠ ndm / 边号越界 → `badArgs`；
    /// 非有限值 → `nonFinite`；不支持 `eleLoad` 的单元 → `unimplemented`。
    pub fn ele_load(
        &mut self,
        pattern: usize,
        element: Tag,
        load: EleLoad,
    ) -> Result<(), FeaError> {
        if pattern >= self.patterns.len() {
            return Err(FeaError::bad_args(format!("unknown pattern {pattern}")));
        }
        let entries: Vec<(Tag, Vec<f64>)> = {
            let Domain {
                nodes,
                elements,
                ndm,
                ndf,
                ..
            } = &mut self.domain;
            let (ndm_v, ndf_v) = (*ndm, *ndf);
            let el = elements.get(&element).ok_or(FeaError::NotFound {
                kind: "element",
                tag: element,
            })?;
            let ctx = ElemCtx {
                nodes,
                ndm: ndm_v,
                ndf: ndf_v,
            };
            let f = match &load {
                EleLoad::BodyForce { values } => el.body_force_load(&ctx, values)?,
                EleLoad::SurfaceLoad { edge, values } => el.surface_load(&ctx, *edge, values)?,
            };
            let tags = el.node_tags();
            if f.len() != tags.len() * ndf_v {
                return Err(FeaError::Other(format!(
                    "eleLoad: element {element} ({}) returned {} equivalent nodal forces, expected {}",
                    el.type_name(),
                    f.len(),
                    tags.len() * ndf_v
                )));
            }
            let mut entries = Vec::with_capacity(tags.len());
            for (i, &tag) in tags.iter().enumerate() {
                let mut values = vec![0.0f64; ndf_v];
                for (d, v) in values.iter_mut().enumerate() {
                    *v = f[i * ndf_v + d];
                }
                entries.push((tag, values));
            }
            entries
        };
        let pat = &mut self.patterns[pattern];
        for (node, values) in entries {
            pat.loads.push(NodalLoad { node, values });
        }
        Ok(())
    }

    /// 一步 LoadControl（线性算法）：`t += stepSize` → 施加 `P(t)` → 求解 → 提交。
    ///
    /// （OpenSees 实测语义：静力 `LoadControl` 每步伪时间 `t += stepSize`（默认 1）；
    /// 荷载 = `pattern_factor · series.factor_at(t) · p`，没有额外的 λ 乘子。）
    pub fn run_static_step(
        &mut self,
        solver: SolverKind,
        step_size: f64,
    ) -> Result<RunStats, FeaError> {
        self.run_static_with(solver, 1, step_size, Algorithm::Linear)
    }

    /// 连续 `steps` 步（`a.run(n)`），步长 `step_size`（LoadControl），线性算法。
    pub fn run_static(
        &mut self,
        solver: SolverKind,
        steps: usize,
        step_size: f64,
    ) -> Result<RunStats, FeaError> {
        self.run_static_with(solver, steps, step_size, Algorithm::Linear)
    }

    /// 连续 `steps` 步（`a.run(n)`），步长 `step_size`，算法 `algorithm`
    /// （`Linear` / `NewtonRaphson { tol, max_iter }` / `ModifiedNewton { tol, max_iter }`）。
    ///
    /// 每步：`t += step_size` → 施加 `P(t)` → 求解（线性一次 / Newton 迭代到 `‖Δu‖₂ < tol`）→ 提交。
    /// 求解失败（奇异 / 不收敛）→ domain 回滚 + `time` 退回 + 返回错误。
    pub fn run_static_with(
        &mut self,
        solver: SolverKind,
        steps: usize,
        step_size: f64,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let mut total = RunStats::default();
        self.run_static_with_into(solver, steps, step_size, algorithm, &mut total)?;
        Ok(total)
    }

    /// 同 `run_static_with`，但把每个已完成步累积进 `total`（`a.run` 中途失败时调用方仍能读到
    /// 已成功步的 `iterations` / `norms`）。失败步不计；出错时返回 `Err`、`total.time = self.time`。
    pub fn run_static_with_into(
        &mut self,
        solver: SolverKind,
        steps: usize,
        step_size: f64,
        algorithm: Algorithm,
        total: &mut RunStats,
    ) -> Result<(), FeaError> {
        // M7-10：有主从约束（隔板 / equalDOF / rigidLink）时 imposedMotion 不支持（run(0) 也校验）
        if !self.imposed_motions.is_empty() && self.domain.has_constraints() {
            return Err(FeaError::Unimplemented(
                "LoadControl with imposedMotion and rigidDiaphragm/equalDOF/rigidLink constraints is not supported"
                    .to_string(),
            ));
        }
        // 切换积分器：清除 ArcLength 方向延续 / MinUnbalDispNorm 自适应状态（M7-01）
        self.arc_length_prev_du = None;
        self.min_unbal_state = None;
        if !step_size.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "LoadControl: stepSize = {step_size}"
            )));
        }
        if step_size == 0.0 {
            return Err(FeaError::bad_args("LoadControl: stepSize must be non-zero"));
        }
        // M7-04：新算法的参数校验（steps == 0 也执行；既有 Linear/Newton 行为不变）
        if matches!(
            algorithm,
            Algorithm::NewtonLineSearch { .. }
                | Algorithm::Broyden { .. }
                | Algorithm::BFGS { .. }
                | Algorithm::KrylovNewton { .. }
        ) {
            validate_nonlinear_algorithm(algorithm, "LoadControl")?;
        }
        let has_imposed = !self.imposed_motions.is_empty();
        // M7-10 审查修订：公开 `Session.imposed_motions` 可直接注入（绕过创建校验）→
        // 求解前重新校验节点存在 / dof 范围 / 重复 (node,dof)，畸形条目 `badArgs` 而非 panic/静默覆盖。
        if has_imposed {
            let mut seen: Vec<(Tag, usize)> = Vec::with_capacity(self.imposed_motions.len());
            for im in &self.imposed_motions {
                if !self.domain.nodes.contains_key(&im.node) {
                    return Err(FeaError::bad_args(format!(
                        "imposedMotion: node {} does not exist",
                        im.node
                    )));
                }
                if im.dof >= self.domain.ndf {
                    return Err(FeaError::bad_args(format!(
                        "imposedMotion: dof index {} (0-based) out of range for ndf={}",
                        im.dof, self.domain.ndf
                    )));
                }
                if seen.contains(&(im.node, im.dof)) {
                    return Err(FeaError::bad_args(format!(
                        "imposedMotion: duplicate prescribed dof (node {}, dof {})",
                        im.node, im.dof
                    )));
                }
                seen.push((im.node, im.dof));
            }
        }
        let res = (|| -> Result<(), FeaError> {
            for _ in 0..steps {
                let t_new = self.time + step_size;
                // 先算荷载（如 UniformExcitation 的质量装配可能失败）→ 失败时 time 不前移
                let p = self.load_and_rate(t_new)?.0;
                // M7-10：本步末 t_new 的规定位移（`prescribed[g] = series.factor_at(t_new)`）
                let prescribed: Vec<Option<f64>> = if has_imposed {
                    let ndf = self.domain.ndf;
                    let order = self.domain.node_order();
                    let mut pres = vec![None; order.len() * ndf];
                    for im in &self.imposed_motions {
                        let v = im.series.factor_at(t_new);
                        if !v.is_finite() {
                            return Err(FeaError::NonFinite(format!(
                                "imposedMotion: node {} dof {} value at t = {t_new} is {v}",
                                im.node, im.dof
                            )));
                        }
                        let pos = order.iter().position(|&t| t == im.node).ok_or_else(|| {
                            FeaError::bad_args(format!(
                                "imposedMotion: node {} does not exist",
                                im.node
                            ))
                        })?;
                        if im.dof >= ndf {
                            return Err(FeaError::bad_args(format!(
                                "imposedMotion: dof index {} (0-based) out of range for ndf={ndf}",
                                im.dof
                            )));
                        }
                        pres[pos * ndf + im.dof] = Some(v);
                    }
                    pres
                } else {
                    Vec::new()
                };
                self.time = t_new;
                let step = match algorithm {
                    Algorithm::Linear => {
                        run_static_step_prescribed(&mut self.domain, &p, solver, &prescribed)
                    }
                    alg => {
                        run_newton_step_prescribed(&mut self.domain, &p, solver, alg, &prescribed)
                    }
                };
                match step {
                    Ok(mut s) => {
                        s.time = self.time;
                        total.steps += 1;
                        total.iterations.extend(s.iterations);
                        total.norms.extend(s.norms);
                        self.record_step();
                    }
                    Err(e) => {
                        // 求解失败：domain 已回滚；伪时间也退回上一步
                        self.time -= step_size;
                        return Err(e);
                    }
                }
            }
            Ok(())
        })();
        total.time = self.time;
        res
    }

    /// `(P(t), dP/dt)`：Plain `Σ lf·factor_at(t)·p` + UniformExcitation `−Σ factor_at(t)·(M·r_dir)`；
    /// `loadConst` 冻结后按冻结时刻求值且 `dP/dt = 0`。
    pub fn load_and_rate(&mut self, t: f64) -> Result<(Vec<f64>, Vec<f64>), FeaError> {
        let ndf = self.domain.ndf;
        let order = self.domain.node_order();
        let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &tg)| (tg, i)).collect();
        let terms = self.uniform_terms()?;
        Ok(load_vectors(&self.patterns, &terms, ndf, &order, &pos, t))
    }

    /// 校验记录器规格（`recorder` / `envelopeRecorder` 共用）：
    /// - 节点：节点存在 + `dof < ndf`（越界 → `badArgs`；缺失 → `notFound`）；
    /// - 单元旧 `ElementAxial`（`{ element, field:"axialForce" }`，M3-04/M3-06 兼容路径）：调用
    ///   [`Session::axial_force`] —— 元素缺失 `notFound`；不支持轴力沿用旧错误
    ///   `unimplemented`（消息 `element {tag} ({type}) has no axialForce`，与 `el.axialForce()` 一致）；
    /// - 单元新 `Element { field, component }`（M7-07）：字段由该单元支持 + `component` 在响应长度内
    ///   （否则 `badArgs`，消息含元素 tag/field/component/length）。
    pub(crate) fn validate_recorder_spec(
        &self,
        spec: &RecorderSpec,
        label: &str,
    ) -> Result<(), FeaError> {
        match spec {
            RecorderSpec::Node { node, dof, .. } => {
                let n = self.domain.node(*node)?;
                if *dof >= n.ndf {
                    return Err(FeaError::bad_args(format!(
                        "{label}: node {node} dof {dof} out of range (ndf = {})",
                        n.ndf
                    )));
                }
            }
            RecorderSpec::NodeSet { nodes, dofs, .. } => {
                if nodes.is_empty() {
                    return Err(FeaError::bad_args(format!(
                        "{label}: nodes must not be empty"
                    )));
                }
                if dofs.is_empty() {
                    return Err(FeaError::bad_args(format!(
                        "{label}: dofs must not be empty"
                    )));
                }
                for &node in nodes {
                    let n = self.domain.node(node)?;
                    for &dof in dofs {
                        if dof >= n.ndf {
                            return Err(FeaError::bad_args(format!(
                                "{label}: node {node} dof {dof} out of range (ndf = {})",
                                n.ndf
                            )));
                        }
                    }
                }
            }
            RecorderSpec::ElementAxial { element } => {
                // 兼容保留（M3-04/M3-06）：旧路径保持 `Session::axial_force` 的旧错误码/消息
                // （不支持轴向力的元素 → `unimplemented`），不走新字段的通用 `badArgs`。
                let _ = self.axial_force(*element)?;
            }
            RecorderSpec::Element {
                element,
                field,
                component,
            } => {
                self.validate_element_field(*element, *field, *component, label)?;
            }
        }
        Ok(())
    }

    /// 单元字段校验（M7-07）：元素存在；字段对应 `Element` 响应返回 `Some`；`component` 在响应长度内。
    fn validate_element_field(
        &self,
        element: Tag,
        field: ElementField,
        component: usize,
        label: &str,
    ) -> Result<(), FeaError> {
        let el = self
            .domain
            .elements
            .get(&element)
            .ok_or(FeaError::NotFound {
                kind: "element",
                tag: element,
            })?;
        let Some(vals) = element_field_values(el.as_ref(), field) else {
            return Err(FeaError::bad_args(format!(
                "{label}: element {element} ({}) does not support field {:?}",
                el.type_name(),
                field.as_str()
            )));
        };
        if component >= vals.len() {
            return Err(FeaError::bad_args(format!(
                "{label}: element {element} field {:?} component {component} out of range (length {})",
                field.as_str(),
                vals.len()
            )));
        }
        Ok(())
    }

    /// 读取当前（已提交）状态的一个节点标量响应；缺失 → `NaN`。
    fn node_response_value(&self, node: Tag, dof: usize, response: NodeResponse) -> f64 {
        match self.domain.node(node) {
            Ok(n) => match response {
                NodeResponse::Disp => n.disp[dof],
                NodeResponse::Vel => n.vel[dof],
                NodeResponse::Accel => n.accel[dof],
                NodeResponse::Reaction => n.reaction[dof],
            },
            Err(_) => f64::NAN,
        }
    }

    /// 读取当前（已提交）状态的一个标量样本：节点 disp/vel/accel/reaction 或单元字段分量；
    /// 缺失 / 不支持 / 分量越界（记录时长度变化）→ `NaN`。`NodeSet` 走 [`Self::sample_nodeset`]。
    fn sample_value(&self, spec: &RecorderSpec) -> f64 {
        match spec {
            RecorderSpec::Node {
                node,
                dof,
                response,
            } => self.node_response_value(*node, *dof, *response),
            RecorderSpec::NodeSet { .. } => f64::NAN,
            RecorderSpec::ElementAxial { element } => {
                self.element_sample_value(*element, ElementField::AxialForce, 0)
            }
            RecorderSpec::Element {
                element,
                field,
                component,
            } => self.element_sample_value(*element, *field, *component),
        }
    }

    /// 读取一个 `NodeSet` 向量样本（M7-13）：`nodes` 外层、`dofs` 内层，
    /// 长度 = `nodes.len() * dofs.len()`。
    fn sample_nodeset(&self, nodes: &[Tag], dofs: &[usize], response: NodeResponse) -> Vec<f64> {
        let mut out = Vec::with_capacity(nodes.len() * dofs.len());
        for &node in nodes {
            for &dof in dofs {
                out.push(self.node_response_value(node, dof, response));
            }
        }
        out
    }

    /// 单元字段样本：元素缺失 / 响应 `None` / `component` 越界 → `NaN`（不 panic）。
    fn element_sample_value(&self, element: Tag, field: ElementField, component: usize) -> f64 {
        match self.domain.elements.get(&element) {
            Some(el) => element_field_sample(el.as_ref(), field, component),
            None => f64::NAN,
        }
    }

    /// 添加记录器（M3-04；`every = 1` 每个成功步记录）：节点标量响应（`disp`/`vel`/`accel`/`reaction`）
    /// 或单元字段分量；返回其下标。每个成功步（静态 / 位移控制 / 弧长 / 自适应 / 时程，commit 与
    /// `time` 更新之后）自动记 `(time, value)`。
    pub fn add_recorder(&mut self, spec: RecorderSpec) -> Result<usize, FeaError> {
        self.add_recorder_with_every(spec, 1)
    }

    /// 添加带采样间隔的记录器（M7-12）：每 `every` 个成功步（第 `every`、`2·every`… 个成功步）记一条
    /// 样本；`every` 须为 `1..=MAX_RECORDER_EVERY` 的整数（否则 `badArgs`，失败不改状态）。
    pub fn add_recorder_with_every(
        &mut self,
        spec: RecorderSpec,
        every: usize,
    ) -> Result<usize, FeaError> {
        self.validate_recorder_spec(&spec, "recorder")?;
        validate_recorder_every(every, "recorder")?;
        self.recorders.push(Recorder {
            spec,
            every,
            steps_since_record: 0,
            times: Vec::new(),
            values: Vec::new(),
        });
        Ok(self.recorders.len() - 1)
    }

    /// 添加包络记录器（M3-06；`every = 1`）：规格与校验同 [`Session::add_recorder`]；返回其下标。
    /// 每个成功步更新极值（`max/min/absMax` + 首次达到时刻），不保存逐 step 历史。
    pub fn add_envelope_recorder(&mut self, spec: RecorderSpec) -> Result<usize, FeaError> {
        self.add_envelope_recorder_with_every(spec, 1)
    }

    /// 添加带采样间隔的包络记录器（M7-12）：每 `every` 个成功步纳入一次极值/计数；`every` 校验同
    /// [`Session::add_recorder_with_every`]。
    pub fn add_envelope_recorder_with_every(
        &mut self,
        spec: RecorderSpec,
        every: usize,
    ) -> Result<usize, FeaError> {
        // M7-13：包络不支持多节点/多自由度向量记录器（badArgs；不追加条目）。
        if matches!(spec, RecorderSpec::NodeSet { .. }) {
            return Err(FeaError::bad_args(
                "envelopeRecorder: multi-node vector recorder (nodeSet) is not supported"
                    .to_string(),
            ));
        }
        self.validate_recorder_spec(&spec, "envelopeRecorder")?;
        validate_recorder_every(every, "envelopeRecorder")?;
        self.envelopes.push(Envelope::with_every(spec, every));
        Ok(self.envelopes.len() - 1)
    }

    /// 把当前（已提交）状态记到到期的记录器 / 包络记录器：`t = self.time`。
    ///
    /// M7-12 采样定时器：每条记录器 / 包络各自维护 `steps_since_record`（初始 0）；本函数在每个成功步
    /// 调用一次，所有条目 `+1`，达 `every` 的条目在此刻采样（`times`/`values` 追加或 `Envelope::update`）
    /// 并归零。`every = 1` 时全部条目每步到期（与 M3-04 起行为逐位一致）。失败步不调用本函数，计数不变。
    fn record_step(&mut self) {
        if self.recorders.is_empty() && self.envelopes.is_empty() {
            return;
        }
        let t = self.time;
        let mut rdue: Vec<usize> = Vec::new();
        for (i, r) in self.recorders.iter_mut().enumerate() {
            r.steps_since_record += 1;
            if r.steps_since_record >= r.every {
                r.steps_since_record = 0;
                rdue.push(i);
            }
        }
        for i in rdue {
            if let RecorderSpec::NodeSet {
                nodes,
                dofs,
                response,
            } = &self.recorders[i].spec
            {
                let vals = self.sample_nodeset(nodes, dofs, *response);
                let r = &mut self.recorders[i];
                r.times.push(t);
                r.values.extend_from_slice(&vals);
            } else {
                let v = self.sample_value(&self.recorders[i].spec);
                let r = &mut self.recorders[i];
                r.times.push(t);
                r.values.push(v);
            }
        }
        let mut edue: Vec<usize> = Vec::new();
        for (i, e) in self.envelopes.iter_mut().enumerate() {
            e.steps_since_record += 1;
            if e.steps_since_record >= e.every {
                e.steps_since_record = 0;
                edue.push(i);
            }
        }
        for i in edue {
            let v = self.sample_value(&self.envelopes[i].spec);
            self.envelopes[i].update(t, v);
        }
    }

    /// 全局质量矩阵 COO（完整 dof；`M` = 节点对角质量 + 单元质量；M3-04 导出）。
    pub fn mass_matrix(&mut self) -> Result<SystemMatrix, FeaError> {
        let n = self.domain.num_dof();
        let triplets = assemble_mass_matrix(&mut self.domain)?;
        // 参数本身有限也可能在装配时溢出（如 A·rho·L → inf）→ 与「非有限质量 → nonFinite」一致
        if triplets.iter().any(|(_, _, v)| !v.is_finite()) {
            return Err(FeaError::NonFinite(
                "massMatrix: non-finite entry (mass overflow?)".to_string(),
            ));
        }
        Ok((n, triplets))
    }

    /// 节点对角质量 `masses`（长度 = ndf；每项有限且 `≥ 0`）。
    pub fn set_node_mass(&mut self, tag: Tag, masses: &[f64]) -> Result<(), FeaError> {
        let ndf = self.domain.ndf;
        if masses.len() != ndf {
            return Err(FeaError::bad_args(format!(
                "node {tag}: mass expects {ndf} values, got {}",
                masses.len()
            )));
        }
        for (d, &m) in masses.iter().enumerate() {
            if !m.is_finite() {
                return Err(FeaError::NonFinite(format!("node {tag}: mass[{d}] = {m}")));
            }
            if m < 0.0 {
                return Err(FeaError::bad_args(format!(
                    "node {tag}: mass[{d}] must be >= 0, got {m}"
                )));
            }
        }
        let n = self.domain.node_mut(tag)?;
        n.mass.copy_from_slice(masses);
        Ok(())
    }

    /// 节点速度（最近一次提交，长度 ndf）。
    pub fn node_vel(&self, tag: Tag) -> Result<Vec<f64>, FeaError> {
        Ok(self.domain.node(tag)?.vel.clone())
    }

    /// 节点加速度（最近一次提交，长度 ndf）。
    pub fn node_accel(&self, tag: Tag) -> Result<Vec<f64>, FeaError> {
        Ok(self.domain.node(tag)?.accel.clone())
    }

    /// 设置 Rayleigh 阻尼（2 参数兼容形式：`betaKinit = betaKcomm = 0`）。
    pub fn set_rayleigh(&mut self, alpha_m: f64, beta_k: f64) -> Result<(), FeaError> {
        self.set_rayleigh_full(alpha_m, beta_k, 0.0, 0.0)
    }

    /// 设置 Rayleigh 阻尼 4 项（M3-05）：`C = alphaM·M + betaK·K_t + betaKinit·K_0 + betaKcomm·K_c`。
    /// `K_t` = 当前切线刚度；`K_0` = 下一次时程运行段首切线（由 `run_transient_integrator*` 装配）；
    /// `K_c` = 段首 / 上一收敛步切线。4 项须有限且 `≥ 0`。
    ///
    /// M7-08：设置 Rayleigh 同时**清空模态阻尼**（`modal_damping = None`；二者互斥，后设置者生效）。
    pub fn set_rayleigh_full(
        &mut self,
        alpha_m: f64,
        beta_k: f64,
        beta_k_init: f64,
        beta_k_comm: f64,
    ) -> Result<(), FeaError> {
        let r = Rayleigh::new(alpha_m, beta_k, beta_k_init, beta_k_comm)?;
        self.rayleigh = r;
        // 新阻尼配置 → 开启新段：K_0 / K_c 在下一时程步前按当前已提交状态重新装配
        self.rayleigh_k0 = None;
        self.rayleigh_kc = None;
        // 模态阻尼与 Rayleigh 互斥：后设置者生效
        self.modal_damping = None;
        Ok(())
    }

    /// 设置模态阻尼（M7-08）：`C = M Φ diag(2 ζ_i ω_i) Φᵀ M`，`Φ` 为当前切线 `K` 与质量 `M` 的
    /// 前 `max_mode+1` 阶 M-归一自由 dof 振型（与 [`Session::eigen`] 完全同源：只读克隆域装配，
    /// 不 commit、不改 `time`/位移/`toJSON()`）；`ratios` = `(mode_index, zeta)` 对（mode 0-based）。
    ///
    /// 校验：`ratios` 非空；`0 <= ζ < 1` 且有限（范围 → `badArgs`，非有限 → `nonFinite`）；重复 mode
    /// → `badArgs`；`mode < n_free`（否则 `badArgs`）；`K` 非正定 / `M` 全零 / 正特征值不足 / 无自由
    /// dof → `badArgs`（`eigen` 同源）；`rigidDiaphragm` → `unimplemented`。
    ///
    /// 设置成功后**清空 Rayleigh**（`rayleigh = 默认 0`、`K_0`/`K_c` 缓存清空）——与 Rayleigh 互斥，
    /// 后设置者生效。仅 `Newmark` / `HHT` / `TRBDF2` / `GeneralizedAlpha` 支持（`ExplicitDifference`
    /// → `badArgs`）；启用期间快照 `toJSON()` / `saveBinary()` → `unimplemented`。
    pub fn set_modal_damping(&mut self, ratios: &[(usize, f64)]) -> Result<(), FeaError> {
        self.reject_imposed_motion_path("modalDamping")?;
        let md = solve_modal_damping(&self.domain, ratios)?;
        self.modal_damping = Some(md);
        // 模态阻尼与 Rayleigh 互斥：后设置者生效（清空 Rayleigh 4 项与 K_0/K_c 缓存）
        self.rayleigh = Rayleigh::default();
        self.rayleigh_k0 = None;
        self.rayleigh_kc = None;
        Ok(())
    }

    /// 清除模态阻尼（M7-08）：回到默认（无阻尼 / 可再用 `set_rayleigh[_full]`）。清除后快照恢复可用。
    pub fn clear_modal_damping(&mut self) {
        self.modal_damping = None;
    }

    /// 当前模态阻尼（只读视图；`None` = 未启用）。
    pub fn modal_damping(&self) -> Option<&ModalDamping> {
        self.modal_damping.as_ref()
    }

    /// 动力时程：连续 `steps` 步 Newmark（每步 `dt`），算法 `algorithm`。
    ///
    /// 每步：`t_new = time + dt` → `P(t_new)` → 求解（`Linear` 一次 / Newton 迭代到 `‖Δu‖₂ < tol`）→ 提交。
    /// 求解失败（奇异 / 不收敛 / 状态确定错误）→ domain 回滚 + `time` 不变 + 返回错误。
    pub fn run_transient(
        &mut self,
        solver: SolverKind,
        steps: usize,
        dt: f64,
        newmark: Newmark,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let mut total = RunStats::default();
        self.run_transient_into(solver, steps, dt, newmark, algorithm, &mut total)?;
        Ok(total)
    }

    /// 同 `run_transient`，但把每个已完成步累积进 `total`（中途失败时保留已成功步的诊断）。
    pub fn run_transient_into(
        &mut self,
        solver: SolverKind,
        steps: usize,
        dt: f64,
        newmark: Newmark,
        algorithm: Algorithm,
        total: &mut RunStats,
    ) -> Result<(), FeaError> {
        self.run_transient_integrator_into(
            solver,
            steps,
            dt,
            TransientIntegrator::Newmark(newmark),
            algorithm,
            total,
        )
    }

    /// 动力时程（Newmark / HHT / TRBDF2；M3-05）：连续 `steps` 步、步长 `dt`（`a.run(n)`）。
    pub fn run_transient_integrator(
        &mut self,
        solver: SolverKind,
        steps: usize,
        dt: f64,
        integrator: TransientIntegrator,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let mut total = RunStats::default();
        self.run_transient_integrator_into(solver, steps, dt, integrator, algorithm, &mut total)?;
        Ok(total)
    }

    /// 同 `run_transient_integrator`，但把每个已完成步累积进 `total`。
    ///
    /// - 每步 `t_new = time + dt`，荷载 `P(t_new)`；HHT 另需 `P(t_n)` 与步首已提交状态装配的 `f_n`；
    /// - TRBDF2：交替整步「梯形（第 1 步 / `dt` 变化 / `time = 0` 后）」与「BDF2」；失败步不推进奇偶与历史；
    ///   任何非 TRBDF2 步（或另一段时程）开始时 TRBDF2 链作废，下一步重新从梯形开始；
    /// - HHT `alpha = 1` 直接走 Newmark 路径（不装配 `f_n`、不求 `P(t_n)`，与 `new Newmark()` 逐位相同）；
    /// - Rayleigh `betaKinit`：`K_0` = 本段段首切线；`betaKcomm`：`K_c` = 上一收敛步切线（每成功步后
    ///   失效，于下一步前按新提交状态重装配——刷新失败时该步尚未推进 `time`/状态）；两者只在系数
    ///   非 0 时装配，缓存跨调用（`a.run(1)` 循环与一次 `a.run(n)` 等价），`set_rayleigh[_full]` 重置；
    /// - `steps == 0`：直接返回（不清 TRBDF2 链、不装配缓存）；
    /// - 求解失败（奇异 / 不收敛 / 状态确定错误）→ domain 回滚 + `time` 不变 + 返回错误。
    pub fn run_transient_integrator_into(
        &mut self,
        solver: SolverKind,
        steps: usize,
        dt: f64,
        integrator: TransientIntegrator,
        algorithm: Algorithm,
        total: &mut RunStats,
    ) -> Result<(), FeaError> {
        // M7-10：imposedMotion 不支持任何时程积分器（`run(0)` 也校验，入口前置）
        self.reject_imposed_motion_path("transient analysis")?;
        if !dt.is_finite() {
            return Err(FeaError::NonFinite(format!("transient: dt = {dt}")));
        }
        if dt <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "transient: dt must be > 0, got {dt}"
            )));
        }
        match integrator {
            TransientIntegrator::Newmark(nm) => {
                let _ = Newmark::new(nm.gamma, nm.beta)?;
            }
            TransientIntegrator::Hht(h) => {
                let _ = Hht::new(h.alpha)?;
            }
            TransientIntegrator::Trbdf2(_) => {}
            TransientIntegrator::GeneralizedAlpha(ga) => {
                ga.validate()?;
            }
            TransientIntegrator::ExplicitDifference(_) => {}
        }
        // M7-08 审查修订：公开字段 `rayleigh` 可绕过 setter 互斥——入口校验二者不能同时非零
        // （`run(0)` 也校验，任何状态改动之前）。
        if self.modal_damping.is_some() {
            let r = &self.rayleigh;
            if r.alpha_m != 0.0 || r.beta_k != 0.0 || r.beta_k_init != 0.0 || r.beta_k_comm != 0.0 {
                return Err(FeaError::bad_args(
                    "modal damping and Rayleigh damping are mutually exclusive: rayleigh must be zero while modalDamping is active (use modalDamping/clearModalDamping or setRayleigh*)",
                ));
            }
        }
        // M7-08：ExplicitDifference 不支持模态阻尼（`run(0)` 也校验 → `badArgs`）。
        if self.modal_damping.is_some()
            && matches!(integrator, TransientIntegrator::ExplicitDifference(_))
        {
            return Err(FeaError::bad_args(
                "ExplicitDifference does not support modal damping (use Newmark / HHT / TRBDF2 / GeneralizedAlpha, or clearModalDamping)",
            ));
        }
        // M7-05 审查修订：`run(0)` 与 `run(n)` 一致先检查主从约束（隔板 / M7-09 equalDOF / rigidLink；
        // 各积分器均 `unimplemented`）。
        if self.domain.has_constraints() {
            return Err(FeaError::Unimplemented(
                "transient analysis with rigidDiaphragm/equalDOF/rigidLink/penalty constraints is not supported (static analysis only)"
                    .to_string(),
            ));
        }
        if steps == 0 {
            // M7-05：ExplicitDifference 的 `run(0)` 也校验质量（对角/集中 + 正）与阻尼（仅 alphaM）
            if matches!(integrator, TransientIntegrator::ExplicitDifference(_)) {
                let ctx = TransientContext::new(&mut self.domain)?;
                let _ = ctx.explicit_diagonal_inv_mass(self.domain.ndf, self.rayleigh)?;
            }
            return Ok(());
        }
        let d = self.rayleigh;
        // M7-08 模态阻尼：一次性克隆（`run(1)` 循环与 `run(n)` 等价；算子常量、无跨步缓存），
        // 与 `self` 的可变借用（domain/time/trbdf2/recorders）解耦供闭包使用。
        let modal = self.modal_damping.clone();
        let md = modal.as_ref();
        // K_0 = 段首切线（betaKinit）；K_c = 上一收敛步切线（betaKcomm）——仅系数非 0 时装配。
        // 两者缓存在 `Session` 上：`a.run(1)` 循环与一次 `a.run(n)` 等价；`set_rayleigh*` 重置。
        // 流程：缺的缓存在「未推进任何步」的已提交状态上先补齐（同一状态只需一次装配）→ 取到局部
        // 变量供闭包使用 → 闭包结束后（无论成败）原样回写；`K_c` 在每成功步后置 None、于下一步前
        // 按最新已提交状态懒刷新（刷新失败时 time / 状态均未推进）。
        let need_k0 = d.beta_k_init != 0.0;
        let need_kc = d.beta_k_comm != 0.0;
        if (need_k0 && self.rayleigh_k0.is_none()) || (need_kc && self.rayleigh_kc.is_none()) {
            let k = assemble_tangent(&mut self.domain)?;
            if need_k0 && self.rayleigh_k0.is_none() {
                self.rayleigh_k0 = Some(k.clone());
            }
            if need_kc && self.rayleigh_kc.is_none() {
                self.rayleigh_kc = Some(k);
            }
        }
        let k0 = if need_k0 {
            self.rayleigh_k0.take()
        } else {
            None
        };
        let mut kc = if need_kc {
            self.rayleigh_kc.take()
        } else {
            None
        };
        if !matches!(integrator, TransientIntegrator::Trbdf2(_)) {
            self.trbdf2 = Trbdf2State::default(); // 非 TRBDF2 步打断交替链
        }
        // 分段上下文（M3-04 性能）：order/pos/free_of/M 只在段首算一次（拓扑/约束/质量不变）；
        // M3-08：单元 dof 映射与工作缓冲也在此缓存；荷载（UniformExcitation 预乘 w、Plain 模式的
        // 节点位置）在段内不变 → 段首算一次，每步只按 t 求值（不再每步重建 order/pos/M）
        let mut ctx = TransientContext::new(&mut self.domain)?;
        let ndf = self.domain.ndf;
        let load_order = self.domain.node_order();
        let load_pos: FxHashMap<Tag, usize> = load_order
            .iter()
            .enumerate()
            .map(|(i, &tg)| (tg, i))
            .collect();
        let uniform = self.uniform_terms()?;
        let ndof = load_order.len() * ndf;
        let mut p_new = vec![0.0f64; ndof];
        let mut p_old = vec![0.0f64; ndof];
        let res = (|| -> Result<(), FeaError> {
            for _ in 0..steps {
                // K_c 懒刷新：上一步成功后缓存为 None → 此刻按最新已提交状态装（失败则本步尚未开始）
                if need_kc && kc.is_none() {
                    kc = Some(assemble_tangent(&mut self.domain)?);
                }
                let t_old = self.time;
                let t_new = t_old + dt;
                load_p_into(
                    &self.patterns,
                    &uniform,
                    ndf,
                    &load_order,
                    &load_pos,
                    t_new,
                    &mut p_new,
                );
                // TRBDF2 成功后才写入（失败时 None → 奇偶 / 历史不变）
                let mut snap: Option<(Vec<f64>, Vec<f64>)> = None;
                let s: RunStats = match integrator {
                    TransientIntegrator::Newmark(nm) => {
                        let dk = DampingK {
                            k0: k0.as_deref(),
                            kc: kc.as_deref(),
                        };
                        ctx.run_newmark(
                            &mut self.domain,
                            &p_new,
                            solver,
                            dt,
                            nm,
                            d,
                            md,
                            dk,
                            algorithm,
                        )?
                    }
                    TransientIntegrator::Hht(h) => {
                        let dk = DampingK {
                            k0: k0.as_deref(),
                            kc: kc.as_deref(),
                        };
                        if h.alpha == 1.0 {
                            // alpha = 1（w = 1）严格退化为平均加速度法：直接走 Newmark 路径
                            // （不装配 f_n、不求 P(t_n)；与 `new Newmark()` 逐值相同）
                            let nm = Newmark {
                                gamma: h.gamma(),
                                beta: h.beta(),
                            };
                            ctx.run_newmark(
                                &mut self.domain,
                                &p_new,
                                solver,
                                dt,
                                nm,
                                d,
                                md,
                                dk,
                                algorithm,
                            )?
                        } else {
                            load_p_into(
                                &self.patterns,
                                &uniform,
                                ndf,
                                &load_order,
                                &load_pos,
                                t_old,
                                &mut p_old,
                            );
                            ctx.run_hht(
                                &mut self.domain,
                                &p_new,
                                &p_old,
                                solver,
                                dt,
                                h,
                                d,
                                md,
                                dk,
                                algorithm,
                            )?
                        }
                    }
                    TransientIntegrator::Trbdf2(_) => {
                        if !self.trbdf2.valid || self.trbdf2.dt != dt || t_old == 0.0 {
                            self.trbdf2.reset(dt);
                        }
                        let pre = ctx.snapshot_committed(&self.domain)?;
                        let dk = DampingK {
                            k0: k0.as_deref(),
                            kc: kc.as_deref(),
                        };
                        let s = if self.trbdf2.parity == 0 {
                            ctx.run_tr_trap(
                                &mut self.domain,
                                &p_new,
                                solver,
                                dt,
                                d,
                                md,
                                dk,
                                algorithm,
                            )?
                        } else {
                            ctx.run_tr_bdf2(
                                &mut self.domain,
                                &p_new,
                                solver,
                                dt,
                                d,
                                md,
                                dk,
                                &self.trbdf2.prev_u,
                                &self.trbdf2.prev_v,
                                algorithm,
                            )?
                        };
                        snap = Some(pre);
                        s
                    }
                    TransientIntegrator::GeneralizedAlpha(ga) => {
                        load_p_into(
                            &self.patterns,
                            &uniform,
                            ndf,
                            &load_order,
                            &load_pos,
                            t_old,
                            &mut p_old,
                        );
                        let dk = DampingK {
                            k0: k0.as_deref(),
                            kc: kc.as_deref(),
                        };
                        ctx.run_generalized_alpha(
                            &mut self.domain,
                            &p_new,
                            &p_old,
                            solver,
                            dt,
                            t_old,
                            ga,
                            d,
                            md,
                            dk,
                            algorithm,
                        )?
                    }
                    TransientIntegrator::ExplicitDifference(_) => {
                        load_p_into(
                            &self.patterns,
                            &uniform,
                            ndf,
                            &load_order,
                            &load_pos,
                            t_old,
                            &mut p_old,
                        );
                        ctx.run_explicit_difference(
                            &mut self.domain,
                            &p_new,
                            &p_old,
                            dt,
                            d,
                            md,
                            algorithm,
                        )?
                    }
                };
                if let Some((su, sv)) = snap {
                    // 成功：历史前移，奇偶翻转（梯形 ↔ BDF2）
                    self.trbdf2.prev_u = su;
                    self.trbdf2.prev_v = sv;
                    self.trbdf2.parity = if self.trbdf2.parity == 0 { 1 } else { 0 };
                }
                total.steps += 1;
                total.iterations.extend(s.iterations);
                total.norms.extend(s.norms);
                self.time = t_new;
                self.record_step();
                if need_kc {
                    kc = None; // 下一步前按新收敛状态重装配
                }
            }
            Ok(())
        })();
        // 回写缓存（即使中途失败也保留：K_0 不变、K_c = 最后一个成功步的切线）
        self.rayleigh_k0 = k0;
        self.rayleigh_kc = kc;
        total.time = self.time;
        res
    }

    /// 连续 `steps` 步（`a.run(n)`）：`integrator`（LoadControl / DisplacementControl / ArcLength /
    /// MinUnbalDispNorm）× `algorithm`（M7-01 新增后两者；见各积分器文档）。
    pub fn run_with(
        &mut self,
        solver: SolverKind,
        steps: usize,
        integrator: Integrator,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let mut total = RunStats::default();
        self.run_with_into(solver, steps, integrator, algorithm, &mut total)?;
        Ok(total)
    }

    /// 同 `run_with`，但把每个已完成步累积进 `total`（中途失败时保留已成功步的诊断；见
    /// `run_static_with_into`）。
    pub fn run_with_into(
        &mut self,
        solver: SolverKind,
        steps: usize,
        integrator: Integrator,
        algorithm: Algorithm,
        total: &mut RunStats,
    ) -> Result<(), FeaError> {
        // M7-10：imposedMotion 仅支持 LoadControl（入口前置，`run(0)` 也校验、不改状态）
        if !self.imposed_motions.is_empty() {
            let what = match integrator {
                Integrator::LoadControl { .. } => None,
                Integrator::DisplacementControl { .. } => Some("DisplacementControl"),
                Integrator::ArcLength { .. } => Some("ArcLength"),
                Integrator::MinUnbalDispNorm { .. } => Some("MinUnbalDispNorm"),
            };
            if let Some(what) = what {
                return Err(FeaError::Unimplemented(format!(
                    "{what} with imposedMotion is not supported (imposedMotion supports static LoadControl only; use LoadControl or remove imposedMotion)"
                )));
            }
        }
        match integrator {
            Integrator::LoadControl { step } => {
                self.run_static_with_into(solver, steps, step, algorithm, total)
            }
            Integrator::DisplacementControl { node, dof, step } => {
                self.run_displacement_control_into(solver, steps, node, dof, step, algorithm, total)
            }
            Integrator::ArcLength { step } => {
                // 切换积分器：清 MinUnbalDispNorm 自适应状态；ArcLength 保值方向延续
                self.min_unbal_state = None;
                self.run_arc_length_into(solver, steps, step, algorithm, total)
            }
            Integrator::MinUnbalDispNorm {
                dlambda1,
                jd,
                min_lambda,
                max_lambda,
            } => {
                // 切换积分器：清 ArcLength 方向延续；MinUnbalDispNorm 自适应状态按参数匹配延续
                self.arc_length_prev_du = None;
                self.run_min_unbal_into(
                    solver, steps, dlambda1, jd, min_lambda, max_lambda, algorithm, total,
                )
            }
        }
    }

    /// 清除 MinUnbalDispNorm 自适应步长状态（M7-01）：新建 `analysis("static", { integrator:
    /// new MinUnbalDispNorm(...) })` 时由 wasm 层调用 → 首步重新从 `dlambda1` 开始。
    pub fn reset_min_unbal(&mut self) {
        self.min_unbal_state = None;
    }

    /// 连续 `steps` 步 ArcLength（M7-01）：每步调用 `feajs_analysis::run_arc_length_step`；
    /// 成功后 `self.time = t_new` 并记录上一步位移增量（自由 dof 缩减向量）用于方向延续；
    /// 失败（无实根 / 不收敛 / 奇异）→ domain 已回滚，`self.time` 与方向状态不变。
    ///
    /// 循环前统一校验（`steps == 0` 也执行）：算法仅支持 `NewtonRaphson` / `ModifiedNewton`
    /// （`Linear` 与 M7-04 四种新算法 → `badArgs`；tol 有限 `> 0`、`max_iter >= 1`）、
    /// `step` 有限且 `> 0`、`time` 有限、无 `rigidDiaphragm`。
    pub fn run_arc_length_into(
        &mut self,
        solver: SolverKind,
        steps: usize,
        step: f64,
        algorithm: Algorithm,
        total: &mut RunStats,
    ) -> Result<(), FeaError> {
        // M7-10：imposedMotion 不支持 ArcLength（`run(0)` 也校验，入口前置）
        self.reject_imposed_motion_path("ArcLength")?;
        // run(0) 也校验参数 / 算法 / 隔板组合（与 run_arc_length_step 相同的错误语义）
        validate_arc_length_algorithm(algorithm)?;
        if !step.is_finite() {
            return Err(FeaError::NonFinite(format!("ArcLength: step = {step}")));
        }
        if step <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "ArcLength: step (Δs) must be > 0, got {step}"
            )));
        }
        if !self.time.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "ArcLength: t0 = {}",
                self.time
            )));
        }
        if self.domain.has_transform_constraints() {
            return Err(FeaError::Unimplemented(
                "ArcLength with rigidDiaphragm/equalDOF/rigidLink constraints is not supported (use LoadControl or DisplacementControl)"
                    .to_string(),
            ));
        }
        let ndf = self.domain.ndf;
        let order = self.domain.node_order();
        let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &tg)| (tg, i)).collect();
        let terms = self.uniform_terms()?;
        // 克隆 Plain 模式（与 DisplacementControl 相同）：闭包不借用 self → 循环内可 record_step
        let patterns = self.patterns.clone();
        let load_fn = |t: f64| -> Result<(Vec<f64>, Vec<f64>), FeaError> {
            Ok(load_vectors(&patterns, &terms, ndf, &order, &pos, t))
        };
        let res = (|| -> Result<(), FeaError> {
            for _ in 0..steps {
                let prev = self.arc_length_prev_du.clone();
                let (stats, t_new, du) = run_arc_length_step(
                    &mut self.domain,
                    &load_fn,
                    self.time,
                    step,
                    solver,
                    algorithm,
                    prev.as_deref(),
                )?;
                total.steps += 1;
                total.iterations.extend(stats.iterations.iter().copied());
                total.norms.extend(stats.norms.iter().copied());
                self.time = t_new;
                self.arc_length_prev_du = Some(du);
                self.record_step();
            }
            Ok(())
        })();
        total.time = self.time;
        res
    }

    /// 连续 `steps` 步 MinUnbalDispNorm（M7-01）：每步以当前增量 `Δλ` 求解 `P(t + Δλ)` 的平衡
    /// （`run_min_unbal_step`：Newton / ModifiedNewton 复用既有路径，支持刚性隔板；收敛判据为
    /// `‖Δu‖₂ < tol`（`NormDispIncr`））；成功后 `t += Δλ`，并按
    /// `Δλ_next = sign(Δλ) · clamp(|Δλ| · jd / max(k, 1), min_lambda, max_lambda)` 更新下一步增量
    /// （`min_lambda` / `max_lambda` 只约束后续步；首步固定为 `dlambda1`）。
    /// 失败（不收敛 / 奇异）→ domain 已回滚，`self.time` 不变，自适应状态停在失败步的 `Δλ`。
    ///
    /// `Algorithm::Linear` 明确拒绝（`badArgs`）；循环前校验（`steps == 0` 也执行）参数与算法。
    #[allow(clippy::too_many_arguments)]
    pub fn run_min_unbal_into(
        &mut self,
        solver: SolverKind,
        steps: usize,
        dlambda1: f64,
        jd: usize,
        min_lambda: f64,
        max_lambda: f64,
        algorithm: Algorithm,
        total: &mut RunStats,
    ) -> Result<(), FeaError> {
        // M7-10：imposedMotion 不支持 MinUnbalDispNorm（`run(0)` 也校验，入口前置）
        self.reject_imposed_motion_path("MinUnbalDispNorm")?;
        // 参数校验（任意 steps 都校验）
        if !dlambda1.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "MinUnbalDispNorm: dlambda1 = {dlambda1}"
            )));
        }
        if dlambda1 == 0.0 {
            return Err(FeaError::bad_args(
                "MinUnbalDispNorm: dlambda1 must be non-zero",
            ));
        }
        if jd < 1 {
            return Err(FeaError::bad_args(format!(
                "MinUnbalDispNorm: jd must be >= 1, got {jd}"
            )));
        }
        if !min_lambda.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "MinUnbalDispNorm: minLambda = {min_lambda}"
            )));
        }
        if !max_lambda.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "MinUnbalDispNorm: maxLambda = {max_lambda}"
            )));
        }
        if min_lambda <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "MinUnbalDispNorm: minLambda must be > 0, got {min_lambda}"
            )));
        }
        if max_lambda <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "MinUnbalDispNorm: maxLambda must be > 0, got {max_lambda}"
            )));
        }
        if min_lambda > max_lambda {
            return Err(FeaError::bad_args(format!(
                "MinUnbalDispNorm: minLambda ({min_lambda}) must be <= maxLambda ({max_lambda})"
            )));
        }
        // 算法校验（steps == 0 也执行）：Linear 不做平衡迭代，拒绝
        validate_nonlinear_algorithm(algorithm, "MinUnbalDispNorm")?;
        // 自适应状态：参数完全一致 → 延续 next_dlambda；否则从 dlambda1 开始
        let same_params = |st: &Option<(f64, usize, f64, f64, f64)>| -> Option<f64> {
            match st {
                Some((a, j, mn, mx, next))
                    if a.to_bits() == dlambda1.to_bits()
                        && *j == jd
                        && mn.to_bits() == min_lambda.to_bits()
                        && mx.to_bits() == max_lambda.to_bits() =>
                {
                    Some(*next)
                }
                _ => None,
            }
        };
        let mut dlambda = same_params(&self.min_unbal_state).unwrap_or(dlambda1);

        let ndf = self.domain.ndf;
        let order = self.domain.node_order();
        let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &tg)| (tg, i)).collect();
        let terms = self.uniform_terms()?;
        let patterns = self.patterns.clone();
        let res = (|| -> Result<(), FeaError> {
            for _ in 0..steps {
                let t_new = self.time + dlambda;
                let p = load_vectors(&patterns, &terms, ndf, &order, &pos, t_new).0;
                let stats = run_min_unbal_step(&mut self.domain, &p, solver, algorithm)?;
                total.steps += 1;
                total.iterations.extend(stats.iterations.iter().copied());
                total.norms.extend(stats.norms.iter().copied());
                self.time = t_new;
                let k = stats.iterations.last().copied().unwrap_or(1).max(1);
                let mag = ((dlambda.abs() * jd as f64) / k as f64).clamp(min_lambda, max_lambda);
                dlambda = if dlambda >= 0.0 { mag } else { -mag };
                self.min_unbal_state = Some((dlambda1, jd, min_lambda, max_lambda, dlambda));
                self.record_step();
            }
            Ok(())
        })();
        if res.is_err() {
            // 失败：状态停在失败步的 Δλ（换参数的新 analysis 会重新从新 dlambda1 开始）
            self.min_unbal_state = Some((dlambda1, jd, min_lambda, max_lambda, dlambda));
        }
        total.time = self.time;
        res
    }

    /// 特征值 / 模态分析（M7-02）：自由 dof 上 `K φ = λ M φ`（`K` = 当前切线刚度，`M` = 节点
    /// 对角质量 + 单元质量）；自写 Cholesky + 循环 Jacobi；振型 M-归一（`φᵀMφ = 1`）。
    ///
    /// 不 commit、不改 `time` / 位移；固定 dof 处振型分量为 0；`eigenvectors` 每个长度 = `ndof`
    /// （节点 tag 升序 × ndf）。错误：`numModes` 0 / 超自由 dof 数 / 无自由 dof / K 非正定或奇异
    /// （机构）/ M 全零或正特征值不足 → `badArgs`；`rigidDiaphragm` → `unimplemented`。
    pub fn eigen(&mut self, num_modes: usize) -> Result<EigenResult, FeaError> {
        self.reject_imposed_motion_path("eigen")?;
        solve_eigen(&mut self.domain, num_modes)
    }

    /// 反应谱分析（M7-06）：基于 [`Session::eigen`] 的模态 + 设计反应谱 `Sa(T)` 分段线性插值。
    ///
    /// `r` = 影响向量（每节点 `direction` dof 为 1，固定 dof 不参与自由子空间）；`Γ_i = φ_iᵀ M r`、
    /// `M_eff_i = Γ_i²`、`M_tot = rᵀ M r`；`Sa_i = interp(T_i)`（范围外端点常值外推）、
    /// `Sd_i = Sa_i/ω_i²`、`Sv_i = Sa_i/ω_i`、`u_i = Γ_i φ_i Sd_i`、`V_i = M_eff_i Sa_i`；
    /// 组合 `SRSS`（默认）或 `CQC`（Der Kiureghian 1981，`damping` 默认 0.05）。
    ///
    /// **只读**：在 `Domain` 克隆上装配（同 [`Session::eigen`]）→ 不 commit、不改 `time` / 位移 /
    /// 材料状态，调用前后 `toJSON()` 逐位一致。错误：选项/谱非法 → `badArgs` / `nonFinite`；
    /// `numModes` 越界 / 无自由 dof → `badArgs`；`eigen` 错误透传（`K` 非正定 / `M` 全零 /
    /// 可用正特征值不足 → `badArgs`；`rigidDiaphragm` → `unimplemented`）；该方向无质量
    /// （`M_tot <= 0`）→ `badArgs`（消息含 `no mass in direction`）。
    pub fn response_spectrum(
        &mut self,
        opts: &ResponseSpectrumOptions,
    ) -> Result<ResponseSpectrumResult, FeaError> {
        self.reject_imposed_motion_path("responseSpectrum")?;
        solve_response_spectrum(&self.domain, opts)
    }

    /// 位移控制（DisplacementControl）：每步受控 dof `+= step`；荷载因子/伪时间 `t` 由平衡解出。
    ///
    /// 每步调用 `feajs_analysis::run_disp_ctrl_step`；成功后 `self.time = t_new`；
    /// 失败（不收敛 / 奇异）→ domain 已回滚，`self.time` 不变。
    pub fn run_displacement_control(
        &mut self,
        solver: SolverKind,
        steps: usize,
        node: Tag,
        dof: usize,
        step: f64,
        algorithm: Algorithm,
    ) -> Result<RunStats, FeaError> {
        let mut total = RunStats::default();
        self.run_displacement_control_into(solver, steps, node, dof, step, algorithm, &mut total)?;
        Ok(total)
    }

    /// 同 `run_displacement_control`，但把每个已完成步累积进 `total`（中途失败时保留已成功步的诊断）。
    #[allow(clippy::too_many_arguments)]
    pub fn run_displacement_control_into(
        &mut self,
        solver: SolverKind,
        steps: usize,
        node: Tag,
        dof: usize,
        step: f64,
        algorithm: Algorithm,
        total: &mut RunStats,
    ) -> Result<(), FeaError> {
        // M7-10：imposedMotion 不支持 DisplacementControl（`run(0)` 也校验，入口前置）
        self.reject_imposed_motion_path("DisplacementControl")?;
        // 切换积分器：清除 ArcLength 方向延续 / MinUnbalDispNorm 自适应状态（M7-01）
        self.arc_length_prev_du = None;
        self.min_unbal_state = None;
        // M7-09 审查修订：约束模型上 DisplacementControl 整体不支持——入口前置拒绝，
        // 使 `run(0)` 与 `run(1)` 一致返回 `unimplemented`（不再零步空操作）。
        if self.domain.has_transform_constraints() {
            return Err(FeaError::Unimplemented(
                "DisplacementControl with rigidDiaphragm/equalDOF/rigidLink constraints is not supported (use LoadControl)"
                    .to_string(),
            ));
        }
        // M7-04：新算法的参数校验（steps == 0 也执行；既有 Newton/ModifiedNewton 行为不变）
        if matches!(
            algorithm,
            Algorithm::NewtonLineSearch { .. }
                | Algorithm::Broyden { .. }
                | Algorithm::BFGS { .. }
                | Algorithm::KrylovNewton { .. }
        ) {
            validate_nonlinear_algorithm(algorithm, "DisplacementControl")?;
        }
        let ndf = self.domain.ndf;
        let order = self.domain.node_order();
        let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &tg)| (tg, i)).collect();
        let terms = self.uniform_terms()?;
        // 克隆一份 Plain 模式（负载轻），使闭包不借用 self → 循环内可 `self.record_step()`
        let patterns = self.patterns.clone();
        let load_fn = |t: f64| -> Result<(Vec<f64>, Vec<f64>), FeaError> {
            Ok(load_vectors(&patterns, &terms, ndf, &order, &pos, t))
        };
        let res = (|| -> Result<(), FeaError> {
            for _ in 0..steps {
                let (stats, t_new) = run_disp_ctrl_step(
                    &mut self.domain,
                    &load_fn,
                    self.time,
                    node,
                    dof,
                    step,
                    solver,
                    algorithm,
                )?;
                total.steps += 1;
                total.iterations.extend(stats.iterations.iter().copied());
                total.norms.extend(stats.norms.iter().copied());
                self.time = t_new;
                self.record_step();
            }
            Ok(())
        })();
        total.time = self.time;
        res
    }

    /// 当前位移（trial = 已提交值；长度 ndf）。
    pub fn node_disp(&self, tag: Tag) -> Result<Vec<f64>, FeaError> {
        Ok(self.domain.node(tag)?.disp.clone())
    }

    /// 反力向量：节点 tag 升序 × ndf。
    pub fn reactions(&self) -> Vec<f64> {
        let order = self.domain.node_order();
        let mut r = Vec::with_capacity(order.len() * self.domain.ndf);
        for tag in &order {
            if let Some(n) = self.domain.nodes.get(tag) {
                r.extend_from_slice(&n.reaction);
            }
        }
        r
    }

    /// 杆轴力（受拉为正）。
    pub fn axial_force(&self, tag: Tag) -> Result<f64, FeaError> {
        let el = self.domain.elements.get(&tag).ok_or(FeaError::NotFound {
            kind: "element",
            tag,
        })?;
        el.axial_force().ok_or_else(|| {
            FeaError::Unimplemented(format!(
                "element {tag} ({}) has no axialForce",
                el.type_name()
            ))
        })
    }

    /// 基本系统力（M2-01：2D 梁 = `[N, M_i, M_j]`）；无基本系统的单元 → `unimplemented`。
    pub fn basic_force(&self, tag: Tag) -> Result<Vec<f64>, FeaError> {
        let el = self.domain.elements.get(&tag).ok_or(FeaError::NotFound {
            kind: "element",
            tag,
        })?;
        el.basic_force().ok_or_else(|| {
            FeaError::Unimplemented(format!(
                "element {tag} ({}) has no basicForce",
                el.type_name()
            ))
        })
    }

    /// 基本系统变形（M2-01：2D 梁 = `[δ, θ_i', θ_j']`）；无基本系统的单元 → `unimplemented`。
    pub fn basic_deformation(&self, tag: Tag) -> Result<Vec<f64>, FeaError> {
        let el = self.domain.elements.get(&tag).ok_or(FeaError::NotFound {
            kind: "element",
            tag,
        })?;
        el.basic_deformation().ok_or_else(|| {
            FeaError::Unimplemented(format!(
                "element {tag} ({}) has no basicDeformation",
                el.type_name()
            ))
        })
    }

    /// 截面力（M2-04 纤维梁：各积分点 `[N, M]` 展平 `[N0, M0, N1, M1, …]`）；无截面单元 → `unimplemented`。
    pub fn section_force(&self, tag: Tag) -> Result<Vec<f64>, FeaError> {
        let el = self.domain.elements.get(&tag).ok_or(FeaError::NotFound {
            kind: "element",
            tag,
        })?;
        el.section_force().ok_or_else(|| {
            FeaError::Unimplemented(format!(
                "element {tag} ({}) has no sectionForce",
                el.type_name()
            ))
        })
    }

    /// 截面变形（M2-04 纤维梁：各积分点 `[ε0, κ]` 展平）；无截面单元 → `unimplemented`。
    pub fn section_deformation(&self, tag: Tag) -> Result<Vec<f64>, FeaError> {
        let el = self.domain.elements.get(&tag).ok_or(FeaError::NotFound {
            kind: "element",
            tag,
        })?;
        el.section_deformation().ok_or_else(|| {
            FeaError::Unimplemented(format!(
                "element {tag} ({}) has no sectionDeformation",
                el.type_name()
            ))
        })
    }

    /// 连续体单元各积分点应力（M4-01：2D 每点 `[σ11, σ22, τ12]` 展平）；非连续体单元 → `unimplemented`。
    pub fn element_stress(&self, tag: Tag) -> Result<Vec<f64>, FeaError> {
        let el = self.domain.elements.get(&tag).ok_or(FeaError::NotFound {
            kind: "element",
            tag,
        })?;
        el.stress().ok_or_else(|| {
            FeaError::Unimplemented(format!("element {tag} ({}) has no stress", el.type_name()))
        })
    }

    /// 连续体单元各积分点应变（M4-01：2D 每点 `[ε11, ε22, γ12]` 展平）；非连续体单元 → `unimplemented`。
    pub fn element_strain(&self, tag: Tag) -> Result<Vec<f64>, FeaError> {
        let el = self.domain.elements.get(&tag).ok_or(FeaError::NotFound {
            kind: "element",
            tag,
        })?;
        el.strain().ok_or_else(|| {
            FeaError::Unimplemented(format!("element {tag} ({}) has no strain", el.type_name()))
        })
    }

    /// 单元的全局节点力向量（`K_e d`，长度 `2·ndf`；仅前 `ndm` 个平动分量非零）。
    ///
    /// 对 `Truss`：`[−N c; +N c]`（与 `axialForce()` 同状态）。
    pub fn element_force(&mut self, tag: Tag) -> Result<Vec<f64>, FeaError> {
        let Domain {
            nodes,
            elements,
            ndm,
            ndf,
            ..
        } = &mut self.domain;
        let (ndm_v, ndf_v) = (*ndm, *ndf);
        let el = elements.get_mut(&tag).ok_or(FeaError::NotFound {
            kind: "element",
            tag,
        })?;
        let mut ctx = ElemCtx {
            nodes,
            ndm: ndm_v,
            ndf: ndf_v,
        };
        let nd = el.num_dof();
        let mut f = Vector::zeros(nd);
        el.resisting_force(&mut ctx, &mut f)?;
        Ok(f.as_slice().to_vec())
    }

    /// 全局切线刚度（**完整 dof**：节点 tag 升序 × ndf）→ `(n, triplets)`。
    ///
    /// 会调用每个单元的 `update`（按当前位移刷新材料 trial 状态）；不改 commit 状态。
    pub fn system_matrix(&mut self) -> Result<SystemMatrix, FeaError> {
        let n = self.domain.num_dof();
        let triplets = assemble_tangent(&mut self.domain)?;
        Ok((n, triplets))
    }

    /// 系统切线刚度矩阵的二进制 COO（M3-06）：布局见 [`coo_to_bytes`]；数据同 [`Session::system_matrix`]。
    pub fn system_matrix_binary(&mut self) -> Result<Vec<u8>, FeaError> {
        let (n, trip) = self.system_matrix()?;
        coo_to_bytes(n, &trip)
    }

    /// 质量矩阵的二进制 COO（M3-06）：布局见 [`coo_to_bytes`]；数据同 [`Session::mass_matrix`]
    /// （含非有限元素校验）。
    pub fn mass_matrix_binary(&mut self) -> Result<Vec<u8>, FeaError> {
        let (n, trip) = self.mass_matrix()?;
        coo_to_bytes(n, &trip)
    }

    /// 某节点的某个 dof（0-based）是否固定。
    pub fn is_fixed(&self, tag: Tag, dof: usize) -> Result<bool, FeaError> {
        let n = self.domain.node(tag)?;
        if dof >= n.ndf {
            return Err(FeaError::bad_args(format!(
                "node {tag}: dof {dof} out of range (ndf = {})",
                n.ndf
            )));
        }
        Ok(n.fixed[dof])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use feajs_core::Constant;
    use feajs_materials::ElasticIsotropic;

    #[test]
    fn load_p_into_matches_load_vectors_bitwise() {
        let mut s = Session::new(1, 1).unwrap();
        s.add_node(1, &[0.0]).unwrap();
        s.add_node(2, &[1.0]).unwrap();
        s.fix_node(1, &[0]).unwrap();
        s.set_node_mass(2, &[1.5]).unwrap();
        let p0 = s.plain_pattern(); // 默认 Linear{factor:1} → P(t) 随 t 变
        s.nodal_load(p0, 2, vec![2.0]).unwrap();
        s.add_uniform_excitation(0, Box::new(feajs_core::Constant::new(0.75)))
            .unwrap();
        let ndf = s.domain.ndf;
        let order = s.domain.node_order();
        let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &tg)| (tg, i)).collect();
        let terms = s.uniform_terms().unwrap();
        for &t in &[0.0, 0.5, 2.25] {
            let (p_ref, _) = load_vectors(&s.patterns, &terms, ndf, &order, &pos, t);
            let mut p = Vec::new();
            load_p_into(&s.patterns, &terms, ndf, &order, &pos, t, &mut p);
            assert_eq!(p_ref.len(), p.len());
            for g in 0..p.len() {
                assert_eq!(p_ref[g].to_bits(), p[g].to_bits(), "t={t} g={g}");
            }
            // 复用缓冲再算一次仍一致
            load_p_into(&s.patterns, &terms, ndf, &order, &pos, t, &mut p);
            for g in 0..p.len() {
                assert_eq!(p_ref[g].to_bits(), p[g].to_bits(), "reuse t={t} g={g}");
            }
        }
    }

    /// M4-01：`eleLoad`（bodyForce + surfaceLoad）换算成 Plain 模式节点荷载后，
    /// `load_p_into`（transient 热路径）与 `load_vectors` 逐位一致，且冻结/缩放语义与节点荷载一致。
    #[test]
    fn load_p_into_matches_load_vectors_bitwise_with_ele_loads() {
        let mut s = Session::new(2, 2).unwrap();
        for (i, (x, y)) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
            .into_iter()
            .enumerate()
        {
            s.add_node((i + 1) as i32, &[x, y]).unwrap();
        }
        let quad = s
            .add_four_node_quad(
                [1, 2, 3, 4],
                2.0,
                StressForm::PlaneStress,
                Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap()),
            )
            .unwrap();
        let p0 = s.plain_pattern(); // Linear
        s.ele_load(
            p0,
            quad,
            EleLoad::BodyForce {
                values: vec![1.0, -0.5],
            },
        )
        .unwrap();
        s.ele_load(
            p0,
            quad,
            EleLoad::SurfaceLoad {
                edge: 2,
                values: vec![0.3, -0.7],
            },
        )
        .unwrap();
        s.nodal_load(p0, 2, vec![0.25, -0.4]).unwrap();
        let p1 = s.plain_pattern_with(Box::new(Constant::new(1.5)));
        s.ele_load(
            p1,
            quad,
            EleLoad::SurfaceLoad {
                edge: 4,
                values: vec![-0.2, 0.6],
            },
        )
        .unwrap();
        let ndf = s.domain.ndf;
        let order = s.domain.node_order();
        let pos: FxHashMap<Tag, usize> = order.iter().enumerate().map(|(i, &tg)| (tg, i)).collect();
        let terms = s.uniform_terms().unwrap();
        let check = |s: &Session, t: f64| {
            let (p_ref, dp_ref) = load_vectors(&s.patterns, &terms, ndf, &order, &pos, t);
            let mut p = Vec::new();
            load_p_into(&s.patterns, &terms, ndf, &order, &pos, t, &mut p);
            assert_eq!(p_ref.len(), p.len());
            for g in 0..p.len() {
                assert_eq!(p_ref[g].to_bits(), p[g].to_bits(), "eleLoad t={t} g={g}");
            }
            (p_ref, dp_ref)
        };
        for &t in &[0.0, 0.5, 2.25] {
            check(&s, t);
        }
        // 冻结后仍逐位一致，且 dP/dt = 0
        s.set_time(0.75).unwrap();
        s.load_const(None).unwrap();
        for &t in &[0.75, 3.0] {
            let (_, dp) = check(&s, t);
            assert!(dp.iter().all(|&v| v == 0.0));
        }
        // 与等价的显式 nodal_load 模型比较（bodyForce 矩形 → 每节点 (t·A/4)·b = (0.5,-0.25)；
        // edge2 → 节点 2,3 各 t·L/2·t̄ = (0.3,-0.7)；另加节点 2 的 nodal (0.25,-0.4)）
        let mut s3 = Session::new(2, 2).unwrap();
        let mut s4 = Session::new(2, 2).unwrap();
        for (i, (x, y)) in [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
            .into_iter()
            .enumerate()
        {
            s3.add_node((i + 1) as i32, &[x, y]).unwrap();
            s4.add_node((i + 1) as i32, &[x, y]).unwrap();
        }
        s3.add_four_node_quad(
            [1, 2, 3, 4],
            2.0,
            StressForm::PlaneStress,
            Box::new(ElasticIsotropic::new(1000.0, 0.3).unwrap()),
        )
        .unwrap();
        let p3 = s3.plain_pattern_with(Box::new(Constant::new(1.5)));
        s3.ele_load(
            p3,
            quad,
            EleLoad::BodyForce {
                values: vec![1.0, -0.5],
            },
        )
        .unwrap();
        s3.ele_load(
            p3,
            quad,
            EleLoad::SurfaceLoad {
                edge: 2,
                values: vec![0.3, -0.7],
            },
        )
        .unwrap();
        s3.nodal_load(p3, 2, vec![0.25, -0.4]).unwrap();
        let p4 = s4.plain_pattern_with(Box::new(Constant::new(1.5)));
        for n in 1..=4 {
            s4.nodal_load(p4, n, vec![0.5, -0.25]).unwrap();
        }
        for n in [2, 3] {
            s4.nodal_load(p4, n, vec![0.3, -0.7]).unwrap();
        }
        s4.nodal_load(p4, 2, vec![0.25, -0.4]).unwrap();
        let order4 = s4.domain.node_order();
        let pos4: FxHashMap<Tag, usize> =
            order4.iter().enumerate().map(|(i, &tg)| (tg, i)).collect();
        let terms4 = s4.uniform_terms().unwrap();
        let order3 = s3.domain.node_order();
        let pos3: FxHashMap<Tag, usize> =
            order3.iter().enumerate().map(|(i, &tg)| (tg, i)).collect();
        let terms3 = s3.uniform_terms().unwrap();
        for &t in &[0.0, 0.5, 2.25] {
            let mut a = Vec::new();
            let mut b = Vec::new();
            load_p_into(&s3.patterns, &terms3, ndf, &order3, &pos3, t, &mut a);
            load_p_into(&s4.patterns, &terms4, ndf, &order4, &pos4, t, &mut b);
            assert_eq!(a.len(), b.len());
            for g in 0..a.len() {
                assert!(
                    (a[g] - b[g]).abs() < 1e-14,
                    "t={t} g={g}: {} vs {}",
                    a[g],
                    b[g]
                );
            }
        }
    }
}
