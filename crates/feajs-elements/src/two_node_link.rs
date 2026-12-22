// SPDX-License-Identifier: MIT OR Apache-2.0
//! `TwoNodeLink` — 两节点连接单元（2D / 3D，按局部方向配单轴材料；M7-11）。
//!
//! 两节点 `i` / `j`（`i != j`，可重合——零长度连接语义，等价于 OpenSees `twoNodeLink`
//! `-shearDist 1.0`（3D 为 `-shearDist 1.0 1.0`）：不引入刚体臂/长度修正；与 OpenSees
//! 默认 `shearDist = 0.5` 的转动-平动耦合不同，详见 spec §7）：
//! - 2D（`ndm = 2, ndf = 2 | 3`）：局部轴 `x` 由 `orientation = [ux, uy]`（缺省取节点
//!   `j − i` 方向，长度 0 时 `[1, 0]`）；`y = [-x_y, x_x]`。槽位 0/1/2 = 局部 x 平动 /
//!   局部 y 平动 / 转动（`rz_j − rz_i`，仅 `ndf = 3`）。
//! - 3D（`ndm = 3, ndf = 6`）：局部轴 `x` 由 `orientation = [ux, uy, uz]`（缺省同上，长度 0 时
//!   `[1, 0, 0]`）；`z = normalize(vecxz − (vecxz·x)x)`、`y = z × x`（与 `beam3d.rs` 的
//!   `vecxz` 约定一致；默认 `vecxz = [0, 0, 1]`；与 x 平行 → `badArgs`）。槽位 0..2 = 局部
//!   x/y/z 平动，3..5 = 绕局部 x/y/z 的转动（`d_k = t_k · (θ_j − θ_i)`）。
//! - 每槽为 `Option<Box<dyn UniaxialMaterial>>`：`None`（JS `null`/缺省）表示该方向不耦合
//!   （`q = 0, k = 0`，不调用材料）；至少一个非 `None`；`d_k = t_k · (u_j − u_i)`，`q_k = σ_k(d_k)`，
//!   `K = Σ k_k b_k b_kᵀ`，节点 i 抗力 `−q_k t_k`、节点 j `+q_k t_k`（相对位移正伸长 → 拉力正）。
//! - `basic_force()` 长度 = 槽位数（`materials` 数组长度），无材料槽恒 `0`；
//!   `basic_deformation()` 长度 = 槽位数，**所有槽位（含无材料槽）保留几何投影**；
//!   `axial_force()` 仅槽 0 有材料时返回 `Some(q_0)`；`stress/strain/section_*` 为 `None`；
//!   单元自身无质量。
//!
//! 与 OpenSees `twoNodeLink` 3.8 黑盒对拍见 `docs/specs/M7-11-two-node-link.md` 与
//! `oracle/probes/probe_two_node_link.py`（clean-room：仅行为参考）。

use feajs_core::{ElemCtx, Element, FeaError, Matrix, StateValue, Tag, UniaxialMaterial, Vector};

use crate::state_util::{check_type, read_vec_exact};

/// 每槽局部变形 / 力 / 切线的缓存长度上界（最长 12 dof = 2×6）。
const MAX_DOF: usize = 12;

pub struct TwoNodeLink {
    tag: Tag,
    i: Tag,
    j: Tag,
    ndm: usize,
    ndf: usize,
    mats: Vec<Option<Box<dyn UniaxialMaterial>>>,
    /// 用户给定局部 x 向量（原始输入，未归一化；`None` = 缺省由节点坐标决定）。
    orientation: Option<[f64; 3]>,
    /// 3D 参考向量（`None` = 默认 `[0, 0, 1]`；2D 恒 `None`）。
    vecxz: Option<[f64; 3]>,
    /// 最近一次 `update` 的局部轴（行 = 局部 x/y/z）。
    axes: [[f64; 3]; 3],
    def: Vec<f64>,
    force: Vec<f64>,
    tan: Vec<f64>,
    c_def: Vec<f64>,
    c_force: Vec<f64>,
    c_tan: Vec<f64>,
}

/// 缩放归一化（先除以最大分量求模，避免大有限数平方/乘方溢出）；返回单位向量。
/// 非有限分量 → `nonFinite`；零向量或归一化后非有限 → `badArgs`。
fn normalized(tag: Tag, v: [f64; 3], ndm: usize, what: &str) -> Result<[f64; 3], FeaError> {
    let mut scale = 0.0f64;
    for k in 0..ndm {
        if !v[k].is_finite() {
            return Err(FeaError::NonFinite(format!(
                "TwoNodeLink {tag}: {what} = {v:?}"
            )));
        }
        scale = scale.max(v[k].abs());
    }
    if scale == 0.0 {
        return Err(FeaError::bad_args(format!(
            "TwoNodeLink {tag}: {what} must be a non-zero vector"
        )));
    }
    let mut out = [0.0f64; 3];
    let mut s2 = 0.0f64;
    for k in 0..ndm {
        out[k] = v[k] / scale;
        s2 += out[k] * out[k];
    }
    let l = s2.sqrt();
    if !l.is_finite() || l <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "TwoNodeLink {tag}: {what} must be a non-zero vector"
        )));
    }
    for out_k in out.iter_mut().take(ndm) {
        *out_k /= l;
        if !out_k.is_finite() {
            return Err(FeaError::NonFinite(format!(
                "TwoNodeLink {tag}: {what} = {v:?}"
            )));
        }
    }
    Ok(out)
}

/// 3D 局部轴校验与构造：`x` 已单位化；`vecxz` 为 z 参考向量（内部缩放归一化，避免大有限数
/// 溢出）。返回 `[x, y, z]`：`z = normalize(vecxz − (vecxz·x)x)`、`y = z × x`（与 `beam3d.rs`
/// 一致）；`vecxz` 与 x 平行（`‖z‖ ≤ 1e-10`）→ `badArgs`。
pub fn axes_3d(tag: Tag, x: [f64; 3], vecxz: [f64; 3]) -> Result<[[f64; 3]; 3], FeaError> {
    let u = normalized(tag, vecxz, 3, "vecxz")?;
    let vx = u[0] * x[0] + u[1] * x[1] + u[2] * x[2];
    let mut z = [u[0] - vx * x[0], u[1] - vx * x[1], u[2] - vx * x[2]];
    let zn = (z[0] * z[0] + z[1] * z[1] + z[2] * z[2]).sqrt();
    if zn <= 1e-10 {
        return Err(FeaError::bad_args(format!(
            "TwoNodeLink {tag}: vecxz is parallel to the local x axis"
        )));
    }
    z = [z[0] / zn, z[1] / zn, z[2] / zn];
    if z.iter().any(|c| !c.is_finite()) {
        return Err(FeaError::bad_args(format!(
            "TwoNodeLink {tag}: vecxz is parallel to the local x axis"
        )));
    }
    let y = [
        z[1] * x[2] - z[2] * x[1],
        z[2] * x[0] - z[0] * x[2],
        z[0] * x[1] - z[1] * x[0],
    ];
    Ok([x, y, z])
}

/// 缺省局部 x：节点 `j − i` 方向（长度 > 0）否则 `[1, 0, 0]`；缩放归一化避免大坐标溢出。
pub fn default_x(tag: Tag, pi: &[f64], pj: &[f64], ndm: usize) -> Result<[f64; 3], FeaError> {
    if pi.len() < ndm || pj.len() < ndm {
        return Err(FeaError::bad_args(format!(
            "TwoNodeLink {tag}: node coordinates have fewer than {ndm} components"
        )));
    }
    let mut d = [0.0f64; 3];
    let mut scale = 0.0f64;
    for k in 0..ndm {
        let dk = pj[k] - pi[k];
        if !dk.is_finite() {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink {tag}: node coordinates produce a non-finite direction"
            )));
        }
        d[k] = dk;
        scale = scale.max(dk.abs());
    }
    if scale == 0.0 {
        return Ok([1.0, 0.0, 0.0]);
    }
    let mut s2 = 0.0f64;
    for dk in d.iter_mut().take(ndm) {
        *dk /= scale;
        s2 += *dk * *dk;
    }
    let l = s2.sqrt();
    if !l.is_finite() || l <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "TwoNodeLink {tag}: node coordinates produce a non-finite direction"
        )));
    }
    for dk in d.iter_mut().take(ndm) {
        *dk /= l;
        if !dk.is_finite() {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink {tag}: node coordinates produce a non-finite direction"
            )));
        }
    }
    Ok(d)
}

impl TwoNodeLink {
    /// 构造（校验：`i != j`；`(ndm, ndf) ∈ {(2,2), (2,3), (3,6)}`；`materials` 非空、长度 ≤ ndf、
    /// 至少一个非 `None`；`orientation` 有限且非零（缩放归一化）；3D `vecxz` 有限非零且（给定
    /// orientation 时）不与 x 平行；2D 不接受 `vecxz`）。缺省方向与有效 `vecxz` 的平行校验在
    /// 节点坐标可用时由 [`TwoNodeLink::validate_axes`] 完成（创建/快照恢复入口调用）。失败不改状态。
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        tag: Tag,
        i: Tag,
        j: Tag,
        ndm: usize,
        ndf: usize,
        mats: Vec<Option<Box<dyn UniaxialMaterial>>>,
        orientation: Option<[f64; 3]>,
        vecxz: Option<[f64; 3]>,
    ) -> Result<Self, FeaError> {
        if i == j {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink {tag}: i and j must be different nodes"
            )));
        }
        let ok = matches!((ndm, ndf), (2, 2) | (2, 3) | (3, 6));
        if !ok {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink {tag}: requires (ndm=2, ndf=2|3) or (ndm=3, ndf=6), got ndm={ndm}, ndf={ndf}"
            )));
        }
        if mats.is_empty() {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink {tag}: materials must not be empty"
            )));
        }
        if mats.len() > ndf {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink {tag}: too many material slots ({} > ndf {ndf})",
                mats.len()
            )));
        }
        if mats.iter().all(|m| m.is_none()) {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink {tag}: at least one material slot must be non-null"
            )));
        }
        if ndm == 2 {
            if vecxz.is_some() {
                return Err(FeaError::bad_args(format!(
                    "TwoNodeLink {tag}: vecxz is only valid for 3D models"
                )));
            }
        } else if let Some(v) = vecxz {
            normalized(tag, v, 3, "vecxz")?;
        }
        if let Some(v) = orientation {
            let x = normalized(tag, v, ndm, "orientation")?;
            if ndm == 3 {
                // 与有效 vecxz（缺省 [0, 0, 1]）校验非平行
                axes_3d(tag, x, vecxz.unwrap_or([0.0, 0.0, 1.0]))?;
            }
        }
        let n = mats.len();
        Ok(Self {
            tag,
            i,
            j,
            ndm,
            ndf,
            mats,
            orientation,
            vecxz,
            axes: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
            def: vec![0.0; n],
            force: vec![0.0; n],
            tan: vec![0.0; n],
            c_def: vec![0.0; n],
            c_force: vec![0.0; n],
            c_tan: vec![0.0; n],
        })
    }

    /// 当前槽位变形（长度 = 槽位数）。
    pub fn deformations(&self) -> &[f64] {
        &self.def
    }

    /// 当前槽位基本力（长度 = 槽位数）。
    pub fn forces(&self) -> &[f64] {
        &self.force
    }

    /// 槽位数（`materials` 数组长度）。
    pub fn num_slots(&self) -> usize {
        self.mats.len()
    }

    fn require_model(&self, ctx: &ElemCtx) -> Result<(), FeaError> {
        if ctx.ndm != self.ndm || ctx.ndf != self.ndf {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink {}: requires ndm={}, ndf={} (got ndm={}, ndf={})",
                self.tag, self.ndm, self.ndf, ctx.ndm, ctx.ndf
            )));
        }
        Ok(())
    }

    /// 用节点坐标解析局部轴并校验（创建与快照恢复入口在节点坐标可用时调用）：`orientation`
    /// 缺省取 `p_j − p_i`（重合回退 `[1,0]` / `[1,0,0]`）；3D 以有效 `vecxz`（缺省 `[0,0,1]`）
    /// 校验非零/非平行；2D 返回 `[x, y, z]`（y 为 x 逆时针 90°）。平行 → `badArgs`。
    pub fn validate_axes(&self, pi: &[f64], pj: &[f64]) -> Result<[[f64; 3]; 3], FeaError> {
        let x = match self.orientation {
            Some(v) => normalized(self.tag, v, self.ndm, "orientation")?,
            None => default_x(self.tag, pi, pj, self.ndm)?,
        };
        if self.ndm == 2 {
            Ok([x, [-x[1], x[0], 0.0], [0.0, 0.0, 1.0]])
        } else {
            axes_3d(self.tag, x, self.vecxz.unwrap_or([0.0, 0.0, 1.0]))
        }
    }

    /// 局部轴 `[x, y, z]`（由 `orientation` 或节点坐标 + `vecxz`；节点缺失 → `NotFound`）。
    fn axes(&self, ctx: &ElemCtx) -> Result<[[f64; 3]; 3], FeaError> {
        let ni = ctx.nodes.get(&self.i).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.i,
        })?;
        let nj = ctx.nodes.get(&self.j).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.j,
        })?;
        self.validate_axes(&ni.coords, &nj.coords)
    }

    /// 槽 k 的线性行向量 `b_k`（长度 `num_dof()`）：`d_k = b_k · u`；i 侧 −，j 侧 +。
    fn slot_row(&self, k: usize, b: &mut [f64; MAX_DOF]) {
        for v in b.iter_mut() {
            *v = 0.0;
        }
        if k < self.ndm {
            let t = self.axes[k];
            for a in 0..self.ndm {
                b[a] = -t[a];
                b[self.ndf + a] = t[a];
            }
        } else if self.ndm == 2 {
            // 2D 转动槽（k = 2，ndf = 3）：全局 rz 差
            b[2] = -1.0;
            b[self.ndf + 2] = 1.0;
        } else {
            let t = self.axes[k - 3];
            for a in 0..3 {
                b[3 + a] = -t[a];
                b[self.ndf + 3 + a] = t[a];
            }
        }
    }
}

impl Clone for TwoNodeLink {
    fn clone(&self) -> Self {
        Self {
            tag: self.tag,
            i: self.i,
            j: self.j,
            ndm: self.ndm,
            ndf: self.ndf,
            mats: self
                .mats
                .iter()
                .map(|m| m.as_ref().map(|m| m.clone_box()))
                .collect(),
            orientation: self.orientation,
            vecxz: self.vecxz,
            axes: self.axes,
            def: self.def.clone(),
            force: self.force.clone(),
            tan: self.tan.clone(),
            c_def: self.c_def.clone(),
            c_force: self.c_force.clone(),
            c_tan: self.c_tan.clone(),
        }
    }
}

impl Element for TwoNodeLink {
    fn type_name(&self) -> &'static str {
        "TwoNodeLink"
    }

    fn tag(&self) -> Tag {
        self.tag
    }

    fn node_tags(&self) -> Vec<Tag> {
        vec![self.i, self.j]
    }

    fn num_dof(&self) -> usize {
        2 * self.ndf
    }

    fn update(&mut self, ctx: &mut ElemCtx) -> Result<(), FeaError> {
        self.require_model(ctx)?;
        let axes = self.axes(ctx)?;
        let ni = ctx.nodes.get(&self.i).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.i,
        })?;
        let nj = ctx.nodes.get(&self.j).ok_or(FeaError::NotFound {
            kind: "node",
            tag: self.j,
        })?;
        let mut du = [0.0f64; 3];
        for k in 0..self.ndm {
            du[k] = nj.disp[k] - ni.disp[k];
        }
        let mut dth = [0.0f64; 3];
        if self.ndf == 3 {
            dth[2] = nj.disp[2] - ni.disp[2];
        } else if self.ndf == 6 {
            for k in 0..3 {
                dth[k] = nj.disp[3 + k] - ni.disp[3 + k];
            }
        }
        self.axes = axes;
        for k in 0..self.mats.len() {
            let d = if k < self.ndm {
                let t = axes[k];
                t[0] * du[0] + t[1] * du[1] + t[2] * du[2]
            } else if self.ndm == 2 {
                dth[2]
            } else {
                let t = axes[k - 3];
                t[0] * dth[0] + t[1] * dth[1] + t[2] * dth[2]
            };
            self.def[k] = d;
            if let Some(m) = self.mats[k].as_mut() {
                m.set_trial_strain(d, 0.0)?;
                self.force[k] = m.stress();
                self.tan[k] = m.tangent();
            } else {
                self.force[k] = 0.0;
                self.tan[k] = 0.0;
            }
        }
        Ok(())
    }

    fn tangent_stiff(&mut self, ctx: &mut ElemCtx, out: &mut Matrix) -> Result<(), FeaError> {
        self.require_model(ctx)?;
        let ndof = self.num_dof();
        if out.rows() != ndof || out.cols() != ndof {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink {}: tangent_stiff expects a {ndof}x{ndof} matrix, got {}x{}",
                self.tag,
                out.rows(),
                out.cols()
            )));
        }
        out.zero();
        let mut b = [0.0f64; MAX_DOF];
        for k in 0..self.mats.len() {
            if self.mats[k].is_none() {
                continue;
            }
            let kk = self.tan[k];
            if kk == 0.0 {
                continue;
            }
            self.slot_row(k, &mut b);
            for r in 0..ndof {
                if b[r] == 0.0 {
                    continue;
                }
                for c in 0..ndof {
                    if b[c] != 0.0 {
                        out[r][c] += kk * b[r] * b[c];
                    }
                }
            }
        }
        Ok(())
    }

    fn resisting_force(&mut self, ctx: &mut ElemCtx, out: &mut Vector) -> Result<(), FeaError> {
        self.require_model(ctx)?;
        let ndof = self.num_dof();
        if out.len() != ndof {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink {}: resisting_force expects a vector of len {ndof}, got {}",
                self.tag,
                out.len()
            )));
        }
        out.zero();
        let mut b = [0.0f64; MAX_DOF];
        for k in 0..self.mats.len() {
            if self.mats[k].is_none() {
                continue;
            }
            let q = self.force[k];
            if q == 0.0 {
                continue;
            }
            self.slot_row(k, &mut b);
            for r in 0..ndof {
                let v = out[r] + q * b[r];
                out[r] = if v == 0.0 { 0.0 } else { v };
            }
        }
        Ok(())
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        for m in self.mats.iter_mut().flatten() {
            m.commit_state()?;
        }
        self.c_def.clone_from(&self.def);
        self.c_force.clone_from(&self.force);
        self.c_tan.clone_from(&self.tan);
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        for m in self.mats.iter_mut().flatten() {
            m.revert_to_last_commit()?;
        }
        self.def.clone_from(&self.c_def);
        self.force.clone_from(&self.c_force);
        self.tan.clone_from(&self.c_tan);
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        for m in self.mats.iter_mut().flatten() {
            m.revert_to_start()?;
        }
        let n = self.mats.len();
        self.def = vec![0.0; n];
        self.force = vec![0.0; n];
        self.tan = vec![0.0; n];
        self.c_def = vec![0.0; n];
        self.c_force = vec![0.0; n];
        self.c_tan = vec![0.0; n];
        Ok(())
    }

    fn axial_force(&self) -> Option<f64> {
        if self.mats.first().map(|m| m.is_some()).unwrap_or(false) {
            Some(self.force[0])
        } else {
            None
        }
    }

    fn basic_force(&self) -> Option<Vec<f64>> {
        Some(self.force.clone())
    }

    fn basic_deformation(&self) -> Option<Vec<f64>> {
        Some(self.def.clone())
    }

    fn has_mass(&self) -> bool {
        false
    }

    fn clone_box(&self) -> Box<dyn Element> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        let mut mats = Vec::with_capacity(self.mats.len());
        for m in &self.mats {
            mats.push(match m {
                Some(m) => m.snapshot()?,
                None => StateValue::null(),
            });
        }
        let orientation = match self.orientation {
            Some(v) => StateValue::f64s(&v[..self.ndm]),
            None => StateValue::null(),
        };
        let vecxz = match self.vecxz {
            Some(v) => StateValue::f64s(&v),
            None => StateValue::null(),
        };
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("TwoNodeLink")),
            ("tag", StateValue::int(self.tag as i64)),
            ("i", StateValue::int(self.i as i64)),
            ("j", StateValue::int(self.j as i64)),
            ("materials", StateValue::Arr(mats)),
            ("orientation", orientation),
            ("vecxz", vecxz),
            (
                "state",
                StateValue::obj(vec![
                    ("deformation", StateValue::f64s(&self.def)),
                    ("force", StateValue::f64s(&self.force)),
                    ("tangent", StateValue::f64s(&self.tan)),
                    ("cDeformation", StateValue::f64s(&self.c_def)),
                    ("cForce", StateValue::f64s(&self.c_force)),
                    ("cTangent", StateValue::f64s(&self.c_tan)),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys(
            "TwoNodeLink snapshot",
            &[
                "type",
                "tag",
                "i",
                "j",
                "materials",
                "orientation",
                "vecxz",
                "state",
            ],
        )?;
        let mat_arr = snapshot.req_arr("materials")?;
        if mat_arr.len() != self.mats.len() {
            return Err(FeaError::bad_args(format!(
                "TwoNodeLink materials: expected {} slots, got {}",
                self.mats.len(),
                mat_arr.len()
            )));
        }
        for (k, (slot, sv)) in self.mats.iter_mut().zip(mat_arr.iter()).enumerate() {
            match slot {
                Some(m) => {
                    if matches!(sv, StateValue::Null) {
                        return Err(FeaError::bad_args(format!(
                            "TwoNodeLink material slot {k}: snapshot is null"
                        )));
                    }
                    let what = format!("TwoNodeLink material slot {k}");
                    check_type(sv, m.type_name(), &what)?;
                    m.restore_state(sv)?;
                }
                None => {
                    if !matches!(sv, StateValue::Null) {
                        return Err(FeaError::bad_args(format!(
                            "TwoNodeLink material slot {k}: snapshot must be null"
                        )));
                    }
                }
            }
        }
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "TwoNodeLink state",
            &[
                "deformation",
                "force",
                "tangent",
                "cDeformation",
                "cForce",
                "cTangent",
            ],
        )?;
        let n = self.mats.len();
        let def = read_vec_exact(st.req("deformation")?, "TwoNodeLink deformation", n)?;
        let force = read_vec_exact(st.req("force")?, "TwoNodeLink force", n)?;
        let tan = read_vec_exact(st.req("tangent")?, "TwoNodeLink tangent", n)?;
        let c_def = read_vec_exact(st.req("cDeformation")?, "TwoNodeLink cDeformation", n)?;
        let c_force = read_vec_exact(st.req("cForce")?, "TwoNodeLink cForce", n)?;
        let c_tan = read_vec_exact(st.req("cTangent")?, "TwoNodeLink cTangent", n)?;
        // null 材料槽位不耦合：力/切线缓存必须恒 0（deformation/cDeformation 保留几何投影，允许非零）
        for k in 0..n {
            if self.mats[k].is_none()
                && (force[k] != 0.0 || tan[k] != 0.0 || c_force[k] != 0.0 || c_tan[k] != 0.0)
            {
                return Err(FeaError::bad_args(format!(
                    "TwoNodeLink null material slot {k}: force/tangent/cForce/cTangent must be 0"
                )));
            }
        }
        self.def = def;
        self.force = force;
        self.tan = tan;
        self.c_def = c_def;
        self.c_force = c_force;
        self.c_tan = c_tan;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    #![allow(clippy::needless_range_loop)]
    use super::*;
    use feajs_core::{Node, NodeMap};
    use feajs_materials::Elastic;

    fn nodes(coords2: [f64; 2], ndf: usize) -> NodeMap {
        let mut m = NodeMap::default();
        m.insert(1, Node::new(1, vec![0.0, 0.0], ndf));
        m.insert(2, Node::new(2, coords2.to_vec(), ndf));
        m
    }

    fn elastic(e: f64) -> Option<Box<dyn UniaxialMaterial>> {
        Some(Box::new(Elastic::new(e).unwrap()))
    }

    #[test]
    fn two_d_case_two_slots_rotation_and_shear() {
        let mut ns = nodes([0.0, 0.0], 2);
        ns.get_mut(&2).unwrap().disp = vec![0.005, 0.002];
        let mut el = TwoNodeLink::new(
            1,
            1,
            2,
            2,
            2,
            vec![elastic(1000.0), elastic(500.0)],
            Some([0.6, 0.8, 0.0]),
            None,
        )
        .unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut ns,
            ndm: 2,
            ndf: 2,
        };
        el.update(&mut ctx).unwrap();
        // d0 = 0.6*0.005 + 0.8*0.002 = 0.0046; d1 = -0.8*0.005 + 0.6*0.002 = -0.0028
        assert!((el.deformations()[0] - 0.0046).abs() < 1e-15);
        assert!((el.deformations()[1] + 0.0028).abs() < 1e-15);
        assert!((el.forces()[0] - 4.6).abs() < 1e-12);
        assert!((el.forces()[1] + 1.4).abs() < 1e-12);
        let mut k = Matrix::zeros(4, 4);
        el.tangent_stiff(&mut ctx, &mut k).unwrap();
        // K = 1000 x xᵀ + 500 y yᵀ with x=(0.6,0.8), y=(-0.8,0.6)
        let k00 = 1000.0 * 0.36 + 500.0 * 0.64;
        let k01 = 1000.0 * 0.48 + 500.0 * (-0.48);
        let k11 = 1000.0 * 0.64 + 500.0 * 0.36;
        assert!((k[0][0] - k00).abs() < 1e-9);
        assert!((k[0][1] - k01).abs() < 1e-9);
        assert!((k[1][1] - k11).abs() < 1e-9);
        assert!((k[0][2] + k00).abs() < 1e-9);
        let mut f = Vector::zeros(4);
        el.resisting_force(&mut ctx, &mut f).unwrap();
        // f_i = -(q0 x + q1 y) = -(4.6*(0.6,0.8) + (-1.4)*(-0.8,0.6))
        let fx = -(4.6 * 0.6 + -1.4 * -0.8);
        let fy = -(4.6 * 0.8 + -1.4 * 0.6);
        assert!((f[0] - fx).abs() < 1e-12);
        assert!((f[1] - fy).abs() < 1e-12);
        assert!((f[2] + fx).abs() < 1e-12);
        assert!((f[3] + fy).abs() < 1e-12);
        assert!(el.axial_force().is_some());
        assert_eq!(el.basic_force().unwrap().len(), 2);
    }

    #[test]
    fn two_d_rotation_slot_and_3d_rotations() {
        let mut ns = nodes([0.0, 0.0], 3);
        ns.get_mut(&2).unwrap().disp = vec![0.0, 0.0, 0.02];
        let mut el =
            TwoNodeLink::new(1, 1, 2, 2, 3, vec![None, None, elastic(300.0)], None, None).unwrap();
        assert!(el.axial_force().is_none());
        let mut ctx = ElemCtx {
            nodes: &mut ns,
            ndm: 2,
            ndf: 3,
        };
        el.update(&mut ctx).unwrap();
        assert_eq!(el.basic_force().unwrap(), vec![0.0, 0.0, 6.0]);
        assert_eq!(el.basic_deformation().unwrap(), vec![0.0, 0.0, 0.02]);
        // 3D: local x=(0,0,1), vecxz=(-1,0,0) → y=(0,1,0), z=(-1,0,0)
        let mut ns3 = NodeMap::default();
        ns3.insert(1, Node::new(1, vec![0.0, 0.0, 0.0], 6));
        ns3.insert(2, Node::new(2, vec![0.0, 0.0, 0.0], 6));
        ns3.get_mut(&2).unwrap().disp = vec![0.01, 0.02, 0.03, 0.01, 0.02, 0.03];
        let mut el3 = TwoNodeLink::new(
            1,
            1,
            2,
            3,
            6,
            vec![
                elastic(100.0),
                elastic(200.0),
                elastic(300.0),
                elastic(400.0),
                elastic(500.0),
                elastic(600.0),
            ],
            Some([0.0, 0.0, 1.0]),
            Some([-1.0, 0.0, 0.0]),
        )
        .unwrap();
        let mut ctx3 = ElemCtx {
            nodes: &mut ns3,
            ndm: 3,
            ndf: 6,
        };
        el3.update(&mut ctx3).unwrap();
        let d = el3.deformations();
        assert!((d[0] - 0.03).abs() < 1e-15);
        assert!((d[1] - 0.02).abs() < 1e-15);
        assert!((d[2] + 0.01).abs() < 1e-15);
        assert!((d[3] - 0.03).abs() < 1e-15);
        assert!((d[4] - 0.02).abs() < 1e-15);
        assert!((d[5] + 0.01).abs() < 1e-15);
        let f = el3.forces();
        assert!((f[3] - 12.0).abs() < 1e-12);
        assert!((f[5] + 6.0).abs() < 1e-12);
    }

    #[test]
    fn validation_errors_and_snapshot_roundtrip() {
        let bad = |mats, ori, vx| TwoNodeLink::new(1, 1, 2, 2, 2, mats, ori, vx);
        assert!(matches!(bad(vec![], None, None), Err(FeaError::BadArgs(_))));
        assert!(matches!(
            bad(vec![None, None], None, None),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            bad(vec![elastic(1.0), elastic(2.0), elastic(3.0)], None, None),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            TwoNodeLink::new(
                1,
                1,
                2,
                2,
                2,
                vec![elastic(1.0)],
                Some([f64::NAN, 0.0, 0.0]),
                None
            ),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            bad(vec![elastic(1.0)], Some([0.0, 0.0, 0.0]), None),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            bad(vec![elastic(1.0)], None, Some([0.0, 1.0, 0.0])),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            TwoNodeLink::new(1, 1, 1, 2, 2, vec![elastic(1.0)], None, None),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            TwoNodeLink::new(
                1,
                1,
                2,
                3,
                6,
                vec![elastic(1.0), elastic(2.0)],
                Some([0.0, 0.0, 1.0]),
                Some([0.0, 0.0, 2.0])
            ),
            Err(FeaError::BadArgs(_))
        ));

        let mut ns = nodes([0.0, 0.0], 2);
        ns.get_mut(&2).unwrap().disp = vec![0.01, 0.0];
        let mut el = TwoNodeLink::new(
            1,
            1,
            2,
            2,
            2,
            vec![elastic(100.0), None],
            Some([1.0, 0.0, 0.0]),
            None,
        )
        .unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut ns,
            ndm: 2,
            ndf: 2,
        };
        el.update(&mut ctx).unwrap();
        el.commit_state().unwrap();
        let snap = el.snapshot().unwrap();
        let mut el2 = TwoNodeLink::new(
            1,
            1,
            2,
            2,
            2,
            vec![elastic(100.0), None],
            Some([1.0, 0.0, 0.0]),
            None,
        )
        .unwrap();
        el2.restore_state(&snap).unwrap();
        assert_eq!(el2.snapshot().unwrap(), snap);
        assert_eq!(el2.basic_force().unwrap(), vec![1.0, 0.0]);
    }

    fn set_state_field(v: &mut StateValue, key: &str, val: StateValue) -> bool {
        if let StateValue::Obj(pairs) = v {
            if let Some((_, slot)) = pairs.iter_mut().find(|(k, _)| k == key) {
                *slot = val;
                return true;
            }
        }
        false
    }

    #[test]
    fn axes_validation_scaled_norm_and_parallel_default() {
        // 大有限数缩放归一化：与同方向普通向量等价（不误判平行/不产生零刚度）
        let big = normalized(1, [1e308, 1e308, 0.0], 2, "orientation").unwrap();
        let small = normalized(1, [1.0, 1.0, 0.0], 2, "orientation").unwrap();
        assert!((big[0] - small[0]).abs() < 1e-15);
        assert!((big[1] - small[1]).abs() < 1e-15);
        let a = axes_3d(1, [0.0, 0.0, 1.0], [1e308, 1e308, 0.0]).unwrap();
        let b = axes_3d(1, [0.0, 0.0, 1.0], [1.0, 1.0, 0.0]).unwrap();
        for k in 0..3 {
            for c in 0..3 {
                assert!((a[k][c] - b[k][c]).abs() < 1e-15, "axis {k}[{c}]");
            }
        }
        // 3D 缺省方向沿 z + 缺省 vecxz=[0,0,1] 平行 → badArgs；沿 x 合法
        let el = TwoNodeLink::new(1, 1, 2, 3, 6, vec![elastic(100.0)], None, None).unwrap();
        assert!(matches!(
            el.validate_axes(&[0.0, 0.0, 0.0], &[0.0, 0.0, 2.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(el.validate_axes(&[0.0, 0.0, 0.0], &[2.0, 0.0, 0.0]).is_ok());
        // 2D 大有限数 orientation 与普通方向等价
        let e2 = TwoNodeLink::new(
            1,
            1,
            2,
            2,
            2,
            vec![elastic(100.0), elastic(200.0)],
            Some([1e308, 1e308, 0.0]),
            None,
        )
        .unwrap();
        let ax = e2.validate_axes(&[0.0, 0.0], &[0.0, 0.0]).unwrap();
        assert!((ax[0][0] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-15);
        assert!((ax[0][1] - std::f64::consts::FRAC_1_SQRT_2).abs() < 1e-15);
    }

    #[test]
    fn null_slot_state_must_be_zero_on_restore() {
        let mut ns = nodes([0.0, 0.0], 2);
        let mut el = TwoNodeLink::new(
            1,
            1,
            2,
            2,
            2,
            vec![elastic(100.0), None],
            Some([1.0, 0.0, 0.0]),
            None,
        )
        .unwrap();
        let mut ctx = ElemCtx {
            nodes: &mut ns,
            ndm: 2,
            ndf: 2,
        };
        el.update(&mut ctx).unwrap();
        let snap = el.snapshot().unwrap();
        for (field, val) in [
            ("force", 7.0),
            ("tangent", 9.0),
            ("cForce", 7.0),
            ("cTangent", 9.0),
        ] {
            let mut bad = snap.clone();
            let mut st = bad.get("state").unwrap().clone();
            let mut arr = match st.get(field).unwrap() {
                StateValue::Arr(a) => a.clone(),
                _ => panic!("state.{field} must be an array"),
            };
            arr[1] = StateValue::num(val);
            assert!(set_state_field(&mut st, field, StateValue::Arr(arr)));
            assert!(set_state_field(&mut bad, "state", st));
            let mut el2 = TwoNodeLink::new(
                1,
                1,
                2,
                2,
                2,
                vec![elastic(100.0), None],
                Some([1.0, 0.0, 0.0]),
                None,
            )
            .unwrap();
            assert!(
                matches!(el2.restore_state(&bad), Err(FeaError::BadArgs(_))),
                "state.{field}[1] = {val} must be rejected"
            );
        }

        // 正例：空槽 deformation/cDeformation 保留几何投影（可非零），force/tangent 为 0，往返通过
        let mut ns2 = nodes([0.0, 0.0], 2);
        ns2.get_mut(&2).unwrap().disp = vec![0.0, 2.0 / 180.0];
        let mut el3 = TwoNodeLink::new(
            1,
            1,
            2,
            2,
            2,
            vec![None, elastic(500.0)],
            Some([0.6, 0.8, 0.0]),
            None,
        )
        .unwrap();
        let mut ctx2 = ElemCtx {
            nodes: &mut ns2,
            ndm: 2,
            ndf: 2,
        };
        el3.update(&mut ctx2).unwrap();
        el3.commit_state().unwrap();
        let snap3 = el3.snapshot().unwrap();
        let mut el4 = TwoNodeLink::new(
            1,
            1,
            2,
            2,
            2,
            vec![None, elastic(500.0)],
            Some([0.6, 0.8, 0.0]),
            None,
        )
        .unwrap();
        el4.restore_state(&snap3).unwrap();
        assert_eq!(el4.snapshot().unwrap(), snap3);
        assert!((el4.basic_deformation().unwrap()[0] - 0.8 * 2.0 / 180.0).abs() < 1e-15);
        assert_eq!(el4.basic_force().unwrap()[0], 0.0);
    }
}
