// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Domain`：对象 arena（节点 / 单元）+ `ndm` / `ndf` + `stamp`。
//!
//! 0.1 阶段用 `BTreeMap<Tag, …>`：按 tag 排序迭代（== plain 编号顺序），
//! 足够小且可复现。M1 之后若性能需要再换 `slotmap`。

use std::collections::BTreeMap;

use crate::{Element, FeaError, FxHashMap, Node, Tag};

/// 节点表（M3-08：FxHash；整数 tag 键的内部热表，顺序无关，迭代一律走 `node_order()`）。
pub type NodeMap = FxHashMap<Tag, Node>;

/// 刚性隔板约束（M4-03）：`axis` 为平面法向轴（0 = x / yz 平面、1 = y / xz 平面、
/// 2 = z / xy 平面）；`master` 为主节点，`slaves` 为同平面从节点。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Diaphragm {
    /// 法向轴（0-based：0=x, 1=y, 2=z）。
    pub axis: usize,
    /// 主节点 tag。
    pub master: Tag,
    /// 从节点 tag 列表（非空、互异、不含主节点）。
    pub slaves: Vec<Tag>,
}

/// 约束求解方法（M7-15）：默认主从变换（M7-09）；`Penalty { alpha }` 为罚函数法。
/// 同一模型中不可混用（全部 transform 或全部 penalty；`rigidDiaphragm` 仅 transform）。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum ConstraintMethod {
    /// 主从变换 `u_full = T·u_retained`（默认）。
    #[default]
    Transformation,
    /// 罚函数法：每约束行 `g(u) = bᵀu`，罚能 `½·α·g²`，罚力 `f_pen = α·g·b`，
    /// 罚切线 `K_pen = α·b bᵀ`。
    Penalty {
        /// 罚参数（有限且 `> 0`；JS 缺省 `1e8`）。
        alpha: f64,
    },
}

impl ConstraintMethod {
    /// 罚参数缺省值（`method: "penalty"` 未给 `alpha` 时）。
    pub const DEFAULT_PENALTY_ALPHA: f64 = 1e8;

    /// 构造罚函数方法并校验 `alpha`：非有限 → `nonFinite`；`<= 0` → `badArgs`。
    pub fn penalty(alpha: f64) -> Result<Self, FeaError> {
        if !alpha.is_finite() {
            return Err(FeaError::NonFinite(format!("penalty alpha = {alpha}")));
        }
        if alpha <= 0.0 {
            return Err(FeaError::bad_args(format!(
                "penalty alpha must be > 0, got {alpha}"
            )));
        }
        Ok(ConstraintMethod::Penalty { alpha })
    }

    /// 是否为罚函数法。
    pub fn is_penalty(&self) -> bool {
        matches!(self, ConstraintMethod::Penalty { .. })
    }

    /// 校验方法参数（公开字段直接注入时的防御）：`alpha` 非有限 → `nonFinite`；`<= 0` → `badArgs`。
    pub(crate) fn validate(&self) -> Result<(), FeaError> {
        if let ConstraintMethod::Penalty { alpha } = self {
            if !alpha.is_finite() {
                return Err(FeaError::NonFinite(format!("penalty alpha = {alpha}")));
            }
            if *alpha <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "penalty alpha must be > 0, got {alpha}"
                )));
            }
        }
        Ok(())
    }
}

/// 等自由度约束（M7-09）：从节点 `slave` 的内部 dof `dofs[k]`（0-based）与主节点 `master`
/// 的同号 dof 相等（`u_slave[d] = u_master[d]`）。`dofs` 非空、互异、按调用顺序保存（每项 `< ndf`）。
/// `method`（M7-15）：`Transformation`（默认）或 `Penalty { alpha }`。
#[derive(Clone, Debug, PartialEq)]
pub struct EqualDof {
    /// 主节点 tag。
    pub master: Tag,
    /// 从节点 tag（≠ `master`）。
    pub slave: Tag,
    /// 被约束的 dof 索引（0-based，非空、互异、`< ndf`）。
    pub dofs: Vec<usize>,
    /// 求解方法（M7-15；默认 `Transformation`）。
    pub method: ConstraintMethod,
}

/// 刚性连接类型（M7-09）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RigidLinkKind {
    /// 刚杆（`"bar"`）：从节点全部**平动** dof 等于主节点（`0..min(ndm, ndf)`），转动不约束。
    Bar,
    /// 刚梁（`"beam"`）：从节点全部 dof 按主节点刚体运动学（小转动）确定：
    /// 2D（`ndm=2, ndf=3`）`ux_s = ux_m − Δy·rz_m`、`uy_s = uy_m + Δx·rz_m`、`rz_s = rz_m`；
    /// 3D（`ndm=3, ndf=6`）`u_s = u_m + θ_m × Δx`、`θ_s = θ_m`。
    Beam,
}

/// 刚性连接约束（M7-09）：从节点 `slave` 的若干 dof 由主节点 `master` 的刚体运动学确定
/// （见 [`RigidLinkKind`]）。`method`（M7-15）：`Transformation`（默认）或 `Penalty { alpha }`。
#[derive(Clone, Debug, PartialEq)]
pub struct RigidLink {
    /// 连接类型（刚杆 / 刚梁）。
    pub kind: RigidLinkKind,
    /// 主节点 tag。
    pub master: Tag,
    /// 从节点 tag（≠ `master`）。
    pub slave: Tag,
    /// 求解方法（M7-15；默认 `Transformation`）。
    pub method: ConstraintMethod,
}

/// 刚性隔板从节点被约束的内部 dof（0-based）：axis 0（yz 平面）→ `uy,uz,rx`；
/// axis 1（xz 平面）→ `ux,uz,ry`；axis 2（xy 平面）→ `ux,uy,rz`。
pub fn diaphragm_slave_dofs(axis: usize) -> &'static [usize] {
    match axis {
        0 => &[1, 2, 3],
        1 => &[0, 2, 4],
        _ => &[0, 1, 5],
    }
}

/// 刚性连接从节点被约束的内部 dof（0-based）：
/// - `Bar`：平动 `0..min(ndm, ndf)`（2D → `ux,uy`；3D → `ux,uy,uz`；`ndf=2` → `ux,uy`），不约束转动；
/// - `Beam`：全部 `0..ndf`（2D `ndf=3` / 3D `ndf=6`，由创建校验保证）。
pub fn rigid_link_slave_dofs(kind: RigidLinkKind, ndm: usize, ndf: usize) -> Vec<usize> {
    match kind {
        RigidLinkKind::Bar => (0..ndm.min(ndf)).collect(),
        RigidLinkKind::Beam => (0..ndf).collect(),
    }
}

pub struct Domain {
    pub ndm: usize,
    pub ndf: usize,
    /// 节点表（M3-04 起 `HashMap`，M3-08 换 FxHash 以压低热路径查表常数）。
    pub nodes: NodeMap,
    pub elements: BTreeMap<Tag, Box<dyn Element>>,
    /// 刚性隔板约束（M4-03；静力求解用主从变换）。
    pub diaphragms: Vec<Diaphragm>,
    /// 等自由度约束（M7-09；静力求解与隔板共用主从变换）。
    pub equal_dofs: Vec<EqualDof>,
    /// 刚性连接约束（M7-09；静力求解与隔板共用主从变换）。
    pub rigid_links: Vec<RigidLink>,
    /// 结构改动计数（增删节点/单元/约束 → +1）。
    pub stamp: u64,
}

impl Clone for Domain {
    fn clone(&self) -> Self {
        Self {
            ndm: self.ndm,
            ndf: self.ndf,
            nodes: self.nodes.clone(),
            elements: self
                .elements
                .iter()
                .map(|(&tag, el)| (tag, el.clone_box()))
                .collect(),
            diaphragms: self.diaphragms.clone(),
            equal_dofs: self.equal_dofs.clone(),
            rigid_links: self.rigid_links.clone(),
            stamp: self.stamp,
        }
    }
}

impl Domain {
    pub fn new(ndm: usize, ndf: usize) -> Result<Self, FeaError> {
        if !(1..=3).contains(&ndm) {
            return Err(FeaError::bad_args(format!("ndm must be 1..=3, got {ndm}")));
        }
        if !(1..=6).contains(&ndf) {
            return Err(FeaError::bad_args(format!("ndf must be 1..=6, got {ndf}")));
        }
        Ok(Self {
            ndm,
            ndf,
            nodes: NodeMap::default(),
            elements: BTreeMap::new(),
            diaphragms: Vec::new(),
            equal_dofs: Vec::new(),
            rigid_links: Vec::new(),
            stamp: 0,
        })
    }

    /// 是否存在任何主从约束 / 罚约束（刚性隔板 / 等自由度 / 刚性连接，M7-09/M7-15）：
    /// 时程 / 特征值 / 模态阻尼 / 反应谱 / imposedMotion 据此返回 `unimplemented`。
    pub fn has_constraints(&self) -> bool {
        !self.diaphragms.is_empty() || !self.equal_dofs.is_empty() || !self.rigid_links.is_empty()
    }

    /// 是否存在变换法约束（刚性隔板，或 method = `Transformation` 的 equalDOF / rigidLink，M7-15）：
    /// 静力求解据此路由到主从变换 `u_full = T·u_retained`。
    pub fn has_transform_constraints(&self) -> bool {
        !self.diaphragms.is_empty()
            || self.equal_dofs.iter().any(|e| !e.method.is_penalty())
            || self.rigid_links.iter().any(|r| !r.method.is_penalty())
    }

    /// 是否存在罚函数约束（method = `Penalty` 的 equalDOF / rigidLink，M7-15）：
    /// 静力求解走罚函数路径（不消去自由度，切线/内力装配注入罚项）。
    pub fn has_penalty_constraints(&self) -> bool {
        self.equal_dofs.iter().any(|e| e.method.is_penalty())
            || self.rigid_links.iter().any(|r| r.method.is_penalty())
    }

    /// 方法混用校验（M7-15）：同一模型不允许 `Transformation` 与 `Penalty` 混用（隔板属变换法）。
    fn ensure_method_compatible(
        &self,
        what: &str,
        method: ConstraintMethod,
    ) -> Result<(), FeaError> {
        if method.is_penalty() {
            if self.has_transform_constraints() {
                return Err(FeaError::bad_args(format!(
                    "{what}: cannot mix transformation and penalty constraints in the same model (model already has transformation constraints / rigidDiaphragm)"
                )));
            }
        } else if self.has_penalty_constraints() {
            return Err(FeaError::bad_args(format!(
                "{what}: cannot mix transformation and penalty constraints in the same model (model already has penalty constraints)"
            )));
        }
        Ok(())
    }

    /// 添加节点。重复 tag → `badArgs`；坐标非有限 → `nonFinite`；长度≠ndm → `badArgs`。
    pub fn add_node(&mut self, tag: Tag, coords: Vec<f64>) -> Result<(), FeaError> {
        if self.nodes.contains_key(&tag) {
            return Err(FeaError::bad_args(format!("node tag {tag} already exists")));
        }
        if coords.len() != self.ndm {
            return Err(FeaError::bad_args(format!(
                "node {tag}: expected {} coordinates, got {}",
                self.ndm,
                coords.len()
            )));
        }
        if coords.iter().any(|c| !c.is_finite()) {
            return Err(FeaError::NonFinite(format!("node {tag} coordinate")));
        }
        self.nodes.insert(tag, Node::new(tag, coords, self.ndf));
        self.stamp += 1;
        Ok(())
    }

    /// 添加单元（`el.tag()` 是单元 tag）。重复 tag / 节点不存在 → 错误。
    pub fn add_element(&mut self, el: Box<dyn Element>) -> Result<Tag, FeaError> {
        let tag = el.tag();
        if self.elements.contains_key(&tag) {
            return Err(FeaError::bad_args(format!(
                "element tag {tag} already exists"
            )));
        }
        for nt in el.node_tags() {
            if !self.nodes.contains_key(&nt) {
                return Err(FeaError::NotFound {
                    kind: "node",
                    tag: nt,
                });
            }
        }
        self.elements.insert(tag, el);
        self.stamp += 1;
        Ok(tag)
    }

    /// 添加刚性隔板约束（M4-03）：要求模型 `ndm = 3, ndf = 6`；`axis` 0-based
    /// （0=x / yz 平面、1=y / xz 平面、2=z / xy 平面）；`master` 与 `slaves` 须存在，
    /// `slaves` 非空、互异、不含 `master`、不与其他隔板重复；所有节点沿 `axis` 的坐标
    /// 须与主节点相同（容差 `1e-9·尺度`），否则 `badArgs` 且错误消息提示不在同一平面。
    /// 成功写入并令 `stamp += 1`。
    pub fn add_diaphragm(
        &mut self,
        axis: usize,
        master: Tag,
        slaves: &[Tag],
    ) -> Result<(), FeaError> {
        if self.ndm != 3 || self.ndf != 6 {
            return Err(FeaError::bad_args(format!(
                "rigidDiaphragm requires ndm=3, ndf=6 (model has ndm={}, ndf={})",
                self.ndm, self.ndf
            )));
        }
        if self.has_penalty_constraints() {
            return Err(FeaError::bad_args(
                "rigidDiaphragm: cannot mix transformation and penalty constraints in the same model (rigidDiaphragm is transformation-only)",
            ));
        }
        if axis >= 3 {
            return Err(FeaError::bad_args(format!(
                "rigidDiaphragm: direction must be 1..=3 (x/y/z normal axis), got {}",
                axis + 1
            )));
        }
        if slaves.is_empty() {
            return Err(FeaError::bad_args(
                "rigidDiaphragm: requires at least one slave node",
            ));
        }
        let m = self.node(master)?;
        if m.coords.len() < 3 {
            return Err(FeaError::bad_args(format!(
                "rigidDiaphragm: master node {master} has fewer than 3 coordinates"
            )));
        }
        let m_coord = m.coords[axis];
        for (i, &s) in slaves.iter().enumerate() {
            if s == master {
                return Err(FeaError::bad_args(format!(
                    "rigidDiaphragm: master node {master} cannot also be a slave node"
                )));
            }
            for &prev in &slaves[..i] {
                if prev == s {
                    return Err(FeaError::bad_args(format!(
                        "rigidDiaphragm: duplicate slave node {s}"
                    )));
                }
            }
            for d in &self.diaphragms {
                if d.slaves.contains(&s) {
                    return Err(FeaError::bad_args(format!(
                        "rigidDiaphragm: node {s} is already a slave of another rigidDiaphragm"
                    )));
                }
            }
            // M7-09：隔板从节点被约束的 dof 不得已被 equalDOF / rigidLink 占用（同一从 dof 重复约束）
            self.ensure_slave_dofs_free("rigidDiaphragm", s, diaphragm_slave_dofs(axis))?;
            let n = self.node(s)?;
            if n.coords.len() < 3 {
                return Err(FeaError::bad_args(format!(
                    "rigidDiaphragm: slave node {s} has fewer than 3 coordinates"
                )));
            }
        }
        let mut scale = 1.0_f64.max(m_coord.abs());
        for &s in slaves {
            let n = self.node(s)?;
            scale = scale.max(n.coords[axis].abs());
        }
        let tol = 1e-9 * scale;
        for &s in slaves {
            let n = self.node(s)?;
            let c = n.coords[axis];
            if (c - m_coord).abs() > tol {
                return Err(FeaError::bad_args(format!(
                    "rigidDiaphragm: slave node {s} is not in the same plane as master node {master} (axis {} coordinate {} vs {}, diff {} > tol {})",
                    axis + 1,
                    c,
                    m_coord,
                    (c - m_coord).abs(),
                    tol
                )));
            }
        }
        self.diaphragms.push(Diaphragm {
            axis,
            master,
            slaves: slaves.to_vec(),
        });
        self.stamp += 1;
        Ok(())
    }

    /// 节点 `tag` 作为从节点已被某条约束（刚性隔板 / equalDOF / rigidLink）占用的内部 dof
    /// （0-based，升序去重）。创建新约束的「同一从 dof 不得重复约束」检测用。
    pub fn constrained_slave_dofs(&self, tag: Tag) -> Vec<usize> {
        let mut out: Vec<usize> = Vec::new();
        for d in &self.diaphragms {
            if d.slaves.contains(&tag) {
                out.extend_from_slice(diaphragm_slave_dofs(d.axis));
            }
        }
        for e in &self.equal_dofs {
            if e.slave == tag {
                out.extend_from_slice(&e.dofs);
            }
        }
        for r in &self.rigid_links {
            if r.slave == tag {
                out.extend(rigid_link_slave_dofs(r.kind, self.ndm, self.ndf));
            }
        }
        out.sort_unstable();
        out.dedup();
        out
    }

    /// 创建校验：`slave` 的 `dofs` 中任一项已被既有约束占用 → `badArgs`（消息含原因）。
    fn ensure_slave_dofs_free(
        &self,
        what: &str,
        slave: Tag,
        dofs: &[usize],
    ) -> Result<(), FeaError> {
        let used = self.constrained_slave_dofs(slave);
        for &d in dofs {
            if used.contains(&d) {
                return Err(FeaError::bad_args(format!(
                    "{what}: slave node {slave} dof {d} (0-based) is already constrained by another constraint (rigidDiaphragm/equalDOF/rigidLink): the same slave dof may be constrained only once"
                )));
            }
        }
        Ok(())
    }

    /// 创建校验：节点必须存在（M7-09 新约束：缺失 → `badArgs`，消息含 tag 与角色）。
    fn require_constraint_node(&self, what: &str, role: &str, tag: Tag) -> Result<(), FeaError> {
        if !self.nodes.contains_key(&tag) {
            return Err(FeaError::bad_args(format!(
                "{what}: {role} node {tag} does not exist"
            )));
        }
        Ok(())
    }

    /// 添加等自由度约束（M7-09）：从节点 `slave` 的内部 dof `dofs`（0-based）与主节点 `master`
    /// 的同号 dof 相等。等价于 `add_equal_dof_with(..., ConstraintMethod::Transformation)`。
    pub fn add_equal_dof(
        &mut self,
        master: Tag,
        slave: Tag,
        dofs: &[usize],
    ) -> Result<(), FeaError> {
        self.add_equal_dof_with(master, slave, dofs, ConstraintMethod::Transformation)
    }

    /// 添加等自由度约束（M7-09）：从节点 `slave` 的内部 dof `dofs`（0-based）与主节点 `master`
    /// 的同号 dof 相等；`method` = 求解方法（M7-15：变换法默认 / 罚函数法）。
    /// 创建校验（全部 `badArgs`，失败不改状态）：
    /// - `master` / `slave` 节点存在且 `master != slave`（自约束拒绝）；
    /// - `dofs` 非空、每项 `< ndf`、同一调用内不重复；
    /// - `slave` 的这些 dof 未被既有约束（`rigidDiaphragm` / `equalDOF` / `rigidLink`）占用
    ///   —— 同一从 dof 只允许被一条约束约束；
    /// - `method` 参数合法（`alpha` 有限且 `> 0`）；不可与不同 method 的既有约束混用（M7-15）；
    /// - 主从链（`A ← B ← C`）允许、变换法环在求解期由主从变换检测 → `badArgs`；主 dof 被固定时
    ///   从 dof 约束为 0（与隔板一致）；从 dof 已固定 → 求解期 `badArgs`（与隔板一致）。
    ///
    /// 成功写入并令 `stamp += 1`。
    pub fn add_equal_dof_with(
        &mut self,
        master: Tag,
        slave: Tag,
        dofs: &[usize],
        method: ConstraintMethod,
    ) -> Result<(), FeaError> {
        let what = "equalDOF";
        method.validate()?;
        self.ensure_method_compatible(what, method)?;
        self.require_constraint_node(what, "master", master)?;
        self.require_constraint_node(what, "slave", slave)?;
        if master == slave {
            return Err(FeaError::bad_args(format!(
                "{what}: master node {master} cannot be its own slave (self-constraint)"
            )));
        }
        if dofs.is_empty() {
            return Err(FeaError::bad_args(format!(
                "{what}: requires at least one dof (0-based dof indices)"
            )));
        }
        for (i, &d) in dofs.iter().enumerate() {
            if d >= self.ndf {
                return Err(FeaError::bad_args(format!(
                    "{what}: dof index {d} (0-based) out of range for ndf={}",
                    self.ndf
                )));
            }
            if dofs[..i].contains(&d) {
                return Err(FeaError::bad_args(format!(
                    "{what}: duplicate dof index {d} (0-based) in the same call"
                )));
            }
        }
        self.ensure_slave_dofs_free(what, slave, dofs)?;
        self.equal_dofs.push(EqualDof {
            master,
            slave,
            dofs: dofs.to_vec(),
            method,
        });
        self.stamp += 1;
        Ok(())
    }

    /// 添加刚性连接约束（M7-09）：见 [`RigidLinkKind`]。等价于
    /// `add_rigid_link_with(..., ConstraintMethod::Transformation)`。
    pub fn add_rigid_link(
        &mut self,
        kind: RigidLinkKind,
        master: Tag,
        slave: Tag,
    ) -> Result<(), FeaError> {
        self.add_rigid_link_with(kind, master, slave, ConstraintMethod::Transformation)
    }

    /// 添加刚性连接约束（M7-09）：见 [`RigidLinkKind`]；`method` = 求解方法（M7-15）。
    /// 创建校验（全部 `badArgs`，失败不改状态）：
    /// - `master` / `slave` 节点存在且 `master != slave`；
    /// - `Beam` 需要转动 dof：2D `ndm=2, ndf=3`（`rz`）或 3D `ndm=3, ndf=6`（`rx,ry,rz`）；
    ///   `ndf=2`（无转动）或其它组合 → `badArgs`；`Bar` 对任意 `ndm/ndf` 合法（只约束平动）；
    /// - `slave` 被约束的 dof（`Bar`：平动；`Beam`：全部 dof）未被既有约束占用；
    /// - `method` 参数合法（`alpha` 有限且 `> 0`）；不可与不同 method 的既有约束混用（M7-15）。
    ///
    /// 成功写入并令 `stamp += 1`。
    pub fn add_rigid_link_with(
        &mut self,
        kind: RigidLinkKind,
        master: Tag,
        slave: Tag,
        method: ConstraintMethod,
    ) -> Result<(), FeaError> {
        let what = match kind {
            RigidLinkKind::Bar => "rigidLink(\"bar\")",
            RigidLinkKind::Beam => "rigidLink(\"beam\")",
        };
        method.validate()?;
        self.ensure_method_compatible(what, method)?;
        self.require_constraint_node(what, "master", master)?;
        self.require_constraint_node(what, "slave", slave)?;
        if master == slave {
            return Err(FeaError::bad_args(format!(
                "{what}: master node {master} cannot be its own slave (self-constraint)"
            )));
        }
        if kind == RigidLinkKind::Beam
            && !((self.ndm == 2 && self.ndf == 3) || (self.ndm == 3 && self.ndf == 6))
        {
            return Err(FeaError::bad_args(format!(
                "{what} requires rotational dofs: ndm=2, ndf=3 (2D, rz) or ndm=3, ndf=6 (3D, rx/ry/rz); model has ndm={}, ndf={}",
                self.ndm, self.ndf
            )));
        }
        let dofs = rigid_link_slave_dofs(kind, self.ndm, self.ndf);
        self.ensure_slave_dofs_free(what, slave, &dofs)?;
        self.rigid_links.push(RigidLink {
            kind,
            master,
            slave,
            method,
        });
        self.stamp += 1;
        Ok(())
    }

    pub fn node(&self, tag: Tag) -> Result<&Node, FeaError> {
        self.nodes
            .get(&tag)
            .ok_or(FeaError::NotFound { kind: "node", tag })
    }

    pub fn node_mut(&mut self, tag: Tag) -> Result<&mut Node, FeaError> {
        self.nodes
            .get_mut(&tag)
            .ok_or(FeaError::NotFound { kind: "node", tag })
    }

    /// 节点 tag 升序 → 全局 dof 序号（`idx * ndf + d`）。
    pub fn node_order(&self) -> Vec<Tag> {
        let mut ks: Vec<Tag> = self.nodes.keys().copied().collect();
        ks.sort_unstable();
        ks
    }

    /// 全局 dof 总数。
    pub fn num_dof(&self) -> usize {
        self.nodes.len() * self.ndf
    }

    /// 把某节点的 trial 位移提交，并提交所有单元的状态。
    pub fn commit_state(&mut self) -> Result<(), FeaError> {
        for n in self.nodes.values_mut() {
            n.commit_state();
        }
        for el in self.elements.values_mut() {
            el.commit_state()?;
        }
        Ok(())
    }

    /// 回滚到上一收敛步（节点 + 单元）。
    pub fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        for n in self.nodes.values_mut() {
            n.revert_to_last_commit();
        }
        for el in self.elements.values_mut() {
            el.revert_to_last_commit()?;
        }
        Ok(())
    }

    pub fn revert_to_start(&mut self) -> Result<(), FeaError> {
        for n in self.nodes.values_mut() {
            n.revert_to_start();
        }
        for el in self.elements.values_mut() {
            el.revert_to_start()?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ndm_ndf_validation() {
        assert!(Domain::new(0, 2).is_err());
        assert!(Domain::new(4, 2).is_err());
        assert!(Domain::new(2, 0).is_err());
        assert!(Domain::new(2, 7).is_err());
        assert!(Domain::new(2, 2).is_ok());
    }

    #[test]
    fn add_node_checks() {
        let mut d = Domain::new(2, 2).unwrap();
        d.add_node(1, vec![0.0, 0.0]).unwrap();
        assert!(matches!(
            d.add_node(1, vec![1.0, 2.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            d.add_node(2, vec![1.0]),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            d.add_node(3, vec![f64::NAN, 0.0]),
            Err(FeaError::NonFinite(_))
        ));
        assert_eq!(d.num_dof(), 2);
        assert!(matches!(
            d.node(99),
            Err(FeaError::NotFound {
                kind: "node",
                tag: 99
            })
        ));
    }

    #[test]
    fn constraint_storage_helpers_and_dof_sets() {
        // 空域：无约束
        let mut d = Domain::new(2, 3).unwrap();
        assert!(!d.has_constraints());
        d.add_node(1, vec![0.0, 0.0]).unwrap();
        d.add_node(2, vec![0.0, 10.0]).unwrap();
        d.add_node(3, vec![2.0, 10.0]).unwrap();

        // rigidLink 从 dof 表：bar = 平动 0..min(ndm, ndf)；beam = 全部 dof
        assert_eq!(
            rigid_link_slave_dofs(RigidLinkKind::Bar, 2, 3),
            vec![0usize, 1]
        );
        assert_eq!(rigid_link_slave_dofs(RigidLinkKind::Bar, 2, 2), vec![0, 1]);
        assert_eq!(
            rigid_link_slave_dofs(RigidLinkKind::Bar, 3, 6),
            vec![0, 1, 2]
        );
        assert_eq!(
            rigid_link_slave_dofs(RigidLinkKind::Beam, 2, 3),
            vec![0, 1, 2]
        );
        assert_eq!(
            rigid_link_slave_dofs(RigidLinkKind::Beam, 3, 6),
            vec![0, 1, 2, 3, 4, 5]
        );
        // 隔板从 dof：axis 0 → {1,2,3}；1 → {0,2,4}；2 → {0,1,5}
        assert_eq!(diaphragm_slave_dofs(0), &[1, 2, 3]);
        assert_eq!(diaphragm_slave_dofs(1), &[0, 2, 4]);
        assert_eq!(diaphragm_slave_dofs(2), &[0, 1, 5]);

        let stamp0 = d.stamp;
        d.add_equal_dof(1, 2, &[0]).unwrap();
        assert!(d.has_constraints());
        assert_eq!(d.stamp, stamp0 + 1);
        assert_eq!(d.constrained_slave_dofs(2), vec![0]);
        assert_eq!(d.constrained_slave_dofs(1), Vec::<usize>::new());

        // 失败不改状态（计数 / stamp / 约束表）
        let stamp1 = d.stamp;
        for e in [
            d.add_equal_dof(1, 2, &[0]),
            d.add_equal_dof(1, 2, &[]),
            d.add_equal_dof(1, 2, &[3]),
            d.add_equal_dof(1, 1, &[1]),
            d.add_equal_dof(99, 2, &[1]),
            d.add_rigid_link(RigidLinkKind::Bar, 1, 2),
            d.add_rigid_link(RigidLinkKind::Beam, 2, 2),
        ] {
            assert!(matches!(e, Err(FeaError::BadArgs(_))), "unexpected: {e:?}");
        }
        assert_eq!(d.stamp, stamp1);
        assert_eq!(d.equal_dofs.len(), 1);
        assert!(d.rigid_links.is_empty());

        // rigidLink 写入与从 dof 占用（bar 只占平动 → rz 可再被 equalDOF）
        d.add_rigid_link(RigidLinkKind::Bar, 1, 3).unwrap();
        assert_eq!(d.constrained_slave_dofs(3), vec![0, 1]);
        d.add_rigid_link(RigidLinkKind::Beam, 1, 2).unwrap_err(); // 2 的平动已被占
        assert_eq!(d.rigid_links.len(), 1);
        assert_eq!(d.rigid_links[0].kind, RigidLinkKind::Bar);
        assert_eq!(d.rigid_links[0].master, 1);
        assert_eq!(d.rigid_links[0].slave, 3);

        // Domain::clone 同步复制约束表
        let c = d.clone();
        assert_eq!(c.equal_dofs, d.equal_dofs);
        assert_eq!(c.rigid_links, d.rigid_links);
        assert!(c.has_constraints());
        // 只有 rigidLink 的域也 has_constraints
        let mut r = Domain::new(2, 3).unwrap();
        r.add_node(1, vec![0.0, 0.0]).unwrap();
        r.add_node(2, vec![0.0, 1.0]).unwrap();
        assert!(!r.has_constraints());
        r.add_rigid_link(RigidLinkKind::Bar, 1, 2).unwrap();
        assert!(r.has_constraints());
    }

    #[test]
    fn constraint_method_penalty_and_mixing_helpers() {
        assert_eq!(
            ConstraintMethod::penalty(1e8).unwrap(),
            ConstraintMethod::Penalty { alpha: 1e8 }
        );
        assert_eq!(ConstraintMethod::DEFAULT_PENALTY_ALPHA, 1e8);
        assert!(ConstraintMethod::penalty(1.0).unwrap().is_penalty());
        assert!(!ConstraintMethod::Transformation.is_penalty());
        assert!(matches!(
            ConstraintMethod::penalty(0.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ConstraintMethod::penalty(-1.0),
            Err(FeaError::BadArgs(_))
        ));
        assert!(matches!(
            ConstraintMethod::penalty(f64::NAN),
            Err(FeaError::NonFinite(_))
        ));
        assert!(matches!(
            ConstraintMethod::penalty(f64::INFINITY),
            Err(FeaError::NonFinite(_))
        ));

        let mut d = Domain::new(2, 3).unwrap();
        d.add_node(1, vec![0.0, 0.0]).unwrap();
        d.add_node(2, vec![0.0, 1.0]).unwrap();
        d.add_node(3, vec![1.0, 1.0]).unwrap();
        assert!(!d.has_constraints());
        assert!(!d.has_transform_constraints());
        assert!(!d.has_penalty_constraints());
        d.add_equal_dof_with(1, 2, &[0], ConstraintMethod::Penalty { alpha: 1e8 })
            .unwrap();
        assert!(d.has_constraints());
        assert!(d.has_penalty_constraints());
        assert!(!d.has_transform_constraints());
        assert_eq!(
            d.equal_dofs[0].method,
            ConstraintMethod::Penalty { alpha: 1e8 }
        );
        let stamp = d.stamp;
        // 混用：penalty 已存在 → 加 transform 约束 / 隔板 → badArgs 且不改状态
        let e = d.add_equal_dof(1, 3, &[1]).unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("cannot mix"));
        let e = d.add_rigid_link(RigidLinkKind::Bar, 1, 3).unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("cannot mix"));
        assert_eq!(d.stamp, stamp);
        assert!(d.rigid_links.is_empty());
        // penalty 与 penalty 混用允许（相同 method 家族）
        d.add_rigid_link_with(
            RigidLinkKind::Bar,
            1,
            3,
            ConstraintMethod::Penalty { alpha: 1e6 },
        )
        .unwrap();
        assert_eq!(d.rigid_links.len(), 1);
        assert_eq!(d.stamp, stamp + 1);
        // 反向：transform 已存在 → 加 penalty 约束 → badArgs
        let mut t = Domain::new(2, 3).unwrap();
        t.add_node(1, vec![0.0, 0.0]).unwrap();
        t.add_node(2, vec![0.0, 1.0]).unwrap();
        t.add_node(3, vec![1.0, 1.0]).unwrap();
        t.add_equal_dof(1, 2, &[0]).unwrap();
        assert!(t.has_transform_constraints());
        assert!(!t.has_penalty_constraints());
        let e = t
            .add_equal_dof_with(1, 3, &[0], ConstraintMethod::Penalty { alpha: 1e8 })
            .unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("cannot mix"));
        let e = t
            .add_rigid_link_with(
                RigidLinkKind::Bar,
                1,
                3,
                ConstraintMethod::Penalty { alpha: 1e8 },
            )
            .unwrap_err();
        assert_eq!(e.code(), "badArgs");
        assert!(e.to_string().contains("cannot mix"));
        assert_eq!(t.equal_dofs.len(), 1);
        assert!(t.rigid_links.is_empty());
    }
}
