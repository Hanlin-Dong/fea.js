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

pub struct Domain {
    pub ndm: usize,
    pub ndf: usize,
    /// 节点表（M3-04 起 `HashMap`，M3-08 换 FxHash 以压低热路径查表常数）。
    pub nodes: NodeMap,
    pub elements: BTreeMap<Tag, Box<dyn Element>>,
    /// 刚性隔板约束（M4-03；静力求解用主从变换）。
    pub diaphragms: Vec<Diaphragm>,
    /// 结构改动计数（增删节点/单元/隔板约束 → +1）。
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
            stamp: 0,
        })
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
}
