// SPDX-License-Identifier: MIT OR Apache-2.0
//! `Node`：坐标 + 约束标记 + 位移/速度/加速度（trial / last-commit）+ 反力 + 对角质量。

use crate::Tag;

#[derive(Clone, Debug)]
pub struct Node {
    pub tag: Tag,
    /// 坐标，长度 = ndm。
    pub coords: Vec<f64>,
    /// 每节点自由度数（= Domain::ndf）。
    pub ndf: usize,
    /// 约束标记（true = 固定），长度 = ndf。
    pub fixed: Vec<bool>,
    /// 位移（trial），长度 = ndf。
    pub disp: Vec<f64>,
    /// 上一收敛步（last commit）的位移。
    pub disp_commit: Vec<f64>,
    /// 反力（`Domain::solve` 填充），长度 = ndf。
    pub reaction: Vec<f64>,
    /// 对角质量（每 dof 一份；默认 0；M3-01）。
    pub mass: Vec<f64>,
    /// 速度（trial），长度 = ndf。
    pub vel: Vec<f64>,
    /// 加速度（trial），长度 = ndf。
    pub accel: Vec<f64>,
    /// 上一收敛步的速度 / 加速度。
    pub vel_commit: Vec<f64>,
    pub accel_commit: Vec<f64>,
}

impl Node {
    pub fn new(tag: Tag, coords: Vec<f64>, ndf: usize) -> Self {
        Self {
            tag,
            coords,
            ndf,
            fixed: vec![false; ndf],
            disp: vec![0.0; ndf],
            disp_commit: vec![0.0; ndf],
            reaction: vec![0.0; ndf],
            mass: vec![0.0; ndf],
            vel: vec![0.0; ndf],
            accel: vec![0.0; ndf],
            vel_commit: vec![0.0; ndf],
            accel_commit: vec![0.0; ndf],
        }
    }

    /// 固定某个 dof（0-based）；越界返回 false。
    pub fn fix_dof(&mut self, dof: usize) -> bool {
        match self.fixed.get_mut(dof) {
            Some(f) => {
                *f = true;
                true
            }
            None => false,
        }
    }

    pub fn is_fixed(&self, dof: usize) -> bool {
        self.fixed.get(dof).copied().unwrap_or(false)
    }

    /// trial → last-commit（位移 + 速度 + 加速度）。
    pub fn commit_state(&mut self) {
        self.disp_commit.copy_from_slice(&self.disp);
        self.vel_commit.copy_from_slice(&self.vel);
        self.accel_commit.copy_from_slice(&self.accel);
    }

    /// trial ← last-commit。
    pub fn revert_to_last_commit(&mut self) {
        self.disp.copy_from_slice(&self.disp_commit);
        self.vel.copy_from_slice(&self.vel_commit);
        self.accel.copy_from_slice(&self.accel_commit);
    }

    /// trial & commit ← 0（start；质量保留）。
    pub fn revert_to_start(&mut self) {
        self.disp.fill(0.0);
        self.disp_commit.fill(0.0);
        self.vel.fill(0.0);
        self.vel_commit.fill(0.0);
        self.accel.fill(0.0);
        self.accel_commit.fill(0.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fix_and_state_roundtrip() {
        let mut n = Node::new(1, vec![0.0, 0.0], 2);
        assert!(n.fix_dof(0));
        assert!(!n.fix_dof(5));
        assert!(n.is_fixed(0) && !n.is_fixed(1));
        n.disp[1] = 0.5;
        n.commit_state();
        n.disp[1] = 9.0;
        n.revert_to_last_commit();
        assert_eq!(n.disp[1], 0.5);
        n.revert_to_start();
        assert_eq!(n.disp[1], 0.0);
        assert_eq!(n.disp_commit[1], 0.0);
    }
}
