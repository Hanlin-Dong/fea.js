// SPDX-License-Identifier: MIT OR Apache-2.0
//! 小的稠密向量 / 矩阵（f64，行主序）。全局稀疏系统由 `feajs-numerics` 负责（faer）。

use crate::FeaError;

/// 稠密列向量。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Vector {
    data: Vec<f64>,
}

impl Vector {
    /// 全零向量。
    pub fn zeros(n: usize) -> Self {
        Self { data: vec![0.0; n] }
    }
    /// 从 `Vec` 构造。
    pub fn from_vec(data: Vec<f64>) -> Self {
        Self { data }
    }
    pub fn len(&self) -> usize {
        self.data.len()
    }
    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }
    pub fn as_slice(&self) -> &[f64] {
        &self.data
    }
    pub fn as_mut_slice(&mut self) -> &mut [f64] {
        &mut self.data
    }
    /// 置零。
    pub fn zero(&mut self) {
        self.data.fill(0.0);
    }
    /// 复用缓冲：重置为长度 `n` 的全零向量（容量够时不重新分配；M3-04 热路径装配用）。
    pub fn reset_zeros(&mut self, n: usize) {
        self.data.clear();
        self.data.resize(n, 0.0);
    }
    /// 点积（长度不等返回 0 并…？—— 这里返回 `FeaError` 交给调用方更好）。
    pub fn dot(&self, rhs: &Vector) -> Result<f64, FeaError> {
        if self.len() != rhs.len() {
            return Err(FeaError::bad_args("dot: length mismatch"));
        }
        Ok(self.data.iter().zip(&rhs.data).map(|(a, b)| a * b).sum())
    }
    /// 2-范数。
    pub fn norm(&self) -> f64 {
        self.data.iter().map(|x| x * x).sum::<f64>().sqrt()
    }
    /// `self += a * x`。
    pub fn axpy(&mut self, a: f64, x: &Vector) -> Result<(), FeaError> {
        if self.len() != x.len() {
            return Err(FeaError::bad_args("axpy: length mismatch"));
        }
        for (s, &xi) in self.data.iter_mut().zip(&x.data) {
            *s += a * xi;
        }
        Ok(())
    }
    /// 是否所有分量都有限（NaN 守卫用）。
    pub fn is_finite(&self) -> bool {
        self.data.iter().all(|x| x.is_finite())
    }
}

impl std::ops::Index<usize> for Vector {
    type Output = f64;
    fn index(&self, i: usize) -> &f64 {
        &self.data[i]
    }
}
impl std::ops::IndexMut<usize> for Vector {
    fn index_mut(&mut self, i: usize) -> &mut f64 {
        &mut self.data[i]
    }
}

/// 稠密矩阵（行主序，`data[i * cols + j]`）。
#[derive(Clone, Debug, PartialEq)]
pub struct Matrix {
    rows: usize,
    cols: usize,
    data: Vec<f64>,
}

impl Matrix {
    /// 全零矩阵。
    pub fn zeros(rows: usize, cols: usize) -> Self {
        Self {
            rows,
            cols,
            data: vec![0.0; rows * cols],
        }
    }
    /// 单位矩阵。
    pub fn identity(n: usize) -> Self {
        let mut m = Self::zeros(n, n);
        for i in 0..n {
            m[i][i] = 1.0;
        }
        m
    }
    pub fn rows(&self) -> usize {
        self.rows
    }
    pub fn cols(&self) -> usize {
        self.cols
    }
    pub fn as_slice(&self) -> &[f64] {
        &self.data
    }
    /// `self * x`。
    pub fn mul_vec(&self, x: &Vector) -> Result<Vector, FeaError> {
        if self.cols != x.len() {
            return Err(FeaError::bad_args("mat*vec: dimension mismatch"));
        }
        let mut y = Vector::zeros(self.rows);
        for i in 0..self.rows {
            let row = &self.data[i * self.cols..(i + 1) * self.cols];
            y[i] = row.iter().zip(x.as_slice()).map(|(a, b)| a * b).sum();
        }
        Ok(y)
    }
    /// 是否全部有限。
    pub fn is_finite(&self) -> bool {
        self.data.iter().all(|x| x.is_finite())
    }
    /// 置零（复用缓冲）。
    pub fn zero(&mut self) {
        self.data.fill(0.0);
    }
    /// 复用缓冲：重置为 `rows × cols` 全零矩阵（容量够时不重新分配；M3-04 热路径装配用）。
    pub fn reset_zeros(&mut self, rows: usize, cols: usize) {
        self.rows = rows;
        self.cols = cols;
        self.data.clear();
        self.data.resize(rows * cols, 0.0);
    }
}

impl std::ops::Index<usize> for Matrix {
    type Output = [f64];
    fn index(&self, i: usize) -> &[f64] {
        &self.data[i * self.cols..(i + 1) * self.cols]
    }
}
impl std::ops::IndexMut<usize> for Matrix {
    fn index_mut(&mut self, i: usize) -> &mut [f64] {
        &mut self.data[i * self.cols..(i + 1) * self.cols]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vector_ops() {
        let mut v = Vector::from_vec(vec![1.0, 2.0, 3.0]);
        assert_eq!(v.len(), 3);
        assert_eq!(v[1], 2.0);
        v[1] = 4.0;
        assert_eq!(v.dot(&Vector::from_vec(vec![1.0, 1.0, 1.0])).unwrap(), 8.0);
        v.axpy(-1.0, &Vector::from_vec(vec![1.0, 1.0, 1.0]))
            .unwrap();
        assert_eq!(v.as_slice(), &[0.0, 3.0, 2.0]);
        assert!(!Vector::from_vec(vec![f64::NAN]).is_finite());
    }

    #[test]
    fn matrix_vec() {
        let m = Matrix::identity(2);
        let x = Vector::from_vec(vec![3.0, -1.0]);
        assert_eq!(m.mul_vec(&x).unwrap(), x);
        assert!(m.mul_vec(&Vector::zeros(3)).is_err());
    }
}
