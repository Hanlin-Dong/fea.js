// SPDX-License-Identifier: MIT OR Apache-2.0
//! `FiberSection2D` — 2D 纤维截面（`[ε0, κ]` → `[N, M]`），面积形心参考。
//!
//! 约定（与 OpenSees `FiberSection2d` 黑盒实测一致）：
//! - 参考轴 = 纤维**面积形心** `y_c = Σ A_i y_i / Σ A_i`，`ŷ_i = y_i − y_c`
//! - 纤维应变 `ε_i = ε0 − κ·ŷ_i`（`κ > 0` 时 `ŷ > 0` 一侧受压）
//! - `N = Σ σ_i A_i`，`M = −Σ σ_i A_i ŷ_i`
//! - 切线 `[[ΣEt A, −ΣEt A ŷ], [−ΣEt A ŷ, ΣEt A ŷ²]]`
//!
//! 几何划分（`RectPatch` / `StraightLayer`）由调用方展开成 `(y, z, A, material)` 列表；见
//! `docs/specs/M2-03-fiber-section-moment-curvature.md` §2。

use feajs_core::{FeaError, Section2D, StateValue, UniaxialMaterial};

struct Fiber {
    y_rel: f64,
    area: f64,
    material: Box<dyn UniaxialMaterial>,
}

/// 2D 纤维截面。
pub struct FiberSection2D {
    fibers: Vec<Fiber>,
    deformation: [f64; 2],
    force: [f64; 2],
    tangent: [[f64; 2]; 2],
    // 最近一次 commit 的快照（revert_to_last_commit 恢复截面自身的变形/力/切线）
    c_deformation: [f64; 2],
    c_force: [f64; 2],
    c_tangent: [[f64; 2]; 2],
}

/// 荷载：单个纤维 `(y, z, A, material)`（`z` 在 2D 仅存储/占位，不参与本构）。
pub type FiberInput = (f64, f64, f64, Box<dyn UniaxialMaterial>);

impl FiberSection2D {
    /// 由纤维列表构造：非空；坐标/面积有限；`A > 0`。
    pub fn new(fibers: Vec<FiberInput>) -> Result<Self, FeaError> {
        if fibers.is_empty() {
            return Err(FeaError::bad_args(
                "FiberSection2D: at least one fiber is required",
            ));
        }
        for (i, (y, z, a, _)) in fibers.iter().enumerate() {
            for (name, v) in [("y", *y), ("z", *z), ("area", *a)] {
                if !v.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "FiberSection2D: fiber {i} {name} = {v}"
                    )));
                }
            }
            if *a <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "FiberSection2D: fiber {i} area must be > 0, got {a}"
                )));
            }
        }
        let area_sum: f64 = fibers.iter().map(|f| f.2).sum();
        let y_bar: f64 = fibers.iter().map(|f| f.0 * f.2).sum::<f64>() / area_sum;
        let fibers = fibers
            .into_iter()
            .map(|(y, _z, area, material)| Fiber {
                y_rel: y - y_bar,
                area,
                material,
            })
            .collect();
        Ok(Self {
            fibers,
            deformation: [0.0; 2],
            force: [0.0; 2],
            tangent: [[0.0; 2]; 2],
            c_deformation: [0.0; 2],
            c_force: [0.0; 2],
            c_tangent: [[0.0; 2]; 2],
        })
    }

    /// 由**相对面积形心**的纤维构造（M6.5 快照恢复）：`fibers` 的 `y` 即 `y_rel`（不再求形心），
    /// `z` 占位忽略；校验同 [`Self::new`]（非空、有限、`A > 0`）。
    pub fn from_relative_fibers(fibers: Vec<FiberInput>) -> Result<Self, FeaError> {
        if fibers.is_empty() {
            return Err(FeaError::bad_args(
                "FiberSection2D: at least one fiber is required",
            ));
        }
        let mut out = Vec::with_capacity(fibers.len());
        for (i, (y_rel, z, area, material)) in fibers.into_iter().enumerate() {
            for (name, v) in [("y", y_rel), ("z", z), ("area", area)] {
                if !v.is_finite() {
                    return Err(FeaError::NonFinite(format!(
                        "FiberSection2D: fiber {i} {name} = {v}"
                    )));
                }
            }
            if area <= 0.0 {
                return Err(FeaError::bad_args(format!(
                    "FiberSection2D: fiber {i} area must be > 0, got {area}"
                )));
            }
            out.push(Fiber {
                y_rel,
                area,
                material,
            });
        }
        Ok(Self {
            fibers: out,
            deformation: [0.0; 2],
            force: [0.0; 2],
            tangent: [[0.0; 2]; 2],
            c_deformation: [0.0; 2],
            c_force: [0.0; 2],
            c_tangent: [[0.0; 2]; 2],
        })
    }

    /// 纤维数。
    pub fn len(&self) -> usize {
        self.fibers.len()
    }

    pub fn is_empty(&self) -> bool {
        self.fibers.is_empty()
    }
}

impl Clone for FiberSection2D {
    fn clone(&self) -> Self {
        Self {
            fibers: self
                .fibers
                .iter()
                .map(|f| Fiber {
                    y_rel: f.y_rel,
                    area: f.area,
                    material: f.material.clone_box(),
                })
                .collect(),
            deformation: self.deformation,
            force: self.force,
            tangent: self.tangent,
            c_deformation: self.c_deformation,
            c_force: self.c_force,
            c_tangent: self.c_tangent,
        }
    }
}

impl Section2D for FiberSection2D {
    fn type_name(&self) -> &'static str {
        "FiberSection2D"
    }

    fn set_trial_deformation(&mut self, e: [f64; 2]) -> Result<(), FeaError> {
        if !e[0].is_finite() || !e[1].is_finite() {
            return Err(FeaError::NonFinite(format!(
                "FiberSection2D: deformation = [{}, {}]",
                e[0], e[1]
            )));
        }
        let mut n = 0.0f64;
        let mut m = 0.0f64;
        let mut k00 = 0.0f64;
        let mut k01 = 0.0f64;
        let mut k11 = 0.0f64;
        for f in self.fibers.iter_mut() {
            let strain = e[0] - e[1] * f.y_rel;
            f.material.set_trial_strain(strain, 0.0)?;
            let sig = f.material.stress();
            let et = f.material.tangent();
            n += sig * f.area;
            m -= sig * f.area * f.y_rel;
            let ea = et * f.area;
            k00 += ea;
            k01 -= ea * f.y_rel;
            k11 += ea * f.y_rel * f.y_rel;
        }
        self.deformation = e;
        self.force = [n, m];
        self.tangent = [[k00, k01], [k01, k11]];
        Ok(())
    }

    fn deformation(&self) -> [f64; 2] {
        self.deformation
    }

    fn force(&self) -> [f64; 2] {
        self.force
    }

    fn tangent(&self) -> [[f64; 2]; 2] {
        self.tangent
    }

    /// 截面面积 `Σ 纤维 A`（M3-07：纤维梁单元质量 `m = rho·area·L` 用）。
    fn area(&self) -> Option<f64> {
        Some(self.fibers.iter().map(|f| f.area).sum())
    }

    fn commit_state(&mut self) -> Result<(), FeaError> {
        for f in self.fibers.iter_mut() {
            f.material.commit_state()?;
        }
        self.c_deformation = self.deformation;
        self.c_force = self.force;
        self.c_tangent = self.tangent;
        Ok(())
    }

    fn revert_to_last_commit(&mut self) -> Result<(), FeaError> {
        for f in self.fibers.iter_mut() {
            f.material.revert_to_last_commit()?;
        }
        self.deformation = self.c_deformation;
        self.force = self.c_force;
        self.tangent = self.c_tangent;
        Ok(())
    }

    fn revert_to_start(&mut self) -> Result<(), FeaError> {
        for f in self.fibers.iter_mut() {
            f.material.revert_to_start()?;
        }
        self.deformation = [0.0; 2];
        self.force = [0.0; 2];
        self.tangent = [[0.0; 2]; 2];
        self.c_deformation = [0.0; 2];
        self.c_force = [0.0; 2];
        self.c_tangent = [[0.0; 2]; 2];
        Ok(())
    }

    fn clone_box(&self) -> Box<dyn Section2D> {
        Box::new(self.clone())
    }

    fn snapshot(&self) -> Result<StateValue, FeaError> {
        let mut fibers = Vec::with_capacity(self.fibers.len());
        for f in &self.fibers {
            fibers.push(StateValue::obj(vec![
                ("yRel", StateValue::num(f.y_rel)),
                ("area", StateValue::num(f.area)),
                ("material", f.material.snapshot()?),
            ]));
        }
        Ok(StateValue::obj(vec![
            ("type", StateValue::str("FiberSection2D")),
            ("fibers", StateValue::arr(fibers)),
            (
                "state",
                StateValue::obj(vec![
                    ("deformation", StateValue::f64s(&self.deformation)),
                    ("force", StateValue::f64s(&self.force)),
                    ("tangent", StateValue::f64_matrix(&self.tangent)),
                    ("cDeformation", StateValue::f64s(&self.c_deformation)),
                    ("cForce", StateValue::f64s(&self.c_force)),
                    ("cTangent", StateValue::f64_matrix(&self.c_tangent)),
                ]),
            ),
        ]))
    }

    fn restore_state(&mut self, snapshot: &StateValue) -> Result<(), FeaError> {
        snapshot.check_known_keys("FiberSection2D snapshot", &["type", "fibers", "state"])?;
        let ty = snapshot.req_str("type")?;
        if ty != "FiberSection2D" {
            return Err(FeaError::bad_args(format!(
                "FiberSection2D snapshot: type {ty:?} does not match FiberSection2D"
            )));
        }
        let fibers = snapshot.req_arr("fibers")?;
        if fibers.len() != self.fibers.len() {
            return Err(FeaError::bad_args(format!(
                "FiberSection2D snapshot: fiber count {} does not match section ({})",
                fibers.len(),
                self.fibers.len()
            )));
        }
        for (i, (f, snap)) in self.fibers.iter_mut().zip(fibers.iter()).enumerate() {
            snap.check_known_keys(
                &format!("FiberSection2D fiber {i}"),
                &["yRel", "area", "material"],
            )?;
            let mat = snap.req_obj("material")?;
            let mty = mat.req_str("type")?;
            if mty != f.material.type_name() {
                return Err(FeaError::bad_args(format!(
                    "FiberSection2D snapshot: fiber {i} material type {mty:?} does not match {}",
                    f.material.type_name()
                )));
            }
            f.material.restore_state(mat).map_err(|e| match e {
                FeaError::BadArgs(m) => FeaError::BadArgs(format!("FiberSection2D fiber {i}: {m}")),
                FeaError::NonFinite(m) => {
                    FeaError::NonFinite(format!("FiberSection2D fiber {i}: {m}"))
                }
                other => other,
            })?;
        }
        let st = snapshot.req_obj("state")?;
        st.check_known_keys(
            "FiberSection2D state",
            &[
                "deformation",
                "force",
                "tangent",
                "cDeformation",
                "cForce",
                "cTangent",
            ],
        )?;
        self.deformation = st
            .req_f64_vec("deformation")?
            .try_into()
            .map_err(|v: Vec<f64>| {
                FeaError::bad_args(format!(
                    "FiberSection2D snapshot: deformation must have 2 entries, got {}",
                    v.len()
                ))
            })?;
        self.force = st.req_f64_vec("force")?.try_into().map_err(|v: Vec<f64>| {
            FeaError::bad_args(format!(
                "FiberSection2D snapshot: force must have 2 entries, got {}",
                v.len()
            ))
        })?;
        self.tangent = read_mat2x2(st.req("tangent")?, "FiberSection2D tangent")?;
        self.c_deformation =
            st.req_f64_vec("cDeformation")?
                .try_into()
                .map_err(|v: Vec<f64>| {
                    FeaError::bad_args(format!(
                        "FiberSection2D snapshot: cDeformation must have 2 entries, got {}",
                        v.len()
                    ))
                })?;
        self.c_force = st
            .req_f64_vec("cForce")?
            .try_into()
            .map_err(|v: Vec<f64>| {
                FeaError::bad_args(format!(
                    "FiberSection2D snapshot: cForce must have 2 entries, got {}",
                    v.len()
                ))
            })?;
        self.c_tangent = read_mat2x2(st.req("cTangent")?, "FiberSection2D cTangent")?;
        Ok(())
    }
}

/// 读取 2×2 数值矩阵。
pub(crate) fn read_mat2x2(v: &StateValue, what: &str) -> Result<[[f64; 2]; 2], FeaError> {
    let rows = v.as_arr(what)?.len();
    if rows != 2 {
        return Err(FeaError::bad_args(format!(
            "{what}: expected 2 rows, got {rows}"
        )));
    }
    let mut out = [[0.0; 2]; 2];
    for (r, row) in v.as_arr(what)?.iter().enumerate() {
        let vals = row.to_f64_vec(&format!("{what}[{r}]"))?;
        if vals.len() != 2 {
            return Err(FeaError::bad_args(format!(
                "{what}[{r}]: expected 2 entries, got {}",
                vals.len()
            )));
        }
        out[r] = [vals[0], vals[1]];
    }
    Ok(out)
}

/// 展开 `RectPatch`：矩形区域 `[yI,yJ]×[zI,zJ]` 分 `ny×nz` 格，纤维位于各格中心，面积 = 格面积。
/// `z` 在 2D 截面只影响纤维数（不参与弯曲），仍按 OpenSees 约定生成 `ny·nz` 根。
pub fn rect_patch_fibers(
    y_i: f64,
    z_i: f64,
    y_j: f64,
    z_j: f64,
    ny: usize,
    nz: usize,
    material: Box<dyn UniaxialMaterial>,
) -> Result<Vec<FiberInput>, FeaError> {
    for (name, v) in [("yI", y_i), ("zI", z_i), ("yJ", y_j), ("zJ", z_j)] {
        if !v.is_finite() {
            return Err(FeaError::NonFinite(format!("RectPatch: {name} = {v}")));
        }
    }
    if ny < 1 || nz < 1 {
        return Err(FeaError::bad_args(format!(
            "RectPatch: ny/nz must be >= 1, got ny={ny}, nz={nz}"
        )));
    }
    if y_j <= y_i || z_j <= z_i {
        return Err(FeaError::bad_args("RectPatch: require yJ > yI and zJ > zI"));
    }
    let dy = (y_j - y_i) / ny as f64;
    let dz = (z_j - z_i) / nz as f64;
    let area = dy * dz;
    let mut out = Vec::with_capacity(ny * nz);
    for iy in 0..ny {
        let y = y_i + (iy as f64 + 0.5) * dy;
        for iz in 0..nz {
            let z = z_i + (iz as f64 + 0.5) * dz;
            out.push((y, z, area, material.clone_box()));
        }
    }
    Ok(out)
}

/// 展开 `StraightLayer`：`n` 根等面积纤维，坐标 `(y, z)` 沿直线/列表分布。
///
/// `y` / `z` 各自可以是：数（常数）、长度 n 的列表（逐一对应）、长度 2 的数组（n 等分线性插值；
/// n=2 时即两端点）。规则：数组长度 == n 且 != 2 → 列表；长度 2 → 插值（n=2 时 [a,b]）。
pub fn straight_layer_fibers(
    n: usize,
    area: f64,
    y: &[f64],
    z: &[f64],
    material: Box<dyn UniaxialMaterial>,
) -> Result<Vec<FiberInput>, FeaError> {
    if n < 1 {
        return Err(FeaError::bad_args(format!(
            "StraightLayer: n must be >= 1, got {n}"
        )));
    }
    if !area.is_finite() {
        return Err(FeaError::NonFinite(format!("StraightLayer: area = {area}")));
    }
    if area <= 0.0 {
        return Err(FeaError::bad_args(format!(
            "StraightLayer: area must be > 0, got {area}"
        )));
    }
    fn coord(values: &[f64], n: usize, idx: usize, what: &str) -> Result<f64, FeaError> {
        let v = match values.len() {
            0 => {
                return Err(FeaError::bad_args(format!(
                    "StraightLayer: {what} is required"
                )))
            }
            1 => values[0],
            len if len == n => values[idx],
            2 => {
                let t = if n == 1 {
                    0.0
                } else {
                    idx as f64 / (n - 1) as f64
                };
                values[0] + (values[1] - values[0]) * t
            }
            len => {
                return Err(FeaError::bad_args(format!(
                    "StraightLayer: {what} length {len} must be 1, 2 (line) or n={n}"
                )))
            }
        };
        if !v.is_finite() {
            return Err(FeaError::NonFinite(format!("StraightLayer: {what} = {v}")));
        }
        Ok(v)
    }
    let mut out = Vec::with_capacity(n);
    for k in 0..n {
        let yk = coord(y, n, k, "y")?;
        let zk = coord(z, n, k, "z")?;
        out.push((yk, zk, area, material.clone_box()));
    }
    Ok(out)
}

/// 展开 `CircPatch`（整圆）：半径 `[r_inner, r_outer]` × 整圆 `2π` 分 `n_circ` 个扇区 × `n_rad` 个环带。
///
/// 每根纤维取该**环形扇区**的精确面积与精确形心（OpenSeesPy 黑盒实测一致，见 M2-04 spec）：
/// ```text
/// Δθ = 2π / n_circ
/// A  = ½ (r₁² − r₀²) Δθ
/// k  = (2/3)·(r₁³ − r₀³)/(r₁² − r₀²)
/// y  = y_c + k·(sin b − sin a)/Δθ        z = z_c + k·(cos a − cos b)/Δθ
/// ```
/// 2D 截面只用到 `y`（`z` 占位）；`startAng/endAng` 部分圆弧未支持。
pub fn circ_patch_fibers(
    n_circ: usize,
    n_rad: usize,
    y_center: f64,
    z_center: f64,
    r_inner: f64,
    r_outer: f64,
    material: Box<dyn UniaxialMaterial>,
) -> Result<Vec<FiberInput>, FeaError> {
    for (name, v) in [
        ("yCenter", y_center),
        ("zCenter", z_center),
        ("intRad", r_inner),
        ("extRad", r_outer),
    ] {
        if !v.is_finite() {
            return Err(FeaError::NonFinite(format!("CircPatch: {name} = {v}")));
        }
    }
    if n_circ < 1 || n_rad < 1 {
        return Err(FeaError::bad_args(format!(
            "CircPatch: nCirc/nRad must be >= 1, got nCirc={n_circ}, nRad={n_rad}"
        )));
    }
    if r_inner < 0.0 || r_outer <= r_inner {
        return Err(FeaError::bad_args(format!(
            "CircPatch: require 0 <= intRad < extRad, got intRad={r_inner}, extRad={r_outer}"
        )));
    }
    let dtheta = std::f64::consts::TAU / n_circ as f64;
    let mut out = Vec::with_capacity(n_circ * n_rad);
    for j in 0..n_rad {
        let r0 = r_inner + (r_outer - r_inner) * j as f64 / n_rad as f64;
        let r1 = r_inner + (r_outer - r_inner) * (j + 1) as f64 / n_rad as f64;
        let area = 0.5 * (r1 * r1 - r0 * r0) * dtheta;
        let k = (2.0 / 3.0) * (r1 * r1 * r1 - r0 * r0 * r0) / (r1 * r1 - r0 * r0);
        for i in 0..n_circ {
            let a = i as f64 * dtheta;
            let b = a + dtheta;
            let y = y_center + k * (b.sin() - a.sin()) / dtheta;
            let z = z_center + k * (a.cos() - b.cos()) / dtheta;
            out.push((y, z, area, material.clone_box()));
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Elastic;

    #[test]
    fn symmetric_elastic_section_diag_ea_ei() {
        // 2 fibers at y=±1, A=1, E=1000 → EA=2000, EI=2000
        let mut s = FiberSection2D::new(vec![
            (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
            (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        ])
        .unwrap();
        s.set_trial_deformation([0.005, 0.0]).unwrap();
        assert!((s.force()[0] - 10.0).abs() < 1e-12);
        assert!(s.force()[1].abs() < 1e-12);
        let k = s.tangent();
        assert!((k[0][0] - 2000.0).abs() < 1e-9);
        assert!(k[0][1].abs() < 1e-9);
        assert!((k[1][1] - 2000.0).abs() < 1e-9);
        // 曲率：κ=0.01 → M = EI κ = 20（+y 一侧受压）
        s.set_trial_deformation([0.0, 0.01]).unwrap();
        assert!(s.force()[0].abs() < 1e-9);
        assert!((s.force()[1] - 20.0).abs() < 1e-9);
    }

    #[test]
    fn centroid_reference_area_weighted() {
        // 探针配置：y=+1 (A=1, E=1000) 与 y=−2 (A=2, E=300)
        // 面积形心 y_c=(1−4)/3=−1 ⇒ ŷ=[2,−1]；EA=1000·1+300·2=1600；ΣEA·ŷ=2000−600=1400
        // k=[[1600,−1400],[−1400,4600]]（与 OpenSees 实测 N=10 → ε=0.00851852, κ=0.00259259 一致）
        let mut s = FiberSection2D::new(vec![
            (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
            (-2.0, 0.0, 2.0, Box::new(Elastic::new(300.0).unwrap())),
        ])
        .unwrap();
        s.set_trial_deformation([0.0, 0.0]).unwrap();
        let k = s.tangent();
        assert!((k[0][0] - 1600.0).abs() < 1e-9);
        assert!((k[0][1] + 1400.0).abs() < 1e-9);
        assert!((k[1][1] - 4600.0).abs() < 1e-9);
        // 逆矩阵：N=10, M=0 → ε=4600·10/5.4e6, κ=1400·10/5.4e6
        let det: f64 = 1600.0 * 4600.0 - 1400.0 * 1400.0;
        let eps: f64 = 4600.0 * 10.0 / det;
        let kappa: f64 = 1400.0 * 10.0 / det;
        assert!((eps - 0.008518518518518519).abs() < 1e-12);
        assert!((kappa - 0.002592592592592593).abs() < 1e-12);
        // 应变直接设定：N = k00 ε + k01 κ
        s.set_trial_deformation([eps, kappa]).unwrap();
        assert!((s.force()[0] - 10.0).abs() < 1e-9);
        assert!(s.force()[1].abs() < 1e-9);
    }

    #[test]
    fn rect_patch_counts_and_area() {
        let f = rect_patch_fibers(
            -12.0,
            -12.0,
            12.0,
            12.0,
            10,
            1,
            Box::new(Elastic::new(1.0).unwrap()),
        )
        .unwrap();
        assert_eq!(f.len(), 10);
        let a: f64 = f.iter().map(|x| x.2).sum();
        assert!((a - 576.0).abs() < 1e-9);
        // 中心位置：dy=2.4 → y = −12+1.2, …
        assert!((f[0].0 + 10.8).abs() < 1e-12);
        assert!((f[9].0 - 10.8).abs() < 1e-12);
        assert!(rect_patch_fibers(
            -1.0,
            -1.0,
            1.0,
            1.0,
            0,
            1,
            Box::new(Elastic::new(1.0).unwrap())
        )
        .is_err());
        assert!(rect_patch_fibers(
            1.0,
            -1.0,
            -1.0,
            1.0,
            2,
            2,
            Box::new(Elastic::new(1.0).unwrap())
        )
        .is_err());
    }

    #[test]
    fn straight_layer_forms() {
        let el = || Box::new(Elastic::new(1.0).unwrap()) as Box<dyn UniaxialMaterial>;
        // n=3, z 列表 [-9,0,9], y=9 常数
        let f = straight_layer_fibers(3, 1.0, &[9.0], &[-9.0, 0.0, 9.0], el()).unwrap();
        assert_eq!(f.len(), 3);
        assert!((f[0].0 - 9.0).abs() < 1e-12 && (f[0].1 + 9.0).abs() < 1e-12);
        assert!((f[2].1 - 9.0).abs() < 1e-12);
        // OpenSees layer straight：两端点插值 n 等分
        let f = straight_layer_fibers(3, 0.6, &[9.0, 9.0], &[-9.0, 9.0], el()).unwrap();
        assert!((f[1].1).abs() < 1e-12);
        // 竖向层：y 从 −9 到 9，z 常数
        let f = straight_layer_fibers(2, 1.0, &[-9.0, 9.0], &[0.0], el()).unwrap();
        assert!((f[0].0 + 9.0).abs() < 1e-12 && (f[1].0 - 9.0).abs() < 1e-12);
        // 错误
        assert!(straight_layer_fibers(0, 1.0, &[0.0], &[0.0], el()).is_err());
        assert!(straight_layer_fibers(3, 0.0, &[0.0], &[0.0], el()).is_err());
        assert!(straight_layer_fibers(3, 1.0, &[0.0], &[0.0, 0.0, 0.0, 0.0], el()).is_err());
    }

    #[test]
    fn errors_and_commit_revert() {
        assert!(FiberSection2D::new(vec![]).is_err());
        assert!(
            FiberSection2D::new(vec![(0.0, 0.0, 0.0, Box::new(Elastic::new(1.0).unwrap()))])
                .is_err()
        );
        assert!(FiberSection2D::new(vec![(
            f64::NAN,
            0.0,
            1.0,
            Box::new(Elastic::new(1.0).unwrap())
        )])
        .is_err());
        let mut s = FiberSection2D::new(vec![
            (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
            (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        ])
        .unwrap();
        assert!(s.set_trial_deformation([f64::NAN, 0.0]).is_err());
        s.set_trial_deformation([0.0, 0.01]).unwrap();
        s.commit_state().unwrap();
        s.set_trial_deformation([0.0, 0.02]).unwrap();
        s.revert_to_last_commit().unwrap();
        // 截面自身的查询态（deformation / force / tangent）也回到 commit 时刻（不是 trial 值）
        assert_eq!(s.deformation(), [0.0, 0.01]);
        assert_eq!(s.force(), [0.0, 20.0]);
        assert_eq!(s.tangent(), [[2000.0, 0.0], [0.0, 2000.0]]);
        s.set_trial_deformation([0.0, 0.01]).unwrap();
        assert!((s.force()[1] - 20.0).abs() < 1e-9);
    }

    #[test]
    fn clone_box_is_independent() {
        let mut s = FiberSection2D::new(vec![
            (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
            (-1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
        ])
        .unwrap();
        s.set_trial_deformation([0.0, 0.01]).unwrap();
        let mut c = s.clone_box();
        c.set_trial_deformation([0.0, 0.02]).unwrap();
        s.set_trial_deformation([0.0, 0.01]).unwrap();
        assert!((s.force()[1] - 20.0).abs() < 1e-9);
        assert!((c.force()[1] - 40.0).abs() < 1e-9);
    }

    #[test]
    fn circ_patch_matches_opensees_moments() {
        let mk = || Box::new(Elastic::new(1000.0).unwrap()) as Box<dyn UniaxialMaterial>;
        // OpenSeesPy patch circ 实测（Elastic E=1000，整圆 r=6）：ΣA 与 ΣA·ŷ²
        for (nc, nr, sa, si) in [
            (
                8usize,
                4usize,
                113.097_335_529_233_f64,
                956.899_694_632_517_f64,
            ),
            (12, 6, 113.097_335_529_233, 990.307_178_458_530),
            (16, 8, 113.097_335_529_233, 1_002.273_029_438_237),
        ] {
            let f = circ_patch_fibers(nc, nr, 0.0, 0.0, 0.0, 6.0, mk()).unwrap();
            assert_eq!(f.len(), nc * nr);
            let a: f64 = f.iter().map(|x| x.2).sum();
            let qy: f64 = f.iter().map(|x| x.2 * x.0).sum();
            let i: f64 = f.iter().map(|x| x.2 * x.0 * x.0).sum();
            assert!((a - sa).abs() < 1e-9, "({nc},{nr}) ΣA = {a} vs {sa}");
            assert!(qy.abs() < 1e-9, "({nc},{nr}) ΣAy = {qy}");
            assert!((i - si).abs() < 1e-6, "({nc},{nr}) ΣAy² = {i} vs {si}");
        }
        // 环形 3..6（8,4）：OpenSeesPy 实测
        let f = circ_patch_fibers(8, 4, 0.0, 0.0, 3.0, 6.0, mk()).unwrap();
        let a: f64 = f.iter().map(|x| x.2).sum();
        let i: f64 = f.iter().map(|x| x.2 * x.0 * x.0).sum();
        assert!((a - 84.823_001_646_924).abs() < 1e-9, "ring ΣA = {a}");
        assert!((i - 904.320_052_747_621).abs() < 1e-6, "ring ΣAy² = {i}");
        // yCenter = 3：形心整体平移 3（中心矩不变）
        let f = circ_patch_fibers(8, 4, 3.0, 0.0, 0.0, 6.0, mk()).unwrap();
        let a: f64 = f.iter().map(|x| x.2).sum();
        let ybar: f64 = f.iter().map(|x| x.2 * x.0).sum::<f64>() / a;
        assert!((ybar - 3.0).abs() < 1e-12, "ybar = {ybar}");
        let ic: f64 = f.iter().map(|x| x.2 * (x.0 - ybar).powi(2)).sum();
        assert!((ic - 956.899_694_632_517).abs() < 1e-6, "central I = {ic}");
        // 错误
        assert!(circ_patch_fibers(0, 4, 0.0, 0.0, 0.0, 6.0, mk()).is_err());
        assert!(circ_patch_fibers(8, 0, 0.0, 0.0, 0.0, 6.0, mk()).is_err());
        assert!(circ_patch_fibers(8, 4, 0.0, 0.0, 6.0, 6.0, mk()).is_err());
        assert!(circ_patch_fibers(8, 4, 0.0, 0.0, -1.0, 6.0, mk()).is_err());
        assert!(matches!(
            circ_patch_fibers(8, 4, f64::NAN, 0.0, 0.0, 6.0, mk()),
            Err(FeaError::NonFinite(_))
        ));
    }

    #[test]
    fn area_is_sum_of_fiber_areas() {
        // M3-07：截面面积 = Σ 纤维 A（克隆后相同）
        let s = FiberSection2D::new(vec![
            (1.0, 0.0, 1.0, Box::new(Elastic::new(1000.0).unwrap())),
            (-2.0, 0.0, 2.5, Box::new(Elastic::new(300.0).unwrap())),
        ])
        .unwrap();
        assert_eq!(s.area(), Some(3.5));
        assert_eq!(s.clone_box().area(), Some(3.5));
    }
}
