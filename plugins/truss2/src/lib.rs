// SPDX-License-Identifier: MIT OR Apache-2.0
//! `truss2` 示例自定义单元 WASM 插件：2 节点 2D（`ndm = 2, ndf = 2`）线性弹簧单元 `Truss2`。
//!
//! 同时具有轴向刚度 `ka` 与横向刚度 `kt`（公式与导出见本 crate README 与
//! `docs/specs/M6-03-wasm-plugins-and-gate.md`）：
//!
//! ```text
//! dx = x2 - x1; dy = y2 - y1; L = sqrt(dx² + dy²)
//! e = (dx/L, dy/L); t = (-e_y, e_x)
//! A = ka e eᵀ + kt t tᵀ
//! K = [[A, -A], [-A, A]]                     // 4×4，dof = [u1x, u1y, u2x, u2y]
//! u_rel = (u2x - u1x, u2y - u1y)
//! f = ka (e·u_rel) e + kt (t·u_rel) t        // 抗力向量 = [-f; +f] = K·u
//! ```
//!
//! 导出（ABI v1；均为 `#[no_mangle] pub extern "C"`，wasm 与 native 均可编译）：
//! `feajs_abi_version`、`feajs_elem_nnodes`、`feajs_elem_ndm`、`feajs_elem_ndf`、
//! `feajs_elem_name_ptr`、`feajs_elem_name_len`、`feajs_elem_stiffness`（→ 静态 `[f64;16]`）、
//! `feajs_elem_force`（→ 静态 `[f64;4]`）。
//!
//! 输出缓冲为静态 `static mut` 数组（wasm 单线程；native 侧仅作演示/单测，不保证并发）。
//! 非法输入（非有限参数或 `L = 0`）原生函数输出 `NaN`；正常路径由 JS 桥接层预先校验并以
//! `FeaError("badArgs")` 拒绝。

#![allow(clippy::missing_safety_doc)]

/// 单元名（`feajs_elem_name_ptr/len`）。
pub const ELEMENT_NAME: &str = "Truss2";
/// 节点数。
pub const NNODES: u32 = 2;
/// 空间维数。
pub const NDM: u32 = 2;
/// 每节点自由度数。
pub const NDF: u32 = 2;

/// 静态切线刚度输出缓冲（行主序 4×4）。
static mut K_OUT: [f64; 16] = [0.0; 16];
/// 静态抗力输出缓冲（`[f1x, f1y, f2x, f2y]`）。
static mut F_OUT: [f64; 4] = [0.0; 4];

/// 几何量：`(L, e_x, e_y)`；非法（非有限 / 零长度）返回 `None`。
fn geometry(x1: f64, y1: f64, x2: f64, y2: f64) -> Option<(f64, f64, f64)> {
    if !(x1.is_finite() && y1.is_finite() && x2.is_finite() && y2.is_finite()) {
        return None;
    }
    let dx = x2 - x1;
    let dy = y2 - y1;
    let l = (dx * dx + dy * dy).sqrt();
    if !l.is_finite() || l <= 0.0 {
        return None;
    }
    Some((l, dx / l, dy / l))
}

/// 归一化 `-0.0` → `0.0`（与内置 `Truss` 相同约定，避免 JS 端显示 "-0"）。
fn nz(x: f64) -> f64 {
    if x == 0.0 {
        0.0
    } else {
        x
    }
}

/// 4×4 切线刚度（纯函数）：`ka` 轴向 + `kt` 横向。
fn compute_stiffness(x1: f64, y1: f64, x2: f64, y2: f64, ka: f64, kt: f64) -> Option<[f64; 16]> {
    if !ka.is_finite() || !kt.is_finite() {
        return None;
    }
    let (_l, ex, ey) = geometry(x1, y1, x2, y2)?;
    let tx = -ey;
    let ty = ex;
    let a00 = ka * ex * ex + kt * tx * tx;
    let a01 = ka * ex * ey + kt * tx * ty;
    let a10 = ka * ey * ex + kt * ty * tx;
    let a11 = ka * ey * ey + kt * ty * ty;
    Some(
        [
            a00, a01, -a00, -a01, //
            a10, a11, -a10, -a11, //
            -a00, -a01, a00, a01, //
            -a10, -a11, a10, a11,
        ]
        .map(nz),
    )
}

/// 抗力向量（纯函数）：`[−f, +f]`。
#[allow(clippy::too_many_arguments)]
fn compute_force(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    ka: f64,
    kt: f64,
    u1: f64,
    u2: f64,
    u3: f64,
    u4: f64,
) -> Option<[f64; 4]> {
    if !(ka.is_finite()
        && kt.is_finite()
        && u1.is_finite()
        && u2.is_finite()
        && u3.is_finite()
        && u4.is_finite())
    {
        return None;
    }
    let (_l, ex, ey) = geometry(x1, y1, x2, y2)?;
    let tx = -ey;
    let ty = ex;
    let rx = u3 - u1;
    let ry = u4 - u2;
    let axial = ex * rx + ey * ry;
    let shear = tx * rx + ty * ry;
    let fx = ka * axial * ex + kt * shear * tx;
    let fy = ka * axial * ey + kt * shear * ty;
    Some([nz(-fx), nz(-fy), nz(fx), nz(fy)])
}

/// WASM 导出：插件 ABI 版本（`== FEAJS_PLUGIN_ABI_VERSION`）。
#[no_mangle]
pub extern "C" fn feajs_abi_version() -> u32 {
    feajs_plugin_abi::FEAJS_PLUGIN_ABI_VERSION
}

/// 导出：单元节点数（2）。
#[no_mangle]
pub extern "C" fn feajs_elem_nnodes() -> u32 {
    NNODES
}

/// 导出：空间维数（2）。
#[no_mangle]
pub extern "C" fn feajs_elem_ndm() -> u32 {
    NDM
}

/// 导出：每节点自由度数（2）。
#[no_mangle]
pub extern "C" fn feajs_elem_ndf() -> u32 {
    NDF
}

/// 导出（可选）：单元名 `Truss2` 静态 UTF-8 字节指针。
#[no_mangle]
pub extern "C" fn feajs_elem_name_ptr() -> *const u8 {
    ELEMENT_NAME.as_ptr()
}

/// 导出（可选）：单元名字节长度。
#[no_mangle]
pub extern "C" fn feajs_elem_name_len() -> usize {
    ELEMENT_NAME.len()
}

/// 导出：4×4 切线刚度（行主序 16 `f64`，静态缓冲指针）。非法输入 → 缓冲填 `NaN`。
#[no_mangle]
pub extern "C" fn feajs_elem_stiffness(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    ka: f64,
    kt: f64,
) -> *const f64 {
    let k = compute_stiffness(x1, y1, x2, y2, ka, kt).unwrap_or([f64::NAN; 16]);
    // SAFETY: 写入本模块静态缓冲（wasm 单线程；native 仅演示/单测顺序使用）。
    unsafe {
        core::ptr::write(&raw mut K_OUT, k);
    }
    (&raw const K_OUT).cast::<f64>()
}

/// 导出：抗力向量（`[f1x, f1y, f2x, f2y]`，静态缓冲指针）。非法输入 → 缓冲填 `NaN`。
#[no_mangle]
pub extern "C" fn feajs_elem_force(
    x1: f64,
    y1: f64,
    x2: f64,
    y2: f64,
    ka: f64,
    kt: f64,
    u1: f64,
    u2: f64,
    u3: f64,
    u4: f64,
) -> *const f64 {
    let f = compute_force(x1, y1, x2, y2, ka, kt, u1, u2, u3, u4).unwrap_or([f64::NAN; 4]);
    // SAFETY: 写入本模块静态缓冲（wasm 单线程；native 仅演示/单测顺序使用）。
    unsafe {
        core::ptr::write(&raw mut F_OUT, f);
    }
    (&raw const F_OUT).cast::<f64>()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() <= 1e-12 * (1.0 + a.abs().max(b.abs()))
    }

    #[test]
    fn axis_aligned_stiffness_and_force_are_diagonal() {
        let k = compute_stiffness(0.0, 0.0, 2.0, 0.0, 100.0, 10.0).unwrap();
        let want = [
            100.0, 0.0, -100.0, 0.0, //
            0.0, 10.0, 0.0, -10.0, //
            -100.0, 0.0, 100.0, 0.0, //
            0.0, -10.0, 0.0, 10.0,
        ];
        for (a, b) in k.iter().zip(want.iter()) {
            assert!(close(*a, *b), "{a} vs {b}");
        }
        // u = [0, 0, 0.02, 0.1] → K·u = [−2, −1, 2, 1]
        let f = compute_force(0.0, 0.0, 2.0, 0.0, 100.0, 10.0, 0.0, 0.0, 0.02, 0.1).unwrap();
        for (a, b) in f.iter().zip([-2.0, -1.0, 2.0, 1.0].iter()) {
            assert!(close(*a, *b), "{a} vs {b}");
        }
    }

    #[test]
    fn inclined_element_stiffness_is_symmetric_and_force_equals_k_u() {
        // e = (0.6, 0.8), t = (-0.8, 0.6)
        let (ka, kt) = (100.0, 40.0);
        let k = compute_stiffness(0.0, 0.0, 3.0, 4.0, ka, kt).unwrap();
        for r in 0..4 {
            for c in 0..4 {
                assert!(close(k[r * 4 + c], k[c * 4 + r]), "K[{r},{c}] asymmetry");
            }
        }
        // A = ka e eᵀ + kt t tᵀ
        let a00 = ka * 0.36 + kt * 0.64;
        let a01 = ka * 0.48 + kt * (-0.48);
        let a11 = ka * 0.64 + kt * 0.36;
        assert!(close(k[0], a00) && close(k[1], a01) && close(k[5], a11));
        let u = [0.0, 0.0, 0.01, -0.02];
        let f = compute_force(0.0, 0.0, 3.0, 4.0, ka, kt, u[0], u[1], u[2], u[3]).unwrap();
        for r in 0..4 {
            let ku: f64 = (0..4).map(|c| k[r * 4 + c] * u[c]).sum();
            assert!(close(f[r], ku), "f[{r}] = {} vs K·u = {ku}", f[r]);
        }
        // 平衡：节点力合力为 0
        assert!(close(f[0] + f[2], 0.0) && close(f[1] + f[3], 0.0));
        // kt = 0 → 纯轴向（力沿 e）
        let f_ax = compute_force(0.0, 0.0, 3.0, 4.0, ka, 0.0, 0.0, 0.0, 0.03, 0.04).unwrap();
        let elong = 0.6 * 0.03 + 0.8 * 0.04;
        assert!(close(f_ax[2], ka * elong * 0.6) && close(f_ax[3], ka * elong * 0.8));
    }

    #[test]
    fn invalid_inputs_produce_nan_and_constants_are_consistent() {
        assert!(compute_stiffness(0.0, 0.0, 0.0, 0.0, 1.0, 1.0).is_none());
        assert!(compute_stiffness(0.0, 0.0, 1.0, 0.0, f64::NAN, 1.0).is_none());
        assert!(
            compute_force(0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 0.0, f64::INFINITY, 0.0).is_none()
        );
        assert_eq!(feajs_abi_version(), 1);
        assert_eq!(feajs_elem_nnodes(), 2);
        assert_eq!(feajs_elem_ndm(), 2);
        assert_eq!(feajs_elem_ndf(), 2);
        let name =
            unsafe { core::slice::from_raw_parts(feajs_elem_name_ptr(), feajs_elem_name_len()) };
        assert_eq!(name, b"Truss2");
    }

    #[test]
    fn exported_buffers_round_trip() {
        // 顺序调用导出函数（避免并发访问静态缓冲）；本 crate 其余测试只用纯函数。
        let kp = feajs_elem_stiffness(0.0, 0.0, 2.0, 0.0, 100.0, 10.0);
        assert!(!kp.is_null());
        let k = unsafe { core::slice::from_raw_parts(kp, 16) };
        assert!(close(k[0], 100.0) && close(k[5], 10.0) && close(k[2], -100.0));
        let fp = feajs_elem_force(0.0, 0.0, 2.0, 0.0, 100.0, 10.0, 0.0, 0.0, 0.02, 0.1);
        let f = unsafe { core::slice::from_raw_parts(fp, 4) };
        assert!(close(f[0], -2.0) && close(f[1], -1.0) && close(f[2], 2.0) && close(f[3], 1.0));
        // 零长度 → NaN
        let bad = feajs_elem_stiffness(1.0, 1.0, 1.0, 1.0, 1.0, 1.0);
        let kb = unsafe { core::slice::from_raw_parts(bad, 16) };
        assert!(kb.iter().all(|v| v.is_nan()));
    }
}
