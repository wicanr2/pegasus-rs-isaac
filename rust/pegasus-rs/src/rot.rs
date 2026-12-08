//! scipy.spatial.transform.Rotation 在 Pegasus 用到的子集。
//!
//! 四元數一律為 [x, y, z, w]，與 scipy 相同。公式照 scipy 1.17 Cython 後端：
//! - `from_quat` 以 `q / sqrt(x² + y² + z² + w²)` 正規化（2026-12-07 在 scipy 1.17.0 以 20,000 組隨機值逐位元核對相同）。
//! - `as_matrix` 用標準展開式。
//! - `inv` 取共軛（向量部取負），所以 `inv().apply(v)` 等於轉置矩陣乘 v。
//! - `p * q`（compose）用 `_compose_quat`，結果再正規化（同樣以 20,000 組核對）。
//!
//! scipy 的 `apply` 經 numpy matmul（OpenBLAS dgemv）相加，累加次序與這裡的逐項相加不同，
//! 兩者差在最後一個位元（相對 1e-16 量級）。

pub type V3 = [f64; 3];
pub type Quat = [f64; 4];
pub type M3 = [[f64; 3]; 3];

/// scipy `Rotation.from_quat` 的正規化；零範數時 scipy 會丟 ValueError，這裡回傳 None。
#[inline]
pub fn normalize(q: Quat) -> Option<Quat> {
    let n = (q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]).sqrt();
    if n == 0.0 {
        return None;
    }
    Some([q[0] / n, q[1] / n, q[2] / n, q[3] / n])
}

/// `Rotation.inv()`：共軛。
#[inline]
pub fn conj(q: Quat) -> Quat {
    [-q[0], -q[1], -q[2], q[3]]
}

/// `Rotation(p) * Rotation(q)`：scipy `_compose_quat` 後再正規化。p、q 須已正規化。
#[inline]
pub fn compose(p: Quat, q: Quat) -> Quat {
    let cross = [
        p[1] * q[2] - p[2] * q[1],
        p[2] * q[0] - p[0] * q[2],
        p[0] * q[1] - p[1] * q[0],
    ];
    let r = [
        p[3] * q[0] + q[3] * p[0] + cross[0],
        p[3] * q[1] + q[3] * p[1] + cross[1],
        p[3] * q[2] + q[3] * p[2] + cross[2],
        p[3] * q[3] - p[0] * q[0] - p[1] * q[1] - p[2] * q[2],
    ];
    // 兩個單位四元數的積範數不為 0
    normalize(r).unwrap_or(r)
}

/// `Rotation.as_matrix()`，q 須已正規化。
#[inline]
pub fn matrix(q: Quat) -> M3 {
    let (x, y, z, w) = (q[0], q[1], q[2], q[3]);
    let (x2, y2, z2, w2) = (x * x, y * y, z * z, w * w);
    let (xy, zw, xz, yw, yz, xw) = (x * y, z * w, x * z, y * w, y * z, x * w);
    [
        [x2 - y2 - z2 + w2, 2.0 * (xy - zw), 2.0 * (xz + yw)],
        [2.0 * (xy + zw), -x2 + y2 - z2 + w2, 2.0 * (yz - xw)],
        [2.0 * (xz - yw), 2.0 * (yz + xw), -x2 - y2 + z2 + w2],
    ]
}

/// `Rotation.apply(v)`：M v。
#[inline]
pub fn apply(m: &M3, v: V3) -> V3 {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// `Rotation.inv().apply(v)`：Mᵀ v。
#[inline]
pub fn apply_inv(m: &M3, v: V3) -> V3 {
    [
        m[0][0] * v[0] + m[1][0] * v[1] + m[2][0] * v[2],
        m[0][1] * v[0] + m[1][1] * v[1] + m[2][1] * v[2],
        m[0][2] * v[0] + m[1][2] * v[1] + m[2][2] * v[2],
    ]
}

/// rotations.py 的 `q_ENU_to_NED = [0.70711, 0.70711, 0, 0]`，經 from_quat 正規化。
pub fn q_enu_to_ned() -> Quat {
    normalize([0.70711, 0.70711, 0.0, 0.0]).unwrap()
}

/// rotations.py 的 `q_FLU_to_FRD = [1, 0, 0, 0]`。
pub const Q_FLU_TO_FRD: Quat = [1.0, 0.0, 0.0, 0.0];

/// 預先算好的固定轉換。
#[derive(Clone, Copy, Debug)]
pub struct Frames {
    pub q_enu_ned: Quat,
    pub m_enu_ned: M3,
    pub q_flu_frd: Quat,
    pub q_flu_frd_inv: Quat,
    pub m_flu_frd: M3,
}

impl Frames {
    pub fn new() -> Self {
        let q_enu_ned = q_enu_to_ned();
        Self {
            q_enu_ned,
            m_enu_ned: matrix(q_enu_ned),
            q_flu_frd: Q_FLU_TO_FRD,
            q_flu_frd_inv: conj(Q_FLU_TO_FRD),
            m_flu_frd: matrix(Q_FLU_TO_FRD),
        }
    }
}

impl Default for Frames {
    fn default() -> Self {
        Self::new()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enu_ned_matches_scipy() {
        // scipy 1.17.0：Rotation.from_quat([0.70711, 0.70711, 0, 0]).as_quat()
        let q = q_enu_to_ned();
        assert_eq!(q, [0.7071067811865476, 0.7071067811865476, 0.0, 0.0]);
        let v = apply(&matrix(q), [1.0, 2.0, 3.0]);
        assert!((v[0] - 2.0).abs() < 1e-12 && (v[1] - 1.0).abs() < 1e-12 && (v[2] + 3.0).abs() < 1e-12);
    }

    #[test]
    fn inverse_is_transpose() {
        let q = normalize([0.1, -0.4, 0.3, 0.8]).unwrap();
        let m = matrix(q);
        let mi = matrix(conj(q));
        for i in 0..3 {
            for j in 0..3 {
                assert_eq!(m[i][j], mi[j][i]);
            }
        }
        let v = [0.3, -1.2, 2.5];
        assert_eq!(apply_inv(&m, v), apply(&mi, v));
    }
}
