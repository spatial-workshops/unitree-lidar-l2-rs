//! Small dense linear algebra for the filter (fixed sizes, no allocation).

// Index loops read most clearly in matrix code.
#![allow(clippy::needless_range_loop)]

pub type Mat<const N: usize> = [[f64; N]; N];

pub fn zeros<const N: usize>() -> Mat<N> {
    [[0.0; N]; N]
}

pub fn identity<const N: usize>() -> Mat<N> {
    let mut m = zeros::<N>();
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// a * b
pub fn mul<const N: usize>(a: &Mat<N>, b: &Mat<N>) -> Mat<N> {
    let mut c = zeros::<N>();
    for i in 0..N {
        for k in 0..N {
            let aik = a[i][k];
            if aik == 0.0 {
                continue;
            }
            for j in 0..N {
                c[i][j] += aik * b[k][j];
            }
        }
    }
    c
}

/// a * b^T
pub fn mul_t<const N: usize>(a: &Mat<N>, b: &Mat<N>) -> Mat<N> {
    let mut c = zeros::<N>();
    for i in 0..N {
        for j in 0..N {
            let mut s = 0.0;
            for k in 0..N {
                s += a[i][k] * b[j][k];
            }
            c[i][j] = s;
        }
    }
    c
}

pub fn mat_vec<const N: usize>(a: &Mat<N>, v: &[f64; N]) -> [f64; N] {
    let mut out = [0.0; N];
    for i in 0..N {
        out[i] = (0..N).map(|k| a[i][k] * v[k]).sum();
    }
    out
}

/// Symmetrises in place (keeps covariances well-behaved).
pub fn symmetrize<const N: usize>(a: &mut Mat<N>) {
    for i in 0..N {
        for j in (i + 1)..N {
            let v = 0.5 * (a[i][j] + a[j][i]);
            a[i][j] = v;
            a[j][i] = v;
        }
    }
}

/// Inverse of a symmetric positive-definite matrix via Cholesky; `None` if not SPD.
pub fn spd_inverse<const N: usize>(a: &Mat<N>) -> Option<Mat<N>> {
    // a = L L^T
    let mut l = zeros::<N>();
    for i in 0..N {
        for j in 0..=i {
            let mut s = a[i][j];
            for k in 0..j {
                s -= l[i][k] * l[j][k];
            }
            if i == j {
                if s <= 0.0 || !s.is_finite() {
                    return None;
                }
                l[i][i] = s.sqrt();
            } else {
                l[i][j] = s / l[j][j];
            }
        }
    }
    // L^-1 (lower triangular)
    let mut li = zeros::<N>();
    for i in 0..N {
        li[i][i] = 1.0 / l[i][i];
        for j in 0..i {
            let mut s = 0.0;
            for k in j..i {
                s -= l[i][k] * li[k][j];
            }
            li[i][j] = s / l[i][i];
        }
    }
    // a^-1 = L^-T L^-1
    let mut inv = zeros::<N>();
    for i in 0..N {
        for j in 0..=i {
            let mut s = 0.0;
            for k in i..N {
                s += li[k][i] * li[k][j];
            }
            inv[i][j] = s;
            inv[j][i] = s;
        }
    }
    Some(inv)
}

/// Eigen-decomposition of a symmetric 3×3 matrix (cyclic Jacobi). Returns eigenvalues in
/// ascending order and the matching unit eigenvectors.
pub fn sym_eigen3(m: [[f64; 3]; 3]) -> ([f64; 3], [[f64; 3]; 3]) {
    let mut a = m;
    let mut v = identity::<3>();
    for _sweep in 0..12 {
        let off = a[0][1] * a[0][1] + a[0][2] * a[0][2] + a[1][2] * a[1][2];
        if off < 1e-22 {
            break;
        }
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1e-300 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let t = if theta == 0.0 { 1.0 } else { t };
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for k in 0..3 {
                let (akp, akq) = (a[k][p], a[k][q]);
                a[k][p] = c * akp - s * akq;
                a[k][q] = s * akp + c * akq;
            }
            for k in 0..3 {
                let (apk, aqk) = (a[p][k], a[q][k]);
                a[p][k] = c * apk - s * aqk;
                a[q][k] = s * apk + c * aqk;
            }
            for row in v.iter_mut() {
                let (vkp, vkq) = (row[p], row[q]);
                row[p] = c * vkp - s * vkq;
                row[q] = s * vkp + c * vkq;
            }
        }
    }
    let mut idx = [0usize, 1, 2];
    idx.sort_by(|&i, &j| a[i][i].total_cmp(&a[j][j]));
    let values = [a[idx[0]][idx[0]], a[idx[1]][idx[1]], a[idx[2]][idx[2]]];
    let vectors = [
        [v[0][idx[0]], v[1][idx[0]], v[2][idx[0]]],
        [v[0][idx[1]], v[1][idx[1]], v[2][idx[1]]],
        [v[0][idx[2]], v[1][idx[2]], v[2][idx[2]]],
    ];
    (values, vectors)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn spd_inverse_inverts() {
        let mut a = identity::<5>();
        for i in 0..5 {
            for j in 0..5 {
                a[i][j] += 0.1 * ((i + 2 * j) % 3) as f64 + if i == j { 2.0 } else { 0.0 };
            }
        }
        symmetrize(&mut a);
        let inv = spd_inverse(&a).unwrap();
        let p = mul(&a, &inv);
        for i in 0..5 {
            for j in 0..5 {
                assert!((p[i][j] - if i == j { 1.0 } else { 0.0 }).abs() < 1e-10);
            }
        }
    }

    #[test]
    fn eigen3_finds_plane_normal() {
        // Points on the plane z = 0.3x spread in x, y: smallest eigenvector ∝ (−0.3, 0, 1).
        let m = [[1.0, 0.0, 0.3], [0.0, 2.0, 0.0], [0.3, 0.0, 0.09]];
        let (vals, vecs) = sym_eigen3(m);
        assert!(vals[0].abs() < 1e-9 && vals[0] <= vals[1] && vals[1] <= vals[2]);
        let n = vecs[0];
        let expected = [-0.3 / 1.09f64.sqrt(), 0.0, 1.0 / 1.09f64.sqrt()];
        let dot: f64 = (0..3).map(|i| n[i] * expected[i]).sum();
        assert!((dot.abs() - 1.0).abs() < 1e-9);
    }
}
