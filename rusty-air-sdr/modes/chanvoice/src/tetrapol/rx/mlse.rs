// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Symbol decisions through the intersymbol interference of GMSK BT 0.25.
//!
//! The integrated discriminator over one symbol is close to `al * a[k] + be * (a[k-1] + a[k+1])` with a = +-1: the
//! Gaussian filter of BT 0.25 spreads each symbol over its neighbours, so a symbol between two of the other sign comes
//! out at a third of the level of one between two of its own sign, and the slicer's errors pile up there (on a real
//! transmitter about 5 % of the symbols are wrong with no noise at all). `al` and `be` are fitted to each frame, and a
//! max-log MAP search over the four states (a[k-1], a[k]) gives each symbol and its reliability for the Viterbi of
//! the frame.

/// The decisions and reliabilities for the soft symbols `y` (positive = mark): `(true when negative, reliability)`
/// for each, or None when the fit makes no sense (no signal, or a level that does not fit the model).
pub(super) fn equalise(y: &[f32]) -> Option<(Vec<u8>, Vec<f32>)> {
    let k = y.len();
    if k < 16 {
        return None;
    }
    let y: Vec<f64> = y
        .iter()
        .map(|&v| if v.is_finite() { f64::from(v) } else { 0.0 })
        .collect();
    let mut a: Vec<f64> = y
        .iter()
        .map(|&v| if v < 0.0 { -1.0 } else { 1.0 })
        .collect();
    let mut out = None;
    for _ in 0..2 {
        let (al, be, var) = fit(&y, &a)?;
        let (bits, llr) = map(&y, al, be, var);
        a = bits
            .iter()
            .map(|&b| if b != 0 { -1.0 } else { 1.0 })
            .collect();
        out = Some((bits, llr));
    }
    out
}

/// Least squares `al`, `be` against the decisions `a`, and the residual variance.
fn fit(y: &[f64], a: &[f64]) -> Option<(f64, f64, f64)> {
    let (mut saa, mut sab, mut sbb, mut sya, mut syb) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for i in 1..y.len() - 1 {
        let nb = a[i - 1] + a[i + 1];
        saa += a[i] * a[i];
        sab += a[i] * nb;
        sbb += nb * nb;
        sya += y[i] * a[i];
        syb += y[i] * nb;
    }
    let det = saa * sbb - sab * sab;
    if det.abs() < 1e-9 {
        return None;
    }
    let al = (sya * sbb - syb * sab) / det;
    let be = (syb * saa - sya * sab) / det;
    // be beyond al / 2 would make a symbol between two of the other sign change its sign: not GMSK
    if !al.is_finite() || !be.is_finite() || al <= 0.0 || be.abs() > 0.5 * al {
        return None;
    }
    let mut e2 = 0.0;
    for i in 1..y.len() - 1 {
        let e = y[i] - al * a[i] - be * (a[i - 1] + a[i + 1]);
        e2 += e * e;
    }
    let var = (e2 / (y.len() - 2) as f64).max(1e-3 * al * al);
    Some((al, be, var))
}

/// Max-log MAP over the states (a[k-1], a[k]) (bit 1 = mark): the decisions (1 = space) and |LLR| of each symbol.
fn map(y: &[f64], al: f64, be: f64, var: f64) -> (Vec<u8>, Vec<f32>) {
    let k = y.len();
    let lv = |b: usize| if b != 0 { 1.0 } else { -1.0 };
    let cost = |i: usize, s: usize, n: usize| {
        let e = y[i] - (al * lv(s & 1) + be * (lv(s >> 1) + lv(n)));
        e * e / (2.0 * var)
    };
    let mut alpha = vec![[0.0f64; 4]; k + 1];
    for i in 0..k {
        let mut nx = [f64::INFINITY; 4];
        for s in 0..4 {
            for n in 0..2 {
                let t = ((s & 1) << 1) | n;
                nx[t] = nx[t].min(alpha[i][s] + cost(i, s, n));
            }
        }
        let m = nx.iter().copied().fold(f64::INFINITY, f64::min);
        alpha[i + 1] = nx.map(|v| v - m);
    }
    let mut beta = [0.0f64; 4];
    let mut bits = vec![0u8; k];
    let mut rel = vec![0f32; k];
    for i in (0..k).rev() {
        let mut b = [f64::INFINITY; 4];
        for (s, bs) in b.iter_mut().enumerate() {
            for n in 0..2 {
                let t = ((s & 1) << 1) | n;
                *bs = bs.min(cost(i, s, n) + beta[t]);
            }
        }
        let (mut mark, mut space) = (f64::INFINITY, f64::INFINITY);
        for s in 0..4 {
            let v = alpha[i][s] + b[s];
            if s & 1 != 0 {
                mark = mark.min(v);
            } else {
                space = space.min(v);
            }
        }
        let llr = space - mark;
        bits[i] = u8::from(llr < 0.0);
        rel[i] = if llr.is_finite() {
            llr.abs() as f32
        } else {
            0.0
        };
        let m = b.iter().copied().fold(f64::INFINITY, f64::min);
        beta = b.map(|v| v - m);
    }
    (bits, rel)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn makes_fewer_errors_than_the_slicer() {
        // the levels of BT 0.25 (a symbol between two of the other sign at 0.9 - 2 * 0.38) and some noise
        let n = 4000;
        let mut s = 12345u32;
        let mut rnd = || {
            s = s.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            f64::from(s >> 8) / f64::from(1u32 << 24) - 0.5
        };
        let a: Vec<f64> = (0..n)
            .map(|_| if rnd() < 0.0 { -1.0 } else { 1.0 })
            .collect();
        let y: Vec<f32> = (0..n)
            .map(|i| {
                let p = if i > 0 { a[i - 1] } else { 1.0 };
                let q = if i + 1 < n { a[i + 1] } else { 1.0 };
                let noise = (rnd() + rnd() + rnd()) * 0.5;
                (0.9 * a[i] + 0.38 * (p + q) + noise) as f32
            })
            .collect();
        let slicer = (1..n - 1).filter(|&i| (y[i] < 0.0) != (a[i] < 0.0)).count();
        let (bits, rel) = equalise(&y).unwrap();
        let search = (1..n - 1)
            .filter(|&i| (bits[i] != 0) != (a[i] < 0.0))
            .count();
        assert!(slicer > 40, "{slicer}");
        assert!(search * 3 < slicer, "search {search}, slicer {slicer}");
        // the wrong decisions are the doubtful ones
        let wrong: f32 = (1..n - 1)
            .filter(|&i| (bits[i] != 0) != (a[i] < 0.0))
            .map(|i| rel[i])
            .sum::<f32>()
            / search.max(1) as f32;
        let all: f32 = rel.iter().sum::<f32>() / n as f32;
        assert!(wrong < all / 2.0, "{wrong} {all}");
    }
}
