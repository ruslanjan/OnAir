// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Stream order [L1-pre][L1-post][data] to `n_p2` P2 symbols of `c_p2` cells.
pub fn p2_distribute(
    stream: &[Complex32],
    n_p2: usize,
    c_p2: usize,
    n_pre: usize,
    n_post: usize,
) -> Vec<Vec<Complex32>> {
    let z = Complex32::new(0.0, 0.0);
    let mut sym = vec![vec![z; c_p2]; n_p2];
    if n_p2 == 0 {
        return sym;
    }
    let at = |j: usize| stream.get(j).copied().unwrap_or(z);
    if n_p2 == 1 {
        for i in 0..c_p2 {
            sym[0][i] = at(i);
        }
        return sym;
    }
    for (n, s) in sym.iter_mut().enumerate() {
        let mut idx = 0;
        for j in 0..n_pre / n_p2 {
            if idx < c_p2 {
                s[idx] = at(n + j * n_p2);
                idx += 1;
            }
        }
        for j in 0..n_post / n_p2 {
            if idx < c_p2 {
                s[idx] = at(n_pre + n + j * n_p2);
                idx += 1;
            }
        }
    }
    let mut rd = n_pre + n_post;
    for s in sym.iter_mut() {
        for idx in (n_pre / n_p2 + n_post / n_p2)..c_p2 {
            s[idx] = at(rd);
            rd += 1;
        }
    }
    sym
}

/// The inverse of [`p2_distribute`] for any element (cells, noise values).
pub fn p2_gather<T: Copy + Default>(
    sym: &[Vec<T>],
    n_p2: usize,
    c_p2: usize,
    n_pre: usize,
    n_post: usize,
) -> Vec<T> {
    let total = n_p2 * c_p2;
    let mut stream = vec![T::default(); total];
    if sym.len() < n_p2 || n_p2 == 0 {
        return stream;
    }
    let cell = |n: usize, i: usize| sym[n].get(i).copied().unwrap_or_default();
    if n_p2 == 1 {
        for i in 0..c_p2 {
            stream[i] = cell(0, i);
        }
        return stream;
    }
    let n_pre = n_pre.min(total);
    let n_post = n_post.min(total - n_pre);
    for n in 0..n_p2 {
        let mut idx = 0;
        for j in 0..n_pre / n_p2 {
            if idx < c_p2 {
                let k = n + j * n_p2;
                if k < total {
                    stream[k] = cell(n, idx);
                }
                idx += 1;
            }
        }
        for j in 0..n_post / n_p2 {
            if idx < c_p2 {
                let k = n_pre + n + j * n_p2;
                if k < total {
                    stream[k] = cell(n, idx);
                }
                idx += 1;
            }
        }
    }
    let mut rd = n_pre + n_post;
    for n in 0..n_p2 {
        for idx in (n_pre / n_p2 + n_post / n_p2)..c_p2 {
            if rd < total {
                stream[rd] = cell(n, idx);
                rd += 1;
            }
        }
    }
    stream
}
