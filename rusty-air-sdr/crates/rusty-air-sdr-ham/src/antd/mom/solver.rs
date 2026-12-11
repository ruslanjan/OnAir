// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// Solve one frequency with a ready mesh.
pub fn solve_mesh(m: &Model, mesh: &Mesh, f: f64) -> Solution {
    let mut sol = Solution {
        f_hz: f,
        mesh: mesh.clone(),
        ..Solution::default()
    };
    let nb = mesh.basis.len();
    let ns = mesh.segs.len();
    if nb == 0 {
        sol.error =
            "no current can flow: no wire has a connected point (check the feed and the wire ends)"
                .into();
        return sol;
    }
    if !(f > 0.0) || !f.is_finite() {
        sol.error = "the frequency must be above 0".into();
        return sol;
    }
    let w = 2.0 * PI * f;
    let k = w / C0;
    let jwmu = J * (w * MU0);
    let sc = 1.0 / (J * (w * EPS0));
    let kk = image_k(&m.ground, f);
    let img = m.ground.kind != GroundType::Free;
    let mut pieces: Vec<Vec<PieceRef>> = vec![Vec::new(); ns];
    for (b, bs) in mesh.basis.iter().enumerate() {
        for q in 0..bs.n_pieces {
            pieces[bs.seg[q]].push(PieceRef {
                basis: b,
                shape: if bs.rise[q] { 0 } else { 1 },
                sign: bs.sign[q],
            });
        }
    }
    let mut t = vec![Vec3::default(); ns];
    let mut len = vec![0.0; ns];
    for s in 0..ns {
        let d = mesh.segs[s].b - mesh.segs[s].a;
        len[s] = d.norm();
        t[s] = d * (1.0 / len[s].max(1e-30));
    }
    let mut z = vec![C::default(); nb * nb];
    // the rows of one test segment p, computed in parallel over p
    let row_of = |p: usize| -> Vec<(usize, usize, C)> {
        let mut out = Vec::new();
        if pieces[p].is_empty() {
            return out;
        }
        for q in 0..ns {
            if pieces[q].is_empty() {
                continue;
            }
            let pi = pair_integrals(
                mesh.segs[p].a,
                t[p],
                len[p],
                mesh.segs[q].a,
                t[q],
                len[q],
                mesh.segs[q].radius,
                k,
            );
            let pj = if img {
                pair_integrals(
                    mesh.segs[p].a,
                    t[p],
                    len[p],
                    mesh.segs[q].a.mirror_z(),
                    t[q].mirror_z(),
                    len[q],
                    mesh.segs[q].radius,
                    k,
                )
            } else {
                PairInt::default()
            };
            let tt = t[p].dot(t[q]);
            let timg = if img {
                -kk * (t[p].x * t[q].x + t[p].y * t[q].y) + kk * (t[p].z * t[q].z)
            } else {
                C::default()
            };
            for pm in &pieces[p] {
                let dfm = f64::from(pm.sign) * if pm.shape == 0 { 1.0 } else { -1.0 } / len[p];
                for pn in &pieces[q] {
                    let dfn = f64::from(pn.sign) * if pn.shape == 0 { 1.0 } else { -1.0 } / len[q];
                    let sgn = f64::from(pm.sign * pn.sign);
                    let mut zz =
                        jwmu * (sgn * tt) * pi.v[pm.shape][pn.shape] + sc * (dfm * dfn) * pi.s;
                    if img {
                        zz += jwmu * sgn * timg * pj.v[pm.shape][pn.shape]
                            - sc * (dfm * dfn) * kk * pj.s;
                    }
                    out.push((pm.basis, pn.basis, zz));
                }
            }
        }
        out
    };
    let threads = std::thread::available_parallelism()
        .map_or(1, |n| n.get())
        .min(8);
    if ns > 60 && threads > 1 {
        let chunks: Vec<Vec<(usize, usize, C)>> = std::thread::scope(|sc| {
            let hs: Vec<_> = (0..threads)
                .map(|q| {
                    let row_of = &row_of;
                    sc.spawn(move || {
                        let mut v = Vec::new();
                        let mut p = q;
                        while p < ns {
                            v.extend(row_of(p));
                            p += threads;
                        }
                        v
                    })
                })
                .collect();
            hs.into_iter()
                .map(|h| h.join().unwrap_or_default())
                .collect()
        });
        for c in chunks {
            for (a, b, v) in c {
                z[a * nb + b] += v;
            }
        }
    } else {
        for p in 0..ns {
            for (a, b, v) in row_of(p) {
                z[a * nb + b] += v;
            }
        }
    }
    // lossy wires
    let mut zs = vec![C::default(); ns];
    for s in 0..ns {
        zs[s] = wire_zs(mesh.segs[s].radius, mesh.segs[s].conductivity, f);
        if zs[s] == C::default() {
            continue;
        }
        for a in &pieces[s] {
            for b in &pieces[s] {
                let f3 = if a.shape == b.shape {
                    1.0 / 3.0
                } else {
                    1.0 / 6.0
                };
                z[a.basis * nb + b.basis] += zs[s] * (len[s] * f64::from(a.sign * b.sign) * f3);
            }
        }
    }
    for (i, l) in m.loads.iter().enumerate() {
        if let Some(Some(b)) = mesh.load_basis.get(i) {
            z[b * nb + b] += load_impedance(l, f);
        }
    }
    // excitation
    let mut v = vec![C::default(); nb];
    let mut any_src = false;
    let mut src_at: Vec<Option<usize>> = vec![None; nb];
    for (i, s) in m.sources.iter().enumerate() {
        if s.line.is_some() {
            any_src = true;
            continue;
        }
        let Some(Some(b)) = mesh.src_basis.get(i) else {
            continue;
        };
        v[*b] += s.volts * f64::from(mesh.src_sign[i]);
        if src_at[*b].is_none() {
            src_at[*b] = Some(i);
        }
        any_src = true;
    }
    if !any_src {
        sol.error = "no source: put a feed point on a wire".into();
        return sol;
    }
    // transmission lines: the ports and their admittance matrix
    #[derive(Clone, Copy)]
    struct Port {
        basis: Option<usize>,
        src: Option<usize>,
        vs: C,
    }
    let mut ports: Vec<Port> = Vec::new();
    let mut port_of = |basis: Option<usize>, src: Option<usize>| -> usize {
        if let Some(i) = ports.iter().position(|p| match basis {
            Some(b) => p.basis == Some(b),
            None => p.basis.is_none() && p.src == src,
        }) {
            return i;
        }
        ports.push(Port {
            basis,
            src,
            vs: C::default(),
        });
        ports.len() - 1
    };
    let mut ylines: Vec<(usize, usize, C, C)> = Vec::new();
    for (i, tl) in m.lines.iter().enumerate() {
        let (Some(Some(b1)), Some(b2)) = (mesh.tl_basis1.get(i), mesh.tl_basis2.get(i)) else {
            continue;
        };
        let drv = m.sources.iter().position(|s| s.line == Some(i));
        if (b2.is_none() && drv.is_none()) || *b2 == Some(*b1) {
            continue;
        }
        let mut l = tl.length;
        if l <= 0.0 {
            l = b2.map_or(0.0, |b2| {
                (mesh.basis[*b1].node - mesh.basis[b2].node).norm()
            });
        }
        let l = l.max(1e-6);
        let beta = w / (C0 * tl.vf.max(0.01));
        let alpha = (tl.loss_db_per_m / 8.685_889_638).max(1e-7 / l);
        let gl = C::new(alpha, beta) * l;
        let z11 = tl.z0 / ctanh(gl);
        let z12 = tl.z0 / gl.sinh();
        let s12 = if tl.crossed { -1.0 } else { 1.0 }
            * f64::from(mesh.tl_sign1[i])
            * if b2.is_some() {
                f64::from(mesh.tl_sign2[i])
            } else {
                1.0
            };
        let det = z11 * z11 - z12 * z12;
        let p1 = port_of(Some(*b1), None);
        let p2 = match b2 {
            Some(b2) => port_of(Some(*b2), None),
            None => port_of(None, drv),
        };
        ylines.push((p1, p2, z11 / det, -s12 * z12 / det));
    }
    let np = ports.len();
    let mut y = vec![C::default(); np * np];
    for &(p1, p2, y11, y12) in &ylines {
        y[p1 * np + p1] += y11;
        y[p2 * np + p2] += y11;
        y[p1 * np + p2] += y12;
        y[p2 * np + p1] += y12;
    }
    let (mut ff, mut ss) = (Vec::new(), Vec::new());
    for (i, pt) in ports.iter_mut().enumerate() {
        match pt.basis {
            Some(b) => {
                if let Some(si) = src_at[b] {
                    pt.src = Some(si);
                    pt.vs = m.sources[si].volts * f64::from(mesh.src_sign[si]);
                }
            }
            None => {
                if let Some(si) = pt.src {
                    pt.vs = m.sources[si].volts;
                }
            }
        }
        if pt.basis.is_some() && pt.src.is_none() {
            ff.push(i);
        } else {
            ss.push(i);
        }
    }
    let nf = ff.len();
    let mut zff = vec![C::default(); nf * nf];
    let mut yfs_vs = vec![C::default(); nf];
    if nf > 0 {
        let mut yff = vec![C::default(); nf * nf];
        for i in 0..nf {
            for j in 0..nf {
                yff[i * nf + j] = y[ff[i] * np + ff[j]];
            }
        }
        let mut pv = Vec::new();
        if !lu_factor(&mut yff, nf, &mut pv) {
            sol.error = "the transmission lines form a singular network".into();
            return sol;
        }
        for j in 0..nf {
            let mut e = vec![C::default(); nf];
            e[j] = C::new(1.0, 0.0);
            lu_solve(&yff, nf, &pv, &mut e);
            for i in 0..nf {
                zff[i * nf + j] = e[i];
            }
        }
        for i in 0..nf {
            for &s2 in &ss {
                yfs_vs[i] += y[ff[i] * np + s2] * ports[s2].vs;
            }
        }
        for i in 0..nf {
            let mut add = C::default();
            let bi = ports[ff[i]].basis.unwrap_or(0);
            for j in 0..nf {
                let bj = ports[ff[j]].basis.unwrap_or(0);
                z[bi * nb + bj] += zff[i * nf + j];
                add += zff[i * nf + j] * yfs_vs[j];
            }
            v[bi] -= add;
        }
    }
    let mut piv = Vec::new();
    if !lu_factor(&mut z, nb, &mut piv) {
        sol.error = "the matrix is singular (overlapping wires or a zero-length segment?)".into();
        return sol;
    }
    lu_solve(&z, nb, &piv, &mut v);
    if v.iter().any(|c| !c.re.is_finite() || !c.im.is_finite()) {
        sol.error = "the solution is not finite (check the model)".into();
        return sol;
    }
    sol.seg_i = vec![SegCurrent::default(); ns];
    for (b, bs) in mesh.basis.iter().enumerate() {
        for q in 0..bs.n_pieces {
            let c = v[b] * f64::from(bs.sign[q]);
            if bs.rise[q] {
                sol.seg_i[bs.seg[q]].ib += c;
            } else {
                sol.seg_i[bs.seg[q]].ia += c;
            }
        }
    }
    let mut vp = vec![C::default(); np];
    let mut inet = vec![C::default(); np];
    for &s2 in &ss {
        vp[s2] = ports[s2].vs;
    }
    for i in 0..nf {
        let mut acc = C::default();
        for j in 0..nf {
            acc += zff[i * nf + j] * (v[ports[ff[j]].basis.unwrap_or(0)] + yfs_vs[j]);
        }
        vp[ff[i]] = -acc;
    }
    for i in 0..np {
        for j in 0..np {
            inet[i] += y[i * np + j] * vp[j];
        }
    }
    for (i, s) in m.sources.iter().enumerate() {
        let b = mesh.src_basis.get(i).copied().flatten();
        let mut cur = None;
        for &s2 in &ss {
            if ports[s2].src == Some(i) {
                cur = Some(match ports[s2].basis {
                    Some(pb) => (v[pb] + inet[s2]) * f64::from(mesh.src_sign[i]),
                    None => inet[s2],
                });
            }
        }
        if cur.is_none()
            && let Some(b) = b
        {
            cur = Some(v[b] * f64::from(mesh.src_sign[i]));
        }
        match cur {
            None => {
                sol.src_z.push(C::new(f64::NAN, f64::NAN));
                sol.src_i.push(C::default());
            }
            Some(ic) => {
                sol.src_i.push(ic);
                sol.src_z.push(if ic.norm() > 0.0 {
                    s.volts / ic
                } else {
                    C::new(1e12, 0.0)
                });
                sol.p_in += 0.5 * (s.volts * ic.conj()).re;
            }
        }
    }
    if let Some(z0) = sol.src_z.iter().find(|z| z.re.is_finite()) {
        sol.zin = *z0;
    }
    for (i, l) in m.loads.iter().enumerate() {
        if let Some(Some(b)) = mesh.load_basis.get(i) {
            sol.p_loss += 0.5 * v[*b].norm_sqr() * load_impedance(l, f).re;
        }
    }
    for s in 0..ns {
        if zs[s] == C::default() {
            continue;
        }
        let (ia, ib) = (sol.seg_i[s].ia, sol.seg_i[s].ib);
        sol.p_loss +=
            0.5 * zs[s].re * len[s] * (ia.norm_sqr() + ib.norm_sqr() + (ia * ib.conj()).re) / 3.0;
    }
    sol.coef = v;
    sol.ok = true;
    sol
}

/// Mesh and solve one frequency.
pub fn solve(m: &Model, f: f64) -> Solution {
    solve_scaled(m, f, 1.0)
}
