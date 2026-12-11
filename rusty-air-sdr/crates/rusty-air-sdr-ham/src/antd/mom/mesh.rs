// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

/// The mesh for frequencies up to `f_max`; a node at every source, load and line end.
pub fn build_mesh(m: &Model, f_max: f64, seg_scale: f64) -> Mesh {
    let mut me = Mesh::default();
    let ext = model_extent(m);
    let mut min_len = ext;
    for w in &m.wires {
        if w.length() > 0.0 {
            min_len = min_len.min(w.length());
        }
    }
    let tol = (1e-4 * ext).min(0.05 * min_len).max(1e-7);
    let gnd = m.ground.kind != GroundType::Free;
    let connected = |wi: usize, p: Vec3| {
        if gnd && p.z.abs() < tol {
            return true;
        }
        m.wires
            .iter()
            .enumerate()
            .any(|(j, w)| j != wi && ((w.a - p).norm() < tol || (w.b - p).norm() < tol))
    };
    let driven = |li: usize| m.sources.iter().any(|s| s.line == Some(li));
    let mut seg_wire_start = vec![0usize; m.wires.len() + 1];
    for (wi, w) in m.wires.iter().enumerate() {
        seg_wire_start[wi] = me.segs.len();
        let len = w.length();
        if !(len > 0.0) || !len.is_finite() {
            me.warnings
                .push(format!("wire {} has zero length (skipped)", wi + 1));
            continue;
        }
        let both = connected(wi, w.a) && connected(wi, w.b);
        let mut n = if w.segments > 0 {
            w.segments
        } else {
            auto_segments(
                w,
                f_max,
                m.seg_per_wavelength,
                if both { 1 } else { m.min_segments },
            )
        };
        n = ((n as f64 * seg_scale - 1e-9).ceil() as usize).clamp(1, MAX_SEGMENTS);
        let mut br = vec![0.0, 1.0];
        let mut add_br = |wire: usize, pos: f64| {
            if wire == wi && pos > 1e-6 && pos < 1.0 - 1e-6 {
                br.push(pos);
            }
        };
        for s in &m.sources {
            if s.line.is_none() {
                add_br(s.wire, s.pos);
            }
        }
        for l in &m.loads {
            add_br(l.wire, l.pos);
        }
        for (li, t) in m.lines.iter().enumerate() {
            add_br(t.wire1, t.pos1);
            if !driven(li) {
                add_br(t.wire2, t.pos2);
            }
        }
        br.sort_by(f64::total_cmp);
        let mut nodes = Vec::new();
        for p in br.windows(2) {
            let (f0, f1) = (p[0], p[1]);
            if f1 - f0 < 1e-9 {
                continue;
            }
            let k = ((n as f64 * (f1 - f0)).round() as usize).max(1);
            for j in 0..k {
                nodes.push(f0 + (f1 - f0) * j as f64 / k as f64);
            }
        }
        nodes.push(1.0);
        let d = w.b - w.a;
        for p in nodes.windows(2) {
            me.segs.push(Segment {
                a: w.a + d * p[0],
                b: w.a + d * p[1],
                radius: w.radius,
                conductivity: w.conductivity,
                wire: wi,
            });
        }
        let sl = len / (nodes.len().max(2) - 1) as f64;
        if w.radius > 0.0 && sl / w.radius < 2.0 {
            me.warnings.push(format!(
                "wire {}: segments only {:.1} radii long (thin-wire limit; use fewer segments or a thinner wire)",
                wi + 1,
                sl / w.radius
            ));
        }
        if sl > C0 / f_max.max(1.0) / 10.0 * 1.01 {
            me.warnings.push(format!(
                "wire {}: segments longer than a tenth of a wavelength",
                wi + 1
            ));
        }
    }
    seg_wire_start[m.wires.len()] = me.segs.len();
    if me.segs.len() > MAX_SEGMENTS {
        me.warnings.push(format!(
            "too many segments ({}): at most {MAX_SEGMENTS}",
            me.segs.len()
        ));
        me.segs.clear();
        return me;
    }
    // nodes: merge coinciding segment ends
    let mut node_pos: Vec<Vec3> = Vec::new();
    let mut node_ends: Vec<Vec<(usize, usize)>> = Vec::new();
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let key = |p: Vec3| {
        let q = tol * 4.0;
        (
            (p.x / q).floor() as i64,
            (p.y / q).floor() as i64,
            (p.z / q).floor() as i64,
        )
    };
    let find_node = |grid: &HashMap<(i64, i64, i64), Vec<usize>>,
                     node_pos: &[Vec3],
                     p: Vec3|
     -> Option<usize> {
        let k0 = key(p);
        for dx in -1..=1 {
            for dy in -1..=1 {
                for dz in -1..=1 {
                    if let Some(ids) = grid.get(&(k0.0 + dx, k0.1 + dy, k0.2 + dz)) {
                        for &id in ids {
                            if (node_pos[id] - p).norm() < tol {
                                return Some(id);
                            }
                        }
                    }
                }
            }
        }
        None
    };
    for s in 0..me.segs.len() {
        for e in 0..2 {
            let p = if e == 1 { me.segs[s].b } else { me.segs[s].a };
            let id = match find_node(&grid, &node_pos, p) {
                Some(id) => id,
                None => {
                    let id = node_pos.len();
                    node_pos.push(p);
                    node_ends.push(Vec::new());
                    grid.entry(key(p)).or_default().push(id);
                    id
                }
            };
            node_ends[id].push((s, e));
        }
    }
    let piece = |b: &mut Basis, k: usize, ne: (usize, usize), inflow: bool| {
        b.seg[k] = ne.0;
        b.rise[k] = ne.1 == 1;
        b.sign[k] = if inflow {
            if ne.1 == 1 { 1 } else { -1 }
        } else if ne.1 == 0 {
            1
        } else {
            -1
        };
    };
    let mut node_first = vec![0usize; node_pos.len()];
    let mut node_count = vec![0usize; node_pos.len()];
    for nd in 0..node_pos.len() {
        let ends = &node_ends[nd];
        let on_ground = gnd && node_pos[nd].z.abs() < tol;
        node_first[nd] = me.basis.len();
        if on_ground {
            for &ne in ends {
                let mut b = Basis {
                    n_pieces: 1,
                    node: node_pos[nd],
                    ..Basis::default()
                };
                piece(&mut b, 0, ne, false);
                me.basis.push(b);
            }
        } else if ends.len() >= 2 {
            for &ne in &ends[1..] {
                let mut b = Basis {
                    n_pieces: 2,
                    node: node_pos[nd],
                    ..Basis::default()
                };
                piece(&mut b, 0, ends[0], true);
                piece(&mut b, 1, ne, false);
                me.basis.push(b);
            }
            if ends.len() > 2 {
                let rmin = ends
                    .iter()
                    .map(|e| me.segs[e.0].radius)
                    .fold(f64::MAX, f64::min);
                let rmax = ends.iter().map(|e| me.segs[e.0].radius).fold(0.0, f64::max);
                if rmax > 3.0 * rmin {
                    me.warnings.push(
                        "a junction joins wires of very different radius (less accurate)".into(),
                    );
                }
            }
        }
        node_count[nd] = me.basis.len() - node_first[nd];
    }
    let place = |me: &Mesh, wire: usize, pos: f64| -> (Option<usize>, i32) {
        let Some(w) = m.wires.get(wire) else {
            return (None, 1);
        };
        let p = w.a + (w.b - w.a) * pos.clamp(0.0, 1.0);
        let mut best = None;
        let mut bd = f64::MAX;
        for s in seg_wire_start[wire]..seg_wire_start[wire + 1] {
            for q in [me.segs[s].a, me.segs[s].b] {
                let d = (q - p).norm();
                if d < bd {
                    bd = d;
                    best = find_node(&grid, &node_pos, q);
                }
            }
        }
        let Some(best) = best else { return (None, 1) };
        let mut pick: Option<(usize, usize)> = None;
        for bi in node_first[best]..node_first[best] + node_count[best] {
            let b = &me.basis[bi];
            for k in 0..b.n_pieces {
                if me.segs[b.seg[k]].wire == wire && (pick.is_none() || k == 1) {
                    pick = Some((bi, k));
                }
            }
        }
        match pick {
            Some((bi, k)) => (Some(bi), me.basis[bi].sign[k]),
            None => (None, 1),
        }
    };
    for s in &m.sources {
        if s.line.is_some() {
            me.src_basis.push(None);
            me.src_sign.push(1);
            continue;
        }
        let (b, sg) = place(&me, s.wire, s.pos);
        if b.is_none() {
            me.warnings
                .push("a source is not on a wire point that carries current (free end?)".into());
        }
        me.src_basis.push(b);
        me.src_sign.push(sg);
    }
    for l in &m.loads {
        let (b, _) = place(&me, l.wire, l.pos);
        if b.is_none() {
            me.warnings
                .push("a load is not on a wire point that carries current".into());
        }
        me.load_basis.push(b);
    }
    for (i, t) in m.lines.iter().enumerate() {
        let drv = driven(i);
        let (b1, s1) = place(&me, t.wire1, t.pos1);
        let (b2, s2) = if drv {
            (None, 1)
        } else {
            place(&me, t.wire2, t.pos2)
        };
        if b1.is_none() || (!drv && b2.is_none()) || (b2.is_some() && b1 == b2) {
            me.warnings
                .push("a transmission line end is not on a usable wire point".into());
        }
        me.tl_basis1.push(b1);
        me.tl_basis2.push(b2);
        me.tl_driven.push(drv);
        me.tl_sign1.push(s1);
        me.tl_sign2.push(s2);
    }
    me
}

// ---- LU ----

/// LU with partial pivoting, row-major `a` (n x n). False when singular.
pub fn lu_factor(a: &mut [C], n: usize, piv: &mut Vec<usize>) -> bool {
    piv.clear();
    piv.resize(n, 0);
    if a.len() < n * n {
        return false;
    }
    let mag1 = |z: C| z.re.abs() + z.im.abs();
    for k in 0..n {
        let mut p = k;
        let mut best = mag1(a[k * n + k]);
        for i in k + 1..n {
            let v = mag1(a[i * n + k]);
            if v > best {
                best = v;
                p = i;
            }
        }
        piv[k] = p;
        if best == 0.0 || !best.is_finite() {
            return false;
        }
        if p != k {
            for j in 0..n {
                a.swap(k * n + j, p * n + j);
            }
        }
        let inv = 1.0 / a[k * n + k];
        let (top, rest) = a.split_at_mut((k + 1) * n);
        let rowk = &top[k * n..k * n + n];
        for i in 0..n - k - 1 {
            let row = &mut rest[i * n..i * n + n];
            let l = row[k] * inv;
            row[k] = l;
            if l.re == 0.0 && l.im == 0.0 {
                continue;
            }
            for j in k + 1..n {
                row[j] -= l * rowk[j];
            }
        }
    }
    true
}

/// Solve with the factors of [`lu_factor`]; `b` becomes x.
pub fn lu_solve(lu: &[C], n: usize, piv: &[usize], b: &mut [C]) {
    for (k, &pk) in piv.iter().enumerate().take(n) {
        if pk != k {
            b.swap(k, pk);
        }
    }
    for i in 0..n {
        let mut s = b[i];
        for j in 0..i {
            s -= lu[i * n + j] * b[j];
        }
        b[i] = s;
    }
    for i in (0..n).rev() {
        let mut s = b[i];
        for j in i + 1..n {
            s -= lu[i * n + j] * b[j];
        }
        b[i] = s / lu[i * n + i];
    }
}

pub fn load_impedance(l: &Load, f: f64) -> C {
    let w = 2.0 * PI * f;
    match l.kind {
        LoadType::Rx => C::new(l.r, l.x),
        LoadType::SeriesRlc => {
            let mut z = C::new(l.r, w * l.l);
            if l.c > 0.0 {
                z += C::new(0.0, -1.0 / (w * l.c));
            }
            z
        }
        LoadType::ParallelRlc => {
            let mut y = C::default();
            if l.r > 0.0 {
                y += 1.0 / l.r;
            }
            if l.l > 0.0 {
                y += C::new(0.0, -1.0 / (w * l.l));
            }
            if l.c > 0.0 {
                y += C::new(0.0, w * l.c);
            }
            if y.norm() < 1e-15 {
                C::new(1e12, 0.0)
            } else {
                1.0 / y
            }
        }
    }
}

pub fn reflection(z: C, z0: f64) -> C {
    (z - z0) / (z + z0)
}

pub fn vswr(z: C, z0: f64) -> f64 {
    let g = reflection(z, z0).norm();
    if !(g < 0.999_999) {
        1e6
    } else {
        (1.0 + g) / (1.0 - g)
    }
}
