// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The method-of-moments solver: mesh, impedance matrix, excitation,
//! currents, far field and pattern. Port of `core/src/antd/antd_mom.cpp`
//! and `antd_lu.cpp`.

use num_complex::Complex64 as C;
use std::collections::HashMap;
use std::f64::consts::PI;
use std::sync::OnceLock;

pub const C0: f64 = 299_792_458.0;
pub const MU0: f64 = 1.256_637_062_12e-6;
pub const EPS0: f64 = 8.854_187_812_8e-12;
pub const ETA0: f64 = 376.730_313_668;

const J: C = C::new(0.0, 1.0);

/// A point or a direction.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Vec3 { x, y, z }
    }
    pub fn dot(self, o: Vec3) -> f64 {
        self.x * o.x + self.y * o.y + self.z * o.z
    }
    pub fn norm(self) -> f64 {
        self.dot(self).sqrt()
    }
    fn mirror_z(self) -> Vec3 {
        Vec3::new(self.x, self.y, -self.z)
    }
}

impl std::ops::Add for Vec3 {
    type Output = Vec3;
    fn add(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x + o.x, self.y + o.y, self.z + o.z)
    }
}
impl std::ops::Sub for Vec3 {
    type Output = Vec3;
    fn sub(self, o: Vec3) -> Vec3 {
        Vec3::new(self.x - o.x, self.y - o.y, self.z - o.z)
    }
}
impl std::ops::Mul<f64> for Vec3 {
    type Output = Vec3;
    fn mul(self, s: f64) -> Vec3 {
        Vec3::new(self.x * s, self.y * s, self.z * s)
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Wire {
    pub a: Vec3,
    pub b: Vec3,
    /// Metres.
    pub radius: f64,
    /// 0: automatic.
    pub segments: usize,
    /// S/m; 0 = a perfect conductor.
    pub conductivity: f64,
}

impl Wire {
    pub fn new(a: Vec3, b: Vec3, radius: f64) -> Self {
        Wire {
            a,
            b,
            radius,
            segments: 0,
            conductivity: 0.0,
        }
    }
    pub fn length(&self) -> f64 {
        (self.b - self.a).norm()
    }
}

/// A delta-gap voltage source.
#[derive(Debug, Clone, PartialEq)]
pub struct Source {
    pub wire: usize,
    /// 0..1 along the wire from a to b.
    pub pos: f64,
    pub volts: C,
    /// Some(i): the source drives end 2 of transmission line i.
    pub line: Option<usize>,
}

impl Source {
    pub fn at(wire: usize, pos: f64) -> Self {
        Source {
            wire,
            pos,
            volts: C::new(1.0, 0.0),
            line: None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum LoadType {
    #[default]
    Rx,
    SeriesRlc,
    ParallelRlc,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Load {
    pub wire: usize,
    pub pos: f64,
    pub kind: LoadType,
    pub r: f64,
    pub x: f64,
    /// Henry and farad.
    pub l: f64,
    pub c: f64,
}

/// A transmission line between two wire points (as the NEC TL card).
#[derive(Debug, Clone, PartialEq)]
pub struct TLine {
    pub wire1: usize,
    pub wire2: usize,
    pub pos1: f64,
    pub pos2: f64,
    pub z0: f64,
    /// Metres; 0 = the straight distance.
    pub length: f64,
    pub vf: f64,
    pub loss_db_per_m: f64,
    pub crossed: bool,
}

impl Default for TLine {
    fn default() -> Self {
        TLine {
            wire1: 0,
            wire2: 0,
            pos1: 0.5,
            pos2: 0.5,
            z0: 50.0,
            length: 0.0,
            vf: 1.0,
            loss_db_per_m: 0.0,
            crossed: false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GroundType {
    #[default]
    Free,
    Perfect,
    Real,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ground {
    pub kind: GroundType,
    pub epsr: f64,
    pub sigma: f64,
}

impl Default for Ground {
    fn default() -> Self {
        Ground {
            kind: GroundType::Free,
            epsr: 13.0,
            sigma: 0.005,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Model {
    pub name: String,
    pub wires: Vec<Wire>,
    pub sources: Vec<Source>,
    pub loads: Vec<Load>,
    pub lines: Vec<TLine>,
    pub ground: Ground,
    pub seg_per_wavelength: f64,
    pub min_segments: usize,
}

impl Default for Model {
    fn default() -> Self {
        Model {
            name: String::new(),
            wires: Vec::new(),
            sources: Vec::new(),
            loads: Vec::new(),
            lines: Vec::new(),
            ground: Ground::default(),
            seg_per_wavelength: 20.0,
            min_segments: 3,
        }
    }
}

/// Most segments in one model (the matrix is n^2 complex numbers).
pub const MAX_SEGMENTS: usize = 3000;

// ---- Gauss-Legendre rules on [0, 1] ----

struct Rule {
    x: Vec<f64>,
    w: Vec<f64>,
}

fn make_rule(n: usize) -> Rule {
    let mut r = Rule {
        x: vec![0.0; n],
        w: vec![0.0; n],
    };
    for i in 0..n {
        let mut z = (PI * (i as f64 + 0.75) / (n as f64 + 0.5)).cos();
        let mut pp = 0.0;
        for _ in 0..100 {
            let (mut p1, mut p2) = (1.0, 0.0);
            for j in 1..=n {
                let p3 = p2;
                p2 = p1;
                p1 = ((2.0 * j as f64 - 1.0) * z * p2 - (j as f64 - 1.0) * p3) / j as f64;
            }
            pp = n as f64 * (z * p1 - p2) / (z * z - 1.0);
            let z1 = z;
            z -= p1 / pp;
            if (z - z1).abs() < 1e-15 {
                break;
            }
        }
        r.x[i] = 0.5 * (1.0 - z);
        r.w[i] = 1.0 / ((1.0 - z * z) * pp * pp);
    }
    r
}

fn rule(n: usize) -> &'static Rule {
    static R: OnceLock<[Rule; 5]> = OnceLock::new();
    let r = R.get_or_init(|| {
        [
            make_rule(2),
            make_rule(3),
            make_rule(4),
            make_rule(6),
            make_rule(8),
        ]
    });
    match n {
        2 => &r[0],
        3 => &r[1],
        4 => &r[2],
        6 => &r[3],
        _ => &r[4],
    }
}

/// tanh of a complex number, stable near the poles (num-complex divides by
/// cosh(2a) + cos(2b), which is 0 at a = 0, b = pi / 2).
pub fn ctanh(z: C) -> C {
    let ta = z.re.tanh();
    let (sb, cb) = z.im.sin_cos();
    C::new(ta * cb, sb) / C::new(cb, ta * sb)
}

/// The quasi-static image factor (eps_c - 1) / (eps_c + 1).
fn image_k(g: &Ground, f: f64) -> C {
    match g.kind {
        GroundType::Perfect => C::new(1.0, 0.0),
        GroundType::Free => C::new(0.0, 0.0),
        GroundType::Real => {
            let ec = C::new(g.epsr, -g.sigma / (2.0 * PI * f * EPS0));
            (ec - 1.0) / (ec + 1.0)
        }
    }
}

#[derive(Clone, Copy, Default)]
struct PairInt {
    s: C,
    /// [test shape][source shape]; shape 0 = rise (u/L), 1 = fall.
    v: [[C; 2]; 2],
}

#[allow(clippy::too_many_arguments)]
fn pair_integrals(
    pa: Vec3,
    tp: Vec3,
    lp: f64,
    qa: Vec3,
    tq: Vec3,
    lq: f64,
    aq: f64,
    k: f64,
) -> PairInt {
    let mut r = PairInt::default();
    let pc = pa + tp * (lp * 0.5);
    let qc = qa + tq * (lq * 0.5);
    let dc = (pc - qc).norm();
    let near = dc < 2.0 * (lp + lq) + 10.0 * aq;
    let inv4pi = 1.0 / (4.0 * PI);
    let mut accum = |v: f64, wv: f64, g0: C, g1: C| {
        let tr = v / lp;
        let tf = 1.0 - tr;
        r.s += g0 * wv;
        r.v[0][0] += g1 * (wv * tr);
        r.v[0][1] += (g0 - g1) * (wv * tr);
        r.v[1][0] += g1 * (wv * tf);
        r.v[1][1] += (g0 - g1) * (wv * tf);
    };
    if !near {
        let rt = rule(3);
        let rs = rule(if dc < 6.0 * (lp + lq) { 4 } else { 3 });
        for i in 0..rt.x.len() {
            let v = rt.x[i] * lp;
            let p = pa + tp * v;
            let (mut g0, mut g1) = (C::default(), C::default());
            for j in 0..rs.x.len() {
                let u = rs.x[j] * lq;
                let d = p - (qa + tq * u);
                let rr = (d.dot(d) + aq * aq).sqrt();
                let g = (-J * (k * rr)).exp() * (inv4pi / rr * rs.w[j] * lq);
                g0 += g;
                g1 += g * rs.x[j];
            }
            accum(v, rt.w[i] * lp, g0, g1);
        }
        return r;
    }
    let rt = rule(6);
    let rs = rule(4);
    for half in 0..2 {
        for i in 0..rt.x.len() {
            let v = (half as f64 + rt.x[i]) * 0.5 * lp;
            let p = pa + tp * v;
            let d = p - qa;
            let z0 = d.dot(tq);
            let c2 = (d.dot(d) - z0 * z0).max(0.0) + aq * aq;
            let c = c2.sqrt();
            let i0 = ((lq - z0) / c).asinh() + (z0 / c).asinh();
            let i1 = ((lq - z0) * (lq - z0) + c2).sqrt() - (z0 * z0 + c2).sqrt() + z0 * i0;
            let mut g0 = C::new(i0 * inv4pi, 0.0);
            let mut g1 = C::new(i1 * inv4pi / lq, 0.0);
            for j in 0..rs.x.len() {
                let u = rs.x[j] * lq;
                let e = p - (qa + tq * u);
                let rr = (e.dot(e) + aq * aq).sqrt();
                let kr = k * rr;
                let f = if kr < 1e-3 {
                    C::new(-0.5 * kr * k, -k * (1.0 - kr * kr / 6.0))
                } else {
                    ((-J * kr).exp() - 1.0) / rr
                } * (inv4pi * rs.w[j] * lq);
                g0 += f;
                g1 += f * rs.x[j];
            }
            accum(v, rt.w[i] * 0.5 * lp, g0, g1);
        }
    }
    r
}

/// The internal impedance per metre of a round wire (skin effect).
fn wire_zs(radius: f64, sigma: f64, f: f64) -> C {
    if sigma <= 0.0 || radius <= 0.0 {
        return C::default();
    }
    let rdc = 1.0 / (sigma * PI * radius * radius);
    let rs = (2.0 * PI * f * MU0 / (2.0 * sigma)).sqrt();
    let rhf = rs / (2.0 * PI * radius);
    C::new((rdc * rdc + rhf * rhf).sqrt(), rhf)
}

// ---- mesh ----

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Segment {
    pub a: Vec3,
    pub b: Vec3,
    pub radius: f64,
    pub conductivity: f64,
    pub wire: usize,
}

/// One triangle (two pieces) or a half triangle (one piece, at the ground).
#[derive(Debug, Clone, Copy, Default)]
pub struct Basis {
    pub n_pieces: usize,
    pub seg: [usize; 2],
    /// +1: the current flows from the segment's a to b.
    pub sign: [i32; 2],
    /// The triangle rises toward b.
    pub rise: [bool; 2],
    pub node: Vec3,
}

#[derive(Debug, Clone, Default)]
pub struct Mesh {
    pub segs: Vec<Segment>,
    pub basis: Vec<Basis>,
    pub src_basis: Vec<Option<usize>>,
    pub src_sign: Vec<i32>,
    pub load_basis: Vec<Option<usize>>,
    /// Per line: end 1 and end 2 (None at end 2 = the source terminal).
    pub tl_basis1: Vec<Option<usize>>,
    pub tl_basis2: Vec<Option<usize>>,
    pub tl_driven: Vec<bool>,
    pub tl_sign1: Vec<i32>,
    pub tl_sign2: Vec<i32>,
    pub warnings: Vec<String>,
}

/// Segments of a wire with automatic segmentation.
pub fn auto_segments(w: &Wire, f_max: f64, spw: f64, min_seg: usize) -> usize {
    let lam = C0 / f_max.max(1.0);
    let n = (w.length() / lam * spw.max(1.0) - 1e-9).ceil().max(0.0) as usize;
    n.max(min_seg).clamp(1, 4000)
}

pub fn model_extent(m: &Model) -> f64 {
    let Some(w0) = m.wires.first() else {
        return 1.0;
    };
    let (mut lo, mut hi) = (w0.a, w0.a);
    for w in &m.wires {
        for p in [w.a, w.b] {
            lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
            hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
        }
    }
    (hi - lo).norm().max(1e-6)
}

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

// ---- solve ----

#[derive(Debug, Clone, Copy, Default)]
pub struct SegCurrent {
    pub ia: C,
    pub ib: C,
}

#[derive(Debug, Clone, Default)]
pub struct Solution {
    pub ok: bool,
    pub error: String,
    pub f_hz: f64,
    pub mesh: Mesh,
    pub coef: Vec<C>,
    pub seg_i: Vec<SegCurrent>,
    pub src_z: Vec<C>,
    pub src_i: Vec<C>,
    /// The first source's impedance.
    pub zin: C,
    pub p_in: f64,
    pub p_loss: f64,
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

#[derive(Clone, Copy)]
struct PieceRef {
    basis: usize,
    shape: usize,
    sign: i32,
}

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

pub fn solve_scaled(m: &Model, f: f64, seg_scale: f64) -> Solution {
    let mesh = build_mesh(m, f, seg_scale);
    solve_mesh(m, &mesh, f)
}

// ---- far field ----

/// r e^{jkr} E (V): the far field times the distance.
#[derive(Debug, Clone, Copy, Default)]
pub struct FarField {
    pub eth: C,
    pub eph: C,
}

#[allow(clippy::too_many_arguments)]
fn seg_rad(a: Vec3, tt: Vec3, l: f64, ia: C, ib: C, rh: Vec3, k: f64, out: &mut [C; 3]) {
    let r = rule(if l * k > 1.5 { 8 } else { 4 });
    let mut s = C::default();
    for i in 0..r.x.len() {
        let p = a + tt * (r.x[i] * l);
        let cur = ia * (1.0 - r.x[i]) + ib * r.x[i];
        s += cur * (J * (k * rh.dot(p))).exp() * (r.w[i] * l);
    }
    out[0] += s * tt.x;
    out[1] += s * tt.y;
    out[2] += s * tt.z;
}

pub fn far_field(m: &Model, s: &Solution, th_deg: f64, ph_deg: f64) -> FarField {
    let mut f = FarField::default();
    if !s.ok {
        return f;
    }
    let gnd = m.ground.kind != GroundType::Free;
    if gnd && th_deg > 90.0 + 1e-9 {
        return f;
    }
    let (th, ph) = (th_deg.to_radians(), ph_deg.to_radians());
    let (st, ct, sp, cp) = (th.sin(), th.cos(), ph.sin(), ph.cos());
    let rh = Vec3::new(st * cp, st * sp, ct);
    let thh = Vec3::new(ct * cp, ct * sp, -st);
    let phh = Vec3::new(-sp, cp, 0.0);
    let w = 2.0 * PI * s.f_hz;
    let k = w / C0;
    let mut dir = [C::default(); 3];
    let mut im = [C::default(); 3];
    for (i, sg) in s.mesh.segs.iter().enumerate() {
        let d = sg.b - sg.a;
        let l = d.norm();
        if l <= 0.0 {
            continue;
        }
        let tt = d * (1.0 / l);
        seg_rad(sg.a, tt, l, s.seg_i[i].ia, s.seg_i[i].ib, rh, k, &mut dir);
        if gnd {
            // the PEC image current: -I along the mirrored segment
            seg_rad(
                sg.a.mirror_z(),
                tt.mirror_z(),
                l,
                -s.seg_i[i].ia,
                -s.seg_i[i].ib,
                rh,
                k,
                &mut im,
            );
        }
    }
    let c = -J * (w * MU0 / (4.0 * PI));
    let dotc = |v: &[C; 3], u: Vec3| v[0] * u.x + v[1] * u.y + v[2] * u.z;
    f.eth = c * dotc(&dir, thh);
    f.eph = c * dotc(&dir, phh);
    if gnd {
        let mut it = c * dotc(&im, thh);
        let mut ip = c * dotc(&im, phh);
        if m.ground.kind == GroundType::Real {
            let ec = C::new(m.ground.epsr, -m.ground.sigma / (w * EPS0));
            let sps = ct;
            let cps2 = st * st;
            let root = (ec - cps2).sqrt();
            let rv = (ec * sps - root) / (ec * sps + root);
            let rhc = (sps - root) / (sps + root);
            it *= rv;
            ip *= -rhc;
        }
        f.eth += it;
        f.eph += ip;
    }
    f
}

/// Gain in dBi (relative to the input power); -999 when not known.
#[derive(Debug, Clone, Copy)]
pub struct Gain {
    pub total: f64,
    pub vert: f64,
    pub horiz: f64,
}

fn db(x: f64) -> f64 {
    if x > 1e-30 { 10.0 * x.log10() } else { -999.0 }
}

pub fn gain_at(m: &Model, s: &Solution, th: f64, ph: f64) -> Gain {
    if !s.ok || !(s.p_in > 0.0) {
        return Gain {
            total: -999.0,
            vert: -999.0,
            horiz: -999.0,
        };
    }
    let f = far_field(m, s, th, ph);
    let c = 4.0 * PI / (2.0 * ETA0 * s.p_in);
    Gain {
        vert: db(c * f.eth.norm_sqr()),
        horiz: db(c * f.eph.norm_sqr()),
        total: db(c * (f.eth.norm_sqr() + f.eph.norm_sqr())),
    }
}

#[derive(Debug, Clone, Default)]
pub struct Pattern {
    pub th_step: f64,
    pub ph_step: f64,
    pub n_th: usize,
    pub n_ph: usize,
    /// n_th x n_ph, total gain dBi (row = theta).
    pub gdbi: Vec<f32>,
    pub max_dbi: f64,
    pub max_theta: f64,
    pub max_phi: f64,
    pub p_rad: f64,
    pub efficiency: f64,
    pub directivity_dbi: f64,
}

impl Pattern {
    pub fn th_at(&self, i: usize) -> f64 {
        i as f64 * self.th_step
    }
    pub fn ph_at(&self, j: usize) -> f64 {
        j as f64 * self.ph_step
    }
    pub fn at(&self, i: usize, j: usize) -> f32 {
        self.gdbi[i * self.n_ph + j]
    }
}

/// The pattern over theta 0..180 (0..90 over ground) and phi 0..360.
pub fn pattern(m: &Model, s: &Solution, th_step: f64, ph_step: f64) -> Pattern {
    let gnd = m.ground.kind != GroundType::Free;
    let th_max = if gnd { 90.0 } else { 180.0 };
    let mut p = Pattern {
        max_dbi: -999.0,
        directivity_dbi: -999.0,
        ..Pattern::default()
    };
    let ths = if th_step.is_finite() {
        th_step.max(0.25)
    } else {
        5.0
    };
    let phs = if ph_step.is_finite() {
        ph_step.max(0.25)
    } else {
        5.0
    };
    p.n_th = (th_max / ths).round() as usize + 1;
    p.th_step = th_max / (p.n_th - 1) as f64;
    p.n_ph = (360.0 / phs).round() as usize + 1;
    p.ph_step = 360.0 / (p.n_ph - 1) as f64;
    p.gdbi = vec![-999.0; p.n_th * p.n_ph];
    if !s.ok || !(s.p_in > 0.0) {
        return p;
    }
    let c = 4.0 * PI / (2.0 * ETA0 * s.p_in);
    let mut u = vec![0.0; p.n_th * p.n_ph];
    for i in 0..p.n_th {
        for j in 0..p.n_ph {
            let f = far_field(m, s, p.th_at(i), p.ph_at(j));
            let g = c * (f.eth.norm_sqr() + f.eph.norm_sqr());
            u[i * p.n_ph + j] = g;
            p.gdbi[i * p.n_ph + j] = db(g) as f32;
        }
    }
    let mut acc = 0.0;
    let dth = p.th_step.to_radians();
    let dph = p.ph_step.to_radians();
    for i in 0..p.n_th {
        let wt = if i == 0 || i == p.n_th - 1 { 0.5 } else { 1.0 };
        let st = p.th_at(i).to_radians().sin();
        for j in 0..p.n_ph - 1 {
            acc += wt * u[i * p.n_ph + j] * st * dth * dph;
        }
        for j in 0..p.n_ph {
            let g = f64::from(p.at(i, j));
            if g > p.max_dbi {
                p.max_dbi = g;
                p.max_theta = p.th_at(i);
                p.max_phi = p.ph_at(j);
            }
        }
    }
    let frac = acc / (4.0 * PI);
    p.p_rad = frac * s.p_in;
    p.efficiency = frac.clamp(0.0, 1.0);
    if frac > 0.0 {
        p.directivity_dbi = p.max_dbi - 10.0 * frac.log10();
    }
    p
}

pub fn azimuth_cut(m: &Model, s: &Solution, el_deg: f64, step: f64) -> Vec<f64> {
    let n = (360.0 / step).round() as usize + 1;
    (0..n)
        .map(|i| gain_at(m, s, 90.0 - el_deg, i as f64 * step).total)
        .collect()
}

/// The vertical plane through phi as a circle: 0 = horizon toward phi, 90 = zenith.
pub fn elevation_cut(m: &Model, s: &Solution, phi: f64, step: f64) -> Vec<f64> {
    let gnd = m.ground.kind != GroundType::Free;
    let amax = if gnd { 180.0 } else { 360.0 };
    let n = (amax / step).round() as usize + 1;
    (0..n)
        .map(|i| {
            let a = i as f64 * step;
            let (th, ph) = if a <= 90.0 {
                (90.0 - a, phi)
            } else if a <= 270.0 {
                (a - 90.0, phi + 180.0)
            } else {
                (450.0 - a, phi)
            };
            gain_at(m, s, th.min(180.0), ph % 360.0).total
        })
        .collect()
}

fn width3(g: &[f64], i0: usize, step: f64, wrap: bool) -> f64 {
    let n = g.len() as i64 - i64::from(wrap);
    if n <= 2 {
        return 0.0;
    }
    let i0 = i0 as i64;
    let reference = g[i0 as usize] - 3.0;
    let at = |i: i64| -> f64 {
        if wrap {
            g[i.rem_euclid(n) as usize]
        } else {
            g[i.clamp(0, g.len() as i64 - 1) as usize]
        }
    };
    let (mut lo, mut hi, mut flo, mut fhi) = (0.0, 0.0, false, false);
    for d in 1..n {
        if !wrap && i0 + d >= g.len() as i64 {
            break;
        }
        if at(i0 + d) < reference {
            let (a, b) = (at(i0 + d - 1), at(i0 + d));
            hi = ((d - 1) as f64 + (a - reference) / (a - b).max(1e-12)) * step;
            fhi = true;
            break;
        }
    }
    for d in 1..n {
        if !wrap && i0 - d < 0 {
            break;
        }
        if at(i0 - d) < reference {
            let (a, b) = (at(i0 - d + 1), at(i0 - d));
            lo = ((d - 1) as f64 + (a - reference) / (a - b).max(1e-12)) * step;
            flo = true;
            break;
        }
    }
    if !flo || !fhi {
        return if wrap { 360.0 } else { 180.0 };
    }
    lo + hi
}

/// The figures of a pattern.
#[derive(Debug, Clone, Copy, Default)]
pub struct Figures {
    pub max_dbi: f64,
    pub max_dbd: f64,
    pub az_max_deg: f64,
    pub el_max_deg: f64,
    pub fb_db: f64,
    pub fs_db: f64,
    pub bw_az_deg: f64,
    pub bw_el_deg: f64,
    pub takeoff_deg: f64,
    pub efficiency: f64,
}

pub fn figures(m: &Model, s: &Solution, p: &Pattern) -> Figures {
    let mut f = Figures::default();
    if !s.ok {
        return f;
    }
    let gnd = m.ground.kind != GroundType::Free;
    let (mut best_g, mut best_th, mut best_ph) = (-999.0, p.max_theta, p.max_phi);
    let mut dt = -p.th_step;
    while dt <= p.th_step + 1e-9 {
        let mut dp = -p.ph_step;
        while dp <= p.ph_step + 1e-9 {
            let th = (p.max_theta + dt).clamp(0.0, if gnd { 90.0 } else { 180.0 });
            let g = gain_at(m, s, th, p.max_phi + dp).total;
            if g > best_g {
                best_g = g;
                best_th = th;
                best_ph = (p.max_phi + dp + 360.0) % 360.0;
            }
            dp += 1.0;
        }
        dt += 1.0;
    }
    f.max_dbi = best_g;
    f.max_dbd = best_g - 2.15;
    f.az_max_deg = best_ph;
    f.el_max_deg = 90.0 - best_th;
    f.takeoff_deg = if gnd { f.el_max_deg } else { 0.0 };
    f.efficiency = p.efficiency;
    f.fb_db = best_g - gain_at(m, s, best_th, best_ph + 180.0).total;
    f.fs_db = best_g - gain_at(m, s, best_th, best_ph + 90.0).total;
    let az = azimuth_cut(m, s, f.el_max_deg, 1.0);
    f.bw_az_deg = width3(&az, (best_ph.round() as usize) % 360, 1.0, true);
    let el = elevation_cut(m, s, best_ph, 1.0);
    f.bw_el_deg = width3(&el, f.el_max_deg.max(0.0).round() as usize, 1.0, !gnd);
    if !gnd && f.bw_el_deg > 180.0 {
        f.bw_el_deg = 360.0;
    }
    f
}

#[derive(Debug, Clone, Copy, Default)]
pub struct SweepPoint {
    pub f_hz: f64,
    pub z: C,
    pub swr: f64,
    pub ok: bool,
}

/// Impedance and SWR from f0 to f1 (n points), in parallel; `cancel` stops it.
pub fn sweep(
    m: &Model,
    f0: f64,
    f1: f64,
    n: usize,
    z0: f64,
    cancel: &(dyn Fn() -> bool + Sync),
) -> Vec<SweepPoint> {
    let n = n.clamp(1, 2000);
    let mesh = build_mesh(m, f0.max(f1), 1.0);
    let freqs: Vec<f64> = (0..n)
        .map(|i| {
            if n == 1 {
                f0
            } else {
                f0 + (f1 - f0) * i as f64 / (n - 1) as f64
            }
        })
        .collect();
    let threads = std::thread::available_parallelism()
        .map_or(1, |x| x.get())
        .min(8)
        .min(n);
    let next = std::sync::atomic::AtomicUsize::new(0);
    let out = std::sync::Mutex::new(vec![SweepPoint::default(); n]);
    std::thread::scope(|sc| {
        for _ in 0..threads {
            sc.spawn(|| {
                loop {
                    if cancel() {
                        return;
                    }
                    let i = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if i >= n {
                        return;
                    }
                    let s = solve_mesh(m, &mesh, freqs[i]);
                    let p = SweepPoint {
                        f_hz: freqs[i],
                        z: s.zin,
                        swr: if s.ok { vswr(s.zin, z0) } else { 0.0 },
                        ok: s.ok,
                    };
                    if let Ok(mut o) = out.lock() {
                        o[i] = p;
                    }
                }
            });
        }
    });
    out.into_inner().unwrap_or_default()
}

// ---- model helpers ----

pub fn translate(m: &mut Model, d: Vec3) {
    for w in &mut m.wires {
        w.a = w.a + d;
        w.b = w.b + d;
    }
}

pub fn rotate_z(m: &mut Model, deg: f64) {
    let (s, c) = deg.to_radians().sin_cos();
    let rot = |v: Vec3| Vec3::new(c * v.x - s * v.y, s * v.x + c * v.y, v.z);
    for w in &mut m.wires {
        w.a = rot(w.a);
        w.b = rot(w.b);
    }
}

/// Problems a user should fix (empty = fine).
pub fn check_model(m: &Model, f: f64) -> Vec<String> {
    let mut out = Vec::new();
    if m.wires.is_empty() {
        out.push("no wires".into());
        return out;
    }
    if m.sources.is_empty() {
        out.push("no feed point: add a source".into());
    }
    let lam = C0 / f.max(1.0);
    for (i, w) in m.wires.iter().enumerate() {
        let id = format!("wire {}", i + 1);
        if !(w.length() > 0.0) {
            out.push(format!("{id}: zero length"));
        }
        if !(w.radius > 0.0) {
            out.push(format!("{id}: the radius must be above 0"));
        } else if w.radius > lam / 30.0 {
            out.push(format!(
                "{id}: very thick for the thin-wire model (radius above wavelength / 30)"
            ));
        }
        if m.ground.kind != GroundType::Free && (w.a.z < -1e-9 || w.b.z < -1e-9) {
            out.push(format!(
                "{id}: below the ground (buried wires are not modelled)"
            ));
        }
    }
    for s in &m.sources {
        if s.line.is_none() && s.wire >= m.wires.len() {
            out.push("a source is on a missing wire".into());
        }
    }
    for l in &m.loads {
        if l.wire >= m.wires.len() {
            out.push("a load is on a missing wire".into());
        }
    }
    out.extend(build_mesh(m, f, 1.0).warnings);
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    const F: f64 = 100e6;

    fn lam() -> f64 {
        C0 / F
    }

    fn dipole(len_lam: f64, rad_lam: f64) -> Model {
        let l = lam();
        Model {
            wires: vec![Wire::new(
                Vec3::new(0.0, 0.0, -len_lam * l / 2.0),
                Vec3::new(0.0, 0.0, len_lam * l / 2.0),
                rad_lam * l,
            )],
            sources: vec![Source::at(0, 0.5)],
            seg_per_wavelength: 40.0,
            ..Model::default()
        }
    }

    fn near(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol, "{a} != {b} +- {tol}");
    }

    #[test]
    fn lu() {
        let mut x0 = 1u64;
        let mut rnd = || {
            x0 = x0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (x0 >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
        };
        for n in [5usize, 47, 130] {
            let a: Vec<C> = (0..n * n).map(|_| C::new(rnd(), rnd())).collect();
            let x: Vec<C> = (0..n).map(|_| C::new(rnd(), rnd())).collect();
            let mut b = vec![C::default(); n];
            for i in 0..n {
                for j in 0..n {
                    b[i] += a[i * n + j] * x[j];
                }
            }
            let mut lu = a.clone();
            let mut piv = Vec::new();
            assert!(lu_factor(&mut lu, n, &mut piv));
            lu_solve(&lu, n, &piv, &mut b);
            let e = b
                .iter()
                .zip(&x)
                .map(|(a, b)| (a - b).norm())
                .fold(0.0, f64::max);
            assert!(e < 1e-9, "{e}");
        }
        let mut z = vec![C::default(); 4];
        assert!(!lu_factor(&mut z, 2, &mut Vec::new()));
    }

    #[test]
    fn half_wave_dipole() {
        let m = dipole(0.5, 1e-5);
        let s = solve(&m, F);
        assert!(s.ok, "{}", s.error);
        near(s.zin.re, 76.0, 4.5);
        near(s.zin.im, 42.5, 4.0);
        let p = pattern(&m, &s, 5.0, 10.0);
        near(p.max_dbi, 2.15, 0.05);
        near(p.max_theta, 90.0, 0.1);
        near(p.efficiency, 1.0, 0.01);
        let fg = figures(&m, &s, &p);
        near(fg.max_dbd, 0.0, 0.05);
        near(fg.bw_el_deg, 78.0, 3.0);
        assert!(fg.bw_az_deg >= 359.0);
        let (mut lo, mut hi) = (0.45, 0.5);
        for _ in 0..20 {
            let mid = 0.5 * (lo + hi);
            let t = solve(&dipole(mid, 1e-5), F);
            if t.zin.im > 0.0 {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        let res = 0.5 * (lo + hi);
        assert!(res > 0.47 && res < 0.495, "{res}");
        near(solve(&dipole(res, 1e-5), F).zin.re, 72.0, 3.0);
    }

    #[test]
    fn short_dipole_and_monopole() {
        let mut m = dipole(0.05, 1e-6);
        m.min_segments = 11;
        let s = solve(&m, F);
        near(s.zin.re, 20.0 * PI * PI * 0.0025, 0.03);
        near(pattern(&m, &s, 5.0, 10.0).max_dbi, 1.76, 0.05);

        let l = lam();
        let g = Model {
            wires: vec![Wire::new(
                Vec3::default(),
                Vec3::new(0.0, 0.0, l / 4.0),
                1e-5 * l,
            )],
            sources: vec![Source::at(0, 0.0)],
            ground: Ground {
                kind: GroundType::Perfect,
                ..Ground::default()
            },
            seg_per_wavelength: 40.0,
            ..Model::default()
        };
        let s = solve(&g, F);
        assert!(s.ok, "{}", s.error);
        let d = solve(&dipole(0.5, 1e-5), F);
        near(s.zin.re, d.zin.re / 2.0, 0.5);
        near(s.zin.im, d.zin.im / 2.0, 0.5);
        let p = pattern(&g, &s, 2.0, 10.0);
        near(p.max_dbi, 5.16, 0.06);
        near(90.0 - p.max_theta, 0.0, 0.1);
        near(p.efficiency, 1.0, 0.02);

        let mut h = dipole(0.48, 1e-4);
        h.wires[0].a = Vec3::new(0.0, -0.24 * l, l / 4.0);
        h.wires[0].b = Vec3::new(0.0, 0.24 * l, l / 4.0);
        h.ground.kind = GroundType::Perfect;
        let hs = solve(&h, F);
        let hp = pattern(&h, &hs, 5.0, 10.0);
        near(hp.max_theta, 0.0, 0.1);
        assert!(hp.max_dbi > 6.5 && hp.max_dbi < 9.0);
        h.ground.kind = GroundType::Real;
        let rs = solve(&h, F);
        let rp = pattern(&h, &rs, 5.0, 10.0);
        assert!(rp.max_dbi < hp.max_dbi);
        assert!(
            rp.efficiency < 0.98 && rp.efficiency > 0.3,
            "{}",
            rp.efficiency
        );
    }

    #[test]
    fn yagi_and_sweep() {
        let l = lam();
        let m = Model {
            wires: vec![
                Wire::new(
                    Vec3::new(0.0, -0.25 * l, 0.0),
                    Vec3::new(0.0, 0.25 * l, 0.0),
                    1e-3 * l,
                ),
                Wire::new(
                    Vec3::new(0.15 * l, -0.237 * l, 0.0),
                    Vec3::new(0.15 * l, 0.237 * l, 0.0),
                    1e-3 * l,
                ),
            ],
            sources: vec![Source::at(1, 0.5)],
            seg_per_wavelength: 30.0,
            ..Model::default()
        };
        let s = solve(&m, F);
        let p = pattern(&m, &s, 5.0, 5.0);
        let fg = figures(&m, &s, &p);
        assert!(fg.max_dbi > 6.0 && fg.max_dbi < 8.0, "{}", fg.max_dbi);
        assert!(fg.az_max_deg.abs() < 1.0 || (fg.az_max_deg - 360.0).abs() < 1.0);
        assert!(fg.fb_db > 5.0);
        assert!(s.zin.re > 10.0 && s.zin.re < 60.0);

        let d = dipole(0.48, 1e-4);
        let sw = sweep(&d, 0.8 * F, 1.2 * F, 11, 72.0, &|| false);
        assert!(sw.iter().all(|p| p.ok));
        assert!(sw.windows(2).all(|w| w[1].z.im > w[0].z.im));
        let best = sw.iter().min_by(|a, b| a.swr.total_cmp(&b.swr)).unwrap();
        assert!((best.f_hz - F).abs() < 0.15 * F);
    }

    #[test]
    fn loads_lines_and_bad_models() {
        // a 50 ohm load in the middle of a short wire fed at one quarter
        let l = lam();
        let mut m = dipole(0.5, 1e-4);
        m.loads.push(Load {
            wire: 0,
            pos: 0.75,
            kind: LoadType::Rx,
            r: 50.0,
            ..Load::default()
        });
        let s = solve(&m, F);
        assert!(s.ok && s.p_loss > 0.0 && s.p_loss < s.p_in);
        // a lossy wire loses power
        let mut c = dipole(0.5, 1e-4);
        c.wires[0].conductivity = 1e5;
        let s = solve(&c, F);
        assert!(s.ok && s.p_loss > 0.0);
        // a quarter-wave 100 ohm line from the source to a dipole: Z = 100^2 / Zdipole
        let mut t = dipole(0.48, 1e-4);
        t.sources = vec![Source {
            line: Some(0),
            ..Source::at(0, 0.5)
        }];
        t.lines.push(TLine {
            wire1: 0,
            pos1: 0.5,
            z0: 100.0,
            length: l / 4.0,
            ..TLine::default()
        });
        let st = solve(&t, F);
        let sd = solve(&dipole(0.48, 1e-4), F);
        assert!(st.ok, "{}", st.error);
        let want = 100.0 * 100.0 / sd.zin;
        assert!(
            (st.zin - want).norm() < 0.05 * want.norm(),
            "{} vs {want}",
            st.zin
        );
        // bad models do not panic
        for bad in [
            Model::default(),
            Model {
                wires: vec![Wire::new(Vec3::default(), Vec3::default(), 0.001)],
                sources: vec![Source::at(0, 0.5)],
                ..Model::default()
            },
            Model {
                wires: vec![Wire::new(
                    Vec3::default(),
                    Vec3::new(f64::NAN, 0.0, 1.0),
                    0.001,
                )],
                sources: vec![Source::at(3, 0.5)],
                ..Model::default()
            },
        ] {
            let s = solve(&bad, F);
            assert!(!s.ok);
            let _ = pattern(&bad, &s, 5.0, 5.0);
            assert!(!check_model(&bad, F).is_empty());
        }
        assert!(!solve(&dipole(0.5, 1e-4), 0.0).ok);
    }
}
