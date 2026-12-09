// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
    pub(super) fn mirror_z(self) -> Vec3 {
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

impl Default for Ground {
    fn default() -> Self {
        Ground {
            kind: GroundType::Free,
            epsr: 13.0,
            sigma: 0.005,
        }
    }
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

pub(super) fn rule(n: usize) -> &'static Rule {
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
pub(super) fn image_k(g: &Ground, f: f64) -> C {
    match g.kind {
        GroundType::Perfect => C::new(1.0, 0.0),
        GroundType::Free => C::new(0.0, 0.0),
        GroundType::Real => {
            let ec = C::new(g.epsr, -g.sigma / (2.0 * PI * f * EPS0));
            (ec - 1.0) / (ec + 1.0)
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(super) fn pair_integrals(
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
pub(super) fn wire_zs(radius: f64, sigma: f64, f: f64) -> C {
    if sigma <= 0.0 || radius <= 0.0 {
        return C::default();
    }
    let rdc = 1.0 / (sigma * PI * radius * radius);
    let rs = (2.0 * PI * f * MU0 / (2.0 * sigma)).sqrt();
    let rhf = rs / (2.0 * PI * radius);
    C::new((rdc * rdc + rhf * rhf).sqrt(), rhf)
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
