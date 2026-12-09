// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn solve_scaled(m: &Model, f: f64, seg_scale: f64) -> Solution {
    let mesh = build_mesh(m, f, seg_scale);
    solve_mesh(m, &mesh, f)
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
