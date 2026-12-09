// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Parametric antenna templates: each takes the design frequency and a few
//! parameters whose defaults come from the handbook formulas. Port of part
//! of `core/src/antd/antd_templates.cpp`.

use super::mom::*;
use std::f64::consts::PI;

/// A template parameter.
#[derive(Debug, Clone, PartialEq)]
pub struct TParam {
    pub key: &'static str,
    pub label: &'static str,
    pub value: f64,
    pub lo: f64,
    pub hi: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct TemplateInfo {
    pub id: &'static str,
    pub name: &'static str,
    pub blurb: &'static str,
    /// The usual feed impedance.
    pub z0: f64,
    /// The parameter that moves the resonance; "" = none.
    pub trim: &'static str,
}

pub const TEMPLATES: &[TemplateInfo] = &[
    TemplateInfo {
        id: "dipole",
        name: "Half-wave dipole",
        blurb: "A straight wire, fed in the middle. 142.65 / f(MHz) metres in total.",
        z0: 50.0,
        trim: "len",
    },
    TemplateInfo {
        id: "invv",
        name: "Inverted-V",
        blurb: "A dipole whose legs slope down from one high point.",
        z0: 50.0,
        trim: "leg",
    },
    TemplateInfo {
        id: "folded",
        name: "Folded dipole",
        blurb: "Two parallel half-wave wires joined at the ends; about 300 ohm.",
        z0: 300.0,
        trim: "len",
    },
    TemplateInfo {
        id: "ocf",
        name: "Off-centre-fed dipole",
        blurb: "A half-wave wire fed about a third from one end.",
        z0: 200.0,
        trim: "len",
    },
    TemplateInfo {
        id: "efhw",
        name: "End-fed half-wave",
        blurb: "A half-wave wire fed at one end against a short counterpoise.",
        z0: 2450.0,
        trim: "len",
    },
    TemplateInfo {
        id: "g5rv",
        name: "G5RV-like",
        blurb: "1.5 wavelength flat top with a half-wave of 450-ohm ladder line.",
        z0: 50.0,
        trim: "top",
    },
    TemplateInfo {
        id: "delta",
        name: "Delta loop",
        blurb: "A full-wave triangle, apex up, fed in the middle of the bottom side.",
        z0: 100.0,
        trim: "per",
    },
    TemplateInfo {
        id: "quadloop",
        name: "Quad loop",
        blurb: "A full-wave square loop, fed in the middle of the bottom side.",
        z0: 100.0,
        trim: "per",
    },
    TemplateInfo {
        id: "yagi",
        name: "Yagi-Uda",
        blurb: "Reflector, driven element and directors on a boom.",
        z0: 50.0,
        trim: "de",
    },
    TemplateInfo {
        id: "quad",
        name: "Cubical quad (2 element)",
        blurb: "A driven square loop and a slightly larger reflector loop.",
        z0: 100.0,
        trim: "per",
    },
    TemplateInfo {
        id: "vertical",
        name: "Vertical with radials",
        blurb: "A quarter-wave vertical with horizontal radials just above the ground.",
        z0: 50.0,
        trim: "len",
    },
    TemplateInfo {
        id: "groundplane",
        name: "Ground plane",
        blurb: "A quarter-wave vertical with four radials sloping down 45 degrees.",
        z0: 50.0,
        trim: "len",
    },
];

pub fn find_template(id: &str) -> Option<&'static TemplateInfo> {
    TEMPLATES.iter().find(|t| t.id == id)
}

fn lam(f: f64) -> f64 {
    C0 / f.max(1.0)
}
fn def_radius(f: f64) -> f64 {
    (lam(f) / 1000.0).clamp(0.0005, 0.002)
}
fn hf(f: f64) -> bool {
    f < 30e6
}
fn def_height(f: f64) -> f64 {
    if hf(f) { (lam(f) / 2.0).min(15.0) } else { 0.0 }
}

pub fn param_value(p: &[TParam], key: &str, dflt: f64) -> f64 {
    p.iter().find(|x| x.key == key).map_or(dflt, |x| x.value)
}

fn p(key: &'static str, label: &'static str, value: f64, lo: f64, hi: f64) -> TParam {
    TParam {
        key,
        label,
        value,
        lo,
        hi,
    }
}

/// The parameters of a template with their defaults for this frequency.
pub fn template_params(id: &str, f: f64) -> Vec<TParam> {
    let l = lam(f);
    let r = def_radius(f);
    let h = def_height(f);
    let fm = f.max(1.0) / 1e6;
    let hmax = (3.0 * l).max(100.0);
    let mut v = Vec::new();
    match id {
        "dipole" => v.push(p("len", "Total length", 142.65 / fm, 0.3 * l, 0.7 * l)),
        "invv" => {
            v.push(p("leg", "Leg length", 146.0 / fm / 2.0, 0.15 * l, 0.35 * l));
            v.push(p("droop", "Leg droop (degrees)", 45.0, 0.0, 70.0));
        }
        "folded" => {
            v.push(p("len", "Length", 0.47 * l, 0.3 * l, 0.6 * l));
            v.push(p("s", "Spacing", (l / 100.0).max(0.01), 0.002, 0.1 * l));
        }
        "ocf" => {
            v.push(p("len", "Total length", 0.49 * l, 0.3 * l, 0.7 * l));
            v.push(p("off", "Feed position", 0.33, 0.05, 0.5));
        }
        "efhw" => {
            v.push(p("len", "Wire length", 0.49 * l, 0.3 * l, 0.7 * l));
            v.push(p("cp", "Counterpoise", 0.05 * l, 0.005 * l, 0.25 * l));
        }
        "g5rv" => {
            v.push(p("top", "Flat top", 1.47 * l, 0.5 * l, 2.5 * l));
            v.push(p(
                "ladder",
                "Ladder line length",
                0.49 * l,
                0.05 * l,
                1.5 * l,
            ));
            v.push(p("lz0", "Ladder line impedance", 450.0, 100.0, 700.0));
            v.push(p("lvf", "Ladder line velocity factor", 0.97, 0.5, 1.0));
        }
        "delta" | "quadloop" => v.push(p("per", "Perimeter", 306.3 / fm, 0.7 * l, 1.4 * l)),
        "yagi" => {
            v.push(p("n", "Elements", 3.0, 2.0, 12.0));
            v.push(p("refl", "Reflector length", 0.495 * l, 0.4 * l, 0.6 * l));
            v.push(p(
                "de",
                "Driven element length",
                0.473 * l,
                0.4 * l,
                0.55 * l,
            ));
            v.push(p(
                "dir",
                "First director length",
                0.440 * l,
                0.35 * l,
                0.5 * l,
            ));
            v.push(p("sp", "Spacing scale", 1.0, 0.5, 2.0));
        }
        "quad" => {
            v.push(p(
                "per",
                "Driven loop perimeter",
                1.02 * l,
                0.8 * l,
                1.2 * l,
            ));
            v.push(p("rper", "Reflector perimeter", 1.05 * l, 0.8 * l, 1.3 * l));
            v.push(p("sp", "Spacing", 0.15 * l, 0.05 * l, 0.3 * l));
        }
        "vertical" | "groundplane" => {
            let gp = id == "groundplane";
            v.push(p("len", "Vertical length", 71.3 / fm, 0.15 * l, 0.7 * l));
            v.push(p("rad", "Radial length", 0.25 * l, 0.05 * l, 0.6 * l));
            v.push(p("nr", "Radials", 4.0, 0.0, 16.0));
            v.push(p(
                "droop",
                "Radial droop (degrees)",
                if gp { 45.0 } else { 0.0 },
                0.0,
                80.0,
            ));
            let bh = if gp {
                if hf(f) { 0.25 * l } else { 0.0 }
            } else {
                (0.02 * l).min(0.5)
            };
            v.push(p("h", "Base height", bh, 0.0, hmax));
            v.push(p("r", "Wire radius", r, 1e-5, 0.05));
            return v;
        }
        _ => return v,
    }
    let hh = match id {
        "invv" => {
            if hf(f) {
                h.max(0.3 * l)
            } else {
                0.3 * l
            }
        }
        "efhw" => {
            if hf(f) {
                h
            } else {
                0.25 * l
            }
        }
        "delta" | "quadloop" => {
            if hf(f) {
                (h - 0.15 * l).max(3.0)
            } else {
                0.0
            }
        }
        _ => h,
    };
    v.push(p("h", "Height", hh, 0.0, hmax));
    v.push(p("r", "Wire radius", r, 1e-5, 0.05));
    v
}

/// The model of a template; the note says what the formula assumes.
/// `ground`: None for the template's usual ground.
pub fn build_template(id: &str, f: f64, prm: &[TParam], ground: Option<Ground>) -> (Model, String) {
    let l = lam(f);
    let v = |k: &str, d: f64| param_value(prm, k, d);
    let r = v("r", def_radius(f));
    let mut h = v("h", def_height(f));
    let mut m = Model {
        name: id.to_owned(),
        ..Model::default()
    };
    m.ground.kind = if hf(f) {
        GroundType::Real
    } else {
        GroundType::Free
    };
    if let Some(g) = ground {
        m.ground = g;
    }
    let free = m.ground.kind == GroundType::Free;
    let mut n = String::new();
    let own_base = matches!(id, "vertical" | "groundplane" | "delta" | "quadloop");
    if !free && !own_base && h < 0.02 * l {
        h = l / 2.0;
        n.push_str("raised to half a wavelength: it was on the ground. ");
    }
    let w = |m: &mut Model, a: Vec3, b: Vec3| m.wires.push(Wire::new(a, b, r));
    let v3 = Vec3::new;
    match id {
        "dipole" => {
            let len = v("len", 0.4758 * l);
            w(&mut m, v3(0.0, -len / 2.0, h), v3(0.0, len / 2.0, h));
            m.sources.push(Source::at(0, 0.5));
        }
        "invv" => {
            let leg = v("leg", 0.2435 * l);
            let d = v("droop", 45.0).to_radians();
            h = h.max(leg * d.sin() + 0.05 * l * f64::from(u8::from(!free)));
            w(
                &mut m,
                v3(0.0, -leg * d.cos(), h - leg * d.sin()),
                v3(0.0, 0.0, h),
            );
            w(
                &mut m,
                v3(0.0, 0.0, h),
                v3(0.0, leg * d.cos(), h - leg * d.sin()),
            );
            m.sources.push(Source::at(0, 1.0));
            n.push_str("the apex height is raised when the legs would touch the ground");
        }
        "folded" => {
            let len = v("len", 0.47 * l);
            let s = v("s", l / 100.0);
            w(&mut m, v3(0.0, -len / 2.0, h), v3(0.0, len / 2.0, h));
            w(&mut m, v3(0.0, len / 2.0, h), v3(0.0, len / 2.0, h + s));
            w(
                &mut m,
                v3(0.0, len / 2.0, h + s),
                v3(0.0, -len / 2.0, h + s),
            );
            w(&mut m, v3(0.0, -len / 2.0, h + s), v3(0.0, -len / 2.0, h));
            m.sources.push(Source::at(0, 0.5));
        }
        "ocf" => {
            let len = v("len", 0.49 * l);
            w(&mut m, v3(0.0, -len / 2.0, h), v3(0.0, len / 2.0, h));
            m.sources.push(Source::at(0, v("off", 0.33)));
        }
        "efhw" => {
            let len = v("len", 0.49 * l);
            let cp = v("cp", 0.05 * l);
            if !free {
                h = h.max(cp + 0.01 * l);
            }
            w(&mut m, v3(0.0, 0.0, h), v3(0.0, len, h));
            w(&mut m, v3(0.0, 0.0, h - cp), v3(0.0, 0.0, h));
            m.sources.push(Source::at(0, 0.0));
            n.push_str("the counterpoise stands for the coax screen; the real feed impedance depends on it");
        }
        "g5rv" => {
            let top = v("top", 1.47 * l);
            w(&mut m, v3(0.0, -top / 2.0, h), v3(0.0, top / 2.0, h));
            m.lines.push(TLine {
                wire1: 0,
                pos1: 0.5,
                z0: v("lz0", 450.0),
                vf: v("lvf", 0.97),
                length: v("ladder", 0.49 * l),
                ..TLine::default()
            });
            m.sources.push(Source {
                line: Some(0),
                ..Source::at(0, 0.5)
            });
            n.push_str("the source drives the bottom of the ladder line (where the coax joins)");
        }
        "delta" => {
            let s = v("per", 1.02 * l) / 3.0;
            let z0 = if free { h } else { h.max(0.02 * l) };
            let top = z0 + s * 3f64.sqrt() / 2.0;
            w(&mut m, v3(0.0, -s / 2.0, z0), v3(0.0, s / 2.0, z0));
            w(&mut m, v3(0.0, s / 2.0, z0), v3(0.0, 0.0, top));
            w(&mut m, v3(0.0, 0.0, top), v3(0.0, -s / 2.0, z0));
            m.sources.push(Source::at(0, 0.5));
            n.push_str(
                "fed in the middle of the bottom side: horizontal polarisation, about 100-120 ohm",
            );
        }
        "quadloop" => {
            let s = v("per", 1.02 * l) / 4.0;
            let z0 = if free { h - s / 2.0 } else { h.max(0.02 * l) };
            square(&mut m, 0.0, z0, s, r);
            m.sources.push(Source::at(0, 0.5));
        }
        "yagi" => {
            let ne = v("n", 3.0).round().clamp(2.0, 12.0) as usize;
            let refl = v("refl", 0.495 * l);
            let de = v("de", 0.473 * l);
            let d1 = v("dir", 0.44 * l);
            let sp = v("sp", 1.0);
            const SP: [f64; 11] = [0.2, 0.1, 0.2, 0.25, 0.3, 0.3, 0.32, 0.34, 0.35, 0.35, 0.35];
            let mut x = 0.0;
            w(&mut m, v3(x, -refl / 2.0, h), v3(x, refl / 2.0, h));
            x += SP[0] * l * sp;
            w(&mut m, v3(x, -de / 2.0, h), v3(x, de / 2.0, h));
            m.sources.push(Source::at(1, 0.5));
            for i in 0..ne - 2 {
                x += SP[1 + i] * l * sp;
                let dl = (d1 - 0.004 * l * i as f64).max(0.38 * l);
                w(&mut m, v3(x, -dl / 2.0, h), v3(x, dl / 2.0, h));
            }
            translate(&mut m, v3(-x / 2.0, 0.0, 0.0));
            n.push_str("beam toward +x (phi 0); trim the driven element or match it");
        }
        "quad" => {
            let sd = v("per", 1.02 * l) / 4.0;
            let sr = v("rper", 1.05 * l) / 4.0;
            let sp = v("sp", 0.15 * l);
            if !free {
                h = h.max(sr / 2.0 + 0.05 * l);
            }
            let first = m.wires.len();
            square(&mut m, -sp / 2.0, h - sr / 2.0, sr, r);
            let de = m.wires.len();
            square(&mut m, sp / 2.0, h - sd / 2.0, sd, r);
            debug_assert!(de > first);
            m.sources.push(Source::at(de, 0.5));
            n.push_str("beam toward +x; the loops' centres are at the height");
        }
        "vertical" | "groundplane" => {
            let len = v("len", 0.2378 * l);
            let rad = v("rad", 0.25 * l);
            let d = v("droop", 0.0).to_radians();
            let nr = v("nr", 4.0).round().clamp(0.0, 16.0) as usize;
            if ground.is_none() && id == "vertical" {
                m.ground.kind = if hf(f) {
                    GroundType::Real
                } else {
                    GroundType::Perfect
                };
            }
            let gnd = m.ground.kind != GroundType::Free;
            let on_ground = gnd && h <= 1e-6;
            if !on_ground && gnd {
                h = h.max(rad * d.sin() + 0.01 * l);
            }
            let z0 = if on_ground { 0.0 } else { h };
            w(&mut m, v3(0.0, 0.0, z0), v3(0.0, 0.0, z0 + len));
            if !on_ground {
                for i in 0..nr {
                    let az = 2.0 * PI * i as f64 / nr.max(1) as f64;
                    w(
                        &mut m,
                        v3(0.0, 0.0, h),
                        v3(
                            rad * d.cos() * az.cos(),
                            rad * d.cos() * az.sin(),
                            h - rad * d.sin(),
                        ),
                    );
                }
            }
            m.sources.push(Source::at(0, 0.0));
            if on_ground {
                n.push_str("a monopole fed against the ground");
            } else if nr == 0 {
                n.push_str("no radials: the feed has nothing to work against (add radials)");
            }
        }
        _ => n.push_str("unknown template"),
    }
    (m, n)
}

fn square(m: &mut Model, x0: f64, z0: f64, s: f64, r: f64) {
    let v3 = Vec3::new;
    let pts = [
        v3(x0, -s / 2.0, z0),
        v3(x0, s / 2.0, z0),
        v3(x0, s / 2.0, z0 + s),
        v3(x0, -s / 2.0, z0 + s),
    ];
    for i in 0..4 {
        m.wires.push(Wire::new(pts[i], pts[(i + 1) % 4], r));
    }
}

/// Move one parameter until the feed reactance is zero at `f` (bisection
/// between grid points where X changes sign; else the lowest SWR). Returns
/// the impedance there.
pub fn trim_param(
    id: &str,
    f: f64,
    prm: &mut [TParam],
    key: &str,
    ground: Option<Ground>,
    z0: f64,
) -> Option<num_complex::Complex64> {
    let idx = prm.iter().position(|p| p.key == key)?;
    let (lo, hi, cur) = (prm[idx].lo, prm[idx].hi, prm[idx].value);
    let mut z_at = |x: f64| {
        let keep = prm[idx].value;
        prm[idx].value = x;
        let (m, _) = build_template(id, f, prm, ground);
        prm[idx].value = keep;
        let s = solve(&m, f);
        s.ok.then_some(s.zin)
    };
    const N: usize = 16;
    let xs: Vec<f64> = (0..=N)
        .map(|i| lo + (hi - lo) * i as f64 / N as f64)
        .collect();
    let zs: Vec<Option<num_complex::Complex64>> = xs.iter().map(|&x| z_at(x)).collect();
    let mut bracket = None;
    let mut best_d = f64::MAX;
    for i in 0..N {
        let (Some(a), Some(b)) = (zs[i], zs[i + 1]) else {
            continue;
        };
        if (a.im <= 0.0) != (b.im <= 0.0) && a.norm() < 1e5 && b.norm() < 1e5 {
            let d = (0.5 * (a.re + b.re) - z0).abs()
                + (0.5 * (xs[i] + xs[i + 1]) - cur).abs() / (hi - lo) * z0;
            if d < best_d {
                best_d = d;
                bracket = Some(i);
            }
        }
    }
    let x = if let Some(i) = bracket {
        let (mut a, mut b) = (xs[i], xs[i + 1]);
        let a_neg = zs[i].is_some_and(|z| z.im <= 0.0);
        for _ in 0..40 {
            let mid = 0.5 * (a + b);
            let Some(z) = z_at(mid) else { break };
            if (z.im <= 0.0) == a_neg {
                a = mid;
            } else {
                b = mid;
            }
            if b - a < 1e-7 * (hi - lo) {
                break;
            }
        }
        0.5 * (a + b)
    } else {
        let (bi, _) = zs
            .iter()
            .enumerate()
            .filter_map(|(i, z)| z.map(|z| (i, vswr(z, z0))))
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        xs[bi]
    };
    prm[idx].value = x;
    let (m, _) = build_template(id, f, prm, ground);
    let s = solve(&m, f);
    s.ok.then_some(s.zin)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_template_builds_and_solves() {
        for t in TEMPLATES {
            let f = 145e6;
            let prm = template_params(t.id, f);
            assert!(!prm.is_empty(), "{}", t.id);
            let (m, _) = build_template(t.id, f, &prm, None);
            assert!(!m.wires.is_empty() && !m.sources.is_empty(), "{}", t.id);
            let s = solve(&m, f);
            assert!(s.ok, "{}: {}", t.id, s.error);
            assert!(s.zin.re > 0.0, "{}: {}", t.id, s.zin);
        }
    }

    #[test]
    fn yagi_points_forward_and_dipole_trims() {
        let f = 100e6;
        let prm = template_params("yagi", f);
        let (y, _) = build_template("yagi", f, &prm, None);
        let s = solve(&y, f);
        let p = pattern(&y, &s, 5.0, 5.0);
        assert!(p.max_dbi > 6.5, "{}", p.max_dbi);
        assert!(p.max_phi.to_radians().cos() > 0.9);
        let mut tp = template_params("dipole", f);
        let z = trim_param("dipole", f, &mut tp, "len", Some(Ground::default()), 50.0).unwrap();
        assert!(z.re > 60.0 && z.re < 80.0 && z.im.abs() < 1.0, "{z}");
        let l = param_value(&tp, "len", 0.0) / lam(f);
        assert!(l > 0.46 && l < 0.5, "{l}");
    }
}
