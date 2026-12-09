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
        id: "magloop",
        name: "Magnetic (small transmitting) loop",
        blurb: "A small loop of thick tube tuned by a capacitor, fed by a coupling loop a fifth of its size.",
        z0: 50.0,
        trim: "C",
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
    TemplateInfo {
        id: "jpole",
        name: "J-pole",
        blurb: "A half-wave radiator on a quarter-wave matching stub, fed at a tap near the bottom.",
        z0: 50.0,
        trim: "stub",
    },
    TemplateInfo {
        id: "slimjim",
        name: "Slim jim",
        blurb: "A folded half-wave over a quarter-wave stub, fed at a tap near the bottom.",
        z0: 50.0,
        trim: "stub",
    },
    TemplateInfo {
        id: "helix",
        name: "Axial-mode helix",
        blurb: "One-wavelength turns over a ground plane: circular polarisation for satellites.",
        z0: 140.0,
        trim: "",
    },
    TemplateInfo {
        id: "turnstile",
        name: "Turnstile",
        blurb: "Two crossed dipoles fed 90 degrees apart (circular overhead), with reflectors below.",
        z0: 50.0,
        trim: "len",
    },
    TemplateInfo {
        id: "lpda",
        name: "Log-periodic dipole array",
        blurb: "Dipoles scaled by tau, fed by a crossed line: wideband and directional.",
        z0: 50.0,
        trim: "",
    },
    TemplateInfo {
        id: "discone",
        name: "Discone (sketch)",
        blurb: "A disc over a cone of radial wires: very wideband, vertically polarised.",
        z0: 50.0,
        trim: "",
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
        "magloop" => {
            let d = (0.15 * l / PI).min(3.0);
            let a = 0.011;
            let lh = MU0 * d / 2.0 * ((8.0 * d / 2.0 / a).ln() - 2.0);
            let c = 1.0 / ((2.0 * PI * f).powi(2) * lh);
            v.push(p("D", "Loop diameter", d, 0.01 * l, 0.1 * l));
            v.push(p("tube", "Tube radius", a, 0.001, 0.05));
            v.push(p(
                "C",
                "Tuning capacitor (pF)",
                c * 1e12,
                c * 0.3e12,
                c * 3e12,
            ));
            v.push(p("cl", "Coupling loop / main", 0.2, 0.08, 0.35));
            v.push(p("h", "Height", if hf(f) { 1.5 } else { 0.0 }, 0.0, hmax));
            // tune: the capacitor to resonance for a few coupling loop sizes, keep the best match to 50 ohm
            let mut best = v.clone();
            let mut best_swr = f64::MAX;
            for cl in [0.12, 0.16, 0.2, 0.24, 0.28] {
                let mut q = v.clone();
                for x in q.iter_mut().filter(|x| x.key == "cl") {
                    x.value = cl;
                }
                let Some(z) = trim_param(id, f, &mut q, "C", None, 50.0) else {
                    continue;
                };
                let s = vswr(z, 50.0);
                if s < best_swr {
                    best_swr = s;
                    best = q;
                }
            }
            return best;
        }
        "jpole" | "slimjim" => {
            let jp = id == "jpole";
            v.push(p("rad", "Radiator", 0.48 * l, 0.3 * l, 0.6 * l));
            v.push(p(
                "stub",
                "Stub",
                if jp { 0.25 } else { 0.24 } * l,
                0.15 * l,
                0.35 * l,
            ));
            v.push(p("s", "Spacing", (l / 50.0).max(0.01), 0.003, 0.1 * l));
            v.push(p(
                "tap",
                "Feed tap height",
                if jp { 0.018 } else { 0.02 } * l,
                0.003 * l,
                0.12 * l,
            ));
            if !jp {
                v.push(p("gap", "Gap", 0.012 * l, 0.002 * l, 0.05 * l));
            }
            v.push(p("h", "Height", 0.0, 0.0, hmax));
            v.push(p("r", "Wire radius", r, 1e-5, 0.05));
            return v;
        }
        "helix" => {
            v.push(p("turns", "Turns", 6.0, 2.0, 20.0));
            v.push(p("circ", "Turn circumference", l, 0.75 * l, 1.33 * l));
            v.push(p("pitch", "Pitch", 0.23 * l, 0.12 * l, 0.35 * l));
            v.push(p("r", "Wire radius", (l / 400.0).max(0.0005), 1e-4, 0.05));
            return v;
        }
        "turnstile" => {
            v.push(p("len", "Dipole length", 0.47 * l, 0.3 * l, 0.6 * l));
            v.push(p("refl", "Reflectors", 1.0, 0.0, 1.0));
            v.push(p("rs", "Reflector spacing", 0.25 * l, 0.1 * l, 0.4 * l));
        }
        "lpda" => {
            v.push(p("flo", "Lowest frequency (MHz)", fm * 0.75, fm * 0.1, fm));
            v.push(p("fhi", "Highest frequency (MHz)", fm * 1.5, fm, fm * 10.0));
            v.push(p("tau", "Scale factor tau", 0.9, 0.78, 0.97));
            v.push(p("sigma", "Spacing factor sigma", 0.06, 0.03, 0.2));
            v.push(p("fz0", "Feeder impedance", 100.0, 50.0, 300.0));
        }
        "discone" => {
            v.push(p("flo", "Lowest frequency (MHz)", fm, fm * 0.1, fm * 10.0));
            v.push(p("angle", "Cone half angle (degrees)", 30.0, 15.0, 45.0));
            v.push(p("nw", "Wires each", 8.0, 4.0, 16.0));
        }
        _ => return v,
    }
    let hh = match id {
        "discone" => {
            if hf(f) {
                5.0
            } else {
                0.0
            }
        }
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
    let own_base = matches!(
        id,
        "vertical"
            | "groundplane"
            | "jpole"
            | "slimjim"
            | "helix"
            | "delta"
            | "quadloop"
            | "magloop"
    );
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
        "magloop" => {
            let (d, a, cpf, cl) = (v("D", 1.0), v("tube", 0.011), v("C", 100.0), v("cl", 0.2));
            let r0 = d / 2.0;
            let zc = h.max(0.0) + r0;
            const N: usize = 24;
            let b = loop_yz(&mut m, zc, r0 / (PI / N as f64).cos(), N, a);
            for wi in &mut m.wires[b..b + N] {
                wi.conductivity = 5.8e7;
            }
            // the capacitor in the top side
            m.loads.push(Load {
                wire: b + N / 2,
                pos: 0.5,
                kind: LoadType::SeriesRlc,
                c: cpf * 1e-12,
                ..Load::default()
            });
            let rc = r0 * cl;
            let rw = (a / 8.0).max(0.0008);
            let zcc = zc - r0 + rc + 4.0 * (a + rw);
            let cb = loop_yz(&mut m, zcc, rc / (PI / 8.0).cos(), 8, rw);
            for wi in &mut m.wires[cb..cb + 8] {
                wi.conductivity = 5.8e7;
            }
            m.sources.push(Source::at(cb, 0.5));
            n.push_str("copper; tune C for the lowest SWR: the bandwidth is only a few kHz on HF");
        }
        "jpole" | "slimjim" => {
            let rad = v("rad", 0.48 * l);
            let stub = v("stub", 0.25 * l);
            let s = v("s", l / 50.0);
            let tap = v("tap", 0.018 * l).min(stub * 0.9);
            if !free {
                h = h.max(0.05 * l);
            }
            w(&mut m, v3(0.0, 0.0, h), v3(0.0, 0.0, h + tap));
            w(&mut m, v3(0.0, 0.0, h + tap), v3(0.0, 0.0, h + stub + rad));
            w(&mut m, v3(0.0, s, h), v3(0.0, s, h + tap));
            w(&mut m, v3(0.0, s, h + tap), v3(0.0, s, h + stub));
            if id == "slimjim" {
                let gap = v("gap", 0.012 * l);
                w(
                    &mut m,
                    v3(0.0, 0.0, h + stub + rad),
                    v3(0.0, s, h + stub + rad),
                );
                w(
                    &mut m,
                    v3(0.0, s, h + stub + rad),
                    v3(0.0, s, h + stub + gap),
                );
            }
            w(&mut m, v3(0.0, 0.0, h), v3(0.0, s, h)); // the shorted bottom
            let fw = m.wires.len();
            w(&mut m, v3(0.0, 0.0, h + tap), v3(0.0, s, h + tap)); // the feed across the stub at the tap
            m.sources.push(Source::at(fw, 0.5));
            n.push_str(if id == "jpole" {
                "move the tap for 50 ohm; the stub's own length sets the resonance"
            } else {
                "the folded top is a half-wave of wire bent in two"
            });
        }
        "helix" => {
            let turns = v("turns", 6.0).round().max(1.0) as usize;
            let c = v("circ", l);
            let sp = v("pitch", 0.23 * l);
            let r0 = c / (2.0 * PI);
            if ground.is_none() {
                m.ground.kind = GroundType::Perfect;
            }
            let z0 = 0.02 * l;
            const PER: usize = 16;
            w(&mut m, v3(r0, 0.0, 0.0), v3(r0, 0.0, z0));
            let mut prev = v3(r0, 0.0, z0);
            for i in 1..=turns * PER {
                let a = 2.0 * PI * i as f64 / PER as f64;
                let q = v3(r0 * a.cos(), r0 * a.sin(), z0 + sp * i as f64 / PER as f64);
                let mut wi = Wire::new(prev, q, r);
                wi.segments = 1;
                m.wires.push(wi);
                prev = q;
            }
            m.sources.push(Source::at(0, 0.0));
            n.push_str("over a perfect ground standing for the reflector (a real one is about a wavelength across); beam straight up");
        }
        "turnstile" => {
            let len = v("len", 0.47 * l);
            let rs = v("rs", 0.25 * l);
            let refl = v("refl", 1.0) > 0.5;
            if !free {
                h = h.max(rs + 0.05 * l);
            }
            w(&mut m, v3(-len / 2.0, 0.0, h), v3(len / 2.0, 0.0, h));
            // a little above the first: crossed, not joined
            w(
                &mut m,
                v3(0.0, -len / 2.0, h + 6.0 * r),
                v3(0.0, len / 2.0, h + 6.0 * r),
            );
            m.sources.push(Source::at(0, 0.5));
            m.sources.push(Source {
                volts: num_complex::Complex64::new(0.0, -1.0),
                ..Source::at(1, 0.5)
            });
            if refl {
                let rl = len * 1.05;
                w(
                    &mut m,
                    v3(-rl / 2.0, 0.0, h - rs),
                    v3(rl / 2.0, 0.0, h - rs),
                );
                w(
                    &mut m,
                    v3(0.0, -rl / 2.0, h - rs + 6.0 * r),
                    v3(0.0, rl / 2.0, h - rs + 6.0 * r),
                );
            }
            n.push_str("two sources 90 degrees apart (the phasing line); circular overhead, the beam straight up");
        }
        "lpda" => {
            let flo = v("flo", f / 1e6 * 0.75) * 1e6;
            let fhi = v("fhi", f / 1e6 * 1.5) * 1e6;
            let tau = v("tau", 0.9);
            let sg = v("sigma", 0.06);
            let mut len = 0.5 * C0 / flo * 1.05;
            let lmin = 0.5 * C0 / fhi * 0.9;
            let mut x = 0.0;
            let mut xs = Vec::new();
            while xs.len() < 40 && len >= lmin {
                w(&mut m, v3(x, -len / 2.0, h), v3(x, len / 2.0, h));
                xs.push(x);
                x += 2.0 * sg * len;
                len *= tau;
            }
            for i in 0..xs.len().saturating_sub(1) {
                m.lines.push(TLine {
                    wire1: i,
                    wire2: i + 1,
                    pos1: 0.5,
                    pos2: 0.5,
                    z0: v("fz0", 100.0),
                    vf: 1.0,
                    crossed: true,
                    length: xs[i + 1] - xs[i],
                    ..TLine::default()
                });
            }
            if let Some(&last) = xs.last() {
                m.sources.push(Source::at(xs.len() - 1, 0.5));
                translate(&mut m, v3(-last / 2.0, 0.0, 0.0));
            }
            if xs.len() > 20 {
                n.push_str(
                    "many elements: a smaller frequency range or a smaller tau solves faster",
                );
            } else {
                n.push_str(&format!(
                    "{} elements; fed at the short (front) end, beam toward +x",
                    xs.len()
                ));
            }
        }
        "discone" => {
            let flo = v("flo", f / 1e6) * 1e6;
            let ang = v("angle", 30.0).to_radians();
            let nw = v("nw", 8.0).round().clamp(4.0, 16.0) as usize;
            let slant = 0.25 * C0 / flo;
            let rc = slant * ang.sin();
            let rdisc = 0.7 * rc;
            let gap = (0.004 * C0 / flo).max(4.0 * r);
            if !free {
                h = h.max(slant * ang.cos() + 0.05 * C0 / flo);
            }
            // 0: the feed between the cone's apex and the disc
            let mut feed = Wire::new(v3(0.0, 0.0, h), v3(0.0, 0.0, h + gap), r);
            feed.segments = 2;
            m.wires.push(feed);
            for i in 0..nw {
                let a = 2.0 * PI * i as f64 / nw as f64;
                w(
                    &mut m,
                    v3(0.0, 0.0, h + gap),
                    v3(rdisc * a.cos(), rdisc * a.sin(), h + gap),
                );
                w(
                    &mut m,
                    v3(0.0, 0.0, h),
                    v3(rc * a.cos(), rc * a.sin(), h - slant * ang.cos()),
                );
            }
            m.sources.push(Source::at(0, 0.5));
            n.push_str("a sketch: real discones use many more wires or sheet metal; the impedance is the rough one");
        }
        _ => n.push_str("unknown template"),
    }
    (m, n)
}

/// A polygon loop in the y-z plane (x = 0) around (0, z0), n sides, one side centred at the bottom; returns the bottom wire's index.
fn loop_yz(m: &mut Model, z0: f64, radius: f64, n: usize, r: f64) -> usize {
    let first = m.wires.len();
    let nf = n as f64;
    for i in 0..n {
        let a0 = -PI / 2.0 - PI / nf + 2.0 * PI * i as f64 / nf;
        let a1 = a0 + 2.0 * PI / nf;
        m.wires.push(Wire::new(
            Vec3::new(0.0, radius * a0.cos(), z0 + radius * a0.sin()),
            Vec3::new(0.0, radius * a1.cos(), z0 + radius * a1.sin()),
            r,
        ));
    }
    first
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
        // no zero crossing: the lowest SWR (golden section around the best grid point)
        let (bi, _) = zs
            .iter()
            .enumerate()
            .filter_map(|(i, z)| z.map(|z| (i, vswr(z, z0))))
            .min_by(|a, b| a.1.total_cmp(&b.1))?;
        let (mut a, mut b) = (xs[bi.saturating_sub(1)], xs[(bi + 1).min(N)]);
        let mut swr = |x: f64| z_at(x).map_or(f64::MAX, |z| vswr(z, z0));
        const G: f64 = 0.618_033_988_7;
        let mut c = b - G * (b - a);
        let mut d = a + G * (b - a);
        let (mut fc, mut fd) = (swr(c), swr(d));
        for _ in 0..40 {
            if fc < fd {
                b = d;
                d = c;
                fd = fc;
                c = b - G * (b - a);
                fc = swr(c);
            } else {
                a = c;
                c = d;
                fc = fd;
                d = a + G * (b - a);
                fd = swr(d);
            }
        }
        0.5 * (a + b)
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
    fn templates_match_the_cpp_resistance_ranges() {
        // the expectations of the C++ tests/antd/test_antd_tools.cpp
        let ex: [(&str, f64, f64, f64); 19] = [
            ("dipole", 14.2e6, 40.0, 110.0),
            ("invv", 7.1e6, 25.0, 90.0),
            ("folded", 145e6, 200.0, 380.0),
            ("ocf", 7.1e6, 80.0, 400.0),
            ("efhw", 14.2e6, 300.0, 8000.0),
            ("g5rv", 14.2e6, 5.0, 2000.0),
            ("delta", 14.2e6, 50.0, 250.0),
            ("quadloop", 145e6, 70.0, 200.0),
            ("magloop", 7.1e6, 25.0, 100.0),
            ("yagi", 145e6, 5.0, 80.0),
            ("quad", 28.5e6, 40.0, 200.0),
            ("vertical", 14.2e6, 15.0, 60.0),
            ("groundplane", 145e6, 25.0, 80.0),
            ("jpole", 145e6, 30.0, 90.0),
            ("slimjim", 145e6, 1.0, 3000.0),
            ("helix", 435e6, 30.0, 400.0),
            ("turnstile", 137.5e6, 10.0, 150.0),
            ("lpda", 200e6, 10.0, 300.0),
            ("discone", 145e6, 5.0, 300.0),
        ];
        assert_eq!(TEMPLATES.len(), ex.len());
        for (id, f, lo, hi) in ex {
            assert!(find_template(id).is_some(), "{id}");
            let prm = template_params(id, f);
            let (m, _) = build_template(id, f, &prm, None);
            let s = solve(&m, f);
            assert!(s.ok, "{id}: {}", s.error);
            assert!(s.zin.re > lo && s.zin.re < hi, "{id}: Z = {}", s.zin);
        }
        // the helix beams straight up
        let f = 435e6;
        let h = build_template("helix", f, &template_params("helix", f), None).0;
        let hs = solve(&h, f);
        let p = pattern(&h, &hs, 5.0, 15.0);
        assert!(p.max_theta < 20.0, "helix beam at theta {}", p.max_theta);
        assert!(p.max_dbi > 9.0, "helix gain {}", p.max_dbi);
    }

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
