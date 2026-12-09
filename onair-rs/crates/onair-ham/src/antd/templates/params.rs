// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

pub fn find_template(id: &str) -> Option<&'static TemplateInfo> {
    TEMPLATES.iter().find(|t| t.id == id)
}

pub(super) fn lam(f: f64) -> f64 {
    C0 / f.max(1.0)
}

pub(super) fn def_radius(f: f64) -> f64 {
    (lam(f) / 1000.0).clamp(0.0005, 0.002)
}

pub(super) fn hf(f: f64) -> bool {
    f < 30e6
}

pub(super) fn def_height(f: f64) -> f64 {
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
