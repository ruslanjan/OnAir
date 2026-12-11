// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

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
