// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Parametric antenna templates: each takes the design frequency and a few
//! parameters whose defaults come from the handbook formulas. Port of part
//! of `core/src/antd/antd_templates.cpp`.

use super::mom::*;
use std::f64::consts::PI;

mod build;
mod params;
mod trim;

pub use build::build_template;
use params::{def_height, def_radius, hf, lam};
pub use params::{find_template, param_value, template_params};
pub use trim::trim_param;
use trim::{loop_yz, square};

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

#[cfg(test)]
mod tests;
