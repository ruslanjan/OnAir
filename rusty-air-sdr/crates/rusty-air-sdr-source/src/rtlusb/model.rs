// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The RTL-SDR model and its HF input (port of `rtlModelFromStrings`,
//! `refineRtlModel`, `directCapable`, `offsetCapable` and the direct
//! sampling choice of `source_rtlsdr.cpp`).
//!
//! * RTL-SDR Blog V4 (R828D) and V4 Lite ("Blog V4L"): HF through the
//!   upconverter that the driver switches itself; never direct sampling.
//! * RTL-SDR Blog V3: HF input on the Q branch, direct sampling below 24 MHz.
//! * DXpatrol SDR: HF input on the Q branch below 28 MHz, from 100 kHz.
//! * Any other dongle: no HF input unless it was modified; Auto still
//!   tries the Q input below 24 MHz (the user can pick I, Q or Off).

use rusty_air_sdr_core::{DirectSampling, RadioSettings};
use rusty_air_sdr_usb::Tuner;

/// Tuners stop at 24 MHz.
pub const DIRECT_BELOW_HZ: f64 = 24e6;
/// The DXpatrol's HF input reaches up to here.
pub const DXP_DIRECT_BELOW_HZ: f64 = 28e6;
/// The lowest frequency of the DXpatrol.
pub const DXP_MIN_HZ: f64 = 0.1e6;

/// The sample rates offered for an RTL-SDR (the rates the RTL2832U gives
/// without loss on most hosts; up to 3.2 MS/s).
pub const RTL_RATES: [f64; 10] = [
    250_000.0,
    1_024_000.0,
    1_400_000.0,
    1_800_000.0,
    1_920_000.0,
    2_048_000.0,
    2_400_000.0,
    2_560_000.0,
    2_880_000.0,
    3_200_000.0,
];

/// What the USB strings say about the HF input.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RtlModel {
    Generic,
    BlogV3,
    BlogV4,
    DxPatrol,
}

impl RtlModel {
    pub fn label(self) -> &'static str {
        match self {
            RtlModel::Generic => "generic",
            RtlModel::BlogV3 => "Blog V3",
            RtlModel::BlogV4 => "Blog V4",
            RtlModel::DxPatrol => "DXpatrol",
        }
    }

    /// Direct sampling is used below this frequency.
    pub fn direct_below(self) -> f64 {
        if self == RtlModel::DxPatrol {
            DXP_DIRECT_BELOW_HZ
        } else {
            DIRECT_BELOW_HZ
        }
    }
}

fn looks_like_dxpatrol(s: &str) -> bool {
    let t: String = s
        .chars()
        .filter(|c| !matches!(c, ' ' | '-' | '_'))
        .flat_map(char::to_lowercase)
        .collect();
    t.contains("dxpatrol")
}

/// The model from the USB manufacturer and product strings.
pub fn model_from_strings(vendor: &str, product: &str) -> RtlModel {
    if looks_like_dxpatrol(vendor) || looks_like_dxpatrol(product) {
        return RtlModel::DxPatrol;
    }
    let blog = vendor == "RTLSDRBlog";
    if (blog && (product == "Blog V4" || product == "Blog V4L"))
        || product.contains("RTL-SDR Blog V4")
    {
        return RtlModel::BlogV4;
    }
    if (blog && product == "Blog V3") || product.contains("RTL-SDR Blog V3") {
        return RtlModel::BlogV3;
    }
    RtlModel::Generic
}

/// The model in use: an R828D is the V4's tuner (the driver is the Blog
/// fork, it upconverts HF), and the user can say what a generic one is.
pub fn effective_model(base: RtlModel, tuner: Tuner, s: &RadioSettings) -> RtlModel {
    let mut m = base;
    if m == RtlModel::Generic && tuner == Tuner::R828D {
        m = RtlModel::BlogV4;
    }
    if m == RtlModel::Generic && s.treat_as_dxpatrol {
        m = RtlModel::DxPatrol;
    }
    if m == RtlModel::Generic && s.treat_as_v4 {
        m = RtlModel::BlogV4;
    }
    m
}

/// Offset tuning works with the E4000 and Fitipower tuners only (on an
/// R820T / R828D the Blog driver switches the antenna power with it).
pub fn offset_capable(tuner: Tuner) -> bool {
    matches!(
        tuner,
        Tuner::E4000 | Tuner::Fc0012 | Tuner::Fc0013 | Tuner::Fc2580
    )
}

/// The direct sampling for frequency `f`: 0 off, 1 I input, 2 Q input.
pub fn direct_mode(model: RtlModel, tuner: Tuner, ds: DirectSampling, f: f64) -> i32 {
    let can = model != RtlModel::BlogV4;
    let below = can && f < model.direct_below();
    match ds {
        DirectSampling::Off => 0,
        DirectSampling::I => i32::from(below),
        DirectSampling::Q => 2 * i32::from(below),
        DirectSampling::Auto => {
            if tuner == Tuner::R828D {
                0
            } else {
                2 * i32::from(below)
            }
        }
    }
}

/// The range this dongle is specified for (Hz), as the tuner drivers accept.
pub fn tuner_range(tuner: Tuner, model: RtlModel) -> (f64, f64) {
    match tuner {
        Tuner::E4000 => (52e6, 2200e6),
        Tuner::Fc0012 => (22e6, 948.6e6),
        Tuner::Fc0013 => (22e6, 1100e6),
        Tuner::Fc2580 => (146e6, 924e6),
        Tuner::R820T | Tuner::R828D => {
            let lo = match model {
                RtlModel::DxPatrol => DXP_MIN_HZ,
                RtlModel::BlogV4 | RtlModel::BlogV3 => 0.5e6,
                RtlModel::Generic => DIRECT_BELOW_HZ,
            };
            (lo, 1766e6)
        }
        _ => (0.0, 0.0),
    }
}

/// Plain-words notes for frequency `f` with direct sampling `ds` in use.
pub fn notes(tuner: Tuner, model: RtlModel, ds: i32, f: f64) -> Vec<String> {
    let mut v = Vec::new();
    let (lo, hi) = tuner_range(tuner, model);
    let lo = if ds != 0 && model == RtlModel::Generic {
        0.5e6
    } else {
        lo
    };
    if hi > 0.0 && (f < lo || f > hi) {
        v.push(format!(
            "this RTL-SDR is specified for {} to {} MHz: the driver may not reach {} MHz or the signal may be weak or absent",
            lo / 1e6,
            hi / 1e6,
            f / 1e6
        ));
    }
    if ds != 0 && model == RtlModel::Generic {
        v.push(
            "below 24 MHz this dongle samples its Q input directly; a stock RTL-SDR has no HF input, so the signal may be weak or absent unless it is modified (the radio settings can pick the I input)"
                .into(),
        );
    }
    v
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn models_from_strings() {
        assert_eq!(
            model_from_strings("RTLSDRBlog", "Blog V4"),
            RtlModel::BlogV4
        );
        assert_eq!(
            model_from_strings("RTLSDRBlog", "Blog V4L"),
            RtlModel::BlogV4
        );
        assert_eq!(
            model_from_strings("RTLSDRBlog", "Blog V3"),
            RtlModel::BlogV3
        );
        assert_eq!(model_from_strings("x", "DX-Patrol SDR"), RtlModel::DxPatrol);
        assert_eq!(
            model_from_strings("Realtek", "RTL2838UHIDIR"),
            RtlModel::Generic
        );
    }

    #[test]
    fn overrides_and_direct_sampling() {
        let mut s = RadioSettings::default();
        let g = effective_model(RtlModel::Generic, Tuner::R820T, &s);
        assert_eq!(g, RtlModel::Generic);
        assert_eq!(
            effective_model(RtlModel::Generic, Tuner::R828D, &s),
            RtlModel::BlogV4
        );
        // Auto: the Q input below 24 MHz on a generic dongle, never on a V4
        assert_eq!(direct_mode(g, Tuner::R820T, DirectSampling::Auto, 7e6), 2);
        assert_eq!(direct_mode(g, Tuner::R820T, DirectSampling::Auto, 100e6), 0);
        assert_eq!(direct_mode(g, Tuner::R820T, DirectSampling::I, 7e6), 1);
        assert_eq!(direct_mode(g, Tuner::R820T, DirectSampling::Off, 7e6), 0);
        s.treat_as_v4 = true;
        let v4 = effective_model(RtlModel::Generic, Tuner::R820T, &s);
        assert_eq!(v4, RtlModel::BlogV4);
        assert_eq!(direct_mode(v4, Tuner::R820T, DirectSampling::Q, 7e6), 0);
        s.treat_as_v4 = false;
        s.treat_as_dxpatrol = true;
        let d = effective_model(RtlModel::Generic, Tuner::R820T, &s);
        assert_eq!(direct_mode(d, Tuner::R820T, DirectSampling::Auto, 26e6), 2);
        // a known model is never overridden
        assert_eq!(
            effective_model(RtlModel::BlogV3, Tuner::R820T, &s),
            RtlModel::BlogV3
        );
        assert!(offset_capable(Tuner::E4000) && !offset_capable(Tuner::R820T));
        assert!(notes(Tuner::R820T, RtlModel::Generic, 2, 7e6).len() == 1);
        assert!(notes(Tuner::R820T, RtlModel::Generic, 0, 2000e6).len() == 1);
    }
}
