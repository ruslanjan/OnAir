// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Rows of the table that come from plugins (`docs/PLUGINS.md`, "Signatures").

use super::super::Mod;
use super::{Known, Sync, mb};
use rusty_air_sdr_core::extend::SignatureDef;

/// The class with this name of `rusty_air_sdr_core::extend::MODULATIONS`.
pub fn class(name: &str) -> Mod {
    match name {
        "carrier" => Mod::Carrier,
        "am" => Mod::Am,
        "fm" => Mod::Fm,
        "fsk2" => Mod::Fsk2,
        "fsk4" => Mod::Fsk4,
        "gmsk" => Mod::Gmsk,
        "bpsk" => Mod::Bpsk,
        "qpsk" => Mod::Qpsk,
        "pi4dqpsk" => Mod::Pi4Dqpsk,
        "psk8" => Mod::Psk8,
        "qam" => Mod::Qam,
        "ofdm" => Mod::Ofdm,
        "chirp" => Mod::Chirp,
        "pulse" => Mod::Pulse,
        _ => Mod::Unknown,
    }
}

fn text(s: &str) -> &'static str {
    Box::leak(s.to_owned().into_boxed_str())
}

fn numbers(v: Vec<f64>) -> &'static [f64] {
    Box::leak(v.into_boxed_slice())
}

/// The row of a plugin signature. The table is built one time, so the texts
/// of the row are kept for the life of the program.
pub fn known(d: &SignatureDef) -> Known {
    let module = class(&d.modulation);
    Known {
        name: text(&d.name),
        mode_id: text(&d.mode),
        sub_id: "",
        family: text(&d.family),
        mods: d.also.iter().fold(mb(module), |m, c| m | mb(class(c))),
        module,
        rates: numbers(d.rates.clone()),
        bw: numbers(d.bandwidth.clone()),
        dev_outer: d.deviation,
        duty: d.duty.min(2),
        burst_ms: d.burst_ms,
        period_ms: d.period_ms,
        sync: Sync::None,
        bands: numbers(d.bands.iter().flat_map(|b| [b.0, b.1]).collect()),
        note: text(&d.note),
        tones: 0,
        tone_hz: 0.0,
        source: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn each_modulation_name_has_a_class() {
        for name in rusty_air_sdr_core::extend::MODULATIONS {
            assert_ne!(class(name), Mod::Unknown, "{name}");
        }
        assert_eq!(class("magic"), Mod::Unknown);
    }

    #[test]
    fn a_plugin_signature_becomes_a_row() {
        let d = SignatureDef {
            name: "My beacon".into(),
            mode: "my_mode".into(),
            family: "Plugins".into(),
            modulation: "fsk2".into(),
            also: vec!["gmsk".into()],
            rates: vec![1200.0, 2400.0],
            bandwidth: vec![12_500.0],
            deviation: 2400.0,
            duty: 2,
            burst_ms: 60.0,
            period_ms: 200.0,
            bands: vec![(433.0, 435.0), (868.0, 870.0)],
            note: "a note".into(),
        };
        let k = known(&d);
        assert_eq!(
            (k.name, k.mode_id, k.family, k.note),
            ("My beacon", "my_mode", "Plugins", "a note")
        );
        assert_eq!(k.module, Mod::Fsk2);
        assert_eq!(k.mods, mb(Mod::Fsk2) | mb(Mod::Gmsk));
        assert_eq!(k.rates, [1200.0, 2400.0]);
        assert_eq!(k.bands, [433.0, 435.0, 868.0, 870.0]);
        assert_eq!((k.duty, k.source, k.dev_outer), (2, 0, 2400.0));
    }
}
