// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The radio settings in a preset ("Presets" of the source panel: save and
//! load named radio settings). The keys are `ppm` and `radio.*` of
//! [`super::SETTING_SPECS`].

use super::{PValue, Preset};
use rusty_air_sdr_core::{Converter, ConverterMode, DirectSampling, RadioSettings};
use std::collections::BTreeMap;

fn ds_text(d: DirectSampling) -> &'static str {
    match d {
        DirectSampling::Auto => "auto",
        DirectSampling::Off => "off",
        DirectSampling::I => "i",
        DirectSampling::Q => "q",
    }
}

fn mode_text(m: ConverterMode) -> &'static str {
    match m {
        ConverterMode::Add => "add",
        ConverterMode::Sub => "sub",
        ConverterMode::HighLo => "high",
    }
}

/// Put the radio settings and the ppm into a preset.
pub fn put_radio(p: &mut Preset, r: &RadioSettings, ppm: f64) {
    let v = &mut p.values;
    let num = |x: f64| PValue::Num(if x.is_finite() { x } else { 0.0 });
    v.insert("ppm".into(), num(ppm.clamp(-1000.0, 1000.0)));
    v.insert(
        "radio.ds".into(),
        PValue::Text(ds_text(r.direct_sampling).into()),
    );
    v.insert("radio.rtlAgc".into(), PValue::Flag(r.rtl_agc));
    v.insert("radio.offsetTuning".into(), PValue::Flag(r.offset_tuning));
    v.insert("radio.v4".into(), PValue::Flag(r.treat_as_v4));
    v.insert("radio.dxp".into(), PValue::Flag(r.treat_as_dxpatrol));
    let c = &r.converter;
    v.insert("radio.conv".into(), PValue::Text(c.preset.clone()));
    v.insert(
        "radio.conv.loMhz".into(),
        num((c.lo_hz / 1e6).clamp(0.0, 1e6)),
    );
    v.insert(
        "radio.conv.mode".into(),
        PValue::Text(mode_text(c.mode).into()),
    );
    v.insert("radio.conv.ppm".into(), num(c.ppm.clamp(-1000.0, 1000.0)));
    v.insert("radio.conv.inv".into(), PValue::Flag(c.invert));
    v.insert("radio.decim".into(), num(f64::from(r.decimation())));
    v.insert("radio.dbmOffset".into(), num(f64::from(r.dbm_offset())));
}

/// The radio settings of a preset (the values `apply_preset` gave), on top
/// of `base` (keys the preset does not have keep their value), and its ppm.
pub fn radio_from(
    values: &BTreeMap<String, PValue>,
    base: &RadioSettings,
) -> (RadioSettings, Option<f64>) {
    let mut r = base.clone();
    let num = |k: &str| match values.get(k) {
        Some(PValue::Num(n)) if n.is_finite() => Some(*n),
        _ => None,
    };
    let flag = |k: &str| match values.get(k) {
        Some(PValue::Flag(b)) => Some(*b),
        _ => None,
    };
    let text = |k: &str| match values.get(k) {
        Some(PValue::Text(t)) => Some(t.as_str()),
        _ => None,
    };
    if let Some(t) = text("radio.ds") {
        r.direct_sampling = match t {
            "off" => DirectSampling::Off,
            "i" => DirectSampling::I,
            "q" => DirectSampling::Q,
            _ => DirectSampling::Auto,
        };
    }
    if let Some(b) = flag("radio.rtlAgc") {
        r.rtl_agc = b;
    }
    if let Some(b) = flag("radio.offsetTuning") {
        r.offset_tuning = b;
    }
    if let Some(b) = flag("radio.v4") {
        r.treat_as_v4 = b;
    }
    if let Some(b) = flag("radio.dxp") {
        r.treat_as_dxpatrol = b;
    }
    if let Some(id) = text("radio.conv") {
        let mut c = Converter::from_preset(id);
        if c.find_preset().is_none() {
            c = Converter::default();
        }
        if let Some(lo) = num("radio.conv.loMhz") {
            c.lo_hz = lo * 1e6;
        }
        if let Some(m) = text("radio.conv.mode") {
            c.mode = match m {
                "sub" => ConverterMode::Sub,
                "high" => ConverterMode::HighLo,
                _ => ConverterMode::Add,
            };
        }
        if let Some(p) = num("radio.conv.ppm") {
            c.ppm = p;
        }
        if let Some(b) = flag("radio.conv.inv") {
            c.invert = b;
        }
        r.converter = c;
    }
    if let Some(d) = num("radio.decim") {
        r.decimation = d.round() as u32;
        r.decimation = r.decimation();
    }
    if let Some(d) = num("radio.dbmOffset") {
        r.dbm_offset_db = d as f32;
    }
    (r, num("ppm"))
}

#[cfg(test)]
mod tests {
    use super::super::{RadioCaps, apply_preset, from_json, to_json};
    use super::*;

    #[test]
    fn radio_settings_round_trip_through_a_preset() {
        let mut c = Converter::from_preset("custom");
        c.lo_hz = 433e6;
        c.mode = ConverterMode::HighLo;
        c.invert = true;
        let r = RadioSettings {
            direct_sampling: DirectSampling::Q,
            rtl_agc: true,
            treat_as_v4: true,
            converter: c,
            decimation: 4,
            dbm_offset_db: -12.5,
            ..Default::default()
        };
        let mut p = Preset {
            name: "HF".into(),
            mode: "usb".into(),
            ..Default::default()
        };
        put_radio(&mut p, &r, 1.5);
        let (back, _) = from_json(&to_json(&p, false)).unwrap();
        let a = apply_preset(&back, &RadioCaps::default());
        assert_eq!(a.rejected + a.skipped, 0, "{:?}", a.notes);
        let (r2, ppm) = radio_from(&a.apply, &RadioSettings::default());
        assert_eq!(r2, r);
        assert_eq!(ppm, Some(1.5));
        let (r3, ppm) = radio_from(&BTreeMap::new(), &r);
        assert_eq!((r3, ppm), (r, None));
    }
}
