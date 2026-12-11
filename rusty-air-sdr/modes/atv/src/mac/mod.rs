// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! MAC television (port of `core/src/mac`): D2-MAC/packet and D-MAC/packet
//! over FM, as the satellites of the 1980s-90s sent them.

pub mod proto;
pub mod rx;
pub mod tx;

use rusty_air_sdr_core::{Generator, ModeId, Receiver};

pub const ID: ModeId = ModeId("mac");
pub const RATE: f64 = 20e6;

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(rx::MacRx::new(ID, RATE))
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(tx::MacGen::new(tx::MacGenConfig::default()))
}

#[cfg(test)]
mod tests {
    use super::proto::Variant;
    use super::rx::MacRx;
    use super::tx::{MacGen, MacGenConfig};
    use super::*;
    use crate::atv::card::Pattern;
    use crate::atv::rx::tests::tone;
    use crate::atv::video::tests::bar_error;
    use rusty_air_sdr_core::{Complex32, ImageOut, RxOutput};

    struct Run {
        rx: MacRx,
        images: Vec<ImageOut>,
        decodes: Vec<String>,
        audio: Vec<f32>,
    }

    fn run(g: &mut MacGen, secs: f64, block: usize) -> Run {
        let mut rx = MacRx::new(ID, RATE);
        let mut buf = vec![Complex32::new(0.0, 0.0); block];
        let mut out = RxOutput::default();
        let mut r = Run {
            rx: MacRx::new(ID, RATE),
            images: Vec::new(),
            decodes: Vec::new(),
            audio: Vec::new(),
        };
        let mut n = 0usize;
        while (n as f64) < secs * RATE {
            g.generate(&mut buf);
            out.clear();
            rx.process(&buf, &mut out);
            r.images.append(&mut out.images);
            r.decodes
                .extend(out.decodes.iter().map(|d| d.summary.clone()));
            if let Some(a) = out.audio.take() {
                r.audio.extend(a.samples);
            }
            n += block;
        }
        r.rx = rx;
        r
    }

    #[test]
    fn d2mac_picture_name_and_sound_cnr20() {
        let mut g = MacGen::new(MacGenConfig {
            snr_db: 20.0,
            cfo_hz: 250e3,
            pattern: Pattern::Bars,
            ..Default::default()
        });
        let r = run(&mut g, 2.6, 8192);
        let i = &r.rx.info;
        assert!(i.framed && i.variant == Some(Variant::D2), "{i:?}");
        assert_eq!(i.channel_name, "ONAIR TV");
        assert_eq!(i.network_name, "ONAIR SATELLITE");
        assert!(
            r.decodes.iter().any(|d| d == "Channel \"ONAIR TV\""),
            "{:?}",
            r.decodes
        );
        assert!(
            r.decodes
                .iter()
                .any(|d| d.starts_with("Line 625: channel id 1A2B, 4:3, free access"))
        );
        let p = r.images.last().expect("picture");
        let e = bar_error(&p.rgba, p.width as usize, p.height as usize);
        assert!(e < 8.0, "bar error {e}");
        assert!(r.images.len() <= 25);
        let t = tone(&r.audio, 1000.0);
        assert!(t > 0.1, "tone {t}");
    }

    #[test]
    fn dmac_scrambled_is_detected() {
        let mut g = MacGen::new(MacGenConfig {
            variant: Variant::D,
            scrambled: true,
            wide: true,
            snr_db: 30.0,
            ..Default::default()
        });
        let r = run(&mut g, 0.5, 4096);
        let i = &r.rx.info;
        assert!(i.framed && i.variant == Some(Variant::D), "{i:?}");
        assert_eq!(i.ca_system, "EuroCrypt");
        assert!(i.sound_scrambled);
        assert!(r.audio.is_empty());
        let s = i.sdf.expect("sdf");
        assert!(s.wide() && s.scrambled() && s.controlled());
        assert!(
            r.decodes
                .iter()
                .any(|d| d == "Conditional access: EuroCrypt"),
            "{:?}",
            r.decodes
        );
    }

    #[test]
    fn block_sizes_and_bad_input() {
        let mut sets = Vec::new();
        for b in [1usize, 37, 4096] {
            let mut g = MacGen::new(MacGenConfig {
                snr_db: 40.0,
                ..Default::default()
            });
            let r = run(&mut g, 0.25, b);
            let mut d = r.decodes.clone();
            d.sort();
            sets.push((r.rx.info.framed, d));
        }
        assert!(sets[0].0);
        assert_eq!(sets[0], sets[1]);
        assert_eq!(sets[1], sets[2]);
        let mut rx = MacRx::new(ID, RATE);
        let mut out = RxOutput::default();
        rx.process(&[], &mut out);
        rx.process(&vec![Complex32::new(f32::NAN, 0.0); 100_000], &mut out);
        let mut v = vec![Complex32::new(0.0, 0.0); 400_000];
        crate::util::Prng::new(2).add_noise(&mut v, 1.0);
        rx.process(&v, &mut out);
        assert!(!rx.status().locked);
    }
}
