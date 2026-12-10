// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Elektro-L N3 / N4 / N5 (port of core/src/elektro: elektro_rx.cpp, elektro_gen.cpp, elektro_tel.h).
//!
//! HRIT and LRIT on 1691 MHz go through the GOES xRIT chain (BPSK, K = 7 Viterbi, Reed-Solomon, CCSDS
//! frames, the GOES product path) at the symbol rate of the chosen link; GGAK (space weather, PCM/PM 5
//! ksym/s on 1693 MHz) has its own receiver (ggak.rs). The test signal, as in the C++, sends the GOES
//! test products at the link's symbol rate (GGAK sends GGAK frames).

use crate::ggak::{GgakGen, GgakReceiver};
use crate::xrit::proto::Dialect;
use crate::xrit::rx::XritReceiver;
use crate::xrit::signal::{XritGen, test_files};
use rusty_air_sdr_core::{
    Complex32, Error, Generator, ModeId, Param, Receiver, Result, RxOutput, RxStatus,
};

pub const ID: ModeId = ModeId("elektro_l");
pub const RATE: f64 = 2_400_000.0;
const SCID: u32 = 0x7E;

/// The links of the C++ (elektro_tel.h), without link 6 (HRIT 1.15 Msym/s OQPSK, not ported).
pub const LINKS: [(&str, f64); 6] = [
    ("HRIT 665.4 ksym/s", 665_400.0),
    ("HRIT 1.0 Msym/s", 1e6),
    ("LRIT 128 ksym/s", 128e3),
    ("LRIT 64 ksym/s", 64e3),
    ("GGAK 5 ksym/s", 5e3),
    ("LRIT 294 ksym/s", 294e3),
];
const GGAK: usize = 4;
pub const CRAFTS: [(&str, &str); 3] = [
    ("Elektro-L N3", "76°E"),
    ("Elektro-L N4", "165.8°E"),
    ("Elektro-L N5", "14.5°W"),
];

/// The Elektro test signal of `link`.
pub fn generator(
    link: usize,
    rate: f64,
    snr: f64,
    cfo: f64,
    ppm: f64,
    seed: u64,
) -> Box<dyn Generator> {
    let link = link.min(LINKS.len() - 1);
    if link == GGAK {
        let mut g = GgakGen::new(rate, snr, cfo, ppm, seed);
        g.id = ID;
        return Box::new(g);
    }
    Box::new(XritGen::with(
        ID,
        test_files(),
        SCID,
        LINKS[link].1,
        false,
        rate,
        snr,
        cfo,
        ppm,
        seed,
    ))
}

/// Like `generator`, an xRIT link only, with the fill frames between rounds set.
pub fn xrit_generator(
    link: usize,
    rate: f64,
    snr: f64,
    cfo: f64,
    ppm: f64,
    seed: u64,
    fill: usize,
) -> XritGen {
    let mut g = XritGen::with(
        ID,
        test_files(),
        SCID,
        LINKS[link.min(LINKS.len() - 1)].1,
        false,
        rate,
        snr,
        cfo,
        ppm,
        seed,
    );
    g.set_fill_frames(fill);
    g
}

pub fn default_gen() -> Box<dyn Generator> {
    generator(0, RATE, 12.0, 0.0, 0.0, 1)
}

pub struct ElektroReceiver {
    rate: f64,
    craft: usize,
    link: usize,
    x: XritReceiver,
    ggak: GgakReceiver,
}

impl Default for ElektroReceiver {
    fn default() -> Self {
        Self::new(RATE)
    }
}

impl ElektroReceiver {
    pub fn new(rate: f64) -> Self {
        let mut ggak = GgakReceiver::new(rate);
        ggak.id = ID;
        ElektroReceiver {
            rate,
            craft: 0,
            link: 0,
            x: XritReceiver::new(ID, "Elektro-L", rate, LINKS[0].1, false, Dialect::Goes),
            ggak,
        }
    }

    pub fn xrit(&self) -> &XritReceiver {
        &self.x
    }

    pub fn set_link(&mut self, link: usize) {
        let link = link.min(LINKS.len() - 1);
        if link == self.link {
            return;
        }
        self.link = link;
        if link != GGAK {
            self.x.retuned(LINKS[link].1, false);
        } else {
            self.ggak.reset();
        }
    }
}

impl Receiver for ElektroReceiver {
    fn mode(&self) -> ModeId {
        ID
    }
    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if self.link == GGAK {
            self.ggak.process(iq, out);
        } else {
            self.x.process(iq, out);
        }
    }
    fn status(&self) -> RxStatus {
        let mut s = if self.link == GGAK {
            self.ggak.status()
        } else {
            self.x.status()
        };
        let (name, pos) = CRAFTS[self.craft];
        s.text = format!("{name} ({pos}) {}: {}", LINKS[self.link].0, s.text);
        if self.link != GGAK && self.rate < 2.1 * LINKS[self.link].1 {
            s.text
                .push_str("; the sample rate is too low for this link");
        }
        s
    }
    fn reset(&mut self) {
        self.x.reset();
        self.ggak.reset();
    }
    fn params(&self) -> Vec<Param> {
        let crafts: Vec<&str> = CRAFTS.iter().map(|c| c.0).collect();
        let links: Vec<&str> = LINKS.iter().map(|l| l.0).collect();
        vec![
            Param::choice("craft", "Spacecraft", CRAFTS[self.craft].0, &crafts),
            Param::choice("link", "Link", LINKS[self.link].0, &links),
            Param::bool("clear", "Clear products", false),
        ]
    }
    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "craft" => match CRAFTS.iter().position(|c| c.0 == value) {
                Some(i) => {
                    self.craft = i;
                    Ok(())
                }
                None => Err(Error::Format(format!("\"{value}\": no such spacecraft"))),
            },
            "link" => match LINKS.iter().position(|l| l.0 == value) {
                Some(i) => {
                    self.set_link(i);
                    Ok(())
                }
                None => Err(Error::Format(format!("\"{value}\": no such link"))),
            },
            "clear" => {
                if crate::parse_bool(value)? {
                    self.x.clear();
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::xrit::signal::{ADMIN_TEXT, FD_H, FD_W, test_full_disk};

    fn run(g: &mut dyn Generator, rx: &mut ElektroReceiver, sec: f64, block: usize) -> RxOutput {
        let mut out = RxOutput::default();
        let mut buf = vec![Complex32::default(); block];
        let mut left = (sec * RATE) as usize;
        while left > 0 {
            let n = left.min(block);
            g.generate(&mut buf[..n]);
            rx.process(&buf[..n], &mut out);
            left -= n;
        }
        rx.x.flush(&mut out);
        out
    }

    fn check(rx: &ElektroReceiver, out: &RxOutput) {
        let fd = test_full_disk();
        let p = rx
            .xrit()
            .products()
            .filter(|p| p.w == FD_W && p.h == FD_H && p.complete)
            .last()
            .unwrap_or_else(|| panic!("no full disk: {}", rx.status().text));
        assert_eq!(p.pix, fd);
        assert!(
            out.text
                .iter()
                .any(|t| t.text.contains(ADMIN_TEXT.trim_end()))
        );
        assert!(out.decodes.iter().any(|d| d.summary.contains("EMWIN")));
    }

    #[test]
    fn hrit_665k_through_noise_and_offsets() {
        let mut g = xrit_generator(0, RATE, 6.0, 15_000.0, 30.0, 2, 10);
        let mut rx = ElektroReceiver::new(RATE);
        let out = run(&mut g, &mut rx, 2.5, 4096);
        check(&rx, &out);
    }

    #[test]
    fn lrit_128k_link() {
        let mut rx = ElektroReceiver::new(RATE);
        rx.set_param("link", "LRIT 128 ksym/s").unwrap();
        rx.set_param("craft", "Elektro-L N4").unwrap();
        let mut g = xrit_generator(2, RATE, 8.0, -2000.0, -40.0, 3, 5);
        let out = run(&mut g, &mut rx, 6.0, 4096);
        check(&rx, &out);
        assert!(rx.status().text.starts_with("Elektro-L N4"));
    }

    #[test]
    fn ggak_link() {
        let mut rx = ElektroReceiver::new(RATE);
        rx.set_param("link", "GGAK 5 ksym/s").unwrap();
        let mut g = generator(GGAK, RATE, 10.0, 300.0, 20.0, 4);
        let out = run(g.as_mut(), &mut rx, 4.0, 4096);
        assert!(out.decodes.len() >= 3, "{}", rx.status().text);
        assert!(out.decodes.iter().all(|d| d.mode == ID));
        assert!(rx.set_param("link", "HRIT 1.15 Msym/s OQPSK").is_err());
    }

    #[test]
    fn block_sizes_agree() {
        let mut res = Vec::new();
        for block in [1usize, 37, 4096] {
            let mut g = xrit_generator(1, RATE, 12.0, 0.0, 0.0, 5, 10);
            let mut rx = ElektroReceiver::new(RATE);
            rx.set_param("link", "HRIT 1.0 Msym/s").unwrap();
            let out = run(&mut g, &mut rx, 1.2, block);
            let mut s: Vec<String> = out.decodes.iter().map(|d| d.summary.clone()).collect();
            s.sort();
            assert!(s.len() >= 4, "{s:?}");
            res.push(s);
        }
        assert_eq!(res[0], res[1]);
        assert_eq!(res[0], res[2]);
    }
}
