// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ExpressLRS on its LoRa rates (500 kHz, implicit header, no LoRa CRC, 8 or 13 byte OTA frames): one channel filter per hop
// channel of the regulatory domain inside the capture, each channel heard in both IQ polarities (the conjugate of the channel
// output, so no second filter), one demodulator per rate. Without the binding phrase only structure is shown: the SYNC frames
// carry the link id, rate and hop index in clear. Receive only. Port of the ExpressLRS parts of core/src/rclink/rc_rx.cpp.

use super::*;

/// One ExpressLRS regulatory domain: the hop band and its channel count (FHSS.cpp, in the order of its table).
#[derive(Clone, Copy, Debug)]
pub struct ElrsDomain {
    pub name: &'static str,
    pub start_hz: f64,
    pub stop_hz: f64,
    pub channels: usize,
}

const fn dom(name: &'static str, start_hz: f64, stop_hz: f64, channels: usize) -> ElrsDomain {
    ElrsDomain {
        name,
        start_hz,
        stop_hz,
        channels,
    }
}

pub const ELRS_DOMAINS: [ElrsDomain; 9] = [
    dom("AU915", 915.5e6, 926.9e6, 20),
    dom("FCC915", 903.5e6, 926.9e6, 40),
    dom("EU868", 863.275e6, 869.575e6, 13),
    dom("IN866", 865.375e6, 866.95e6, 4),
    dom("AU433", 433.42e6, 434.42e6, 3),
    dom("EU433", 433.1e6, 434.45e6, 3),
    dom("US433", 433.25e6, 438.0e6, 8),
    dom("US433W", 423.5e6, 438.0e6, 20),
    dom("TH920", 920.5e6, 924.7e6, 8),
];

/// EU868.
pub const ELRS_DEFAULT_DOMAIN: usize = 2;

/// The LoRa rates of the 900 MHz / 433 MHz ExpressLRS packet rates: (SF, coding rate, preamble, payload bytes).
pub const ELRS_RATES: [(u32, u32, u32, usize); 5] = [
    (6, 7, 8, 8),
    (7, 7, 8, 8),
    (8, 7, 10, 8),
    (9, 7, 10, 8),
    (6, 8, 8, 13),
];

/// The LoRa settings of one ExpressLRS rate.
pub fn elrs_params(sf: u32, cr: u32, preamble: u32, len: usize) -> Params {
    Params {
        sf,
        bw_hz: 500e3,
        cr,
        preamble,
        sync_word: 0x12,
        more_sync: Vec::new(),
        ldro: false,
        crc: false,
        implicit_len: Some(len),
    }
}

/// The hop channels of a domain inside a capture of rate `fs` centred on `ref_hz`, as offsets from it (at most 16 channels).
pub fn elrs_channel_offsets(d: &ElrsDomain, ref_hz: f64, fs: f64) -> Vec<f64> {
    let step = if d.channels > 1 {
        (d.stop_hz - d.start_hz) / (d.channels - 1) as f64
    } else {
        0.0
    };
    (0..d.channels)
        .map(|i| d.start_hz + i as f64 * step - ref_hz)
        .filter(|off| off.abs() <= 0.5 * fs - 300e3)
        .take(16)
        .collect()
}

impl RcReceiver {
    pub(super) fn rebuild_elrs(&mut self) {
        let d = ELRS_DOMAINS[self.elrs_domain.min(ELRS_DOMAINS.len() - 1)];
        let mid = 0.5 * (d.start_hz + d.stop_hz);
        let ref_hz = self.tuned_hz.unwrap_or(mid);
        let fs = self.fs;
        for off in elrs_channel_offsets(&d, ref_hz, fs) {
            let ch = Channelizer::new(fs, off, 500e3);
            let r = ch.out_rate();
            let decs = || {
                ELRS_RATES
                    .iter()
                    .map(|&(sf, cr, pre, len)| Demod::new(elrs_params(sf, cr, pre, len), r))
                    .collect()
            };
            self.chains.push(LoraChain {
                ch,
                buf: ChanBuf::default(),
                decs: decs(),
                off_hz: off,
                inv: Some(InvChain {
                    buf: ChanBuf::default(),
                    decs: decs(),
                    scratch: Vec::new(),
                }),
            });
        }
        if self.elrs_phrase.is_empty() {
            self.elrs.phrase = false;
        } else {
            let uid = elrs_uid_from_phrase(&self.elrs_phrase);
            self.elrs = ElrsLink {
                known: true,
                phrase: true,
                uid4: uid[4],
                uid5: uid[5],
                uid,
            };
        }
    }

    /// One frame of an ExpressLRS demodulator on the channel at `off_hz` (inverted: heard in the conjugate channel).
    pub(super) fn on_elrs(&mut self, f: RxFrame, off_hz: f64, inverted: bool, out: &mut RxOutput) {
        let d = elrs_parse(&f.payload, &mut self.elrs);
        if !d.ok {
            self.n_bad += 1;
            return;
        }
        let cfo = if inverted { -f.cfo_hz } else { f.cfo_hz };
        let fq = self.centre() + off_hz + cfo;
        self.add_frame(d, fq, f.snr_db as f32, &f.payload, out);
    }

    pub(super) fn elrs_param_list(&self) -> Vec<Param> {
        let names: Vec<&str> = ELRS_DOMAINS.iter().map(|d| d.name).collect();
        vec![
            Param::choice(
                "domain",
                "Regulatory domain (hop plan)",
                ELRS_DOMAINS[self.elrs_domain].name,
                &names,
            ),
            Param::text(
                "binding_phrase",
                "Your own binding phrase (shows the RC channels of that link)",
                &self.elrs_phrase,
            ),
        ]
    }

    pub(super) fn set_elrs_param(&mut self, key: &str, value: &str) {
        if key == "domain" {
            self.elrs_domain = ELRS_DOMAINS
                .iter()
                .position(|d| d.name == value)
                .unwrap_or(ELRS_DEFAULT_DOMAIN);
        } else {
            self.elrs_phrase = value.to_owned();
        }
    }
}
