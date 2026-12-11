// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! RustyAirSDR modes: DRM (ETSI ES 201 980): DRM30 (robustness modes A to D, below 30 MHz) and DRM+ (mode E, 100 kHz, VHF), found by themselves.
//! The receiver synchronises, estimates the channel, decodes the FAC, the SDC (services, labels, language and country, time, audio and
//! application information) and the MSC (multilevel coding, Viterbi, time deinterleaving), splits the audio super frames into their frames,
//! reads the text message and the MOT slide show (pictures out as images). The audio codecs (AAC with the DRM 960 transform, HE-AAC SBR,
//! xHE-AAC) are not decoded: their frames are counted and checked (see README.md).
#![allow(clippy::needless_range_loop)] // bit, cell and table code is clearer with explicit indices, as in the specification

pub mod audio;
pub mod backend;
pub mod data;
pub mod defs;
pub mod fec;
pub mod msg;
pub mod ofdm;
mod tables;
pub mod txgen;

#[cfg(test)]
mod tests;

use audio::{AudioFrame, XheParser};
use backend::LogicalFrame;
use data::{MotDecoder, PacketDemux};
use defs::{MODE_E, mode_params, occupancy_khz};
use rusty_air_sdr_core::{
    Decode, ImageOut, ModeDef, ModeId, ModeInfo, Param, Receiver, Result, RxOutput, RxStatus,
    TableOut, TextOut,
};
use std::collections::VecDeque;

/// The id of the mode.
pub const ID: ModeId = ModeId("drm");

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "DRM",
        group: "Broadcast Radio",
        blurb: "DRM30 and DRM+ digital radio (shortwave, medium wave, VHF)",
        default_frequency: 9.5e6,
        sample_rate: txgen::RATE,
        source_rate: 2_000_000.0,
        bandwidth: 20_000.0,
        band_center: 0.0,
        audio: false,
        keys: "drm drm30 drm+ digital radio mondiale shortwave medium wave sw mw vhf fac sdc journaline slideshow xhe-aac",
    },
    receiver: || Box::new(DrmReceiver::new()),
    generator: Some(txgen::generator),
}];

/// Audio frames kept for inspection.
const KEEP_FRAMES: usize = 64;
/// Input samples worked on at a time (25 ms).
const CHUNK: usize = 4800;

/// One data service (packet mode) of the multiplex.
struct DataService {
    key: (i32, i32, i32, i32, u32),
    demux: PacketDemux,
    mot: MotDecoder,
    last_slide: u64,
    tpeg_frames: u64,
}

/// The DRM receiver.
pub struct DrmReceiver {
    ofdm: ofdm::Ofdm,
    frames: Vec<LogicalFrame>,
    pending: Vec<Complex32Alias>,
    text: msg::TextDecoder,
    selected: i32,
    audio_key: Option<(i32, i32, i32, i32)>,
    audio_ok: u64,
    audio_bad: u64,
    super_ok: u64,
    super_bad: u64,
    xhe: XheParser,
    pend_e: Option<(u64, Vec<u8>, usize)>,
    recent: VecDeque<AudioFrame>,
    data: [Option<DataService>; 4],
    service_key: String,
    slides: u64,
    decodes: u64,
    level_db: f32,
    status_text: String,
}

impl Default for DrmReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn fnv(b: &[u8]) -> u64 {
    b.iter().fold(0xcbf2_9ce4_8422_2325u64, |h, &c| {
        (h ^ c as u64).wrapping_mul(0x100_0000_01b3)
    }) | 1
}

impl DrmReceiver {
    fn services(&mut self, out: &mut RxOutput) {
        let be = &self.ofdm.be;
        let Some(fac) = be.fac() else { return };
        let sd = be.sdc();
        let e = self.mode_e();
        let mut rows = Vec::new();
        let mut key = String::new();
        for id in 0..4usize {
            let fs = be.fac_service(id);
            let label = if sd.label[id].present != 0 {
                msg::clean_text(&sd.label[id].text[..sd.label[id].n_text as usize])
            } else {
                String::new()
            };
            if fs.is_none()
                && label.is_empty()
                && sd.audio[id].present == 0
                && sd.app[id].present == 0
            {
                continue;
            }
            let lang = sd.lang[id];
            let language = if lang.present != 0 {
                String::from_utf8_lossy(&lang.language).into_owned()
            } else {
                fs.map(|s| {
                    String::from_utf8_lossy(rusty_air_sdr_drm::names::language_name(s.language))
                        .into_owned()
                })
                .unwrap_or_default()
            };
            let country = if lang.present != 0 {
                String::from_utf8_lossy(&lang.country).into_owned()
            } else {
                String::new()
            };
            let is_data = fs.map(|s| s.data != 0).unwrap_or(sd.app[id].present != 0);
            let kind = if is_data {
                let a = &sd.app[id];
                if a.present != 0 && a.n_app >= 2 {
                    String::from_utf8_lossy(rusty_air_sdr_drm::names::app_name(
                        a.domain,
                        (((a.app_data[0] & 7) as i32) << 8) | a.app_data[1] as i32,
                    ))
                    .into_owned()
                } else {
                    "data".into()
                }
            } else {
                fs.map(|s| {
                    String::from_utf8_lossy(rusty_air_sdr_drm::names::programme_type_name(s.descriptor))
                        .into_owned()
                })
                .unwrap_or_else(|| "audio".into())
            };
            let a = &sd.audio[id];
            let codec = if a.present != 0 {
                format!(
                    "{}{}, {}{}",
                    match a.coding {
                        0 => "AAC",
                        3 => "xHE-AAC",
                        _ => "other",
                    },
                    if a.sbr != 0 { " + SBR" } else { "" },
                    match a.mode {
                        0 => "mono",
                        1 => "parametric stereo",
                        _ => "stereo",
                    },
                    if a.text != 0 { ", text" } else { "" }
                )
            } else {
                String::new()
            };
            let sid = fs.map(|s| format!("{:06X}", s.id)).unwrap_or_default();
            key.push_str(&format!(
                "{id}|{sid}|{label}|{language}|{country}|{kind}|{codec};"
            ));
            rows.push(vec![
                id.to_string(),
                sid,
                label,
                if is_data {
                    "data".into()
                } else {
                    "audio".into()
                },
                kind,
                language,
                country,
                codec,
            ]);
        }
        if key != self.service_key && !rows.is_empty() {
            self.service_key = key;
            for r in &rows {
                if r[2].is_empty() {
                    continue;
                }
                self.decodes += 1;
                out.decodes.push(
                    Decode::new(
                        ID,
                        format!("service {}: {} ({}, {})", r[0], r[2], r[3], r[4]),
                    )
                    .field("type", "service")
                    .field("short_id", &r[0])
                    .field("service_id", &r[1])
                    .field("label", &r[2])
                    .field("kind", &r[3])
                    .field("programme", &r[4])
                    .field("language", &r[5])
                    .field("country", &r[6])
                    .field("audio", &r[7]),
                );
            }
        }
        out.tables.push(TableOut {
            key: "drm-services".into(),
            title: "DRM services".into(),
            columns: [
                "Id",
                "Service id",
                "Label",
                "Kind",
                "Programme / application",
                "Language",
                "Country",
                "Audio",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let mode = be.mode().unwrap_or(0);
        let mx = sd.mux;
        let mut rows = vec![
            vec![
                "Robustness mode".into(),
                format!(
                    "{}{}",
                    mode_params(mode).name,
                    if e { " (DRM+)" } else { "" }
                ),
            ],
            vec![
                "Bandwidth".into(),
                format!("{} kHz", occupancy_khz(mode, fac.occupancy)),
            ],
            vec![
                "Interleaving".into(),
                if fac.interleaver != 0 {
                    "short (400 ms)".into()
                } else {
                    "long (2 s)".into()
                },
            ],
            vec![
                "MSC".into(),
                String::from_utf8_lossy(rusty_air_sdr_drm::names::msc_mode_name(e, fac.msc_mode))
                    .into_owned(),
            ],
            vec![
                "Protection A / B".into(),
                format!("{} / {}", mx.prot_a, mx.prot_b),
            ],
            vec![
                "FAC ok / bad".into(),
                format!("{} / {}", be.fac_ok, be.fac_bad),
            ],
            vec![
                "SDC ok / bad".into(),
                format!("{} / {}", be.sdc_ok, be.sdc_bad),
            ],
            vec![
                "MSC frames ok / bad".into(),
                format!("{} / {}", be.msc_ok, be.msc_bad),
            ],
            vec![
                "Audio frames ok / bad".into(),
                format!("{} / {}", self.audio_ok, self.audio_bad),
            ],
            vec!["Slides".into(), self.slides.to_string()],
        ];
        for i in 0..(mx.n_streams.clamp(0, 4) as usize) {
            rows.push(vec![
                format!("Stream {i}"),
                format!("{} + {} bytes", mx.stream[i].len_a, mx.stream[i].len_b),
            ]);
        }
        if sd.time.present != 0 {
            let (y, m, d) = rusty_air_sdr_drm::data::mjd_to_date(sd.time.mjd);
            rows.push(vec![
                "Time (UTC)".into(),
                format!(
                    "{y:04}-{m:02}-{d:02} {:02}:{:02}",
                    sd.time.hour, sd.time.minute
                ),
            ]);
        }
        for (i, ds) in self.data.iter().enumerate() {
            if let Some(ds) = ds {
                rows.push(vec![
                    format!("Data service {i}"),
                    format!(
                        "packets {} (bad {}, lost {}), units {}, MOT objects {}, TPEG frames {}",
                        ds.demux.packets,
                        ds.demux.bad_packets,
                        ds.demux.lost_packets,
                        ds.demux.units_ok,
                        ds.mot.stats.objects,
                        ds.tpeg_frames
                    ),
                ]);
            }
        }
        out.tables.push(TableOut {
            key: "drm-multiplex".into(),
            title: "DRM multiplex".into(),
            columns: vec!["Parameter".into(), "Value".into()],
            rows,
        });
    }
}

impl DrmReceiver {
    fn chunk(&mut self, iq: &[Complex32Alias], out: &mut RxOutput) {
        let mut frames = std::mem::take(&mut self.frames);
        frames.clear();
        let had_fac = self.ofdm.be.fac_ok;
        let had_sdc = self.ofdm.be.sdc_ok;
        self.ofdm.feed(iq, &mut frames);
        if self.ofdm.be.fac_ok != had_fac || self.ofdm.be.sdc_ok != had_sdc {
            self.services(out);
        }
        for f in frames.drain(..) {
            self.on_logical(f, out);
        }
        self.frames = frames;
    }
}

impl Receiver for DrmReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32Alias], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let mut p = 0f64;
        let mut n = 0usize;
        for v in iq {
            let q = v.norm_sqr();
            if q.is_finite() {
                p += q as f64;
                n += 1;
            }
        }
        if n > 0 {
            self.level_db = (10.0 * (p / n as f64).max(1e-12).log10()) as f32;
        }
        // the input is worked on in pieces of a fixed size, so that the output does not depend on how it is cut
        let mut at = 0;
        while at < iq.len() {
            let take = (CHUNK - self.pending.len()).min(iq.len() - at);
            self.pending.extend_from_slice(&iq[at..at + take]);
            at += take;
            if self.pending.len() == CHUNK {
                let p = std::mem::take(&mut self.pending);
                self.chunk(&p, out);
                self.pending = p;
                self.pending.clear();
            }
        }
        for l in self.ofdm.log.drain(..) {
            log::debug!("DRM: {l}");
        }
        let st = self.ofdm.status();
        self.status_text = match st.mode {
            None => "searching".into(),
            Some(m) => {
                let be = &self.ofdm.be;
                let label = (0..4)
                    .find(|&i| be.sdc().label[i].present != 0)
                    .map(|i| {
                        msg::clean_text(
                            &be.sdc().label[i].text[..be.sdc().label[i].n_text as usize],
                        )
                    })
                    .unwrap_or_default();
                format!(
                    "mode {}{}, {}, FAC {}/{}, SDC {}/{}, audio frames {}/{}{}",
                    mode_params(m).name,
                    if m == MODE_E { " (DRM+)" } else { "" },
                    if !st.frame_sync {
                        "frame search".to_string()
                    } else if be.msc_ready() {
                        format!("{}-QAM", be.msc_qam())
                    } else {
                        "synchronised".to_string()
                    },
                    be.fac_ok,
                    be.fac_bad,
                    be.sdc_ok,
                    be.sdc_bad,
                    self.audio_ok,
                    self.audio_bad,
                    if label.is_empty() {
                        String::new()
                    } else {
                        format!(", '{label}'")
                    }
                )
            }
        };
    }

    fn status(&self) -> RxStatus {
        let st = self.ofdm.status();
        RxStatus {
            locked: st.mode.is_some() && self.ofdm.be.fac().is_some(),
            level_db: self.level_db,
            snr_db: st.mode.map(|_| st.snr_db as f32),
            text: self.status_text.clone(),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let sel = self.selected;
        *self = DrmReceiver::new();
        self.selected = sel;
    }

    fn params(&self) -> Vec<Param> {
        let v = if self.selected < 0 {
            "auto".to_string()
        } else {
            self.selected.to_string()
        };
        vec![Param::choice(
            "service",
            "Audio service",
            &v,
            &["auto", "0", "1", "2", "3"],
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "service" => {
                self.params()[0].kind.check(value)?;
                self.selected = value.parse().unwrap_or(-1);
                self.audio_key = None;
                Ok(())
            }
            _ => Err(rusty_air_sdr_core::Error::Unsupported(format!(
                "no setting \"{key}\""
            ))),
        }
    }
}

type Complex32Alias = rusty_air_sdr_core::Complex32;

mod on_logical;
