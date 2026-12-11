// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! OnAir modes: DAB / DAB+ (ETSI EN 300 401, TS 102 563), transmission mode I. Port of `core/src/dab/` (receiver, FIC, MSC, audio, PAD) and its
//! test transmitter. See README.md for what is ported and what is not.

pub mod audio;
pub mod fec;
pub mod fic;
pub mod msc;
pub mod ofdm;
pub mod pad;
pub mod txgen;

#[cfg(test)]
mod tests;

use audio::AudioDecoder;
use fic::{Ensemble, FicDecoder, SubChannel};
use msc::SubDecoder;
use ofdm::Ofdm;
use rusty_air_sdr_core::{
    AudioBlock, Complex32, Decode, Error, ImageOut, ModeDef, ModeId, ModeInfo, Param, Receiver,
    Result, RxOutput, RxStatus, TableOut, TextOut,
};

pub const ID: ModeId = ModeId("dab");

/// The modes of this crate.
pub const MODES: &[ModeDef] = &[ModeDef {
    info: ModeInfo {
        id: ID,
        name: "DAB / DAB+",
        group: "Broadcast Radio",
        blurb: "DAB / DAB+ digital radio, Band III channels 5A to 13F",
        default_frequency: 227.36e6,
        sample_rate: fec::RATE,
        source_rate: fec::RATE,
        bandwidth: 1_536_000.0,
        band_center: 0.0,
        audio: true,
        keys: "dab dab+ digital radio band iii ensemble mux mot slideshow dls aac mp2",
    },
    receiver: || Box::new(DabReceiver::new()),
    generator: Some(|| Box::new(txgen::DabGenerator::new())),
}];

/// The DAB receiver: OFDM, FIC, the selected sub-channel and its audio.
pub struct DabReceiver {
    ofdm: Ofdm,
    fic: FicDecoder,
    ens: Ensemble,
    /// The "service" setting: empty = the first audio service.
    want: String,
    sel: Option<(u32, SubChannel, bool)>,
    sub: Option<SubDecoder>,
    audio: Option<AudioDecoder>,
    announced_ens: String,
    announced: std::collections::BTreeMap<u32, String>,
    table_sig: String,
    decodes: u64,
    dls: String,
}

impl Default for DabReceiver {
    fn default() -> Self {
        Self::new()
    }
}

impl DabReceiver {
    pub fn new() -> Self {
        DabReceiver {
            ofdm: Ofdm::new(),
            fic: FicDecoder::new(),
            ens: Ensemble::default(),
            want: String::new(),
            sel: None,
            sub: None,
            audio: None,
            announced_ens: String::new(),
            announced: Default::default(),
            table_sig: String::new(),
            decodes: 0,
            dls: String::new(),
        }
    }

    /// The ensemble as heard so far.
    pub fn ensemble(&self) -> &Ensemble {
        &self.ens
    }

    /// The audio statistics of the selected service.
    pub fn audio_stats(&self) -> Option<&audio::AudioStats> {
        self.audio.as_ref().map(|a| &a.stats)
    }

    /// The SId the setting asks for.
    fn wanted_sid(&self) -> Option<u32> {
        let w = self.want.trim();
        let playable = |sid: &u32| self.ens.audio_of(*sid).is_some_and(|(s, _)| s.bitrate > 0);
        if w.is_empty() || w.eq_ignore_ascii_case("auto") {
            return self.ens.services.keys().find(|s| playable(s)).copied();
        }
        let hex = w.trim_start_matches("0x").trim_start_matches("0X");
        if let Ok(v) = u32::from_str_radix(hex, 16)
            && self.ens.services.contains_key(&v)
        {
            return Some(v);
        }
        self.ens
            .services
            .values()
            .find(|s| s.label.eq_ignore_ascii_case(w))
            .map(|s| s.sid)
    }

    fn apply_selection(&mut self) {
        let want = self.wanted_sid().and_then(|sid| {
            self.ens
                .audio_of(sid)
                .map(|(s, plus)| (sid, s.clone(), plus))
        });
        if want == self.sel {
            return;
        }
        self.sel = want.clone();
        match want {
            Some((_, sub, plus)) => {
                let d = SubDecoder::new(sub, plus);
                if d.usable() {
                    self.sub = Some(d);
                    self.audio = Some(AudioDecoder::new(plus));
                } else {
                    self.sub = None;
                    self.audio = None;
                }
            }
            None => {
                self.sub = None;
                self.audio = None;
            }
        }
        self.dls.clear();
    }

    fn frame(&mut self, f: ofdm::FrameSoft, out: &mut RxOutput) {
        let (fibs, bad) = self.fic.decode(&f.fic);
        self.ens.frame(&fibs, bad);
        if self.ens.valid() {
            if self.announced_ens != self.ens.label {
                self.announced_ens = self.ens.label.clone();
                self.decodes += 1;
                out.decodes.push(
                    Decode::new(ID, format!("Ensemble {}", self.ens.label))
                        .field("EId", format!("{:04X}", self.ens.eid.unwrap_or(0)))
                        .field("services", self.ens.services.len()),
                );
            }
            let svcs: Vec<_> = self
                .ens
                .services
                .values()
                .filter(|s| !s.label.is_empty())
                .cloned()
                .collect();
            for s in svcs {
                if self.announced.get(&s.sid) != Some(&s.label) {
                    self.announced.insert(s.sid, s.label.clone());
                    let mut d = Decode::new(ID, format!("Service {}", s.label))
                        .field("SId", format!("{:04X}", s.sid));
                    if let Some((sub, plus)) = self.ens.audio_of(s.sid) {
                        d = d
                            .field("type", if plus { "DAB+" } else { "DAB" })
                            .field("sub-channel", sub.id)
                            .field("bit rate", format!("{} kbit/s", sub.bitrate))
                            .field("protection", sub.protection_text());
                    }
                    self.decodes += 1;
                    out.decodes.push(d);
                }
            }
            self.apply_selection();
        }
        // the selected sub-channel: lost frames go in as erased CIFs
        if let (Some(sub), Some(audio)) = (self.sub.as_mut(), self.audio.as_mut()) {
            if f.lost_frames > 5 {
                sub.reset();
                audio.flush();
            } else {
                for _ in 0..4 * f.lost_frames {
                    if let Some((bytes, erased)) = sub.cif(None) {
                        audio.push(&bytes, erased);
                    }
                }
            }
            for c in 0..4 {
                let cif = f.msc.get(c * fec::CIF_BITS..(c + 1) * fec::CIF_BITS);
                if let Some((bytes, erased)) = sub.cif(cif) {
                    audio.push(&bytes, erased);
                }
            }
        }
    }

    fn services_table(&self) -> TableOut {
        let rows = self
            .ens
            .services
            .values()
            .filter(|s| !s.label.is_empty() || !s.comps.is_empty())
            .map(|s| {
                let (typ, sub, br, prot) = match self.ens.audio_of(s.sid) {
                    Some((sub, plus)) => (
                        if plus { "DAB+" } else { "DAB" }.to_string(),
                        sub.id.to_string(),
                        sub.bitrate.to_string(),
                        sub.protection_text(),
                    ),
                    None => (
                        "data".to_string(),
                        String::new(),
                        String::new(),
                        String::new(),
                    ),
                };
                let playing = self.sel.as_ref().is_some_and(|x| x.0 == s.sid);
                vec![
                    format!("{:04X}", s.sid),
                    s.label.clone(),
                    typ,
                    sub,
                    br,
                    prot,
                    if playing {
                        "playing".into()
                    } else {
                        String::new()
                    },
                ]
            })
            .collect();
        TableOut {
            key: "services".into(),
            title: format!(
                "Services of {}",
                if self.ens.label.is_empty() {
                    "the ensemble"
                } else {
                    &self.ens.label
                }
            ),
            columns: ["SId", "Label", "Type", "Sub-ch", "kbit/s", "Protection", ""]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows,
        }
    }
}

impl Receiver for DabReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        // large blocks in pieces, so the sample buffer stays small
        for chunk in iq.chunks(fec::FRAME / 2) {
            self.ofdm.push(chunk);
            while let Some(f) = self.ofdm.next_frame() {
                self.frame(f, out);
            }
        }
        if let Some(a) = self.audio.as_mut() {
            if !a.out.is_empty() {
                let samples = std::mem::take(&mut a.out);
                match out.audio.as_mut() {
                    Some(b) if b.channels == 2 => b.samples.extend_from_slice(&samples),
                    _ => {
                        out.audio = Some(AudioBlock {
                            rate: audio::OUT_RATE,
                            channels: 2,
                            samples,
                        })
                    }
                }
            }
            if let Some(l) = a.pad.new_label.take() {
                self.dls = l.clone();
                self.decodes += 1;
                let svc = self
                    .sel
                    .as_ref()
                    .and_then(|s| self.ens.services.get(&s.0))
                    .map(|s| s.label.clone())
                    .unwrap_or_default();
                out.decodes
                    .push(Decode::new(ID, format!("{svc}: {l}")).field("dynamic label", &l));
                out.text.push(TextOut {
                    channel: "dls".into(),
                    text: format!("{l}\n"),
                });
            }
            if let Some(s) = a.pad.new_slide.take() {
                self.decodes += 1;
                out.decodes.push(
                    Decode::new(ID, format!("Slide {} ({}x{})", s.name, s.width, s.height))
                        .field("name", &s.name),
                );
                out.images.push(ImageOut {
                    key: "slide".into(),
                    title: if s.name.is_empty() {
                        "Slide show".into()
                    } else {
                        format!("Slide show: {}", s.name)
                    },
                    width: s.width,
                    height: s.height,
                    rgba: s.rgba,
                    partial: false,
                });
            }
        }
        let t = self.services_table();
        let sig = format!("{}|{:?}", t.title, t.rows);
        if sig != self.table_sig && !t.rows.is_empty() {
            self.table_sig = sig;
            out.tables.push(t);
        }
    }

    fn status(&self) -> RxStatus {
        let mut text = if self.ofdm.locked() {
            format!("sync, {:+.0} Hz", self.ofdm.cfo_hz())
        } else {
            "searching".to_string()
        };
        if !self.ens.label.is_empty() {
            text += &format!(", {}", self.ens.label);
        }
        if let Some((sid, _, _)) = &self.sel
            && let Some(s) = self.ens.services.get(sid)
        {
            text += &format!(", playing {}", s.label);
            if let Some(a) = &self.audio {
                text += &format!(" ({})", a.stats.codec);
            }
        }
        if !self.dls.is_empty() {
            text += &format!(": {}", self.dls);
        }
        RxStatus {
            locked: self.ofdm.locked(),
            level_db: (10.0 * (self.ofdm.power + 1e-20).log10()) as f32,
            snr_db: self.ofdm.locked().then_some(self.ofdm.snr_db),
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        let want = std::mem::take(&mut self.want);
        *self = DabReceiver::new();
        self.want = want;
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::text(
            "service",
            "Service (label or SId, empty = first)",
            &self.want,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "service" => {
                if value.len() > 64 {
                    return Err(Error::Unsupported("service name too long".into()));
                }
                self.want = value.trim().to_string();
                self.apply_selection();
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }
}
