// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What to send as a payload (the request of `makeReq` in `app/panels/tx_ui.cpp`), and the sink of the target.
//! Both run on a worker thread: a mode generator or a radio can take a moment.

use super::state::{AudioIn, Saved, What};
use onair_core::{ModeId, Sink};
use onair_tx::dtmf::DtmfQueue;
use onair_tx::mic::LiveAudio;
use onair_tx::msg;
use onair_tx::payload::Carrier;
use onair_tx::radio;
use onair_tx::safety::Target;
use onair_tx::sink::{self, AudioOut, DummyLoad, IqFileSink, NetMode, NetSink, SoundCardSink};
use onair_tx::voice::{AudioSource, VoicePayload};
use onair_tx::{ModePayload, Payload};
use std::sync::Arc;

/// Everything a payload is made from (a copy, for the worker thread).
#[derive(Clone)]
pub(super) struct Spec {
    pub s: Saved,
    pub mode: ModeId,
    pub wav: Option<Arc<Vec<f32>>>,
    /// The microphone queue (None: a preview, which uses a tone instead).
    pub live: Option<Arc<LiveAudio>>,
    pub dtmf: Arc<DtmfQueue>,
    /// Slotted modes wait for their UTC slot (not in a preview).
    pub align_utc: bool,
}

/// A payload, the band it fills (low, high, Hz from the signal's frequency) and its label for the log.
pub(super) struct Made {
    pub payload: Box<dyn Payload>,
    pub band: (f64, f64),
    pub label: String,
    pub what: String,
}

pub(super) fn make(sp: &Spec) -> Result<Made, String> {
    let s = &sp.s;
    match s.what {
        What::Mode => {
            let def = onair_modes::registry::get(sp.mode)
                .ok_or_else(|| format!("the mode \"{}\" is not known", sp.mode))?;
            let band = def.info.band();
            let id = def.info.id.0;
            if s.message
                && let Some(f) = msg::form(id)
            {
                let v = s.msg.get(id).cloned().unwrap_or_else(|| f.defaults());
                let payload = msg::build(f, &v, def.info.sample_rate, sp.align_utc)?;
                return Ok(Made {
                    payload,
                    band,
                    label: id.to_owned(),
                    what: msg::summary(f, &v),
                });
            }
            let p = ModePayload::new(def)
                .ok_or_else(|| format!("{} has no transmit generator", def.info.name))?;
            Ok(Made {
                payload: Box::new(p),
                band,
                label: id.to_owned(),
                what: "test signal".into(),
            })
        }
        What::Voice => {
            let (source, what) = match s.audio {
                AudioIn::Microphone => match &sp.live {
                    Some(l) => (AudioSource::Live(l.clone()), "microphone".to_string()),
                    None => (
                        AudioSource::Tone {
                            hz: 1000.0,
                            level: 0.8,
                        },
                        "microphone (a tone in the preview)".into(),
                    ),
                },
                AudioIn::Wav => {
                    let a = sp.wav.clone().ok_or("load a WAV file first")?;
                    (
                        AudioSource::Samples {
                            audio: a,
                            looped: s.looped,
                        },
                        "WAV file".into(),
                    )
                }
                AudioIn::Tone => (
                    AudioSource::Tone {
                        hz: s.tone_hz,
                        level: 0.8,
                    },
                    format!("{:.0} Hz tone", s.tone_hz),
                ),
                AudioIn::Silence => (AudioSource::Silence, "silence".into()),
            };
            let p = VoicePayload::new(s.modulation, source, Some(sp.dtmf.clone()));
            Ok(Made {
                payload: Box::new(p),
                band: s.modulation.band(),
                label: format!("{} voice", s.modulation.name()),
                what,
            })
        }
        What::Dtmf => {
            if sp.dtmf.pending() == 0 && sp.dtmf.push(&s.keys) == 0 {
                return Err("type DTMF keys (0-9 * # A-D) first".into());
            }
            let p = VoicePayload::dtmf_only(s.modulation, sp.dtmf.clone());
            Ok(Made {
                payload: Box::new(p),
                band: s.modulation.band(),
                label: "DTMF".into(),
                what: s.keys.clone(),
            })
        }
        What::Carrier => Ok(Made {
            payload: Box::new(Carrier {
                rate: 48_000.0,
                level: 1.0,
            }),
            band: (-50.0, 50.0),
            label: "carrier".into(),
            what: String::new(),
        }),
    }
}

/// Opens the sound card of the target (the app's audio output behind [`AudioOut`]).
pub(super) struct CardOut(onair_audio::AudioOutput);

impl AudioOut for CardOut {
    fn rate(&self) -> f64 {
        f64::from(self.0.rate())
    }
    fn push(&mut self, frames: &[[f32; 2]]) -> usize {
        self.0.push(frames)
    }
    fn name(&self) -> String {
        self.0.name().to_owned()
    }
}

/// Opens the sink of the target. A radio is opened only when its driver can transmit.
pub(super) fn open_sink(s: &Saved, center: f64, label: &str) -> Result<Box<dyn Sink>, String> {
    Ok(match s.target {
        Target::DummyLoad => Box::new(DummyLoad::new(s.rate, true)),
        Target::IqFile => {
            let base = sink::file_base_name(label, center, s.rate);
            let folder = s.folder.clone().unwrap_or_default();
            let path = sink::file_path(&folder, &base, s.format);
            Box::new(
                IqFileSink::create(&path, s.format, s.rate, center, label, false)
                    .map_err(|e| e.to_string())?,
            )
        }
        Target::Network => {
            let mode = if s.net_tcp {
                NetMode::Tcp
            } else {
                NetMode::Udp
            };
            Box::new(NetSink::open(mode, &s.net_addr, s.rate, center).map_err(|e| e.to_string())?)
        }
        Target::SoundCard => {
            let ctl = onair_audio::OutputCtl::new();
            let out = onair_audio::AudioOutput::open(&s.sound_device, ctl, 0.5)?;
            let mut k = SoundCardSink::new(Box::new(CardOut(out)), s.sound_mode, s.sound_level);
            let _ = k.set_center_frequency(center);
            Box::new(k)
        }
        Target::Radio => {
            if !radio::can_transmit(&s.radio_driver) {
                return Err(format!(
                    "the radio driver \"{}\" cannot transmit: choose a radio with a transmitter",
                    s.radio_driver
                ));
            }
            let mut k = onair_sdr::open_sink(&s.radio_driver, &s.radio_args, s.rate)
                .map_err(|e| e.to_string())?;
            k.set_center_frequency(center).map_err(|e| e.to_string())?;
            k
        }
    })
}
