// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Makes a plugin mode from a receiver of the program (`rusty_air_sdr_core::Receiver`): the samples
//! go to the receiver, and what the receiver gives goes to the host functions. A receiver
//! that asks for a speech codec (`rusty_air_sdr_core::codec`) gets the codecs of the program.

use rusty_air_sdr_core::codec::{SpeechCodecs, SpeechDecoder};
use rusty_air_sdr_core::{Complex32, Receiver, RxOutput};
use rusty_air_sdr_plugin_sdk as sdk;
use std::marker::PhantomData;
use std::sync::{Arc, Mutex};

/// Gives the receiver of mode number `index` of the manifest.
pub trait Make {
    fn make(index: u32) -> Option<Box<dyn Receiver>>;
}

/// A plugin mode around a receiver.
pub struct Bridge<M: Make> {
    rx: Box<dyn Receiver>,
    out: RxOutput,
    samples: Vec<Complex32>,
    mono: Vec<f32>,
    make: PhantomData<M>,
}

impl<M: Make> Bridge<M> {
    /// Reports what the receiver gave, then its status.
    fn report(&mut self) {
        for d in self.out.decodes.drain(..) {
            let mut decode = sdk::decode(&d.summary);
            for (key, value) in &d.fields {
                decode = decode.field(key, value);
            }
            if let Some((lat, lon)) = d.position {
                decode = decode.at(lat, lon);
            }
            decode.send();
        }
        for t in self.out.text.drain(..) {
            sdk::text(&t.channel, &t.text);
        }
        for t in self.out.tables.drain(..) {
            sdk::table_define(&t.key, &t.title, &t.columns.join("\t"));
            // the host puts a new row at the top: send the last row first
            for row in t.rows.iter().rev() {
                sdk::table_row(&t.key, &row.join("\t"));
            }
        }
        for i in self.out.images.drain(..) {
            sdk::image(&i.key, &i.title, i.width, i.height, &i.rgba, i.partial);
        }
        if let Some(a) = self.out.audio.take() {
            if a.channels == 2 {
                self.mono.clear();
                self.mono
                    .extend(a.samples.chunks_exact(2).map(|s| (s[0] + s[1]) * 0.5));
                sdk::audio(&self.mono, a.rate);
            } else {
                sdk::audio(&a.samples, a.rate);
            }
        }
        let st = self.rx.status();
        sdk::status(&st.text, st.locked, st.snr_db);
    }
}

impl<M: Make> sdk::Mode for Bridge<M> {
    fn open(index: u32, _sample_rate: f64) -> Option<Self> {
        rusty_air_sdr_core::codec::install(Arc::new(HostCodecs::default()));
        Some(Bridge {
            rx: M::make(index)?,
            out: RxOutput::default(),
            samples: Vec::new(),
            mono: Vec::new(),
            make: PhantomData,
        })
    }

    fn process(&mut self, iq: &[sdk::Iq]) {
        self.samples.clear();
        self.samples
            .extend(iq.iter().map(|s| Complex32::new(s.re, s.im)));
        self.rx.process(&self.samples, &mut self.out);
        self.report();
    }

    fn param(&mut self, key: &str, value: &str) -> bool {
        self.rx.set_param(key, value).is_ok()
    }

    fn tuning(&mut self, center_hz: f64, offset_hz: f64) {
        self.rx.set_tuning(center_hz, offset_hz);
    }

    fn reset(&mut self) {
        self.rx.reset();
    }

    fn flush(&mut self) {
        self.out = self.rx.flush();
        self.report();
    }
}

/// The speech codecs of the program, as the receiver code asks for them.
#[derive(Default)]
struct HostCodecs {
    /// The ids that were opened with success one time.
    known: Mutex<Vec<String>>,
}

struct HostDecoder(sdk::HostCodec, Vec<i16>);

impl SpeechDecoder for HostDecoder {
    fn sample_rate(&self) -> u32 {
        self.0.sample_rate()
    }

    fn decode(&mut self, coded: &[u8]) -> Vec<i16> {
        let n = self.0.decode(coded, &mut self.1);
        self.1[..n].to_vec()
    }
}

impl SpeechCodecs for HostCodecs {
    fn decoder(&self, id: &str) -> Option<Box<dyn SpeechDecoder>> {
        let codec = sdk::HostCodec::open(id)?;
        Some(Box::new(HostDecoder(codec, vec![0; 16_000])))
    }

    fn available(&self, id: &str) -> bool {
        let mut known = self.known.lock().unwrap_or_else(|e| e.into_inner());
        if known.iter().any(|k| k == id) {
            return true;
        }
        // opened and closed at once: the question is only if the program has the codec
        let there = sdk::HostCodec::open(id).is_some();
        if there {
            known.push(id.to_owned());
        }
        there
    }
}
