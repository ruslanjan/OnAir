// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Internet TV (port of `core/src/tv/iptv_*.cpp` and the IPTV parts of `app/tv*`). There is no radio: the receiver
//! ignores its IQ input except as a clock, reads the address set with `set_param("url", ...)` (an M3U channel list,
//! an HLS playlist, MPEG-TS over HTTP(S), `udp://` / `rtp://`, a local `.ts` / `.m3u` file, or `demo:`) and plays it
//! through a [`TvFrontEnd`]. The generator is silent.
pub mod http;
pub mod parse;
pub mod stream;

#[cfg(test)]
mod tests;

use crate::frontend::TvFrontEnd;
use crate::ts::{TS_PACKET, TsSink};
use rusty_air_sdr_core::{
    Complex32, Error, Generator, ModeDef, ModeId, ModeInfo, Param, Receiver, Result, RxOutput,
    RxStatus, TableOut, TextOut,
};
use parse::{Guide, Playlist, guide_now, redact_url};
use std::sync::mpsc;
use stream::{Chunk, Stream, StreamMsg, StreamOptions, StreamState, fetch_guide};

/// The mode id (the C++ row's id).
pub const ID: ModeId = ModeId("iptv");
/// The input rate: the samples only count time.
pub const RATE: f64 = 48_000.0;
/// Most stream seconds played in one call after a pause.
const MAX_BUDGET: f64 = 1.0;
/// Chunks taken from the reader per call at most.
const MAX_CHUNKS_PER_CALL: usize = 64;
/// Most programmes kept from an XMLTV guide.
const MAX_GUIDE: usize = 200_000;
/// Stream seconds between refreshes of the channel table (now / next).
const CHANNELS_PERIOD: f64 = 60.0;

/// The Internet TV receiver.
pub struct IptvReceiver {
    fe: TvFrontEnd,
    url: String,
    user_agent: String,
    guide_url: String,
    stream: Option<Stream>,
    /// The stream is the address itself (may be a channel list), not a channel of a list.
    stream_is_url: bool,
    pending: Option<(Chunk, usize)>,
    budget: f64,
    playlist: Option<Playlist>,
    channel: usize,
    variant: Option<usize>,
    guide: Option<Guide>,
    guide_rx: Option<mpsc::Receiver<std::result::Result<Guide, String>>>,
    channels_dirty: bool,
    since_channels: f64,
    last_state: Option<(StreamState, String)>,
    notes: Vec<String>,
    opts: StreamOptions,
}

impl Default for IptvReceiver {
    fn default() -> Self {
        Self::new()
    }
}

fn now_utc() -> i64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_secs() as i64)
}

impl Receiver for IptvReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let dt = iq.len() as f64 / RATE;
        self.budget = (self.budget + dt).min(MAX_BUDGET);
        self.pump();
        if let Some(rx) = &self.guide_rx {
            match rx.try_recv() {
                Ok(Ok(g)) => {
                    self.notes
                        .push(format!("guide: {} programmes", g.programmes));
                    self.guide = Some(g);
                    self.guide_rx = None;
                    self.channels_dirty = true;
                }
                Ok(Err(e)) => {
                    self.notes.push(format!("guide: {e}"));
                    self.guide_rx = None;
                }
                Err(mpsc::TryRecvError::Empty) => {}
                Err(mpsc::TryRecvError::Disconnected) => self.guide_rx = None,
            }
        }
        if let Some(s) = &self.stream {
            let i = s.info();
            let st = (i.state, i.message.clone());
            if self.last_state.as_ref() != Some(&st) {
                let mut t = format!("{}{}", i.kind, if i.kind.is_empty() { "" } else { ": " });
                t += st.0.name();
                if !st.1.is_empty() {
                    t += &format!(" ({})", st.1);
                }
                self.notes.push(t);
                let err = match st.0 {
                    StreamState::Error | StreamState::Reconnecting => st.1.clone(),
                    _ => String::new(),
                };
                self.fe.set_error(&err);
                self.last_state = Some(st);
            }
        }
        for n in self.notes.drain(..) {
            out.text.push(TextOut {
                channel: "stream".into(),
                text: n,
            });
        }
        self.fe.advance(dt);
        self.fe.output(out);
        self.since_channels += dt;
        if self.playlist.is_some()
            && (self.channels_dirty || self.since_channels >= CHANNELS_PERIOD)
        {
            out.tables.push(self.channels_table());
            self.channels_dirty = false;
            self.since_channels = 0.0;
        }
    }

    fn status(&self) -> RxStatus {
        let mut s = self.fe.status();
        let mut head = String::new();
        if let Some(n) = self.channel_name() {
            head += &format!("{n} | ");
        }
        match &self.stream {
            None if self.url.is_empty() => {
                head += "no address: set the url (M3U list, HLS, http, udp or rtp)"
            }
            None => head += "stopped",
            Some(st) => {
                let i = st.info();
                if !i.kind.is_empty() {
                    head += &format!("{} ", i.kind);
                }
                head += i.state.name();
                if let Some(v) = i.variant.and_then(|v| i.variants.get(v)) {
                    head += &format!(" | {}x{} {:.1} Mbit/s", v.w, v.h, v.bandwidth as f64 / 1e6);
                }
            }
        }
        s.text = format!("{head} | {}", s.text);
        s
    }

    fn reset(&mut self) {
        self.fe.reset();
        self.pending = None;
        self.budget = 0.0;
    }

    fn params(&self) -> Vec<Param> {
        let var = self
            .variant
            .map_or("auto".to_owned(), |v| (v + 1).to_string());
        let mut v = vec![
            Param::text(
                "url",
                "Address (M3U list, HLS .m3u8, http(s)://, udp://, rtp://, file, demo:)",
                &self.url,
            ),
            Param::int(
                "channel",
                "Channel of the list",
                self.channel as i64 + 1,
                1,
                parse::MAX_CHANNELS as i64,
            ),
            Param::choice(
                "variant",
                "HLS quality",
                &var,
                &["auto", "1", "2", "3", "4", "5", "6", "7", "8"],
            ),
            Param::text(
                "user_agent",
                "HTTP User-Agent (empty: RustyAirSDR)",
                &self.user_agent,
            ),
            Param::text(
                "guide",
                "XMLTV guide address (empty: from the list)",
                &self.guide_url,
            ),
        ];
        v.extend(self.fe.params());
        v
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let v = value.trim();
        match key {
            "url" => {
                if v.len() > 8192 {
                    return Err(Error::Format("the address is too long".into()));
                }
                if v.starts_with("file://")
                    || v.starts_with("demo:")
                    || v.is_empty()
                    || parse::parse_url(v).is_some()
                    || !v.contains("://")
                {
                    self.url = v.to_owned();
                    self.start_url();
                    Ok(())
                } else {
                    Err(Error::Format(format!(
                        "\"{}\" is not an address",
                        redact_url(v)
                    )))
                }
            }
            "channel" => {
                let n: usize = v
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{v}\": not a channel number")))?;
                if n == 0 || n > parse::MAX_CHANNELS {
                    return Err(Error::Format(format!("channel {n} is out of range")));
                }
                if let Some(pl) = &self.playlist
                    && n > pl.channels.len()
                {
                    return Err(Error::Format(format!(
                        "the list has {} channels",
                        pl.channels.len()
                    )));
                }
                self.channel = n - 1;
                if self.playlist.is_some() {
                    self.start_channel();
                }
                Ok(())
            }
            "variant" => {
                self.variant = match v {
                    "auto" | "" => None,
                    n => Some(
                        n.parse::<usize>()
                            .ok()
                            .filter(|&n| (1..=8).contains(&n))
                            .ok_or_else(|| Error::Format(format!("\"{n}\": not a quality")))?
                            - 1,
                    ),
                };
                if let Some(s) = &self.stream {
                    s.set_variant(self.variant);
                }
                Ok(())
            }
            "user_agent" => {
                self.user_agent = v.chars().filter(|c| !c.is_control()).take(256).collect();
                Ok(())
            }
            "guide" => {
                self.guide_url = v.to_owned();
                let g = if v.is_empty() {
                    self.playlist
                        .as_ref()
                        .map(|p| p.guide_url.clone())
                        .unwrap_or_default()
                } else {
                    v.to_owned()
                };
                self.load_guide(&g);
                Ok(())
            }
            _ => self.fe.set_param(key, value),
        }
    }
}

/// The silent test signal (Internet TV has no radio signal).
pub struct SilentGen;

impl Generator for SilentGen {
    fn mode(&self) -> ModeId {
        ID
    }
    fn generate(&mut self, out: &mut [Complex32]) {
        out.fill(Complex32::new(0.0, 0.0));
    }
}

pub fn receiver() -> Box<dyn Receiver> {
    Box::new(IptvReceiver::new())
}

pub fn generator() -> Box<dyn Generator> {
    Box::new(SilentGen)
}

/// The mode definition.
pub const MODE: ModeDef = ModeDef {
    info: ModeInfo {
        id: ID,
        name: "Internet TV (IPTV)",
        group: "TV",
        blurb: "Internet TV: playlists and stream addresses (HLS, MPEG-TS, UDP, RTP), no radio needed",
        default_frequency: 100e6,
        sample_rate: RATE,
        source_rate: 1_000_000.0,
        bandwidth: RATE,
        band_center: 0.0,
        audio: true,
        keys: "iptv internet tv stream streaming m3u m3u8 playlist hls udp rtp multicast xmltv epg online channels url",
    },
    receiver,
    generator: Some(generator),
};

mod iptv_receiver;
