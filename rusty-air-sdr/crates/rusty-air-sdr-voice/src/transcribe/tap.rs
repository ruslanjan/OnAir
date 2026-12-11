// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The engine tap of a transcriber: it copies the receiver's audio into
//! the cutter's queue when a route says so. It never waits.

use super::*;

pub(super) struct TranscribeTap {
    pub tx: Sender<Msg>,
    pub shared: Arc<Shared>,
    pub freq: f64,
    pub mode: String,
    /// The routes version that `src` was made from.
    pub ver: u64,
    pub src: Option<Arc<SourceInfo>>,
    pub clock: Option<Arc<CaptionTrack>>,
    /// The engine stopped: the next audio reads the routes again.
    pub stopped: bool,
}

/// The source of a mode and a frequency under the routes; None: not fed.
pub(super) fn resolve(routes: &[Route], mode_id: &str, freq: f64) -> Option<SourceInfo> {
    let r = routes
        .iter()
        .find(|r| r.mode_id == mode_id || r.mode_id == "*")?;
    if !r.feed || mode_id.is_empty() {
        return None;
    }
    let channel = if r.channel.is_empty() && freq > 0.0 {
        format!("{:.3}", freq / 1e6)
    } else {
        r.channel.clone()
    };
    // one key for each kind of sound and frequency (100 Hz steps)
    let kind = match r.mode.as_str() {
        "airband" => 1,
        "marine" => 2,
        "captions" => 3,
        _ => 0,
    };
    Some(SourceInfo {
        key: (kind << 44) | ((freq / 100.0).round() as i64 & 0xFFF_FFFF_FFFF),
        freq_hz: freq,
        mode: r.mode.clone(),
        channel,
        domain: r.domain.clone(),
        reject_music: r.reject_music,
    })
}

impl TranscribeTap {
    fn end(&mut self) {
        if let Some(s) = self.src.take() {
            let m = Msg::End {
                key: s.key,
                wall_ms: wall_ms(),
            };
            self.shared.send(&self.tx, m);
        }
    }

    /// Reads the routes again after a tuning or a routes change.
    fn route(&mut self) {
        let (routes, clock) = {
            let g = self.shared.st.lock().unwrap_or_else(|e| e.into_inner());
            (g.routes.clone(), g.clock.clone())
        };
        let new = resolve(&routes, &self.mode, self.freq);
        if self.src.as_deref() != new.as_ref() {
            self.end();
            self.src = new.map(Arc::new);
        }
        self.clock = clock;
    }
}

impl Tap for TranscribeTap {
    fn name(&self) -> &str {
        "transcriber"
    }
    fn wants(&self) -> TapMask {
        TapMask::AUDIO | TapMask::STATE
    }
    fn event(&mut self, ev: &TapEvent<'_>, _ctx: &mut TapCtx) {
        match ev {
            TapEvent::Tuned(t) => {
                self.freq = t.center + t.offset;
                if self.mode != t.mode.0 {
                    self.mode = t.mode.0.to_owned();
                }
                self.route();
            }
            TapEvent::Stopped | TapEvent::EndOfInput => {
                self.end();
                self.stopped = true;
            }
            TapEvent::Audio(a) if a.rate > 0 => {
                let ver = self.shared.routes_ver.load(Ordering::Relaxed);
                if ver != self.ver {
                    self.ver = ver;
                    self.route();
                }
                if !self.shared.live.load(Ordering::Relaxed) {
                    return;
                }
                if self.stopped {
                    // after a stop the same tuning starts again
                    self.stopped = false;
                    self.route();
                }
                let Some(src) = self.src.clone() else { return };
                let st = to_stereo(a);
                let mono: Vec<f32> = st.chunks_exact(2).map(|f| 0.5 * (f[0] + f[1])).collect();
                let now = wall_ms();
                if let Some(c) = &self.clock {
                    c.on_audio(mono.len(), a.rate, now);
                }
                let m = Msg::Audio {
                    src,
                    mono,
                    rate: a.rate,
                    wall_ms: now,
                };
                self.shared.send(&self.tx, m);
            }
            _ => {}
        }
    }
}
