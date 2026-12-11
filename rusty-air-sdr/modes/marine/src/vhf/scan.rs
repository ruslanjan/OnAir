// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Marine VHF voice, channels 1 to 88 at 156 to 162 MHz: every channel of the captured span at once. A carrier
// finder looks for carriers on the 25 kHz raster of the marine channels (every channel frequency is a multiple of
// 25 kHz); each carrier gets a channelizer (mixed to 0 Hz, 48 kHz) and its own narrow-FM receiver with the quieting
// squelch (voice.rs). Each transmission is reported with its channel (number, name, use), length and level; one
// channel plays: the one picked, or with scan the first open one of the list (held until quiet for the hang time),
// or the strongest open one; the priority watch on channel 16 takes over. Port of core/src/marinevhf
// (marinevhf_rx.cpp, marinevhf_scan.cpp, marinevhf_channels.cpp).
//
// Input: 1.2 MHz complex centred on the tuned frequency (156.8 MHz by default: channels 1 to 28 and 60 to 88 of the
// ship side between 156.2 and 157.4 MHz).

use super::*;

impl MarineVhfReceiver {
    pub(super) fn on_frame(&mut self) {
        let mut w: Vec<Complex32> = self
            .frame
            .iter()
            .zip(&self.win)
            .map(|(v, &h)| *v * h)
            .collect();
        self.fft.run(&mut w);
        let p: Vec<f64> = w.iter().map(|v| f64::from(v.norm_sqr())).collect();
        let mut sorted = p.clone();
        let mid = sorted.len() / 2;
        sorted.select_nth_unstable_by(mid, f64::total_cmp);
        let floor = sorted[mid].max(1e-30);
        let now = self.now();
        let frame_sec = NFFT as f64 / RATE;
        let alpha = (frame_sec / 0.05).min(1.0);
        let offs = self.raster_offsets();
        if self.raster.len() != offs.len()
            || self.raster.first().map(|r| r.0) != offs.first().map(|o| o.0)
        {
            self.raster = offs.iter().map(|&(k, _)| (k, 0.0, -1.0, false)).collect();
        }
        for (i, &(_, off)) in offs.iter().enumerate() {
            let b0 = (off / BIN_HZ).round() as i64;
            let half = (4000.0 / BIN_HZ) as i64;
            let mut s = 0.0;
            for b in b0 - half..=b0 + half {
                s += p[b.rem_euclid(NFFT as i64) as usize];
            }
            let ratio = 10.0 * (s / ((2 * half + 1) as f64 * floor)).log10();
            let r = &mut self.raster[i];
            r.1 += alpha * (ratio - r.1);
            // r.2: time the level went above the on threshold (debounce), r.3: on
            if r.1 > ON_DB {
                if r.2 < 0.0 {
                    r.2 = now;
                }
                if !r.3 && now - r.2 >= DEBOUNCE_SEC {
                    r.3 = true;
                }
            } else {
                r.2 = -1.0;
                if r.1 < OFF_DB {
                    r.3 = false;
                }
            }
        }
        // channels: new carriers get a receiver (with the last 0.25 s replayed); receivers of carriers gone for the
        // hold time go once their call has ended
        for i in 0..offs.len() {
            let on = self.raster[i].3;
            let off = offs[i].1;
            if let Some(c) = self.chans.iter_mut().find(|c| (c.off - off).abs() < 1.0) {
                if on {
                    c.last_on = now;
                }
                continue;
            }
            if !on || self.chans.len() >= self.max_carriers {
                continue;
            }
            let abs = if self.centre > 0.0 {
                (self.centre + off) / 1e6
            } else {
                0.0
            };
            let mut c = Chan::new(off, abs, self.region);
            c.nfm.squelch = self.squelch;
            c.nfm.deemphasis = self.deemph;
            c.last_on = now;
            c.t0 = now - self.pre.len() as f64 / RATE;
            let pre: Vec<Complex32> = self.pre.iter().copied().collect();
            c.feed(&pre);
            self.chans.push(c);
        }
        let before = self.chans.len();
        let playing = self.playing.map(|i| self.chans[i].off);
        self.chans
            .retain(|c| now - c.last_on < HOLD_SEC || c.nfm.in_call());
        if self.chans.len() != before {
            self.playing = playing.and_then(|o| self.chans.iter().position(|c| c.off == o));
        }
        self.decide(now);
    }

    pub(super) fn decide(&mut self, now: f64) {
        let open = |c: &Chan| c.nfm.is_open();
        let prio = if self.prio16 {
            self.chans.iter().position(|c| c.is16 && open(c))
        } else {
            None
        };
        let pick = match self.play.as_str() {
            "auto" => {
                // the strongest open voice channel, sticky
                let cur = self
                    .playing
                    .filter(|&i| self.chans.get(i).is_some_and(|c| c.nfm.in_call()));
                let best = self
                    .chans
                    .iter()
                    .enumerate()
                    .filter(|(_, c)| open(c) && c.voice)
                    .max_by(|a, b| a.1.nfm.level_db().total_cmp(&b.1.nfm.level_db()))
                    .map(|(i, _)| i);
                match (cur, best) {
                    (Some(c), Some(b))
                        if self.chans[b].nfm.level_db() > self.chans[c].nfm.level_db() + 6.0 =>
                    {
                        Some(b)
                    }
                    (Some(c), _) => Some(c),
                    (None, b) => b,
                }
            }
            "scan" => {
                // hold the channel until it has been quiet for the hang time, then the next open one after it
                let cur = self.playing.filter(|&i| self.chans.get(i).is_some());
                if let Some(c) = cur.filter(|&i| open(&self.chans[i])) {
                    self.hold_until = now + 2.0;
                    Some(c)
                } else if cur.is_some() && now < self.hold_until {
                    cur
                } else {
                    let mut v: Vec<(f64, usize)> = self
                        .chans
                        .iter()
                        .enumerate()
                        .filter(|(_, c)| open(c) && c.voice)
                        .map(|(i, c)| (c.abs_mhz, i))
                        .collect();
                    v.sort_by(|a, b| a.0.total_cmp(&b.0));
                    let last = self
                        .scan_last
                        .as_ref()
                        .and_then(|l| self.chans.iter().find(|c| &c.label == l))
                        .map(|c| c.abs_mhz);
                    let next = v
                        .iter()
                        .find(|(f, _)| last.is_none_or(|l| *f > l))
                        .or(v.first())
                        .map(|x| x.1);
                    if let Some(i) = next {
                        self.scan_last = Some(self.chans[i].label.clone());
                        self.hold_until = now + 2.0;
                    }
                    next
                }
            }
            label => {
                let ch = find_label(self.region, label);
                ch.and_then(|ch| {
                    self.chans.iter().position(|c| {
                        (c.abs_mhz - ch.ship_mhz).abs() < 0.0075
                            || (c.abs_mhz - ch.coast_mhz).abs() < 0.0075
                    })
                })
            }
        };
        self.playing = prio.or(pick);
    }
}
