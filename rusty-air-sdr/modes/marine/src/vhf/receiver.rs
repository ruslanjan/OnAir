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

impl Receiver for MarineVhfReceiver {
    fn mode(&self) -> ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let x: Vec<Complex32> = iq.iter().map(|v| crate::util::clean(*v)).collect();
        let p = x.iter().map(|v| f64::from(v.norm_sqr())).sum::<f64>() / x.len() as f64;
        self.level = db(p) as f32;
        let mut audio = Vec::with_capacity(x.len() / 25 + 1);
        let mut i = 0;
        while i < x.len() {
            // pieces end on the finder's frames, so the result does not depend on the block size
            let take = (NFFT - self.frame.len()).min(x.len() - i);
            self.feed_chunk(&x[i..i + take], &mut audio);
            i += take;
            if self.frame.len() == NFFT {
                self.on_frame();
                self.frame.clear();
            }
            self.take_calls(out);
        }
        out.audio = Some(AudioBlock {
            rate: 48_000,
            channels: 1,
            samples: audio,
        });
    }

    fn status(&self) -> RxStatus {
        let open: Vec<String> = self
            .chans
            .iter()
            .filter(|c| c.nfm.is_open())
            .map(|c| c.title())
            .collect();
        let playing = self
            .playing
            .and_then(|i| self.chans.get(i))
            .map(|c| c.title());
        RxStatus {
            locked: !open.is_empty(),
            level_db: self.level,
            snr_db: None,
            text: format!(
                "{} carriers, open: {}; playing: {}; {} calls; plan {}",
                self.chans.len(),
                if open.is_empty() {
                    "none".into()
                } else {
                    open.join(", ")
                },
                playing.unwrap_or_else(|| "nothing".into()),
                self.calls,
                self.region.name()
            ),
            decodes: self.calls,
        }
    }

    fn reset(&mut self) {
        let keep = (
            self.centre,
            self.region,
            self.play.clone(),
            self.prio16,
            self.squelch,
            self.deemph,
            self.max_carriers,
            std::mem::take(&mut self.stats),
            self.calls,
        );
        *self = MarineVhfReceiver::new();
        (
            self.centre,
            self.region,
            self.play,
            self.prio16,
            self.squelch,
            self.deemph,
            self.max_carriers,
            self.stats,
            self.calls,
        ) = keep;
    }

    fn params(&self) -> Vec<Param> {
        let mut play: Vec<String> = PLAY.iter().map(|s| (*s).to_owned()).collect();
        play.extend(
            channels::channels(self.region)
                .iter()
                .filter(|c| c.voice())
                .map(|c| c.label()),
        );
        let play_ref: Vec<&str> = play.iter().map(String::as_str).collect();
        vec![
            Param::choice("region", "Channel plan", self.region.code(), &REGION_CODES),
            Param::choice("play", "Play", &self.play, &play_ref),
            Param::bool("priority16", "Priority watch on 16", self.prio16),
            Param::int("squelch", "Squelch", i64::from(self.squelch), 0, 100),
            Param::bool("deemphasis", "De-emphasis (750 us)", self.deemph),
            Param::int(
                "carriers",
                "Carriers followed at once",
                self.max_carriers as i64,
                1,
                24,
            ),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let flag = |v: &str| -> Result<bool> {
            match v {
                "true" | "1" | "on" => Ok(true),
                "false" | "0" | "off" => Ok(false),
                _ => Err(Error::Format(format!("\"{v}\": not true or false"))),
            }
        };
        let int = |v: &str, lo: i64, hi: i64| -> Result<i64> {
            let n: i64 = v
                .trim()
                .parse()
                .map_err(|_| Error::Format(format!("\"{v}\": not a number")))?;
            if (lo..=hi).contains(&n) {
                Ok(n)
            } else {
                Err(Error::Format(format!("{lo} .. {hi}")))
            }
        };
        match key {
            "region" => {
                self.region = Region::parse(value)
                    .ok_or_else(|| Error::Format(format!("\"{value}\": not a plan")))?;
                self.chans.clear();
                self.playing = None;
            }
            "play" => {
                if PLAY.contains(&value) {
                    self.play = value.to_owned();
                } else {
                    let c = find_label(self.region, value)
                        .ok_or_else(|| Error::Format(format!("\"{value}\": no such channel")))?;
                    self.play = c.label();
                }
            }
            "priority16" => self.prio16 = flag(value)?,
            "squelch" => {
                self.squelch = int(value, 0, 100)? as i32;
                for c in self.chans.iter_mut() {
                    c.nfm.squelch = self.squelch;
                }
            }
            "deemphasis" => {
                self.deemph = flag(value)?;
                for c in self.chans.iter_mut() {
                    c.nfm.deemphasis = self.deemph;
                }
            }
            "carriers" => self.max_carriers = int(value, 1, 24)? as usize,
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        Ok(())
    }

    fn set_tuning(&mut self, center: Hz, offset: Hz) {
        // the channels sit where they are in the samples: the span's centre is what counts
        let _ = offset;
        if center.is_finite() && center >= 0.0 && (center - self.centre).abs() > 1.0 {
            self.centre = center;
            self.chans.clear();
            self.raster.clear();
            self.playing = None;
        }
    }
}
