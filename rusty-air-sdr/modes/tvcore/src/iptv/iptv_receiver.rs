// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl IptvReceiver {
    pub fn new() -> Self {
        IptvReceiver {
            fe: TvFrontEnd::new(ID),
            url: String::new(),
            user_agent: String::new(),
            guide_url: String::new(),
            stream: None,
            stream_is_url: false,
            pending: None,
            budget: 0.0,
            playlist: None,
            channel: 0,
            variant: None,
            guide: None,
            guide_rx: None,
            channels_dirty: false,
            since_channels: 0.0,
            last_state: None,
            notes: Vec::new(),
            opts: StreamOptions::default(),
        }
    }

    /// Reader settings for the next stream (retries, timeouts, multicast interface).
    pub fn set_stream_options(&mut self, o: StreamOptions) {
        self.opts = o;
    }

    pub fn front_end(&self) -> &TvFrontEnd {
        &self.fe
    }

    /// The channel list read, if the address was one.
    pub fn playlist(&self) -> Option<&Playlist> {
        self.playlist.as_ref()
    }

    pub fn guide(&self) -> Option<&Guide> {
        self.guide.as_ref()
    }

    /// The reader's state.
    pub fn stream_info(&self) -> Option<stream::StreamInfo> {
        self.stream.as_ref().map(Stream::info)
    }

    pub(super) fn stop_stream(&mut self) {
        self.stream = None;
        self.pending = None;
        self.budget = 0.0;
        self.last_state = None;
    }

    pub(super) fn open(&mut self, url: &str, o: StreamOptions, is_url: bool) {
        self.stop_stream();
        self.fe.reset();
        self.fe.set_error("");
        let s = Stream::start(url, o);
        s.set_variant(self.variant);
        self.stream = Some(s);
        self.stream_is_url = is_url;
    }

    pub(super) fn start_url(&mut self) {
        self.playlist = None;
        self.channels_dirty = true;
        if self.url.is_empty() {
            self.stop_stream();
            return;
        }
        let mut o = self.opts.clone();
        o.http.user_agent = self.user_agent.clone();
        let u = self.url.clone();
        self.open(&u, o, true);
    }

    pub(super) fn start_channel(&mut self) {
        let Some(pl) = &self.playlist else { return };
        if pl.channels.is_empty() {
            self.stop_stream();
            self.fe.set_error("the channel list is empty");
            return;
        }
        self.channel = self.channel.min(pl.channels.len() - 1);
        let c = pl.channels[self.channel].clone();
        if c.drm {
            self.stop_stream();
            let m = format!(
                "{} is protected by DRM; RustyAirSDR does not open DRM protected streams",
                c.name
            );
            self.fe.set_error(&m);
            self.notes.push(m);
            return;
        }
        let mut o = self.opts.clone();
        o.http.user_agent = if c.user_agent.is_empty() {
            self.user_agent.clone()
        } else {
            c.user_agent.clone()
        };
        o.http.referer = c.referer.clone();
        o.http.headers = c.headers.clone();
        self.notes
            .push(format!("channel {}: {}", self.channel + 1, c.name));
        self.open(&c.url, o, false);
        self.channels_dirty = true;
    }

    pub(super) fn load_guide(&mut self, url: &str) {
        self.guide = None;
        self.guide_rx = None;
        if url.is_empty() {
            return;
        }
        let mut h = self.opts.http.clone();
        h.user_agent = self.user_agent.clone();
        self.guide_rx = Some(fetch_guide(url, h, MAX_GUIDE));
    }

    pub(super) fn on_playlist(&mut self, pl: Playlist) {
        if !self.stream_is_url {
            self.stop_stream();
            self.fe
                .set_error("the channel points to another channel list");
            return;
        }
        self.notes
            .push(format!("channel list: {} channels", pl.channels.len()));
        if self.guide_url.is_empty() && !pl.guide_url.is_empty() {
            let g = pl.guide_url.clone();
            self.load_guide(&g);
        }
        self.playlist = Some(pl);
        self.channels_dirty = true;
        self.start_channel();
    }

    /// Feed packets from the reader at the pace of their stream time.
    pub(super) fn pump(&mut self) {
        for _ in 0..MAX_CHUNKS_PER_CALL {
            if self.pending.is_none() {
                let Some(s) = &self.stream else { return };
                match s.try_recv() {
                    Some(StreamMsg::Data(c)) => {
                        if c.discontinuity {
                            self.fe.mark_loss();
                        }
                        self.pending = Some((c, 0));
                    }
                    Some(StreamMsg::Playlist(p)) => {
                        self.on_playlist(p);
                        continue;
                    }
                    None => return,
                }
            }
            let Some((c, off)) = &mut self.pending else {
                return;
            };
            let n = c.data.len() / TS_PACKET;
            let mut k = n - (*off).min(n);
            if c.dur > 0.0 && n > 0 {
                let cost = c.dur / n as f64;
                k = k.min((self.budget / cost).floor().max(0.0) as usize);
                self.budget -= k as f64 * cost;
            }
            for i in *off..*off + k {
                if let Ok(p) =
                    <&[u8; TS_PACKET]>::try_from(&c.data[i * TS_PACKET..(i + 1) * TS_PACKET])
                {
                    self.fe.push_packet(p);
                }
            }
            *off += k;
            if *off >= n {
                self.pending = None;
            } else {
                return;
            }
        }
    }

    pub(super) fn channels_table(&self) -> TableOut {
        let mut t = TableOut {
            key: "channels".into(),
            title: "Channels".into(),
            columns: ["#", "Channel", "Group", "Now", "Next", "Address"]
                .iter()
                .map(|s| (*s).to_owned())
                .collect(),
            rows: Vec::new(),
        };
        let Some(pl) = &self.playlist else { return t };
        let now = now_utc();
        for (i, c) in pl.channels.iter().enumerate().take(5000) {
            let (a, b) = self
                .guide
                .as_ref()
                .map_or((None, None), |g| guide_now(g, c, now));
            let mark = if i == self.channel { "▶ " } else { "" };
            let mut name = format!("{mark}{}", c.name);
            if c.drm {
                name += " (DRM)";
            }
            t.rows.push(vec![
                (i + 1).to_string(),
                name,
                c.group.clone(),
                a.map_or(String::new(), |p| p.title.clone()),
                b.map_or(String::new(), |p| p.title.clone()),
                redact_url(&c.url),
            ]);
        }
        t
    }

    pub(super) fn channel_name(&self) -> Option<&str> {
        self.playlist
            .as_ref()
            .and_then(|p| p.channels.get(self.channel))
            .map(|c| c.name.as_str())
    }
}
