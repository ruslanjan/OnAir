// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! [`TvFrontEnd`]: what every TV receiver puts behind its demodulator. Transport packets go in through [`TsSink`];
//! out come, through [`TvFrontEnd::output`], the service list, the guide and the PID statistics as tables, a decode
//! per service found, the player's sound, pictures, subtitles, captions and teletext, and the recording and UDP / RTP
//! stream outputs. Its settings ([`TvFrontEnd::params`]) are meant to be listed by the receiver next to its own.

use crate::demux::{TsDemux, TsSnapshot};
use crate::epg::{EpgDb, ServiceKey, format_utc};
use crate::output::{TsRecorder, UdpOut, parse_stream_url};
use crate::player::{Player, SubtitleChoice};
use crate::text::Encoding;
use crate::ts::{TS_PACKET, TsSink};
use onair_core::{Decode, Error, ModeId, Param, Result, RxOutput, RxStatus, TableOut};
use std::collections::BTreeSet;

/// Stream seconds between table updates.
const TABLE_PERIOD: f64 = 1.0;

/// The TV front end.
pub struct TvFrontEnd {
    mode: ModeId,
    demux: TsDemux,
    epg: EpgDb,
    player: Player,
    rec: Option<TsRecorder>,
    rec_path: String,
    rec_service: bool,
    udp: Option<UdpOut>,
    udp_url: String,
    error: String,
    snap: TsSnapshot,
    snap_gen: u64,
    since_tables: f64,
    clock: f64,
    announced: BTreeSet<(u16, String)>,
    packets_win: u64,
    packets_rate: f64,
    last_tables: Vec<TableOut>,
    decodes: u64,
}

impl TvFrontEnd {
    /// A front end whose decodes carry `mode`.
    pub fn new(mode: ModeId) -> Self {
        TvFrontEnd {
            mode,
            demux: TsDemux::new(),
            epg: EpgDb::default(),
            player: Player::new(),
            rec: None,
            rec_path: String::new(),
            rec_service: false,
            udp: None,
            udp_url: String::new(),
            error: String::new(),
            snap: TsSnapshot::default(),
            snap_gen: u64::MAX,
            since_tables: TABLE_PERIOD,
            clock: 0.0,
            announced: BTreeSet::new(),
            packets_win: 0,
            packets_rate: 0.0,
            last_tables: Vec::new(),
            decodes: 0,
        }
    }

    /// The character table of text without a prefix (GB 2312 on DTMB, ...).
    pub fn set_text_encoding(&mut self, e: Encoding) {
        self.demux.set_text_encoding(e);
    }

    /// Forget the multiplex (after a retune); recording and streaming stay on.
    pub fn reset(&mut self) {
        self.demux.reset();
        self.epg.clear();
        let sel = self.player.selection();
        self.player = Player::new();
        self.player.select(sel);
        self.snap = TsSnapshot::default();
        self.snap_gen = u64::MAX;
        self.announced.clear();
        self.last_tables.clear();
        self.since_tables = TABLE_PERIOD;
    }

    pub fn demux(&self) -> &TsDemux {
        &self.demux
    }

    pub fn epg(&self) -> &EpgDb {
        &self.epg
    }

    pub fn player(&self) -> &Player {
        &self.player
    }

    /// The last service list (refreshed by [`TvFrontEnd::advance`]).
    pub fn snapshot(&self) -> &TsSnapshot {
        &self.snap
    }

    /// The stream time that passed (seconds): bit rates, the guide's clock, table updates.
    pub fn advance(&mut self, dt: f64) {
        if !(dt.is_finite() && dt > 0.0) {
            return;
        }
        let dt = dt.min(10.0);
        self.demux.advance(dt);
        self.clock += dt;
        self.since_tables += dt;
        let a = (dt / 1.0).min(1.0);
        self.packets_rate = self.packets_rate * (1.0 - a) + (self.packets_win as f64 / dt) * a;
        self.packets_win = 0;
        self.refresh(false);
    }

    fn refresh(&mut self, force: bool) {
        let g = self.demux.generation();
        if g == self.snap_gen && !force {
            return;
        }
        self.snap_gen = g;
        self.snap = self.demux.snapshot();
        self.player.configure(&self.snap);
        if let Some(r) = &mut self.rec {
            r.update(&self.snap);
        }
        if let Some(u) = &mut self.udp {
            u.update(&self.snap);
        }
        let now = self.snap.utc_now;
        let n = self
            .epg
            .ingest_demux(self.snap.onid, self.snap.tsid, &self.demux.epg(), now);
        if n > 0 && now > 0 {
            self.epg.prune(now);
        }
    }

    /// Hand out what was decoded since the last call.
    pub fn output(&mut self, out: &mut RxOutput) {
        self.player
            .output(&mut out.audio, &mut out.images, &mut out.text);
        // a decode per service found (and again when its name changes)
        for sv in &self.snap.services {
            if !sv.have_sdt && !sv.have_pmt {
                continue;
            }
            let key = (sv.id, sv.name.clone());
            if sv.name.is_empty() || self.announced.contains(&key) || self.announced.len() >= 4096 {
                continue;
            }
            self.announced.insert(key);
            self.decodes += 1;
            let streams: Vec<String> = sv
                .streams
                .iter()
                .map(|s| format!("{} {} (PID {})", s.kind.as_str(), s.codec, s.pid))
                .collect();
            out.decodes.push(
                Decode::new(
                    self.mode,
                    format!("Service {}: {} ({})", sv.id, sv.name, sv.type_name()),
                )
                .field("service_id", sv.id)
                .field("name", &sv.name)
                .field("provider", &sv.provider)
                .field("type", sv.type_name())
                .field("lcn", sv.lcn)
                .field("tsid", self.snap.tsid)
                .field("onid", self.snap.onid)
                .field("pmt_pid", sv.pmt_pid)
                .field("scrambled", sv.scrambled)
                .field("streams", streams.join(", ")),
            );
        }
        if self.since_tables >= TABLE_PERIOD {
            self.since_tables = 0.0;
            let tables = self.tables();
            for t in tables {
                if !self.last_tables.contains(&t) {
                    self.last_tables.retain(|o| o.key != t.key);
                    self.last_tables.push(t.clone());
                    out.tables.push(t);
                }
            }
        }
    }

    /// The service list, the guide of the service being played and the PIDs.
    pub fn tables(&self) -> Vec<TableOut> {
        let sn = &self.snap;
        let services = TableOut {
            key: "services".into(),
            title: if sn.network_name.is_empty() {
                "Services".into()
            } else {
                format!("Services - {}", sn.network_name)
            },
            columns: [
                "No.",
                "SID",
                "Name",
                "Provider",
                "Type",
                "Now",
                "Next",
                "Streams",
                "Scrambled",
            ]
            .map(String::from)
            .to_vec(),
            rows: sn
                .services
                .iter()
                .map(|s| {
                    vec![
                        if s.lcn > 0 {
                            s.lcn.to_string()
                        } else {
                            String::new()
                        },
                        s.id.to_string(),
                        s.display_name(),
                        s.provider.clone(),
                        s.type_name().into(),
                        s.now.clone(),
                        s.next.clone(),
                        s.streams
                            .iter()
                            .map(|t| t.codec.clone())
                            .collect::<Vec<_>>()
                            .join(", "),
                        if s.scrambled {
                            "yes".into()
                        } else if s.ca_flag {
                            "CA signalled".into()
                        } else {
                            String::new()
                        },
                    ]
                })
                .collect(),
        };
        let mut epg = TableOut {
            key: "epg".into(),
            title: "Programme guide".into(),
            columns: ["Start (UTC)", "Length", "Title", "Description"]
                .map(String::from)
                .to_vec(),
            rows: Vec::new(),
        };
        if let Some(sid) = self.player.service() {
            let name = sn
                .services
                .iter()
                .find(|s| s.id == sid)
                .map(|s| s.display_name())
                .unwrap_or_default();
            epg.title = format!("Programme guide - {name}");
            let k = ServiceKey {
                onid: sn.onid,
                tsid: sn.tsid,
                sid,
            };
            for e in self.epg.events(&k).iter().take(200) {
                let mut d = e.text.clone();
                if !e.extended.is_empty() {
                    if !d.is_empty() {
                        d.push(' ');
                    }
                    d.push_str(&e.extended);
                }
                epg.rows.push(vec![
                    format_utc(e.start),
                    format!("{} min", e.duration / 60),
                    e.title.clone(),
                    d,
                ]);
            }
        }
        let pids = TableOut {
            key: "pids".into(),
            title: format!(
                "PIDs - {:.2} Mbit/s, {} continuity errors",
                sn.mux_kbps / 1000.0,
                sn.cc_errors
            ),
            columns: [
                "PID",
                "Packets",
                "kbit/s",
                "CC errors",
                "Scrambled",
                "Contents",
            ]
            .map(String::from)
            .to_vec(),
            rows: sn
                .pids
                .iter()
                .take(512)
                .map(|p| {
                    vec![
                        format!("0x{:04X}", p.pid),
                        p.packets.to_string(),
                        format!("{:.0}", p.kbps),
                        p.cc_errors.to_string(),
                        if p.scrambled {
                            "yes".into()
                        } else {
                            String::new()
                        },
                        p.label.clone(),
                    ]
                })
                .collect(),
        };
        vec![services, epg, pids]
    }

    /// Receiver status: lock while packets flow and a PAT or channel table was read.
    pub fn status(&self) -> RxStatus {
        let sn = &self.snap;
        let mut text = format!("{} services", sn.services.len());
        if self.player.service().is_some() {
            text += &format!(" | {}", self.player.describe());
        }
        text += &format!(" | {:.2} Mbit/s", sn.mux_kbps / 1000.0);
        if let Some(r) = &self.rec {
            text += &format!(" | recording {:.1} MB", r.bytes() as f64 / 1e6);
        }
        if !self.error.is_empty() {
            text += &format!(" | {}", self.error);
        }
        RxStatus {
            locked: self.packets_rate > 1.0 && !sn.services.is_empty(),
            level_db: 0.0,
            snr_db: None,
            text,
            decodes: self.decodes,
        }
    }

    /// The front end's settings.
    pub fn params(&self) -> Vec<Param> {
        let sel = self.player.selection();
        let subs = match sel.subtitles {
            SubtitleChoice::Off => "off".to_owned(),
            SubtitleChoice::Auto => "auto".to_owned(),
            SubtitleChoice::Track(n) => (n + 1).to_string(),
        };
        vec![
            Param::int(
                "service",
                "Service id (0: automatic)",
                sel.service.map_or(0, |s| s as i64),
                0,
                65535,
            ),
            Param::int("audio", "Audio track", sel.audio as i64 + 1, 1, 16),
            Param::choice(
                "subtitles",
                "Subtitles",
                &subs,
                &["off", "auto", "1", "2", "3", "4", "5", "6", "7", "8"],
            ),
            Param::int(
                "teletext_page",
                "Teletext page",
                sel.teletext_page as i64,
                100,
                899,
            ),
            Param::bool("video", "Show pictures", sel.video),
            Param::text("record", "Record to .ts file", &self.rec_path),
            Param::bool(
                "record_service",
                "Record only the service played",
                self.rec_service,
            ),
            Param::text(
                "stream_out",
                "Stream out (udp:// or rtp://host:port)",
                &self.udp_url,
            ),
        ]
    }

    /// Change a setting of [`TvFrontEnd::params`].
    pub fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let mut sel = self.player.selection();
        if let Some(p) = self.params().into_iter().find(|p| p.key == key) {
            p.kind.check(value)?;
        }
        let v = value.trim();
        match key {
            "service" => {
                let n: u16 = v
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{v}\": not a service id")))?;
                sel.service = (n != 0).then_some(n);
            }
            "audio" => {
                sel.audio = v
                    .parse::<usize>()
                    .map_err(|_| Error::Format(v.into()))?
                    .saturating_sub(1)
            }
            "subtitles" => {
                sel.subtitles = match v {
                    "off" => SubtitleChoice::Off,
                    "auto" => SubtitleChoice::Auto,
                    n => SubtitleChoice::Track(
                        n.parse::<usize>()
                            .map_err(|_| Error::Format(n.into()))?
                            .saturating_sub(1),
                    ),
                }
            }
            "teletext_page" => {
                sel.teletext_page = v.parse().map_err(|_| Error::Format(v.into()))?
            }
            "video" => sel.video = v == "true",
            "record" => {
                self.set_record(v, self.rec_service)?;
                return Ok(());
            }
            "record_service" => {
                let path = self.rec_path.clone();
                self.rec_service = v == "true";
                if !path.is_empty() {
                    self.set_record(&path, self.rec_service)?;
                }
                return Ok(());
            }
            "stream_out" => {
                self.set_stream_out(v)?;
                return Ok(());
            }
            _ => return Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
        self.player.select(sel);
        self.refresh(true);
        Ok(())
    }

    /// Start (non-empty path) or stop recording.
    pub fn set_record(&mut self, path: &str, service_only: bool) -> Result<()> {
        if let Some(mut r) = self.rec.take() {
            r.close();
        }
        self.rec_path.clear();
        self.rec_service = service_only;
        if path.is_empty() {
            return Ok(());
        }
        let sid = if service_only {
            self.player.service()
        } else {
            None
        };
        let mut r = TsRecorder::open(path, 32 << 20, sid)?;
        r.update(&self.snap);
        self.rec = Some(r);
        self.rec_path = path.to_owned();
        Ok(())
    }

    /// Start (an address) or stop (empty) the UDP / RTP output.
    pub fn set_stream_out(&mut self, url: &str) -> Result<()> {
        self.udp = None;
        self.udp_url.clear();
        if url.is_empty() {
            return Ok(());
        }
        let t = parse_stream_url(url).map_err(Error::Format)?;
        let mut u = UdpOut::open(&t, None, false)?;
        u.update(&self.snap);
        self.udp = Some(u);
        self.udp_url = url.to_owned();
        Ok(())
    }

    /// A message shown in the status line (the source's state).
    pub fn set_error(&mut self, e: &str) {
        self.error = e.to_owned();
    }
}

impl TsSink for TvFrontEnd {
    fn push_packet(&mut self, p: &[u8; TS_PACKET]) {
        if p[0] != 0x47 {
            return;
        }
        self.packets_win += 1;
        self.demux.push_packet(p);
        if self.demux.generation() != self.snap_gen {
            self.refresh(false);
        }
        self.player.push(p);
        if let Some(r) = &mut self.rec {
            r.write(p);
        }
        if let Some(u) = &mut self.udp {
            u.write(p);
        }
    }

    fn mark_loss(&mut self) {
        self.demux.mark_loss();
        self.player.loss();
    }
}
