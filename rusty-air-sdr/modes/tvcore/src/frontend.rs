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
use rusty_air_sdr_core::{Decode, Error, ModeId, Param, Result, RxOutput, RxStatus, TableOut};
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

mod tables;
