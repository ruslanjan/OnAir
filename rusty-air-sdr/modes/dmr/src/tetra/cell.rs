// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What the TETRA signalling says about the cell: SYNC, SYSINFO, D-NWRK-BROADCAST and call set-up PDUs become decodes,
//! the cell and neighbour tables and the status line. The PDU layer is `rusty_air_sdr_tetra`.

use super::rx::TetraReceiver;
use crate::common::buf_text;
use rusty_air_sdr_core::{Decode, RxStatus, TableOut};
use rusty_air_sdr_tetra::abi::{MacBlock, Neighbour, Nwrk, Sync, Sysinfo};
use rusty_air_sdr_tetra::mac::{Out, parse_block, parse_tl_sdu};
use rusty_air_sdr_tetra::sysinfo::{
    dl_carrier_hz, dl_usage_text, network_time_text, security, service_text, ul_carrier_hz,
};

impl TetraReceiver {
    pub(super) fn on_sync(&mut self, s: Sync) {
        let changed = self
            .cell
            .sync
            .is_none_or(|o| o.mcc != s.mcc || o.mnc != s.mnc || o.colour_code != s.colour_code);
        self.cell.sync = Some(s);
        if changed {
            self.dirty = true;
            let d = Decode::new(
                super::ID,
                format!(
                    "TETRA cell MCC {} MNC {}, colour code {}",
                    s.mcc, s.mnc, s.colour_code
                ),
            )
            .field("mcc", s.mcc)
            .field("mnc", s.mnc)
            .field("colour_code", s.colour_code)
            .field("system_code", s.system_code)
            .field("sharing_mode", s.sharing_mode)
            .field("cell_load", s.cell_load);
            self.emit_once(format!("sync {} {} {}", s.mcc, s.mnc, s.colour_code), d);
        }
    }

    /// The network of the cell for the decodes of a call ("MCC-MNC"): a call identifier means a call only inside it.
    pub(super) fn with_network(&self, d: Decode) -> Decode {
        match self.cell.sync {
            Some(s) => d.field("network", format!("{}-{}", s.mcc, s.mnc)),
            None => d,
        }
    }

    /// One decoded signalling block of timeslot `tn` (0: not known) at `now` seconds of input.
    pub(super) fn mac_block(&mut self, t1: &[u8], tn: usize, now: f64) {
        let mut nwrk = [Nwrk::default(); 4];
        let mut nbr = [Neighbour::default(); 16];
        let mut o = Out {
            blk: Default::default(),
            nwrk: &mut nwrk,
            nbr: &mut nbr,
        };
        parse_block(t1, &mut o);
        let blk = o.blk;
        self.block_pdus.0 += blk.encrypted.max(0) as u64;
        self.block_pdus.1 += (blk.resources - blk.encrypted).max(0) as u64;
        self.apply_block(&blk, &nwrk, &nbr, now);
        if blk.frag_kind != 0 {
            let (a, b) = (blk.frag_from as usize, blk.frag_to as usize);
            let bits = t1.get(a..b).unwrap_or(&[]);
            let meta = (blk.frag_addr, blk.frag_slots, blk.frag_carrier);
            let fr = &mut self.frags[if tn <= 4 { tn } else { 0 }];
            if let Some((sdu, (addr, slots, carrier))) = fr.feed(blk.frag_kind, bits, meta) {
                let mut nwrk = [Nwrk::default(); 4];
                let mut nbr = [Neighbour::default(); 16];
                let mut o = Out {
                    blk: Default::default(),
                    nwrk: &mut nwrk,
                    nbr: &mut nbr,
                };
                parse_tl_sdu(&sdu, 0, sdu.len(), slots, carrier, addr, &mut o);
                let blk = o.blk;
                self.apply_block(&blk, &nwrk, &nbr, now);
            }
        }
    }

    pub(super) fn apply_block(
        &mut self,
        blk: &MacBlock,
        nwrk: &[Nwrk],
        nbr: &[Neighbour],
        now: f64,
    ) {
        self.cell.encrypted += blk.encrypted.max(0) as u64;
        for (a, b) in self.cell.by_pd.iter_mut().zip(blk.by_pd) {
            *a += b.max(0) as u64;
        }
        if blk.sysinfo != 0 {
            self.calls.set_main_carrier(blk.si.main_carrier);
            self.on_sysinfo(blk.si);
        }
        let nn = (blk.n_nwrk as usize).min(nwrk.len());
        for w in nwrk.iter().take(nn) {
            let first = w.nbr_first as usize;
            let list: Vec<Neighbour> = nbr
                .iter()
                .skip(first)
                .take(w.nbr_count as usize)
                .copied()
                .collect();
            self.on_nwrk(*w, list);
        }
        if blk.encrypted > 0 || blk.n_call > 0 {
            self.dirty = true;
        }
        for c in blk.call.iter().take(blk.n_call.clamp(0, 4) as usize) {
            self.calls.on_event(c, now);
            // a D-CONNECT that does not state the encryption has the state of its set-up
            let enc = self.call_enc(c);
            // the group and subscriber addresses stay inside rusty_air_sdr_tetra (see `CallInfo`): only the call and its encryption are shown
            let what = match c.kind {
                1 => "set-up",
                2 => "connect",
                3 => "release",
                4 => "transmission",
                5 => "alerting",
                _ => "proceeding",
            };
            let mut text = format!("TETRA call {}: {what}", c.call_id);
            // -1: the PDU came without a channel allocation
            if c.slots > 0 {
                text += &format!(" on timeslots {:04b}", c.slots & 15);
            }
            if enc == 1 {
                text += ", end-to-end encrypted";
            }
            let mut d = Decode::new(super::ID, text)
                .field("call_id", c.call_id)
                .field("event", what)
                .field(
                    "encrypted",
                    if enc == 1 {
                        "yes"
                    } else if enc == 0 {
                        "no"
                    } else {
                        "not stated"
                    },
                );
            if c.slots > 0 {
                d = d.field("timeslots", format!("{:04b}", c.slots & 15));
            }
            // a network uses a call identifier again: the release forgets the call, a later PDU of it is a new call
            if c.kind == 3 {
                d = d.field("released", "yes");
                for k in [1, 2, 4, 5, 6] {
                    self.seen.remove(&format!("call {} {k}", c.call_id));
                }
            } else {
                self.seen.remove(&format!("call {} 3", c.call_id));
            }
            let d = self.with_grant(d, c);
            let d = self.with_network(d);
            self.emit_once(format!("call {} {}", c.call_id, c.kind), d);
        }
    }

    fn on_sysinfo(&mut self, si: Sysinfo) {
        let changed = self.cell.si.is_none_or(|o| o != si);
        self.cell.si = Some(si);
        if !changed {
            return;
        }
        self.dirty = true;
        let dl = dl_carrier_hz(si.band, si.main_carrier, si.offset);
        let ul = ul_carrier_hz(
            si.band,
            si.main_carrier,
            si.offset,
            si.duplex,
            si.reverse != 0,
        );
        let mut b = [0u8; 256];
        let n = service_text(si.bs_service, &mut b);
        let services = buf_text(&b[..n]);
        let sec = security(&si);
        let sec_text = if sec & 1 == 0 {
            "not stated".to_string()
        } else {
            let class = if sec & 16 != 0 {
                3
            } else if sec & 8 != 0 {
                2
            } else {
                1
            };
            format!(
                "class {class}{}",
                if sec & 2 != 0 {
                    ", authentication required"
                } else {
                    ""
                }
            )
        };
        let enc = si.bs_service & 2 != 0;
        let d = Decode::new(
            super::ID,
            format!(
                "TETRA SYSINFO: LA {}, carrier {} ({:.4} MHz), {}",
                si.la,
                si.main_carrier,
                dl / 1e6,
                if enc {
                    "air interface encryption"
                } else {
                    "no encryption"
                }
            ),
        )
        .field("location_area", si.la)
        .field("carrier", si.main_carrier)
        .field("downlink_mhz", format!("{:.4}", dl / 1e6))
        .field(
            "uplink_mhz",
            if ul > 0.0 {
                format!("{:.4}", ul / 1e6)
            } else {
                "-".into()
            },
        )
        .field("band", si.band)
        .field("services", services)
        .field("security", sec_text)
        .field("encryption", if enc { "yes" } else { "no" })
        .field("hyperframe", si.hyperframe_or_cck)
        .field("ms_tx_max", si.ms_tx_pwr_max)
        .field("rx_level_min", si.rx_lev_access_min);
        self.emit_once(
            format!(
                "si {} {} {} {}",
                si.la, si.main_carrier, si.bs_service, si.opt_value
            ),
            d,
        );
    }

    fn on_nwrk(&mut self, w: Nwrk, list: Vec<Neighbour>) {
        if w.has_time != 0 {
            let mut b = [0u8; 64];
            let n = network_time_text(w.time48, &mut b);
            if n > 0 {
                let t = buf_text(&b[..n]);
                if self.cell.time_text.is_empty() {
                    let d =
                        Decode::new(super::ID, format!("TETRA network time {t}")).field("time", &t);
                    self.emit_once("time".into(), d);
                }
                if t != self.cell.time_text {
                    self.cell.time_text = t;
                    self.dirty = true;
                }
            }
        }
        for nb in &list {
            let f = if nb.has_ext != 0 {
                dl_carrier_hz(nb.band, nb.carrier, nb.offset)
            } else {
                0.0
            };
            let mut s = format!(
                "TETRA neighbour cell {}: carrier {}",
                nb.cell_id, nb.carrier
            );
            if f > 0.0 {
                s.push_str(&format!(" ({:.4} MHz)", f / 1e6));
            }
            if nb.la >= 0 {
                s.push_str(&format!(", LA {}", nb.la));
            }
            let d = Decode::new(super::ID, s)
                .field("cell_id", nb.cell_id)
                .field("carrier", nb.carrier)
                .field("location_area", nb.la)
                .field("synchronised", nb.synced != 0)
                .field("cell_load", nb.cell_load);
            self.emit_once(format!("nbr {} {} {}", nb.cell_id, nb.carrier, nb.la), d);
        }
        if !list.is_empty() && list != self.cell.nbrs {
            self.cell.nbrs = list;
            self.dirty = true;
        }
        self.cell.nwrk = Some(w);
    }

    pub(super) fn cell_table(&self) -> TableOut {
        let mut rows: Vec<Vec<String>> = Vec::new();
        let mut kv = |k: &str, v: String| rows.push(vec![k.to_string(), v]);
        if let Some(s) = &self.cell.sync {
            kv("MCC / MNC", format!("{} / {}", s.mcc, s.mnc));
            kv("Colour code", s.colour_code.to_string());
        }
        if let Some(si) = &self.cell.si {
            kv("Location area", si.la.to_string());
            kv(
                "Downlink",
                format!(
                    "{:.4} MHz",
                    dl_carrier_hz(si.band, si.main_carrier, si.offset) / 1e6
                ),
            );
            let mut b = [0u8; 256];
            let n = service_text(si.bs_service, &mut b);
            kv("Services", buf_text(&b[..n]));
        }
        if !self.cell.time_text.is_empty() {
            kv("Network time", self.cell.time_text.clone());
        }
        for tn in 0..4 {
            let u = self.cell.usage[tn];
            let t = buf_text(dl_usage_text(u))
                .trim_end_matches('\0')
                .to_string();
            kv(
                &format!("Timeslot {}", tn + 1),
                format!(
                    "{t}{}",
                    if self.cell.traffic_slots[tn] > 0 {
                        format!(" ({} traffic bursts)", self.cell.traffic_slots[tn])
                    } else {
                        String::new()
                    }
                ),
            );
        }
        kv("Voice", self.voice.status());
        if self.mirrored {
            kv(
                "Spectrum",
                "mirrored (I/Q swapped): read turned over".into(),
            );
        }
        if self.voice.frames + self.voice.crc_bad + self.voice.refused > 0 {
            kv(
                "Speech frames / bad bursts / not clear",
                format!(
                    "{} / {} / {}",
                    self.voice.frames, self.voice.crc_bad, self.voice.refused
                ),
            );
        }
        kv("Encrypted signalling PDUs", self.cell.encrypted.to_string());
        kv(
            "Blocks good / bad",
            format!("{} / {}", self.cell.blocks_ok, self.cell.blocks_bad),
        );
        TableOut {
            key: "tetra_cell".into(),
            title: "TETRA cell".into(),
            columns: vec!["Item".into(), "Value".into()],
            rows,
        }
    }

    pub(super) fn nbr_table(&self) -> TableOut {
        TableOut {
            key: "tetra_neighbours".into(),
            title: "TETRA neighbour cells".into(),
            columns: ["Cell", "Carrier", "Downlink (MHz)", "LA", "Load"]
                .iter()
                .map(|s| s.to_string())
                .collect(),
            rows: self
                .cell
                .nbrs
                .iter()
                .map(|n| {
                    vec![
                        n.cell_id.to_string(),
                        n.carrier.to_string(),
                        if n.has_ext != 0 {
                            format!("{:.4}", dl_carrier_hz(n.band, n.carrier, n.offset) / 1e6)
                        } else {
                            "-".into()
                        },
                        if n.la >= 0 {
                            n.la.to_string()
                        } else {
                            "-".into()
                        },
                        n.cell_load.to_string(),
                    ]
                })
                .collect(),
        }
    }

    pub fn status(&self) -> RxStatus {
        let text = match (&self.cell.sync, self.locked) {
            (Some(s), true) => {
                let mut t = format!("MCC {} MNC {} CC {}", s.mcc, s.mnc, s.colour_code);
                if let Some(si) = &self.cell.si {
                    t.push_str(&format!(", LA {}", si.la));
                }
                t.push_str(&format!(", offset {:+.0} Hz", self.cfo_hz));
                if self.cell.encrypted > 0 {
                    t.push_str(&format!(", {} encrypted PDUs", self.cell.encrypted));
                }
                if self.voice.timeslot() > 0 || self.voice.codec_missing() {
                    t.push_str(&format!(", {}", self.voice.status()));
                }
                t
            }
            _ => "searching".into(),
        };
        RxStatus {
            locked: self.locked,
            level_db: self.level_db,
            snr_db: if self.locked { self.snr_db } else { None },
            text,
            decodes: self.decodes,
        }
    }

    /// Signalling blocks decoded and failed, encrypted PDUs, traffic bursts of each timeslot.
    pub fn counts(&self) -> (u64, u64, u64, [u64; 4]) {
        (
            self.cell.blocks_ok,
            self.cell.blocks_bad,
            self.cell.encrypted,
            self.cell.traffic_slots,
        )
    }
}
