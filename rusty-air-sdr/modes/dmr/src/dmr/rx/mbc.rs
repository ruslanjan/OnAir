// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Control blocks out: the CSBK decode (with the channel of a grant and its frequency, when it is known), and the
//! multiple block control (MBC) of a trunked network (ETSI TS 102 361-4): a header block (data type 4, a CSBK with its
//! own CRC mask) and a continuation block (data type 5) that carries the absolute parameters of a channel, its
//! logical number and its two frequencies.
//!
//! A Tier III grant names the voice channel by its logical number only; the frequency of that number is in the
//! network's channel plan. A network tells the plan itself in three ways: a grant with absolute parameters (channel
//! 4095 in the header, the frequency in the continuation), the C_BCAST "channel frequency" announcement and the
//! announcement of its control channels. The receiver keeps what it learns, and every later grant of a known channel
//! says the frequency (`freq_hz`), which the Trunking follower and the Calls tab read.

use super::csbk;
use super::*;
use rusty_air_sdr_dmr::lc::Csbk;

/// The data types of the two kinds of MBC block.
pub(super) const DT_MBC_HEADER: i32 = 4;
pub(super) const DT_MBC_CONTINUATION: i32 = 5;
/// CRC masks (TS 102 361-1 B.3.12): the MBC header; the last block's CRC has none.
const MASK_MBC_HEADER: u16 = 0xAAAA;
const MASK_MBC_LAST: u16 = 0x0000;
/// The longest time between an MBC header and its continuation (samples): the next burst of the slot is 60 ms on.
const MBC_GAP: u64 = 48_000 / 4;
/// The most channels kept (the logical number has 12 bits).
const MAX_CHANNELS: usize = 4096;

impl DmrReceiver {
    /// An MBC header: kept until its continuation comes.
    pub(super) fn mbc_header(&mut self, slot: usize, info: &[u8; 96], fixed: i32) {
        let mut d = [0u8; 10];
        if !crc_block_check(info, MASK_MBC_HEADER, &mut d) {
            return self.bad_check(info, fixed);
        }
        self.good(fixed);
        self.end_by_data(slot);
        let mut data = [0u8; 8];
        data.copy_from_slice(&d[2..]);
        let c = Csbk {
            lb: d[0] >> 7 != 0,
            pf: (d[0] >> 6) & 1 != 0,
            opcode: i32::from(d[0] & 0x3F),
            fid: i32::from(d[1]),
            data,
        };
        self.slots[slot].mbc = Some((c, self.ring.n));
    }

    /// The continuation of an MBC: the absolute parameters of a channel, read with the header before it.
    pub(super) fn mbc_continuation(&mut self, slot: usize, cc: i32, info: &[u8; 96], fixed: i32) {
        let mut d = [0u8; 10];
        if !crc_block_check(info, MASK_MBC_LAST, &mut d) {
            self.slots[slot].mbc = None;
            return self.bad_check(info, fixed);
        }
        self.good(fixed);
        let now = self.ring.n;
        let Some((h, _)) = self.slots[slot]
            .mbc
            .take()
            .filter(|(_, t)| now - t <= MBC_GAP)
        else {
            return;
        };
        let Some(abs) = csbk::absolute(&d) else {
            return;
        };
        if h.fid != 0 {
            return;
        }
        match (
            csbk::grant(h.opcode, &h.data),
            csbk::announcement(h.opcode, &h.data),
        ) {
            (Some(_), _) => {
                self.learn_channel(slot, cc, abs.lcn, abs.rx_hz, "a grant");
                self.csbk_out(slot, cc, &h, Some(abs));
            }
            // the frequency of a channel of the plan, and the control channels of the network
            (None, Some(csbk::ANN_CHAN_FREQ | csbk::ANN_TSCC)) => {
                self.learn_channel(slot, cc, abs.lcn, abs.rx_hz, "an announcement");
            }
            _ => {}
        }
    }

    /// Keep the frequency of a channel of the network; a decode tells it the first time and when it changes.
    fn learn_channel(&mut self, slot: usize, cc: i32, lcn: u16, hz: f64, how: &str) {
        if lcn == 0 || lcn == csbk::LPCN_ABSOLUTE || !(1e6..=3e9).contains(&hz) {
            return;
        }
        if self
            .channel_hz
            .get(&lcn)
            .is_some_and(|f| (f - hz).abs() < 1.0)
            || self.channel_hz.len() >= MAX_CHANNELS
        {
            return;
        }
        self.channel_hz.insert(lcn, hz);
        let d = Decode::new(
            super::super::ID,
            format!(
                "{}: channel {lcn} is {:.5} MHz (from {how} of the network)",
                Self::slot_name(slot),
                hz / 1e6
            ),
        )
        .field("slot", slot + 1)
        .field("cc", cc)
        .field("type", "channel_freq")
        .field("kind", "control")
        .field("channel", lcn)
        .field("freq_hz", format!("{hz:.0}"));
        self.emit(d);
    }

    /// The decode of a CSBK (or of an MBC header with its absolute parameters). The same CSBK again within 3 s is
    /// not told again.
    pub(super) fn csbk_out(&mut self, slot: usize, cc: i32, c: &Csbk, abs: Option<csbk::Absolute>) {
        let mut key = [0u8; 10];
        key[0] = c.opcode as u8;
        key[1] = c.fid as u8;
        key[2..].copy_from_slice(&c.data);
        let now = self.ring.n;
        if let Some((k, t)) = self.slots[slot].last_csbk
            && k == key
            && now - t < 3 * 48_000
        {
            return;
        }
        self.slots[slot].last_csbk = Some((key, now));
        let name =
            vendor_csbk_name(c.fid, c.opcode).unwrap_or_else(|| cstr(csbk_name(c.opcode, c.fid)));
        let slot_name = Self::slot_name(slot);
        // a manufacturer's CSBK has its own layout: its octets are not the two addresses of the standard
        let rest = (c.fid == 0x10 && c.opcode == 0x3E).then_some(c.data[0] & 0x0F);
        let (dst, src) = (be24(&c.data[2..]), be24(&c.data[5..]));
        let addresses = c.fid == 0 && csbk::has_addresses(c.opcode);
        let grant = (c.fid == 0)
            .then(|| csbk::grant(c.opcode, &c.data))
            .flatten()
            .map(|mut g| {
                if let Some(a) = abs {
                    g.lpcn = a.lcn;
                }
                g
            });
        // the frequency of the granted channel: in the grant itself, or learnt from the network before
        let freq = grant.and_then(|g| {
            abs.map(|a| a.rx_hz)
                .or_else(|| self.channel_hz.get(&g.lpcn).copied())
        });
        let to = match grant {
            Some(g) if g.group => format!("TG {}", id_text(dst)),
            _ => id_text(dst),
        };
        let mhz = freq.map_or(String::new(), |f| format!(" ({:.5} MHz)", f / 1e6));
        let summary = match (addresses, grant, rest) {
            (true, Some(g), _) => format!(
                "{slot_name}: CSBK {name} {src} -> {to} on channel {} slot {}{mhz}{}",
                g.lpcn,
                g.slot,
                if g.emergency { ", EMERGENCY" } else { "" }
            ),
            (true, None, _) => format!("{slot_name}: CSBK {name} {src} -> {to}"),
            (false, _, Some(r)) => format!("{slot_name}: CSBK {name}, rest channel {r}"),
            _ => format!("{slot_name}: CSBK {name}"),
        };
        let mut d = Decode::new(super::super::ID, summary)
            .field("slot", slot + 1)
            .field("cc", cc)
            .field("opcode", format!("0x{:02X}", c.opcode))
            .field("fid", c.fid);
        if addresses {
            d = d.field("source", src).field("destination", id_text(dst));
        }
        match grant {
            // a voice grant is the set-up of a call on the channel it names (trunk follower, Calls tab)
            Some(g) if g.voice => {
                d = d
                    .field("type", "grant")
                    .field("kind", if g.group { "group" } else { "unit to unit" })
                    .field("group", g.group)
                    .field("channel", g.lpcn)
                    .field("channel_slot", g.slot)
                    .field("late_entry", g.late_entry)
                    .field("emergency", if g.emergency { "yes" } else { "no" });
            }
            Some(g) => {
                d = d
                    .field("kind", "data")
                    .field("channel", g.lpcn)
                    .field("channel_slot", g.slot)
            }
            // signalling, not a call: the Calls tab leaves it out
            None => d = d.field("kind", "control"),
        }
        if let Some(f) = freq {
            d = d.field("freq_hz", format!("{f:.0}"));
        }
        if let Some(r) = rest {
            d = d.field("rest_channel", r);
        }
        let d = d.field(
            "data",
            c.data
                .iter()
                .map(|b| format!("{b:02X}"))
                .collect::<String>(),
        );
        self.emit(d);
    }
}
