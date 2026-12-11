// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Data bursts.

use super::*;

impl DmrReceiver {
    pub(super) fn data_burst(
        &mut self,
        slot: usize,
        cc: i32,
        dt: i32,
        z: &[f32; 144],
        bits: &[u8; 264],
        soft: &[f32; 264],
    ) {
        let mut pay = [0u8; 196];
        pay[..98].copy_from_slice(&bits[..98]);
        pay[98..].copy_from_slice(&bits[166..]);
        let mut spay = [0f32; 196];
        spay[..98].copy_from_slice(&soft[..98]);
        spay[98..].copy_from_slice(&soft[166..]);
        self.slots[slot].last_burst = data_short(dt).to_string();
        self.note_data_burst(slot, dt);
        // the hard decision decoder first; the soft one reads what it cannot. A block of a kind that has no check of
        // its own is taken from the soft decoder only with few bits changed (it finds a word in noise too).
        // (the blocks of a message are under its CRC-32)
        let checked = matches!(dt, DT_VLC | DT_TLC | DT_CSBK | DT_PI | DT_DATA_HEADER)
            || (dt == DT_RATE12 && self.slots[slot].msg.is_some());
        let bptc = |pay: &[u8; 196]| -> Option<([u8; 96], i32)> {
            let mut info = [0u8; 96];
            let r = bptc196_decode(pay, &mut info);
            if r >= 0 {
                return Some((info, r));
            }
            let r = bptc196_decode_soft(&spay, &mut info);
            (r >= 0 && (checked || r <= SOFT_UNCHECKED_MAX)).then_some((info, r))
        };
        match dt {
            DT_VLC | DT_TLC => {
                let Some((info, fixed)) = bptc(&pay) else {
                    return self.bad();
                };
                let mut lc = [0u8; 9];
                if lc_burst_decode(&info, dt == DT_TLC, &mut lc) < 0 {
                    // not the parity of the standard. A block with no bit repaired is as it was sent (a network
                    // with restricted access): its LC is read when the same LC came before in this slot.
                    self.bad_check(&info, fixed);
                    lc = std::array::from_fn(|i| {
                        info[i * 8..i * 8 + 8].iter().fold(0, |a, &b| a << 1 | b)
                    });
                    if fixed != 0 || !vendor::again(&mut self.slots[slot].lc_seen, lc) {
                        return;
                    }
                } else {
                    self.good(fixed);
                }
                let Some(f) = vendor::call_lc(&parse_full_lc(&lc)) else {
                    return;
                };
                if dt == DT_VLC {
                    self.start_call(slot, &f, false);
                } else {
                    let key = (u64::from(f.src) << 24) | u64::from(f.dst);
                    let now = self.ring.n;
                    let st = &self.slots[slot];
                    if st.call.is_none() {
                        if let Some((k, t)) = st.last_term
                            && k == key
                            && now - t < 8 * 48_000
                        {
                            self.slots[slot].last_term = Some((key, now));
                            return; // hang time: the base station repeats the terminator
                        }
                        self.start_call(slot, &f, true);
                    } else if st
                        .call
                        .as_ref()
                        .is_some_and(|c| !c.ids || c.src != f.src || c.dst != f.dst)
                    {
                        self.start_call(slot, &f, true);
                    }
                    self.end_call(slot, true);
                    self.slots[slot].last_term = Some((key, now));
                }
            }
            DT_CSBK => {
                let Some((info, fixed)) = bptc(&pay) else {
                    return self.bad();
                };
                let Some(c) = csbk_parse(&info) else {
                    return self.bad_check(&info, fixed);
                };
                self.good(fixed);
                self.end_by_data(slot);
                if c.opcode == 0x3D && c.fid == 0 {
                    return; // preamble: the data follows
                }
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
                let name = vendor_csbk_name(c.fid, c.opcode)
                    .unwrap_or_else(|| cstr(csbk_name(c.opcode, c.fid)));
                let slot_name = Self::slot_name(slot);
                // a manufacturer's CSBK has its own layout: its octets are not the two addresses of the standard
                let rest = (c.fid == 0x10 && c.opcode == 0x3E).then_some(c.data[0] & 0x0F);
                let (dst, src) = (be24(&c.data[2..]), be24(&c.data[5..]));
                let addresses = c.fid == 0 && csbk::has_addresses(c.opcode);
                let grant = (c.fid == 0)
                    .then(|| csbk::grant(c.opcode, &c.data))
                    .flatten();
                let to = match grant {
                    Some(g) if g.group => format!("TG {}", id_text(dst)),
                    _ => id_text(dst),
                };
                let summary = match (addresses, grant, rest) {
                    (true, Some(g), _) => format!(
                        "{slot_name}: CSBK {name} {src} -> {to} on channel {} slot {}{}",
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
                            .field("channel_slot", g.slot);
                    }
                    // signalling, not a call: the Calls tab leaves it out
                    None => d = d.field("kind", "control"),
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
            DT_PI => {
                let Some((info, fixed)) = bptc(&pay) else {
                    return self.bad();
                };
                let mut d10 = [0u8; 10];
                if !crc_block_check(&info, MASK_PI, &mut d10) {
                    return self.bad();
                }
                self.good(fixed);
                if let Some(c) = &mut self.slots[slot].call {
                    c.pi = true;
                }
                let raw: String = d10.iter().map(|b| format!("{b:02X}")).collect();
                let d = Decode::new(
                    super::super::ID,
                    format!("{}: privacy indicator header {raw}", Self::slot_name(slot)),
                )
                .field("slot", slot + 1)
                .field("encrypted", "yes")
                .field("algorithm", d10[0] & 7)
                .field("key_id", d10[2])
                .field("raw", raw);
                self.emit(d);
            }
            DT_IDLE => {
                if let Some((_, fixed)) = bptc(&pay) {
                    self.good(fixed);
                    // an idle burst read without the soft decoder has passed its BPTC checks
                    if bptc196_decode(&pay, &mut [0u8; 96]) >= 0 {
                        self.confirm_polarity();
                    }
                }
                self.end_by_data(slot);
            }
            DT_DATA_HEADER => {
                let Some((info, fixed)) = bptc(&pay) else {
                    return self.bad();
                };
                let mut d10 = [0u8; 10];
                if !crc_block_check(&info, MASK_DATA_HEADER, &mut d10) {
                    return self.bad_check(&info, fixed);
                }
                let (ok, h) = parse_data_header(&d10);
                if !ok {
                    return self.bad();
                }
                self.good(fixed);
                self.end_by_data(slot);
                let blocks = h.blocks > 0
                    && [
                        DPF_UNCONFIRMED,
                        DPF_CONFIRMED,
                        DPF_SHORT_DEFINED,
                        DPF_SHORT_RAW,
                        DPF_RESPONSE,
                        DPF_UDT,
                    ]
                    .contains(&h.dpf);
                if blocks {
                    self.slots[slot].msg = Some(Msg {
                        hdr: h,
                        dt: 0,
                        bytes: Vec::new(),
                        got: 0,
                        crc_ok: true,
                    });
                } else if h.dpf == DPF_SHORT_RAW || h.dpf == DPF_RESPONSE {
                    let text = if h.dpf == DPF_RESPONSE {
                        format!("response, status 0x{:02X}", h.status)
                    } else {
                        format!("status {}", h.status)
                    };
                    let d = Decode::new(
                        super::super::ID,
                        format!(
                            "{}: {} {} -> {}: {text}",
                            Self::slot_name(slot),
                            cstr(dpf_name(h.dpf)),
                            h.src,
                            id_text(h.dst)
                        ),
                    )
                    .field("slot", slot + 1)
                    .field("source", h.src)
                    .field("destination", id_text(h.dst))
                    .field("format", cstr(dpf_name(h.dpf)))
                    .field("kind", "data");
                    self.emit(d);
                }
            }
            DT_RATE12 | DT_RATE34 | DT_RATE1 => {
                let mut oct = [0u8; 24];
                if dt == DT_RATE12 {
                    let Some((info, fixed)) = bptc(&pay) else {
                        return self.bad();
                    };
                    self.good_unchecked(fixed);
                    for (i, &b) in info.iter().enumerate() {
                        oct[i / 8] |= b << (7 - i % 8);
                    }
                } else if dt == DT_RATE34 {
                    let mut sym = [0f32; 98];
                    for i in 0..49 {
                        sym[i] = z[12 + i];
                        sym[49 + i] = z[12 + 83 + i];
                    }
                    let mut d18 = [0u8; 18];
                    let e = trellis34_decode(&sym, &mut d18);
                    if e < 0 {
                        return self.bad();
                    }
                    self.good_unchecked(e);
                    oct[..18].copy_from_slice(&d18);
                } else {
                    rate1_decode(&pay, &mut oct);
                    self.good_unchecked(0);
                }
                let st = &mut self.slots[slot];
                let Some(m) = &mut st.msg else { return };
                if m.dt == 0 {
                    m.dt = dt;
                }
                if m.dt != dt {
                    st.msg = None;
                    return;
                }
                let confirmed = m.hdr.dpf == DPF_CONFIRMED;
                let Some(b) = data_block_parse(dt, &oct, confirmed) else {
                    st.msg = None;
                    return;
                };
                if !b.crc_ok {
                    m.crc_ok = false;
                }
                let (from, len) = if confirmed {
                    (2, b.len - 2)
                } else {
                    (0, b.len)
                };
                m.bytes
                    .extend_from_slice(&b.bytes[from..from + len.min(24 - from)]);
                m.got += 1;
                if m.got >= m.hdr.blocks || m.bytes.len() > 4096 {
                    let m = st.msg.take();
                    if let Some(m) = m {
                        self.finish_message(slot, m);
                    }
                }
            }
            _ => {
                if bptc(&pay).is_some() {
                    self.good_unchecked(0);
                }
            }
        }
    }

    /// A burst that passed a check of its own (CRC, Reed-Solomon code).
    pub(super) fn good(&mut self, fixed: i32) {
        self.good_unchecked(fixed);
        self.confirm_polarity();
    }

    /// A burst that decoded, with no check that tells that it was read right (data blocks under the CRC of their
    /// message, blocks of reserved kinds).
    pub(super) fn good_unchecked(&mut self, fixed: i32) {
        self.bursts_ok += 1;
        self.bits_checked += 196;
        self.bits_fixed += fixed.max(0) as u64;
        if fixed > 0 {
            self.fec_fixed += 1;
        }
        self.last_good = self.ring.n;
    }

    pub(super) fn bad(&mut self) {
        self.bursts_bad += 1;
    }

    /// A block that the error correction read but whose CRC is not the one of the standard. With no bit repaired the
    /// block is as it was sent: its sender marked the CRC (networks with restricted access do this to the bursts
    /// of their radios), so it is not a reception error and it is not read. Otherwise it is a failed burst.
    pub(super) fn bad_check(&mut self, info: &[u8; 96], fixed: i32) {
        if fixed == 0 && info.iter().any(|&b| b != 0) {
            self.bursts_marked += 1;
            // its BPTC checks passed without a repair: the levels are read the right way round
            self.confirm_polarity();
        } else {
            self.bad();
        }
    }

    pub(super) fn end_by_data(&mut self, slot: usize) {
        if self.slots[slot].call.is_some() {
            self.end_call(slot, false);
        }
    }
}
