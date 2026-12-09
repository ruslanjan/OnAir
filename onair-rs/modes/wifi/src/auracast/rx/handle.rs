// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Auracast receiver, port of the announcement side of core/src/auracast/auracast_rx.cpp: every 2 MHz BLE channel inside the capture
// (16 Msps at 2440 MHz: channels 2434..2446 MHz) is mixed down, filtered and taken to 4 Msps, then searched for the advertising access
// address and for the periodic-advertising access addresses learnt from the announcements. A Broadcast Audio Announcement (AUX_ADV_IND
// with UUID 0x1852 or 0x1856) makes a table row and gives the periodic train's SyncInfo; the AUX_SYNC_IND packets of that train give
// the BASE (codec, program, language, BIS count) and the BIGInfo. Only CRC-checked extended PDUs are used. The audio streams (BIG) are
// not followed and no Broadcast Code is used: the audio column says why there is no sound.

use super::*;

impl AuracastReceiver {
    pub(super) fn handle(&mut self, ch: i32, p: &Packet, out: &mut RxOutput) {
        let Some(sa) = self.aas.get(p.aa_idx).copied() else {
            return;
        };
        let Some(e) = parse_ext(&p.pdu) else {
            return;
        };
        let mut an = Announce::default();
        parse_announce(&e.data, &mut an);
        parse_acad(&e.acad, &mut an);
        let sec = p.at as f64 / OUT;
        let bc = match sa.bc {
            Some(b) => b,
            None => {
                let Some(adv_a) = e.adv_a else { return };
                if an.broadcast_id.is_none() && !an.public {
                    return; // not an Auracast announcement
                }
                match self
                    .table
                    .iter()
                    .position(|b| b.adv_a == adv_a && b.sid == e.sid)
                {
                    Some(i) => i,
                    None => {
                        if self.table.len() >= MAX_BROADCASTS {
                            return;
                        }
                        self.table.push(Broadcast {
                            adv_a,
                            sid: e.sid,
                            address: addr_text(&adv_a),
                            first: sec,
                            big_phy: -1,
                            ..Default::default()
                        });
                        self.table.len() - 1
                    }
                }
            }
        };
        let Some(b) = self.table.get_mut(bc) else {
            return;
        };
        self.good += 1;
        self.snr_avg = if self.good == 1 {
            p.snr_db
        } else {
            0.8 * self.snr_avg + 0.2 * p.snr_db
        };
        self.last_good = sec;
        self.dirty = true;
        b.last = sec;
        let mhz = channel_mhz(ch);
        let mut d;
        if sa.bc.is_none() {
            b.announcements += 1;
            b.rssi = p.rssi;
            b.channel = ch;
            if an.broadcast_id.is_some() {
                b.broadcast_id = an.broadcast_id;
            }
            if !an.name.is_empty() {
                b.name = an.name.clone();
            }
            if an.public {
                b.public = true;
                b.encrypted = an.encrypted;
                b.standard_quality = an.standard_quality;
                b.high_quality = an.high_quality;
                if !an.meta_program.is_empty() {
                    b.program = an.meta_program.clone();
                }
                if !an.meta_language.is_empty() {
                    b.language = an.meta_language.clone();
                }
            }
            let mut new_aa = None;
            if let Some(s) = e.sync {
                b.sync = Some(s);
                if !self.aas.iter().any(|a| a.aa == s.aa) && self.aas.len() <= MAX_BROADCASTS {
                    new_aa = Some(SyncAddr {
                        aa: s.aa,
                        crc: s.crc_init,
                        bc: Some(bc),
                    });
                }
            }
            let id = b
                .broadcast_id
                .map(|i| format!("{i:06X}"))
                .unwrap_or_default();
            let title = if b.name.is_empty() {
                b.address.clone()
            } else {
                format!("\"{}\"", b.name)
            };
            let mut sum = format!("ch {ch} ({mhz:.0} MHz) announcement {title}");
            if !id.is_empty() {
                sum += &format!(" id {id}");
            }
            if b.encrypted {
                sum += ", encrypted";
            }
            d = Decode::new(super::super::ID, sum)
                .field("type", "announcement")
                .field("address", &b.address)
                .field("sid", e.sid)
                .field("broadcast_id", &id)
                .field("name", &b.name)
                .field("public", b.public)
                .field("encrypted", b.encrypted)
                .field("quality", b.quality());
            if let Some(s) = e.sync {
                d = d
                    .field("sync_interval_ms", format!("{:.2}", s.interval_ms()))
                    .field("sync_aa", format!("{:08X}", s.aa))
                    .field("sync_channels", s.used_channels());
            }
            if let Some(a) = new_aa {
                self.aas.push(a);
                let v: Vec<u32> = self.aas.iter().map(|a| a.aa).collect();
                for c in &mut self.chans {
                    c.demod.set_access(&v);
                }
            }
        } else {
            b.periodics += 1;
            let mut sum = format!(
                "ch {ch} ({mhz:.0} MHz) periodic {}",
                if b.name.is_empty() {
                    &b.address
                } else {
                    &b.name
                }
            );
            if let Some(base) = an.base {
                if let Some(s) = base.subgroups.first() {
                    if !s.program_info.is_empty() {
                        b.program = s.program_info.clone();
                    }
                    if !s.language.is_empty() {
                        b.language = s.language.clone();
                    }
                }
                b.base = Some(base);
                sum += &format!(
                    ": {}, {} BIS",
                    b.codec(),
                    b.base.as_ref().map_or(0, |x| x.num_bis())
                );
                if !b.program.is_empty() {
                    sum += &format!(", \"{}\"", b.program);
                }
            }
            d = Decode::new(super::super::ID, String::new())
                .field("type", "periodic")
                .field("address", &b.address);
            if let Some(bi) = an.big_info {
                b.big_encrypted = an.big_encrypted;
                sum += if an.big_encrypted {
                    ", BIGInfo (encrypted)"
                } else {
                    ", BIGInfo"
                };
                if let Some(x) = parse_big_info(&bi) {
                    b.big_phy = x.phy;
                    d = d
                        .field("big_bis", x.num_bis)
                        .field(
                            "big_iso_interval_ms",
                            format!("{:.2}", x.iso_interval_us() / 1000.),
                        )
                        .field(
                            "big_phy",
                            ["1M", "2M", "Coded"]
                                .get(x.phy as usize)
                                .copied()
                                .unwrap_or("?"),
                        )
                        .field("big_max_pdu", x.max_pdu);
                }
                d = d.field("big_info", crate::util::hex(&bi));
                b.big_info = Some(bi);
            }
            if let Some(base) = &b.base {
                d = d
                    .field("codec", b.codec())
                    .field("bis", base.num_bis())
                    .field("presentation_delay_us", base.presentation_delay_us);
            }
            d = d
                .field("program", &b.program)
                .field("language", &b.language);
            d.summary = sum;
        }
        d = d
            .field("channel", ch)
            .field("mhz", format!("{mhz:.0}"))
            .field("audio", b.audio_status())
            .field("rssi_db", format!("{:.1}", p.rssi))
            .field("snr_db", format!("{:.1}", p.snr_db))
            .field("cfo_hz", format!("{:.0}", p.cfo_hz));
        out.decodes.push(d);
    }
}
