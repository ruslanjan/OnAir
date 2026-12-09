// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// LoRaWAN wide-capture monitor: every channel of a regional plan that fits the input band gets a channel filter and one LoRa
// demodulator per spreading factor (normal IQ for uplinks, conjugated samples for the gateways' inverted-IQ downlinks), plus the
// plan's FSK channel; every frame is parsed down to the MAC layer. Keyless: nothing is decrypted, no MIC is checked.
// Port of core/src/lorawan/lorawan_rx.cpp and lora_bank.cpp (the LoRa PHY is the mesh crate's).

use super::*;

impl LorawanReceiver {
    pub(super) fn on_lora(
        &mut self,
        ci: usize,
        sf: u32,
        inv: bool,
        t: f64,
        f: &RxFrame,
        out: &mut RxOutput,
    ) {
        let info = self.chans[ci].info;
        let bw = self.chans[ci].bw;
        self.infos[info].frames += 1;
        if f.hdr.crc && !f.crc_ok {
            self.infos[info].crc_bad += 1;
            self.n_crc_bad += 1;
            return;
        }
        let m = parse(&f.payload);
        if !m.ok && !f.hdr.crc {
            return; // a header-only frame that is no LoRaWAN is most likely noise
        }
        let freq = self.infos[info].freq_hz;
        let mut d = Decode::new(
            super::super::ID,
            format!(
                "{:.3} MHz SF{} {}{}: {}",
                freq / 1e6,
                sf,
                if m.ok {
                    MTYPE_NAMES[(m.mtype & 7) as usize]
                } else {
                    "not LoRaWAN"
                },
                if inv { " (gateway)" } else { "" },
                if m.ok {
                    m.summary.as_str()
                } else {
                    m.why.as_str()
                }
            ),
        )
        .field("time_s", format!("{t:.3}"))
        .field("freq_mhz", format!("{:.4}", freq / 1e6))
        .field("bw_khz", format!("{:.0}", bw / 1e3))
        .field("modulation", "LoRa")
        .field("sf", sf)
        .field("inverted_iq", inv)
        .field("crc", if f.hdr.crc { "ok" } else { "none" })
        .field("snr_db", format!("{:.1}", f.snr_db))
        .field("level_db", format!("{:.1}", f.level_db))
        .field("cfo_hz", format!("{:.0}", f.cfo_hz));
        d = Self::mac_fields(d, &m, &f.payload);
        self.after_good(t, freq, sf, f.snr_db as f32, &m, out, d);
    }

    pub(super) fn on_fsk(&mut self, f: &fsk::RxFrame, out: &mut RxOutput) {
        let Some(&info) = self.fsk_info.get(f.chan) else {
            return;
        };
        self.infos[info].frames += 1;
        let m = parse(&f.payload);
        let freq = self.infos[info].freq_hz;
        let mut d = Decode::new(
            super::super::ID,
            format!(
                "{:.3} MHz FSK {}: {}",
                freq / 1e6,
                if m.ok {
                    MTYPE_NAMES[(m.mtype & 7) as usize]
                } else {
                    "not LoRaWAN"
                },
                if m.ok {
                    m.summary.as_str()
                } else {
                    m.why.as_str()
                }
            ),
        )
        .field("time_s", format!("{:.3}", f.sec))
        .field("freq_mhz", format!("{:.4}", freq / 1e6))
        .field("modulation", "FSK 50 kbit/s")
        .field("crc", "ok")
        .field("snr_db", format!("{:.1}", f.snr_db))
        .field("level_db", format!("{:.1}", f.level_db))
        .field("cfo_hz", format!("{:.0}", f.cfo_hz))
        .field("deviation_hz", format!("{:.0}", f.dev_hz));
        d = Self::mac_fields(d, &m, &f.payload);
        self.after_good(f.sec, freq, 0, f.snr_db, &m, out, d);
    }

    pub(super) fn mac_fields(mut d: Decode, m: &Frame, payload: &[u8]) -> Decode {
        if m.ok {
            d = d.field("type", MTYPE_NAMES[(m.mtype & 7) as usize]);
            if (2..=5).contains(&m.mtype) {
                d = d
                    .field("devaddr", format!("{:08X}", m.dev_addr))
                    .field("addr_type", m.addr_type)
                    .field("nwkid", format!("0x{:X}", m.nwk_id))
                    .field("fcnt", m.fcnt)
                    .field("flags", &m.flags);
                if m.fport >= 0 {
                    d = d.field("fport", m.fport).field("frm_bytes", m.frm_len);
                }
                if !m.mac.is_empty() {
                    let s: Vec<String> = m
                        .mac
                        .iter()
                        .map(|c| {
                            if c.detail.is_empty() {
                                c.name.clone()
                            } else {
                                format!("{} ({})", c.name, c.detail)
                            }
                        })
                        .collect();
                    d = d.field("mac", s.join(", "));
                }
            }
            if m.mtype == 0 || m.mtype == 6 {
                d = d
                    .field("dev_eui", eui(m.dev_eui))
                    .field("dev_nonce", m.dev_nonce);
                if m.join_eui != 0 {
                    d = d.field("join_eui", eui(m.join_eui));
                }
            }
            if m.mtype != 7 {
                d = d.field("mic", format!("{:08X}", m.mic));
            }
        }
        d.field("hex", hex(payload))
    }

    #[allow(clippy::too_many_arguments)]
    pub(super) fn after_good(
        &mut self,
        t: f64,
        freq: f64,
        sf: u32,
        snr: f32,
        m: &Frame,
        out: &mut RxOutput,
        d: Decode,
    ) {
        self.n_good += 1;
        self.last_good = t;
        self.last_snr = Some(snr);
        out.decodes.push(d);
        if m.ok {
            self.update_device(t, freq, sf, snr, m);
        }
        self.tables_due = true;
    }

    pub(super) fn update_device(&mut self, t: f64, freq: f64, sf: u32, snr: f32, m: &Frame) {
        let has_addr = (2..=5).contains(&m.mtype);
        if !has_addr && m.dev_eui == 0 {
            return;
        }
        let id = if has_addr {
            format!("{:08X}", m.dev_addr)
        } else {
            format!("DevEUI {}", eui(m.dev_eui))
        };
        let i = match self.devices.iter().position(|d| d.id == id) {
            Some(i) => i,
            None => {
                if self.devices.len() >= DEV_MAX {
                    let old = (0..self.devices.len())
                        .min_by(|&a, &b| self.devices[a].last.total_cmp(&self.devices[b].last))
                        .unwrap_or(0);
                    self.devices.remove(old);
                }
                self.devices.push(Device {
                    id,
                    ..Device::default()
                });
                self.devices.len() - 1
            }
        };
        let dv = &mut self.devices[i];
        dv.last = t;
        dv.freq_hz = freq;
        dv.sf = sf;
        dv.snr = snr;
        dv.packets += 1;
        dv.last_type = MTYPE_NAMES[(m.mtype & 7) as usize].to_owned();
        dv.last_mac = m
            .mac
            .iter()
            .map(|c| c.name.as_str())
            .collect::<Vec<_>>()
            .join(", ");
        if m.mtype == 0 || m.mtype == 6 {
            dv.joins += 1;
        }
        if has_addr {
            if m.uplink {
                dv.uplinks += 1;
                if let Some(prev) = dv.fcnt {
                    let gap = m.fcnt.wrapping_sub(prev);
                    if gap > 1 && gap < 200 {
                        dv.missed += u64::from(gap - 1);
                    }
                }
                dv.fcnt = Some(m.fcnt);
            } else {
                dv.downlinks += 1;
            }
        }
    }
}
