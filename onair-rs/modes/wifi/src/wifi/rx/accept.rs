// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Wi-Fi network monitor (port of wifi_rx.cpp): the 802.11b DSSS chain (2.4 GHz, or an unknown band) and the OFDM receiver run side by
// side on the same 20 Msps channel; beacons, probe responses and FILS discovery frames update the network table, every other frame is
// only counted (data frames never decoded). A frame heard on a secondary 20 MHz of a wider 5 / 6 GHz BSS (the non-HT duplicate) is
// counted, not listed again. `WifiCore` is shared with the ESP-NOW mode.

use super::*;

impl WifiReceiver {
    pub(super) fn accept(&mut self, fr: &RxFrame, out: &mut RxOutput) {
        if !fr.fcs_ok {
            self.counts.bad_fcs += 1;
            return;
        }
        let sec = self.core.sec();
        let (bnd, tuned) = (self.core.band, self.core.channel);
        let Some(f) = parse_frame(&fr.mpdu, bnd) else {
            return;
        };
        if (0..3).contains(&f.typ) {
            self.counts.per_type[f.typ as usize] += 1;
        }
        let bss = if fr.mpdu.len() >= 22 {
            mac_text(&f.bssid)
        } else {
            String::new()
        };
        if let Some(a) = self.clients.observe(&fr.mpdu, &bss, sec) {
            out.decodes.push(
                Decode::new(
                    super::super::ID,
                    format!(
                        "Deauthentication flood: {} frames from {} within 10 s",
                        a.frames, a.bssid
                    ),
                )
                .field("type", "deauth flood")
                .field("bssid", &a.bssid)
                .field("frames", a.frames),
            );
            self.dirty = true;
        }
        if !f.beacon && !f.probe_resp && !f.fils {
            return;
        }
        if bnd >= BAND5
            && tuned != 0
            && f.channel != 0
            && f.channel != tuned
            && valid_channel(bnd, f.channel)
            && !f.fils
        {
            self.counts.dup_frames += 1;
            return;
        }
        if f.fils {
            self.counts.fils += 1;
        } else if f.beacon {
            self.counts.beacons += 1;
        } else {
            self.counts.probe_resps += 1;
        }
        let i = self.ap(&f.bssid, sec);
        let a = &mut self.aps[i];
        if f.fils {
            a.fils = true;
            a.fils_frames += 1;
            if !f.ssid.is_empty() && a.ssid.is_empty() {
                a.ssid = f.ssid.clone();
            }
        } else if f.beacon {
            a.hidden = f.hidden;
            if !f.hidden {
                a.ssid = f.ssid.clone();
            }
            a.beacons += 1;
        } else {
            if !f.hidden {
                a.ssid = f.ssid.clone();
            }
            a.probe_resps += 1;
            if f.unsolicited {
                a.unsolicited = true;
            }
        }
        if f.channel != 0 {
            a.channel = f.channel;
        } else if tuned != 0 && a.channel == 0 && bnd != BAND24 {
            a.channel = tuned;
        }
        if tuned != 0 {
            a.heard_on = tuned;
        }
        if bnd >= 0 {
            a.band = bnd;
        }
        a.ofdm = fr.ofdm;
        if !f.fils {
            a.security = f.security;
            a.enterprise = f.enterprise;
            a.ciphers = f.ciphers.clone();
            let r = rates_text(&f.rates);
            if !r.is_empty() {
                a.rates = r;
            }
            a.interval = f.interval;
            let e = &f.el;
            a.width = e.width_mhz;
            a.standard = e.standard.clone();
            a.caps = caps_text(e);
            a.akms = e.akms.clone();
            a.pmf = e.pmf;
            a.bss_color = e.bss_color;
            a.twt = e.he_twt_req || e.he_twt_resp;
            a.eht = e.eht;
            if !e.country.is_empty() {
                a.country = e.country.clone();
            }
            if e.power_constraint >= 0 {
                a.power_constraint = e.power_constraint;
            }
            if e.mobility {
                a.mdid = e.mdid;
            }
            if e.he6 {
                a.he6_reg = e.he6_reg;
            }
            if !e.rnr.is_empty() {
                let mut t = String::new();
                for nb in &e.rnr {
                    if !t.is_empty() {
                        t += "; ";
                    }
                    t += &format!(
                        "{} ch {}",
                        band_name(if nb.band >= 0 { nb.band } else { 2 }),
                        nb.channel
                    );
                    if let Some(b) = &nb.bssid {
                        t += &format!(" {}", mac_text(b));
                    }
                    if nb.co_located {
                        t += " (co-located)";
                    }
                    if nb.unsolicited_probe {
                        t += " (unsolicited probe responses)";
                    }
                    if let Some(s) = nb.short_ssid {
                        t += &format!(" short SSID {}", fmt_short_ssid(s));
                    }
                }
                a.neighbors = t;
            }
        }
        a.rssi = fr.rssi_db;
        a.rssi_hist.push(fr.rssi_db);
        if a.rssi_hist.len() > RSSI_HIST {
            a.rssi_hist.remove(0);
        }
        a.last = sec;
        let a = &self.aps[i];
        let mut d = Decode::new(
            super::super::ID,
            format!(
                "{} {}{}",
                a.bssid,
                f.summary,
                if a.vendor.is_empty() {
                    String::new()
                } else {
                    format!(" ({})", a.vendor)
                }
            ),
        )
        .field(
            "type",
            if f.fils {
                "FILS discovery"
            } else if f.beacon {
                "beacon"
            } else {
                "probe response"
            },
        )
        .field("bssid", &a.bssid)
        .field(
            "ssid",
            if f.hidden {
                "(hidden)"
            } else {
                f.ssid.as_str()
            },
        )
        .field("channel", a.channel)
        .field("band", if bnd >= 0 { band_name(bnd) } else { "" })
        .field(
            "phy",
            if fr.ofdm {
                format!("OFDM {} Mbit/s", fr.rate_kbps / 1000)
            } else {
                format!("DSSS {} Mbit/s", fr.rate_kbps / 1000)
            },
        )
        .field("rssi_dbfs", format!("{:.1}", fr.rssi_db))
        .field("snr_db", format!("{:.1}", fr.snr_db))
        .field("cfo_hz", format!("{:.0}", fr.cfo_hz));
        if !a.vendor.is_empty() {
            d = d.field("vendor", &a.vendor);
        }
        if !f.fils {
            d = d
                .field("security", security_name(f.security, f.enterprise))
                .field("interval_tu", f.interval)
                .field("width_mhz", a.width);
            for (k, v) in [
                ("ciphers", &a.ciphers),
                ("akm", &a.akms),
                ("standard", &a.standard),
                ("capabilities", &a.caps),
                ("rates", &a.rates),
                ("country", &a.country),
                ("neighbors", &a.neighbors),
            ] {
                if !v.is_empty() {
                    d = d.field(k, v);
                }
            }
            if a.pmf > 0 {
                d = d.field("pmf", if a.pmf == 2 { "required" } else { "capable" });
            }
        } else {
            d = d.field("short_ssid", fmt_short_ssid(f.short_ssid));
        }
        if f.unsolicited {
            d = d.field("unsolicited", "yes");
        }
        out.decodes.push(d);
        self.dirty = true;
    }
}
