// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Wi-Fi client view: stations probing for networks, stations seen with an access point, deauthentication floods and counts of 4-way
//! handshakes (IEEE 802.11-2020 9.2 - 9.3). Station addresses are hashed with a random per-run salt and shown as a short tag, never as
//! MAC addresses; handshakes are counted, never captured. Port of wifi_clients.cpp.

#[derive(Clone, Debug, Default)]
pub struct ClientInfo {
    pub tag: String,
    pub with_ap: String,
    pub probes: Vec<String>,
    pub probe_frames: u64,
    pub data_frames: u64,
    pub last_sec: f64,
}

#[derive(Clone, Debug)]
pub struct FloodAlarm {
    pub sec: f64,
    pub bssid: String,
    pub frames: u32,
}

struct Win {
    key: String,
    t0: f64,
    count: u32,
    last_alarm: f64,
}

pub struct ClientTracker {
    salt: u32,
    pub clients: Vec<ClientInfo>,
    pub alarms: Vec<FloodAlarm>,
    pub deauths: u64,
    pub handshakes: u64,
    win: Vec<Win>,
}

impl ClientTracker {
    pub fn new(salt: u32) -> Self {
        ClientTracker {
            salt,
            clients: Vec::new(),
            alarms: Vec::new(),
            deauths: 0,
            handshakes: 0,
            win: Vec::new(),
        }
    }

    pub fn tag_of(&self, m: &[u8]) -> String {
        let mut h = 2166136261u32 ^ self.salt;
        for &b in &m[..6] {
            h ^= b as u32;
            h = h.wrapping_mul(16777619);
        }
        format!("c-{:06x}", h & 0xFFFFFF)
    }

    pub fn clear(&mut self) {
        self.clients.clear();
        self.alarms.clear();
        self.win.clear();
        self.deauths = 0;
        self.handshakes = 0;
    }

    fn client(&mut self, tag: String, sec: f64) -> &mut ClientInfo {
        let i = match self.clients.iter().position(|c| c.tag == tag) {
            Some(i) => i,
            None if self.clients.len() >= 256 => {
                let i = (0..self.clients.len())
                    .min_by(|&a, &b| {
                        self.clients[a]
                            .last_sec
                            .total_cmp(&self.clients[b].last_sec)
                    })
                    .unwrap_or(0);
                self.clients[i] = ClientInfo {
                    tag,
                    ..Default::default()
                };
                i
            }
            None => {
                self.clients.push(ClientInfo {
                    tag,
                    ..Default::default()
                });
                self.clients.len() - 1
            }
        };
        let c = &mut self.clients[i];
        c.last_sec = sec;
        c
    }

    /// A complete frame with a good FCS (without it); `bssid` from the parsed frame ("" unknown). Returns a new flood alarm.
    pub fn observe(&mut self, p: &[u8], bssid: &str, sec: f64) -> Option<FloodAlarm> {
        let n = p.len();
        if n < 24 {
            return None;
        }
        let (fc0, fc1) = (p[0], p[1]);
        let typ = fc0 >> 2 & 3;
        let sub = fc0 >> 4 & 15;
        let (a1, a2) = (&p[4..10], &p[10..16]);
        let bc = |m: &[u8]| m[0] & 1 != 0;
        if typ == 0 {
            if sub == 4 {
                if bc(a2) {
                    return None;
                }
                let tag = self.tag_of(a2);
                let c = self.client(tag, sec);
                c.probe_frames += 1;
                let mut i = 24;
                while i + 2 <= n {
                    let (id, len) = (p[i], p[i + 1] as usize);
                    if i + 2 + len > n {
                        break;
                    }
                    if id == 0 && (1..=32).contains(&len) {
                        let ssid = String::from_utf8_lossy(&p[i + 2..i + 2 + len]).into_owned();
                        if !c.probes.contains(&ssid) {
                            c.probes.push(ssid);
                            if c.probes.len() > 12 {
                                c.probes.remove(0);
                            }
                        }
                    }
                    i += 2 + len;
                }
            } else if sub == 12 || sub == 10 {
                self.deauths += 1;
                let key = if bssid.is_empty() { "broadcast" } else { bssid }.to_string();
                let w = match self.win.iter().position(|w| w.key == key) {
                    Some(i) => i,
                    None => {
                        if self.win.len() >= 256 {
                            self.win.remove(0);
                        }
                        self.win.push(Win {
                            key: key.clone(),
                            t0: sec,
                            count: 0,
                            last_alarm: -1e9,
                        });
                        self.win.len() - 1
                    }
                };
                let w = &mut self.win[w];
                if sec - w.t0 > 10.0 {
                    w.t0 = sec;
                    w.count = 0;
                }
                w.count += 1;
                if w.count >= 15 && sec - w.last_alarm > 60.0 {
                    w.last_alarm = sec;
                    let a = FloodAlarm {
                        sec,
                        bssid: key,
                        frames: w.count,
                    };
                    self.alarms.insert(0, a.clone());
                    self.alarms.truncate(50);
                    return Some(a);
                }
            }
            return None;
        }
        if typ != 2 {
            return None;
        }
        let (to_ds, from_ds) = (fc1 & 1 != 0, fc1 & 2 != 0);
        if to_ds == from_ds {
            return None;
        }
        let sta = if to_ds { a2 } else { a1 };
        if !bc(sta) {
            let tag = self.tag_of(sta);
            let c = self.client(tag, sec);
            c.data_frames += 1;
            if !bssid.is_empty() {
                c.with_ap = bssid.to_string();
            }
        }
        let hdr = 24 + if sub & 8 != 0 { 2 } else { 0 } + if fc1 & 0x80 != 0 { 4 } else { 0 };
        if n >= hdr + 10 {
            let l = &p[hdr..];
            if fc1 & 0x40 == 0
                && l[0] == 0xAA
                && l[1] == 0xAA
                && l[2] == 3
                && l[6] == 0x88
                && l[7] == 0x8E
                && l[9] == 3
            {
                self.handshakes += 1;
            }
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn probes_data_and_floods() {
        let mut t = ClientTracker::new(7);
        let sta = [0x3A, 1, 2, 3, 4, 5];
        let mut pr = vec![0x40, 0, 0, 0];
        pr.extend_from_slice(&[0xFF; 6]);
        pr.extend_from_slice(&sta);
        pr.extend_from_slice(&[0xFF; 6]);
        pr.extend_from_slice(&[0, 0, 0, 4]);
        pr.extend_from_slice(b"Home");
        assert!(t.observe(&pr, "", 1.0).is_none());
        assert_eq!(t.clients[0].probes, vec!["Home".to_string()]);
        assert_eq!(t.clients[0].tag, t.tag_of(&sta));
        let mut de = vec![0xC0, 0, 0, 0];
        de.extend_from_slice(&[0xFF; 6]);
        de.extend_from_slice(&[0x00, 0x04, 0x0E, 1, 2, 3]);
        de.extend_from_slice(&[0x00, 0x04, 0x0E, 1, 2, 3]);
        de.extend_from_slice(&[0, 0, 7, 0]);
        let alarms: usize = (0..20)
            .filter(|&i| {
                t.observe(&de, "00:04:0E:01:02:03", 2.0 + i as f64 * 0.1)
                    .is_some()
            })
            .count();
        assert_eq!(alarms, 1);
        assert_eq!(t.deauths, 20);
    }
}
