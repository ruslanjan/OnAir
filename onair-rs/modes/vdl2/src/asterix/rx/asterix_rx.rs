// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// ASTERIX receiver: ignores the IQ samples and reads surveillance data from a UDP port, a file (data blocks or a pcap capture) or the
// built-in demo traffic. The samples only drive the clock: track ages and the demo run on it, and each call reads what has arrived.

use super::*;

impl AsterixRx {
    pub fn new() -> AsterixRx {
        AsterixRx {
            samples: 0,
            tracks: BTreeMap::new(),
            sources: BTreeMap::new(),
            stats: BlockStats::default(),
            origin: None,
            max_age: 60.0,
            udp_port: 0,
            udp_lan: false,
            udp_group: String::new(),
            sock: None,
            udp_buf: vec![0; 65536],
            datagrams: 0,
            bytes: 0,
            file_path: String::new(),
            file: None,
            file_total: 0,
            demo: false,
            demo_start: 0,
            demo_next: 0,
            next_table: 0,
            no_identity: 0,
            decodes: 0,
            error: String::new(),
        }
    }

    pub(super) fn now(&self) -> f64 {
        self.samples as f64 / RATE
    }

    /// Decodes a datagram or a chunk of whole data blocks and merges it (also for callers that bring their own data).
    pub fn ingest(&mut self, d: &[u8], from: Input, out: &mut RxOutput) -> usize {
        let mut v = Vec::new();
        let used = decode_blocks(d, &mut v, &mut self.stats);
        for t in v {
            self.apply(t, from, out);
        }
        used
    }

    pub(super) fn apply(&mut self, t: Target, from: Input, out: &mut RxOutput) {
        let now = self.now();
        let sk = ((t.sac & 255) as u32) << 8 | (t.sic & 255) as u32;
        let s = self.sources.entry(sk).or_default();
        s.per_cat[match t.cat {
            21 => 0,
            48 => 1,
            _ => 2,
        }] += 1;
        s.reports += 1;
        s.last = now;
        let id = if t.cat == 21 {
            t.address
                .map(|a| 1u64 << 33 | a as u64)
                .or(t.track_no.map(|n| 1u64 << 32 | n as u64))
        } else {
            t.track_no
                .map(|n| 1u64 << 32 | n as u64)
                .or(t.address.map(|a| 1u64 << 33 | a as u64))
        };
        // the position: WGS-84 as given, or polar / Cartesian from the origin
        let alt_ft = t.flight_level.map(|f| f * 100.0);
        let mut pos = None;
        let mut reported = false;
        if let Some(p) = t.lat_lon {
            pos = Some(p);
            reported = true;
        } else if let (Some((la0, lo0)), Some((rho, th))) = (self.origin, t.polar) {
            let alt = alt_ft.or(id
                .and_then(|i| self.key(&t, i))
                .and_then(|k| self.tracks.get(&k))
                .and_then(|k| k.t.flight_level.map(|f| f * 100.0)));
            pos = Some(polar_to_lat_lon(la0, lo0, rho, th, alt.unwrap_or(0.0)));
        } else if let (Some((la0, lo0)), Some((x, y))) = (self.origin, t.xy) {
            pos = Some(xy_to_lat_lon(la0, lo0, x, y));
        }
        let pos = pos.filter(|p| {
            p.0.is_finite() && p.1.is_finite() && p.0.abs() <= 90.0 && p.1.abs() <= 180.0
        });
        self.emit(&t, pos, from, out);
        let Some(id) = id else {
            self.no_identity += 1;
            return;
        };
        let key = self.key(&t, id).unwrap_or(0);
        if !self.tracks.contains_key(&key)
            && self.tracks.len() >= MAX_TRACKS
            && let Some((&k, _)) = self
                .tracks
                .iter()
                .min_by(|a, b| a.1.last.total_cmp(&b.1.last))
        {
            self.tracks.remove(&k);
        }
        let k = self.tracks.entry(key).or_default();
        k.reports += 1;
        k.last = now;
        let a = &mut k.t;
        a.cat = t.cat;
        a.sac = t.sac;
        a.sic = t.sic;
        if t.track_no.is_some() {
            a.track_no = t.track_no;
        }
        if t.address.is_some() {
            a.address = t.address;
        }
        if !t.callsign.is_empty() {
            a.callsign = t.callsign.clone();
        }
        if t.squawk.is_some() {
            a.squawk = t.squawk;
        }
        macro_rules! keep {
            ($($f:ident),*) => { $( if t.$f.is_some() { a.$f = t.$f; } )* };
        }
        keep!(
            flight_level,
            alt_ft,
            gs_kt,
            track_deg,
            vrate_fpm,
            tod_s,
            tas_kt
        );
        if !t.kind.is_empty() {
            a.kind = t.kind.clone();
        }
        if !t.dep.is_empty() {
            a.dep = t.dep.clone();
        }
        if !t.dst.is_empty() {
            a.dst = t.dst.clone();
        }
        a.on_ground = t.on_ground;
        if let Some(p) = pos {
            k.pos = Some(p);
            k.reported = reported;
            if k.trail
                .back()
                .is_none_or(|b| (b.0 - p.0).abs() + (b.1 - p.1).abs() > 1e-4)
            {
                k.trail.push_back(p);
                if k.trail.len() > TRAIL {
                    k.trail.pop_front();
                }
            }
        }
    }

    pub(super) fn key(&self, t: &Target, id: u64) -> Option<u64> {
        Some(
            (t.cat as u64) << 56 | ((t.sac & 255) as u64) << 48 | ((t.sic & 255) as u64) << 40 | id,
        )
    }

    pub(super) fn emit(
        &mut self,
        t: &Target,
        pos: Option<(f64, f64)>,
        from: Input,
        out: &mut RxOutput,
    ) {
        let mut s = format!("CAT {:03} {}/{}", t.cat, t.sac, t.sic);
        if let Some(n) = t.track_no {
            s += &format!(" trk {n}");
        }
        if let Some(a) = t.address {
            s += &format!(" {a:06X}");
        }
        if !t.callsign.is_empty() {
            s += &format!(" {}", t.callsign);
        }
        if t.squawk.is_some() {
            s += &format!(" sq {}", squawk_text(t.squawk));
        }
        if let Some(fl) = t.flight_level {
            s += &format!(" FL{fl:03.0}");
        }
        if let Some((la, lo)) = t.lat_lon {
            s += &format!(" {la:.4} {lo:.4}");
        } else if let Some((r, th)) = t.polar {
            s += &format!(" {r:.1} NM {th:.1} deg");
        } else if let Some((x, y)) = t.xy {
            s += &format!(" x {x:.0} y {y:.0} m");
        }
        if !t.kind.is_empty() {
            s += &format!(" [{}]", t.kind);
        }
        if t.partial {
            s += " (record cut at an item of unknown length)";
        }
        let mut d = Decode::new(super::super::ID, s)
            .field("cat", format!("{:03}", t.cat))
            .field("source", format!("{}/{}", t.sac, t.sic))
            .field("input", from.name())
            .field("items", t.items.clone());
        let mut f = |k: &str, v: String| {
            if !v.is_empty() {
                d.fields.push((k.to_string(), v));
            }
        };
        f("track", opt(t.track_no));
        f(
            "address",
            t.address.map(|a| format!("{a:06X}")).unwrap_or_default(),
        );
        f("callsign", t.callsign.clone());
        f(
            "squawk",
            t.squawk.map(|_| squawk_text(t.squawk)).unwrap_or_default(),
        );
        f(
            "flight_level",
            t.flight_level
                .map(|v| format!("{v:.2}"))
                .unwrap_or_default(),
        );
        f(
            "alt_ft",
            t.alt_ft.map(|v| format!("{v:.0}")).unwrap_or_default(),
        );
        f(
            "gs_kt",
            t.gs_kt.map(|v| format!("{v:.1}")).unwrap_or_default(),
        );
        f(
            "track_deg",
            t.track_deg.map(|v| format!("{v:.1}")).unwrap_or_default(),
        );
        f(
            "vrate_fpm",
            t.vrate_fpm.map(|v| format!("{v:.0}")).unwrap_or_default(),
        );
        f("kind", t.kind.clone());
        f("dep", t.dep.clone());
        f("dst", t.dst.clone());
        f(
            "tod_s",
            t.tod_s.map(|v| format!("{v:.3}")).unwrap_or_default(),
        );
        if let Some((la, lo)) = pos {
            d = d.at(la, lo);
        }
        self.decodes += 1;
        out.decodes.push(d);
    }

    pub(super) fn open_udp(&mut self) -> std::result::Result<(), String> {
        self.sock = None;
        let multi = !self.udp_group.is_empty();
        let group: Option<Ipv4Addr> = if multi {
            let g: Ipv4Addr = self
                .udp_group
                .parse()
                .map_err(|_| "not an IPv4 address".to_string())?;
            if !g.is_multicast() {
                return Err("not a multicast group address (224.0.0.0 to 239.255.255.255)".into());
            }
            Some(g)
        } else {
            None
        };
        if self.udp_port == 0 {
            return Ok(());
        }
        let bind = if self.udp_lan || multi {
            Ipv4Addr::UNSPECIFIED
        } else {
            Ipv4Addr::LOCALHOST
        };
        let s = UdpSocket::bind((bind, self.udp_port))
            .map_err(|e| format!("cannot listen on UDP port {} ({e})", self.udp_port))?;
        s.set_nonblocking(true).map_err(|e| e.to_string())?;
        if let Some(g) = group {
            s.join_multicast_v4(&g, &Ipv4Addr::UNSPECIFIED)
                .map_err(|e| format!("cannot join the multicast group ({e})"))?;
        }
        self.sock = Some(s);
        Ok(())
    }

    /// Reads a file of data blocks or a classic pcap capture.
    pub(super) fn load_file(&mut self, path: &str) -> std::result::Result<(), String> {
        self.file = None;
        self.file_total = 0;
        if path.is_empty() {
            return Ok(());
        }
        let meta = std::fs::metadata(path).map_err(|e| format!("cannot open the file ({e})"))?;
        if meta.len() == 0 {
            return Err("the file is empty".into());
        }
        if meta.len() > MAX_FILE {
            return Err(format!("the file is larger than {} MB", MAX_FILE >> 20));
        }
        let data = std::fs::read(path).map_err(|e| format!("cannot read the file ({e})"))?;
        let pcap = data.len() >= 4
            && matches!(
                (data[0], data[1]),
                (0xD4, 0xC3) | (0xA1, 0xB2) | (0x4D, 0x3C) | (0x0A, 0x0D)
            );
        if pcap {
            let p = pcap_payloads(&data)?;
            if p.is_empty() {
                return Err("no UDP datagrams in the capture".into());
            }
            self.file_total = p.len();
            self.file = Some(FileData::Datagrams(p.into(), 0));
        } else {
            let len = if data.len() >= 3 {
                (data[1] as usize) << 8 | data[2] as usize
            } else {
                0
            };
            if len < 3 || len > data.len() {
                return Err("not ASTERIX data blocks or a pcap capture".into());
            }
            self.file_total = data.len();
            self.file = Some(FileData::Raw(data, 0));
        }
        Ok(())
    }

    pub(super) fn poll_udp(&mut self, out: &mut RxOutput) {
        let Some(sock) = self.sock.take() else { return };
        let mut buf = std::mem::take(&mut self.udp_buf);
        for _ in 0..MAX_DATAGRAMS {
            match sock.recv_from(&mut buf) {
                Ok((n, _)) => {
                    self.datagrams += 1;
                    self.bytes += n as u64;
                    self.ingest(&buf[..n], Input::Udp, out);
                }
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => break,
                Err(e) if e.kind() == std::io::ErrorKind::Interrupted => continue,
                Err(e) => {
                    self.error = format!("UDP: {e}");
                    break;
                }
            }
        }
        self.udp_buf = buf;
        self.sock = Some(sock);
    }

    pub(super) fn feed_file(&mut self, out: &mut RxOutput) {
        let Some(mut f) = self.file.take() else {
            return;
        };
        let start = out.decodes.len();
        let mut done = false;
        while out.decodes.len() - start < MAX_DECODES && !done {
            match &mut f {
                FileData::Raw(data, pos) => {
                    // one data block at a time
                    if *pos + 3 > data.len() {
                        done = true;
                        continue;
                    }
                    let len = (data[*pos + 1] as usize) << 8 | data[*pos + 2] as usize;
                    if len < 3 || *pos + len > data.len() {
                        // a bad length or a cut block: stop here
                        self.stats.bad_blocks += 1;
                        done = true;
                        continue;
                    }
                    let end = *pos + len;
                    let chunk = data[*pos..end].to_vec();
                    *pos = end;
                    self.ingest(&chunk, Input::File, out);
                }
                FileData::Datagrams(q, n) => match q.pop_front() {
                    Some(d) => {
                        *n += 1;
                        self.datagrams += 1;
                        self.bytes += d.len() as u64;
                        self.ingest(&d, Input::File, out);
                    }
                    None => done = true,
                },
            }
        }
        if !done {
            self.file = Some(f);
        }
    }

    pub(super) fn tables(&mut self, out: &mut RxOutput) {
        let now = self.now();
        let age = self.max_age;
        self.tracks.retain(|_, k| now - k.last <= age);
        let mut v: Vec<&Track> = self.tracks.values().collect();
        v.sort_by(|a, b| b.last.total_cmp(&a.last));
        let rows = v
            .iter()
            .take(500)
            .map(|k| {
                let a = &k.t;
                vec![
                    format!("{:03}", a.cat),
                    format!("{}/{}", a.sac, a.sic),
                    opt(a.track_no),
                    a.address.map(|x| format!("{x:06X}")).unwrap_or_default(),
                    a.callsign.clone(),
                    a.squawk.map(|_| squawk_text(a.squawk)).unwrap_or_default(),
                    a.flight_level
                        .map(|x| format!("{x:.0}"))
                        .unwrap_or_default(),
                    a.alt_ft.map(|x| format!("{x:.0}")).unwrap_or_default(),
                    a.gs_kt.map(|x| format!("{x:.0}")).unwrap_or_default(),
                    a.track_deg.map(|x| format!("{x:.0}")).unwrap_or_default(),
                    a.vrate_fpm.map(|x| format!("{x:.0}")).unwrap_or_default(),
                    k.pos.map(|p| format!("{:.5}", p.0)).unwrap_or_default(),
                    k.pos.map(|p| format!("{:.5}", p.1)).unwrap_or_default(),
                    if k.pos.is_some() && !k.reported {
                        "from origin".into()
                    } else {
                        String::new()
                    },
                    a.kind.clone(),
                    a.dep.clone(),
                    a.dst.clone(),
                    k.reports.to_string(),
                    format!("{:.0}", now - k.last),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "asterix_tracks".into(),
            title: "ASTERIX tracks".into(),
            columns: [
                "Cat", "Source", "Track", "Address", "Callsign", "Squawk", "FL", "Alt ft", "GS kt",
                "Track", "V/S fpm", "Lat", "Lon", "Position", "Kind", "Dep", "Dst", "Reports",
                "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
        let rows = self
            .sources
            .iter()
            .map(|(k, s)| {
                vec![
                    format!("{}/{}", k >> 8, k & 255),
                    s.per_cat[0].to_string(),
                    s.per_cat[1].to_string(),
                    s.per_cat[2].to_string(),
                    s.reports.to_string(),
                    format!("{:.0}", now - s.last),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "asterix_sources".into(),
            title: "ASTERIX sources".into(),
            columns: [
                "SAC/SIC", "CAT 021", "CAT 048", "CAT 062", "Reports", "Age s",
            ]
            .iter()
            .map(|s| s.to_string())
            .collect(),
            rows,
        });
    }
}
