// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Receiver for NipReceiver {
    fn mode(&self) -> ModeId {
        DVBNIP
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        if iq.is_empty() {
            return;
        }
        let db = level_db(iq);
        self.level = if self.level <= -119.0 {
            db
        } else {
            self.level + 0.1 * (db - self.level)
        };
        let mut sink = Sink {
            ip: &mut self.ip,
            nip: &mut self.nip,
            scratch: Vec::new(),
        };
        self.demod.process(iq, &mut sink);
        let s = self.demod.status();
        let d = describe(&s);
        if !d.is_empty() && d != self.announced {
            self.announced = d.clone();
            self.decodes += 1;
            out.decodes.push(
                Decode::new(DVBNIP, format!("Signal: {d}"))
                    .field("symbol_rate", format!("{:.0}", s.symbol_rate))
                    .field("modcod", &s.modcod),
            );
        }
        for e in self.nip.take_events() {
            let dec = match e {
                NipEvent::Announcement { source, changed } => Decode::new(
                    DVBNIP,
                    if changed {
                        format!(
                            "Announcement channel source changed to {source} (another NIP stream)"
                        )
                    } else {
                        format!("Announcement channel found, source {source}")
                    },
                )
                .field("source", source),
                NipEvent::File {
                    session,
                    info,
                    kind,
                    ..
                } => Decode::new(
                    DVBNIP,
                    format!(
                        "File {} ({}, {} bytes)",
                        if info.location.is_empty() {
                            format!("TOI {}", info.toi)
                        } else {
                            info.location.clone()
                        },
                        if kind.is_empty() {
                            info.ty.as_str()
                        } else {
                            kind
                        },
                        info.length
                    ),
                )
                .field("session", session)
                .field("toi", info.toi)
                .field("location", &info.location)
                .field("type", &info.ty)
                .field("kind", kind)
                .field("bytes", info.length)
                .field(
                    "md5",
                    match info.md5 {
                        Some(true) => "ok",
                        Some(false) => "bad",
                        None => "none",
                    },
                ),
                NipEvent::Nif(n) => Decode::new(
                    DVBNIP,
                    format!(
                        "Network information: {}",
                        n.networks
                            .iter()
                            .map(|w| format!("{} ({} streams)", w.name, w.streams.len()))
                            .collect::<Vec<_>>()
                            .join(", ")
                    ),
                )
                .field("version", &n.version),
                NipEvent::ServiceList(l) => Decode::new(
                    DVBNIP,
                    format!(
                        "Service list {}: {}",
                        l.name,
                        l.services
                            .iter()
                            .map(|s| s.name.as_str())
                            .collect::<Vec<_>>()
                            .join(", ")
                    ),
                )
                .field("provider", &l.provider)
                .field("services", l.services.len()),
            };
            self.decodes += 1;
            out.decodes.push(dec);
        }
        let dt = iq.len() as f64 / crate::receiver::RATE;
        self.since_image += dt;
        self.since_table += dt;
        if self.since_image >= 0.5 && !self.demod.cells().is_empty() {
            self.since_image = 0.0;
            out.images
                .push(constellation_image(self.demod.cells(), "Constellation"));
        }
        if self.since_table >= 1.0 {
            self.since_table = 0.0;
            out.tables.extend(self.tables());
        }
    }

    fn status(&self) -> RxStatus {
        let s = self.demod.status();
        let n = &self.nip;
        let text = format!(
            "DVB-NIP: {}  {:.3} Msym/s  IP packets {}  files {}  services {}",
            if !n.announce_source.is_empty() {
                "announcement found"
            } else if s.locked {
                "locked, no announcement yet"
            } else {
                "searching"
            },
            s.symbol_rate / 1e6,
            self.ip.stats.packets,
            n.sessions
                .values()
                .map(|x| x.flute.stats().files_complete)
                .sum::<u64>(),
            n.service_count()
        );
        RxStatus {
            locked: s.locked,
            level_db: self.level,
            snr_db: s.snr_db,
            text,
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.demod.reset();
        self.ip = BbIp::new();
        self.nip = NipStack::new();
        self.announced.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::float(
                "symbol_rate",
                "Symbol rate, ksym/s (0: automatic)",
                self.symbol_rate_k,
                0.0,
                10_000.0,
            ),
            Param::int("isi", "Input stream (-1: the first)", self.isi, -1, 255),
            Param::int("pl_code", "PL scrambling code", self.pl_code, 0, 262_142),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let Some(p) = self.params().into_iter().find(|p| p.key == key) else {
            return Err(Error::Unsupported(format!("no setting \"{key}\"")));
        };
        p.kind.check(value)?;
        let v: f64 = value
            .trim()
            .parse()
            .map_err(|_| Error::Format(value.into()))?;
        match key {
            "symbol_rate" => {
                self.symbol_rate_k = v;
                self.demod.set_symbol_rate((v > 0.0).then_some(v * 1e3));
            }
            "isi" => {
                self.isi = v as i64;
                self.demod
                    .set_isi((self.isi >= 0).then_some(self.isi as u8));
            }
            _ => {
                self.pl_code = v as i64;
                self.demod.set_pl_code(self.pl_code as u32);
            }
        }
        Ok(())
    }
}
