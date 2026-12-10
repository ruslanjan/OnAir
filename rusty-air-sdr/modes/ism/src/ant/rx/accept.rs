// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Accepted frames: the devices, the readings and the tables.

use super::*;

impl AntReceiver {
    pub(super) fn accept(
        &mut self,
        f: &Frame,
        rssi: f32,
        snr: f32,
        thr: f64,
        sec: f64,
        out: &mut RxOutput,
    ) {
        self.ok += 1;
        self.last_good = sec;
        self.level_db = rssi;
        self.snr_avg = Some(match self.snr_avg {
            None => snr,
            Some(s) => 0.8 * s + 0.2 * snr,
        });
        let r = proto::decode_payload(f.typ(), &f.payload);
        let pos = self.devices.iter().position(|d| {
            d.number == f.device_number && d.typ == f.typ() && d.trans == f.trans_type
        });
        let idx = match pos {
            Some(i) => i,
            None => {
                if self.devices.len() >= DEV_MAX
                    && let Some((i, _)) = self
                        .devices
                        .iter()
                        .enumerate()
                        .min_by(|a, b| a.1.last_sec.total_cmp(&b.1.last_sec))
                {
                    self.devices.remove(i);
                }
                self.devices.push(Device {
                    number: f.device_number,
                    typ: f.typ(),
                    trans: f.trans_type,
                    marker: f.marker,
                    thr,
                    ..Default::default()
                });
                self.devices.len() - 1
            }
        };
        let wheel_m = self.wheel_mm / 1000.0;
        let d = &mut self.devices[idx];
        d.frames += 1;
        if d.last_sec > 0.0 && sec - d.last_sec > 0.05 && sec - d.last_sec < 5.0 {
            d.period_sec = if d.period_sec > 0.0 {
                0.9 * d.period_sec + 0.1 * (sec - d.last_sec)
            } else {
                sec - d.last_sec
            };
        }
        d.rssi = rssi;
        d.last_sec = sec;
        d.thr = 0.7 * d.thr + 0.3 * thr;
        d.pairing |= f.pairing();
        if let Some(p) = r.page.filter(|&p| p < 32) {
            d.pages_seen |= 1 << p;
        }
        d.last_page = r.page_name.clone();
        d.last_text = r.text.clone();
        if let Some(m) = r.manufacturer {
            let n = proto::manufacturer_name(m);
            d.manufacturer = if n.is_empty() {
                format!("manufacturer {m}")
            } else {
                n.to_string()
            };
        }
        if r.serial.is_some() {
            d.serial = r.serial;
        }
        if r.model.is_some() {
            d.model = r.model;
        }
        if let Some(st) = r.battery_status {
            d.battery = match r.battery_pct {
                Some(p) => format!("{p}% {}", proto::battery_status_name(st)),
                None => proto::battery_status_name(st).to_string(),
            };
        }
        match f.typ() {
            proto::HEART_RATE => {
                if let Some(h) = r.heart_rate.filter(|&h| h > 0) {
                    d.heart_rate = Some(h);
                }
                if r.rr_interval_sec.is_some() {
                    d.rr_sec = r.rr_interval_sec;
                }
            }
            proto::BIKE_POWER => {
                if r.inst_power_w.is_some() {
                    d.power_w = r.inst_power_w;
                }
                if r.inst_cadence_rpm.is_some() {
                    d.cadence_rpm = r.inst_cadence_rpm;
                }
            }
            proto::BIKE_SPEED_CADENCE | proto::BIKE_SPEED | proto::BIKE_CADENCE => {
                let delta = |now: (i32, i32), last: Option<(i32, i32)>| {
                    last.map(|(lt, lr)| {
                        (
                            (now.0 - lt).rem_euclid(65536),
                            (now.1 - lr).rem_euclid(65536),
                        )
                    })
                };
                if let (Some(t), Some(n)) = (r.cadence_event_time, r.cadence_revs) {
                    if let Some((dt, dr)) = delta((t, n), d.last_cad)
                        && dt > 0
                        && dr > 0
                        && dr < 50
                    {
                        d.cadence_rpm =
                            Some((dr as f64 * 60.0 * 1024.0 / dt as f64).round() as i32);
                    }
                    d.last_cad = Some((t, n));
                }
                if let (Some(t), Some(n)) = (r.speed_event_time, r.speed_revs) {
                    if let Some((dt, dr)) = delta((t, n), d.last_spd)
                        && dt > 0
                        && dr > 0
                        && dr < 200
                    {
                        d.speed_kmh = Some(dr as f64 * wheel_m * 1024.0 / dt as f64 * 3.6);
                    }
                    d.last_spd = Some((t, n));
                }
            }
            proto::STRIDE_SDM => {
                if let Some(v) = r.sdm_speed_ms {
                    d.speed_kmh = Some(v * 3.6);
                }
                if r.sdm_distance_m.is_some() {
                    d.distance_m = r.sdm_distance_m;
                }
                if r.sdm_cadence_spm.is_some() {
                    d.cadence_rpm = r.sdm_cadence_spm;
                }
            }
            proto::ENVIRONMENT if r.temperature_c.is_some() => {
                d.temperature_c = r.temperature_c;
            }
            _ => {}
        }
        // each sensor has its own carrier error: the receiver reports the median over the sensors heard
        let mut t: Vec<f64> = self.devices.iter().map(|d| d.thr).collect();
        t.sort_by(f64::total_cmp);
        let n = t.len();
        self.cfo_hz = if n % 2 == 1 {
            t[n / 2]
        } else {
            0.5 * (t[n / 2 - 1] + t[n / 2])
        };
        let d = &self.devices[idx];
        let type_name = proto::device_type_name(f.typ());
        let network = if f.ant_plus() {
            "ANT+".to_string()
        } else {
            format!("marker {:04X}", f.marker)
        };
        let mut dec = Decode::new(
            self.mode,
            format!(
                "{type_name} {}: {}: {}",
                f.device_number, r.page_name, r.text
            ),
        )
        .field("model", type_name)
        .field("id", f.device_number)
        .field("device_type", f.typ())
        .field("trans_type", f.trans_type)
        .field("network", network)
        .field("pairing", f.pairing())
        .field("page", &r.page_name)
        .field("text", &r.text);
        if let Some(h) = d.heart_rate {
            dec = dec.field("heart_rate_bpm", h);
        }
        if let Some(v) = r.rr_interval_sec {
            dec = dec.field("rr_ms", format!("{:.0}", v * 1000.0));
        }
        if let Some(p) = r.inst_power_w {
            dec = dec.field("power_w", p);
        }
        if let Some(c) = d.cadence_rpm {
            dec = dec.field("cadence_rpm", c);
        }
        if let Some(s) = d.speed_kmh {
            dec = dec.field("speed_kmh", format!("{s:.1}"));
        }
        if let Some(t) = r.temperature_c {
            dec = dec.field("temperature_c", format!("{t:.2}"));
        }
        if !d.manufacturer.is_empty() {
            dec = dec.field("manufacturer", &d.manufacturer);
        }
        if let Some(s) = d.serial {
            dec = dec.field("serial", s);
        }
        if !d.battery.is_empty() {
            dec = dec.field("battery", &d.battery);
        }
        dec = dec
            .field("rssi_db", format!("{rssi:.1}"))
            .field("snr_db", format!("{snr:.1}"))
            .field("cfo_khz", format!("{:.1}", thr / 1e3))
            .field("time_s", format!("{sec:.4}"))
            .field(
                "hex",
                proto::build_frame(f)
                    .iter()
                    .map(|b| format!("{b:02X}"))
                    .collect::<String>(),
            );
        out.decodes.push(dec);
        self.changed = true;
    }

    pub(super) fn tables(&self, out: &mut RxOutput) {
        let now = self.now();
        let col = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        let opt = |v: Option<String>| v.unwrap_or_default();
        let mut ds: Vec<&Device> = self.devices.iter().collect();
        ds.sort_by(|a, b| b.last_sec.total_cmp(&a.last_sec));
        out.tables.push(TableOut {
            key: "sensors".into(),
            title: "ANT+ sensors".into(),
            columns: col(&[
                "Device",
                "Type",
                "Trans",
                "Network",
                "Frames",
                "Period s",
                "RSSI dB",
                "Value",
                "Manufacturer",
                "Serial",
                "Battery",
                "Last page",
                "Age s",
            ]),
            rows: ds
                .iter()
                .map(|d| {
                    let value = if let Some(h) = d.heart_rate {
                        format!("{h} bpm")
                    } else if let Some(p) = d.power_w {
                        format!("{p} W")
                    } else if let Some(s) = d.speed_kmh {
                        format!("{s:.1} km/h")
                    } else if let Some(t) = d.temperature_c {
                        format!("{t:.1} C")
                    } else {
                        opt(d.cadence_rpm.map(|c| format!("{c} rpm")))
                    };
                    vec![
                        d.number.to_string(),
                        proto::device_type_name(d.typ).to_string(),
                        d.trans.to_string(),
                        if d.marker == proto::ANT_PLUS_MARKER {
                            "ANT+".into()
                        } else {
                            format!("{:04X}", d.marker)
                        },
                        d.frames.to_string(),
                        format!("{:.3}", d.period_sec),
                        format!("{:.1}", d.rssi),
                        value,
                        d.manufacturer.clone(),
                        opt(d.serial.map(|s| s.to_string())),
                        d.battery.clone(),
                        format!("{}: {}", d.last_page, d.last_text),
                        format!("{:.0}", now - d.last_sec),
                    ]
                })
                .collect(),
        });
    }
}

impl Receiver for AntReceiver {
    fn mode(&self) -> ModeId {
        self.mode
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let Some(mut ddc) = self.ddc.take() else {
            return;
        };
        for &x in iq {
            self.tmp.clear();
            ddc.process(&[x], &mut self.tmp);
            if let Some(&y) = self.tmp.first() {
                self.demod(y);
                if self
                    .cands
                    .front()
                    .is_some_and(|c| c.0 + NEED < self.base + self.fb.len() as i64)
                    || self.fb.len() > 2 * 65536
                {
                    self.process_cands(out);
                }
            }
        }
        self.ddc = Some(ddc);
        if self.changed {
            self.changed = false;
            self.tables(out);
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.now() - self.last_good < 5.0,
            level_db: self.level_db,
            snr_db: self.snr_avg,
            text: if self.ddc.is_none() {
                "needs a sample rate of 4 Msps (or a multiple)".into()
            } else {
                format!(
                    "{} sensors; {} frames, {} CRC failed, {} sync hits, carrier {:+.1} kHz",
                    self.devices.len(),
                    self.ok,
                    self.bad,
                    self.hits,
                    self.cfo_hz / 1e3
                )
            },
            decodes: self.ok,
        }
    }

    fn reset(&mut self) {
        self.rebuild();
    }

    fn params(&self) -> Vec<Param> {
        vec![
            Param::bool(
                "any_network",
                "Other ANT networks too (not only ANT+)",
                self.any_net,
            ),
            Param::float(
                "wheel_mm",
                "Wheel circumference, mm",
                self.wheel_mm,
                1000.0,
                3000.0,
            ),
            Param::bool("clear", "Clear the sensor list", false),
        ]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        let bool_of = |v: &str| match v {
            "true" => Ok(true),
            "false" => Ok(false),
            _ => Err(Error::Format(format!("\"{v}\": not true or false"))),
        };
        match key {
            "any_network" => {
                self.any_net = bool_of(value)?;
                Ok(())
            }
            "wheel_mm" => {
                let v: f64 = value
                    .trim()
                    .parse()
                    .map_err(|_| Error::Format(format!("\"{value}\": not a number")))?;
                if !(1000.0..=3000.0).contains(&v) {
                    return Err(Error::Format(format!("{v}: outside 1000 - 3000 mm")));
                }
                self.wheel_mm = v;
                Ok(())
            }
            "clear" => {
                if bool_of(value)? {
                    self.devices.clear();
                    self.ok = 0;
                    self.bad = 0;
                    self.changed = true;
                }
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, _center: f64, _offset: f64) {}
}
