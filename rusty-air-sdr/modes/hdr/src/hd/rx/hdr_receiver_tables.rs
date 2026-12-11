// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl HdrReceiver {
    pub(super) fn tables(&mut self, out: &mut RxOutput) {
        let v = &self.view;
        let progs: Vec<Vec<String>> = v
            .programs
            .iter()
            .map(|p| {
                vec![
                    format!("HD{}", p.number + 1),
                    p.name.clone(),
                    program_type_name(p.ptype).to_string(),
                    if p.codec_mode >= 0 {
                        p.codec_mode.to_string()
                    } else {
                        String::new()
                    },
                    format!("{:.1}", p.kbps),
                    format!("{} / {}", p.packets_ok, p.packets_bad),
                    p.title.clone(),
                    p.artist.clone(),
                    p.album.clone(),
                ]
            })
            .collect();
        let data: Vec<Vec<String>> = v
            .data_services
            .iter()
            .map(|d| {
                vec![
                    if d.from_sig {
                        "SIG".into()
                    } else {
                        "SIS".into()
                    },
                    d.name.clone(),
                    if d.port >= 0 {
                        format!("{:04X}", d.port)
                    } else {
                        String::new()
                    },
                    data_type_name(d.sd_type).to_string(),
                    if d.from_sig {
                        mime_name(d.mime).to_string()
                    } else {
                        format!("{}", d.sis_mime)
                    },
                    format!("{}", d.packets),
                ]
            })
            .collect();
        let lots: Vec<Vec<String>> = v
            .lots
            .iter()
            .map(|l| {
                vec![
                    format!("{:04X}", l.port),
                    l.lot.to_string(),
                    l.name.clone(),
                    mime_name(l.mime).to_string(),
                    format!("{} / {}", l.have.min(l.size), l.size),
                    if l.complete {
                        "yes".into()
                    } else {
                        "no".into()
                    },
                ]
            })
            .collect();
        let t = &self.tel;
        let stats = vec![
            vec![
                "Waveform".into(),
                format!("{} {}", if t.band == 2 { "AM" } else { "FM" }, t.mode_name),
            ],
            vec![
                "MER lower / upper (dB)".into(),
                format!("{:.1} / {:.1}", t.mer_lower, t.mer_upper),
            ],
            vec!["Carrier offset (Hz)".into(), format!("{:.1}", t.cfo_hz)],
            vec!["Channel BER".into(), format!("{:.2e}", t.ber)],
            vec![
                "P1 frames good / bad".into(),
                format!("{} / {}", t.p1_ok, t.p1_bad),
            ],
            vec![
                "P3 frames good / bad".into(),
                format!("{} / {}", t.p3_ok, t.p3_bad),
            ],
            vec![
                "PIDS good / bad".into(),
                format!("{} / {}", v.pids_ok, v.pids_bad),
            ],
            vec!["Audio PDUs".into(), v.pdus.to_string()],
            vec![
                "AAS packets good / bad".into(),
                format!("{} / {}", v.aas_ok, v.aas_bad),
            ],
            vec!["Block syncs".into(), t.syncs.to_string()],
            vec![
                "Spectrum mirrored".into(),
                if t.mirrored {
                    "yes".into()
                } else {
                    "no".into()
                },
            ],
        ];
        let sig = format!("{progs:?}{data:?}{lots:?}");
        let changed = sig != self.tables_sig;
        self.tables_sig = sig;
        if t.state >= 2 {
            out.tables.push(TableOut {
                key: "hdr_stats".into(),
                title: "HD Radio signal".into(),
                columns: vec!["".into(), "".into()],
                rows: stats,
            });
        }
        if !changed {
            return;
        }
        let cols = |c: &[&str]| c.iter().map(|s| s.to_string()).collect::<Vec<_>>();
        out.tables.push(TableOut {
            key: "hdr_programs".into(),
            title: "Programs".into(),
            columns: cols(&[
                "Program",
                "Name",
                "Type",
                "Codec mode",
                "kbit/s",
                "Packets ok / bad",
                "Title",
                "Artist",
                "Album",
            ]),
            rows: progs,
        });
        out.tables.push(TableOut {
            key: "hdr_data".into(),
            title: "Data services".into(),
            columns: cols(&["From", "Name", "Port", "Type", "MIME", "Packets"]),
            rows: data,
        });
        out.tables.push(TableOut {
            key: "hdr_lots".into(),
            title: "Files (LOT)".into(),
            columns: cols(&["Port", "LOT", "Name", "MIME", "Bytes", "Complete"]),
            rows: lots,
        });
    }

    pub(super) fn clear(&mut self) {
        let (analog_on, center) = (self.analog_on, self.center_hz);
        *self = Self::new();
        self.analog_on = analog_on;
        self.center_hz = center;
    }
}

pub(super) fn constellation(pts: &[C], range: f32) -> ImageOut {
    const N: usize = 128;
    let mut rgba = vec![0u8; N * N * 4];
    for px in rgba.chunks_exact_mut(4) {
        px.copy_from_slice(&[16, 20, 28, 255]);
    }
    for i in 0..N {
        for p in [i * N + N / 2, (N / 2) * N + i] {
            rgba[p * 4..p * 4 + 4].copy_from_slice(&[60, 64, 72, 255]);
        }
    }
    for v in pts.iter().take(20_000) {
        if !v.re.is_finite() || !v.im.is_finite() {
            continue;
        }
        let x = ((v.re / range + 1.0) * 0.5 * N as f32) as isize;
        let y = ((1.0 - v.im / range) * 0.5 * N as f32) as isize;
        if (0..N as isize).contains(&x) && (0..N as isize).contains(&y) {
            let p = (y as usize * N + x as usize) * 4;
            rgba[p..p + 4].copy_from_slice(&[240, 190, 90, 255]);
        }
    }
    ImageOut {
        key: "hdr_constellation".into(),
        title: "Constellation".into(),
        width: N as u32,
        height: N as u32,
        rgba,
        partial: true,
    }
}

impl Receiver for HdrReceiver {
    fn mode(&self) -> rusty_air_sdr_core::ModeId {
        ID
    }

    fn process(&mut self, iq: &[Complex32], out: &mut RxOutput) {
        let mut i = 0;
        while i < iq.len() {
            let k = (PIECE - self.inbuf.len()).min(iq.len() - i);
            self.inbuf.extend_from_slice(&iq[i..i + k]);
            i += k;
            if self.inbuf.len() == PIECE {
                let buf = std::mem::take(&mut self.inbuf);
                self.piece(&buf, out);
                self.inbuf = buf;
                self.inbuf.clear();
            }
        }
        if !self.pcm.is_empty() {
            push_audio(out, 48_000, 1, &self.pcm);
            self.pcm.clear();
        }
    }

    fn status(&self) -> RxStatus {
        RxStatus {
            locked: self.tel.state >= 2,
            level_db: self.tel.level_db,
            snr_db: (self.tel.state >= 2).then_some(self.tel.snr_db),
            text: summary(&self.tel, &self.view),
            decodes: self.decodes,
        }
    }

    fn reset(&mut self) {
        self.clear();
    }

    fn params(&self) -> Vec<Param> {
        vec![Param::bool(
            "analog",
            "Analog audio (the host station)",
            self.analog_on,
        )]
    }

    fn set_param(&mut self, key: &str, value: &str) -> Result<()> {
        match key {
            "analog" => {
                Param::bool("analog", "", false).kind.check(value)?;
                self.analog_on = value == "true";
                Ok(())
            }
            _ => Err(Error::Unsupported(format!("no setting \"{key}\""))),
        }
    }

    fn set_tuning(&mut self, center: f64, offset: f64) {
        let f = center + offset;
        if f.is_finite() {
            self.center_hz = f;
        }
    }
}
