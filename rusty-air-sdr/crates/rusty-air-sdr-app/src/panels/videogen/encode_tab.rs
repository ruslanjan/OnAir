// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The tab "Sources and encoding": the input, the output, the encoding
//! settings and, on the right, the bitrate that the settings need.
use super::VideoGenPanel;
use super::persist::{FITS, OUTPUTS, PATTERNS};
use egui::{Color32, DragValue, Rect, Sense, Stroke, StrokeKind, Ui, pos2, vec2};
use rusty_air_sdr_videogen::generator::{AudioSource, Source};
use rusty_air_sdr_videogen::media::PICTURE_EXTENSIONS;
use rusty_air_sdr_videogen::mp2tone::MAX_TONE_HZ;
use rusty_air_sdr_videogen::output::{Output, is_multicast};
use rusty_air_sdr_videogen::params::{
    AUDIO_KBPS, Budget, FRAME_RATES, FrameTypes, Settings, TsContent, check_settings,
    effective_audio_kbps, estimate, fps_text, kbps_text, min_video_kbps, suggest_video_kbps,
};

const SIZES: [(i32, i32); 10] = [
    (320, 240),
    (352, 288),
    (640, 360),
    (640, 480),
    (720, 480),
    (720, 576),
    (960, 540),
    (1024, 576),
    (1280, 720),
    (1920, 1080),
];

fn help(ui: &mut Ui, text: &str) {
    ui.weak("(?)").on_hover_text(text);
}

fn row(ui: &mut Ui, label: &str, tip: &str, add: impl FnOnce(&mut Ui)) {
    ui.label(label);
    ui.horizontal(|ui| {
        add(ui);
        if !tip.is_empty() {
            help(ui, tip);
        }
    });
    ui.end_row();
}

fn combo<T: PartialEq + Copy>(ui: &mut Ui, id: &str, v: &mut T, list: &[(T, &str)]) {
    let text = list.iter().find(|x| x.0 == *v).map_or("", |x| x.1);
    egui::ComboBox::from_id_salt(id)
        .selected_text(text)
        .show_ui(ui, |ui| {
            for (val, name) in list {
                ui.selectable_value(v, *val, *name);
            }
        });
}

impl VideoGenPanel {
    pub(super) fn encode_tab(&mut self, ui: &mut Ui) {
        let locked = self.encoding();
        let budget = estimate(&self.cfg.enc);
        ui.horizontal_top(|ui| {
            ui.vertical(|ui| {
                ui.set_width((ui.available_width() - 310.0).clamp(360.0, 520.0));
                egui::ScrollArea::vertical()
                    .id_salt("vg-settings")
                    .max_height(560.0)
                    .show(ui, |ui| {
                        ui.add_enabled_ui(!locked, |ui| self.settings(ui));
                        if locked {
                            ui.weak("Stop the generator to change the settings.");
                        }
                    });
            });
            ui.separator();
            ui.vertical(|ui| {
                ui.set_width(290.0);
                estimate_panel(ui, &self.cfg.enc, &budget);
            });
        });
    }

    fn settings(&mut self, ui: &mut Ui) {
        let c = &mut self.cfg;
        egui::Grid::new("vg-basic").num_columns(2).show(ui, |ui| {
            row(ui, "Input", "Test generator: a moving test picture. Still picture: one picture, or a folder of pictures as a slideshow.", |ui| {
                combo(ui, "vg-src", &mut c.source, &[(Source::Generator, "Test generator"), (Source::Picture, "Still picture")]);
            });
            if c.source == Source::Generator {
                row(ui, "Pattern", "Test card: colour bars, a moving sweep and a chequerboard with a bouncing ball. A white bar grows along the bottom once a second.", |ui| {
                    combo(ui, "vg-pattern", &mut c.pattern, &PATTERNS);
                });
            } else {
                row(ui, "Picture", "A PNG, JPEG or BMP file, or a folder of them (shown in name order).", |ui| {
                    ui.add(egui::TextEdit::singleline(&mut c.path).desired_width(220.0));
                    if ui.button("File...").clicked()
                        && let Some(p) = crate::filedlg::FileDialog::new().add_filter("Pictures", &PICTURE_EXTENSIONS).pick_file()
                    {
                        c.path = p.to_string_lossy().to_string();
                    }
                    if ui.button("Folder...").clicked()
                        && let Some(p) = crate::filedlg::FileDialog::new().pick_folder()
                    {
                        c.path = p.to_string_lossy().to_string();
                    }
                });
                row(ui, "Picture fit", "Stretch fills the picture (shapes change). Letterbox keeps the whole source with black bars. Crop fills the picture and cuts the edges.", |ui| {
                    combo(ui, "vg-fit", &mut c.fit, &FITS);
                });
            }
            row(ui, "Resolution", "A smaller picture needs less bitrate and less processor time. 720x576 is standard definition in Europe; 1280x720 and 1920x1080 are HD.", |ui| {
                let e = &mut c.enc;
                egui::ComboBox::from_id_salt("vg-size").selected_text(format!("{}x{}", e.width, e.height)).show_ui(ui, |ui| {
                    for (w, h) in SIZES {
                        if ui.selectable_label((e.width, e.height) == (w, h), format!("{w}x{h}")).clicked() {
                            (e.width, e.height) = (w, h);
                        }
                    }
                });
                if self.advanced {
                    ui.add(DragValue::new(&mut e.width).range(16..=1920));
                    let name_lbl = ui.label("x");
                    ui.add(DragValue::new(&mut e.height).range(16..=1152)).labelled_by(name_lbl.id);
                    (e.width, e.height) = (e.width & !1, e.height & !1);
                }
            });
            row(ui, "Frame rate", "Lower rates need less data but look less smooth. Some equipment accepts only 25 fps (50 Hz countries) or 30 fps (60 Hz countries).", |ui| {
                egui::ComboBox::from_id_salt("vg-fps").selected_text(fps_text(c.enc.fps)).show_ui(ui, |ui| {
                    for f in FRAME_RATES {
                        ui.selectable_value(&mut c.enc.fps, f, fps_text(f));
                    }
                });
            });
        });
        ui.checkbox(&mut self.advanced, "Advanced").on_hover_text("Show the output, the sound and every encoding setting. Settings that are not shown keep their values.");
        if !self.advanced {
            return;
        }
        ui.separator();
        ui.strong("Output");
        egui::Grid::new("vg-out").num_columns(2).show(ui, |ui| {
            row(ui, "Output", "A file for the transmitter or a player, or transport stream packets sent in real time, 7 in each datagram (RTP: with a 12 byte header, payload type 33).", |ui| {
                combo(ui, "vg-output", &mut c.output, &OUTPUTS);
            });
            if c.output == Output::File {
                row(ui, "File", "An existing file is replaced.", |ui| {
                    ui.add(egui::TextEdit::singleline(&mut c.ts_path).desired_width(220.0));
                    if ui.button("Save as...").clicked()
                        && let Some(p) = crate::filedlg::FileDialog::new().add_filter("MPEG transport stream", &["ts"]).set_file_name("video.ts").save_file()
                    {
                        c.ts_path = p.to_string_lossy().to_string();
                    }
                });
                row(ui, "Length", "The length of the file. A file is written faster than real time.", |ui| {
                    ui.add(DragValue::new(&mut c.seconds).range(1.0..=86400.0).suffix(" s"));
                });
            } else {
                row(ui, "Address", "The receiving computer (for example 192.168.1.20), a multicast group (239.0.0.0 to 239.255.255.255) or 127.0.0.1 for this computer.", |ui| {
                    ui.add(egui::TextEdit::singleline(&mut c.host).desired_width(160.0));
                    let name_lbl = ui.label("port");
                    ui.add(DragValue::new(&mut c.port).range(1..=65535)).labelled_by(name_lbl.id);
                });
                if is_multicast(&c.host) {
                    row(ui, "TTL", "How many routers the multicast stream may cross; 1 keeps it on this network.", |ui| {
                        ui.add(DragValue::new(&mut c.ttl).range(1..=255));
                    });
                }
            }
            if c.source == Source::Picture {
                row(ui, "Seconds per picture", "A folder of pictures: how long each picture is shown.", |ui| {
                    ui.add(DragValue::new(&mut c.slide_seconds).range(0.5..=3600.0).speed(0.5));
                    ui.checkbox(&mut c.repeat, "Start again at the end");
                });
            }
        });
        ui.separator();
        ui.strong("Video");
        let e = &mut c.enc;
        egui::Grid::new("vg-video").num_columns(2).show(ui, |ui| {
            row(ui, "Video codec", "This port has one encoder, written in Rust: MPEG-2 video, which every DVB receiver decodes. It has no motion search, so a moving picture needs more bitrate than with the encoders of the C++ program.", |ui| {
                ui.label("MPEG-2");
            });
            row(ui, "Frame types", "I/P: an I-picture starts each GOP, and between them only the parts of the picture that changed are sent. I-only: every picture stands alone.", |ui| {
                combo(ui, "vg-frames", &mut e.frames, &[(FrameTypes::Ip, "I/P"), (FrameTypes::IOnly, "I-only")]);
            });
            row(ui, "GOP", "The time between sequence headers. A receiver can start or recover only there: a short GOP helps after a dropout.", |ui| {
                ui.add(DragValue::new(&mut e.gop_seconds).range(0.1..=10.0).speed(0.1).suffix(" s"));
            });
            row(ui, "Video bitrate", "Auto follows a rule of thumb for the resolution and the frame rate. The encoder keeps to the bitrate: with too few bits the picture becomes coarse, and then pictures are repeated.", |ui| {
                ui.checkbox(&mut e.auto_bitrate, "Auto");
                if e.auto_bitrate {
                    e.video_kbps = suggest_video_kbps(e);
                }
                let min = min_video_kbps(e);
                ui.add_enabled(!e.auto_bitrate, DragValue::new(&mut e.video_kbps).range(min..=100_000).speed(10).suffix(" kbit/s"));
            });
        });
        ui.separator();
        ui.strong("Audio");
        egui::Grid::new("vg-audio").num_columns(2).show(ui, |ui| {
            row(ui, "TS content", "With more than one audio track, each track carries the same sound on its own PID, to test receivers that offer a language choice.", |ui| {
                combo(ui, "vg-content", &mut e.content, &[(TsContent::VideoOnly, "Video only"), (TsContent::VideoAudio, "Video + audio"), (TsContent::VideoMultiAudio, "Video + 2 to 4 audio tracks")]);
                if e.content == TsContent::VideoMultiAudio {
                    ui.add(DragValue::new(&mut e.audio_tracks).range(2..=4).suffix(" tracks"));
                }
            });
            if e.content != TsContent::VideoOnly {
                row(ui, "Sound", "Silence, or a test tone at -20 dBFS.", |ui| {
                    combo(ui, "vg-sound", &mut c.audio, &[(AudioSource::Silence, "Silence"), (AudioSource::Tone, "Test tone")]);
                    if c.audio == AudioSource::Tone {
                        ui.add(DragValue::new(&mut c.tone_hz).range(20.0..=MAX_TONE_HZ).suffix(" Hz"));
                    }
                });
                row(ui, "Audio codec", "MPEG-1 Layer II at 48 kHz, which nearly every DVB receiver accepts.", |ui| {
                    ui.label("MPEG-1 Layer II, 48 kHz");
                });
                row(ui, "Channels", "", |ui| {
                    combo(ui, "vg-ch", &mut e.channels, &[(1, "Mono"), (2, "Stereo")]);
                });
                row(ui, "Audio bitrate", "For each track. Mono: 64 to 192 kbit/s. Stereo: 128 to 384 kbit/s.", |ui| {
                    e.audio_kbps = effective_audio_kbps(e);
                    let stereo = e.channels >= 2;
                    egui::ComboBox::from_id_salt("vg-akbps").selected_text(format!("{} kbit/s", e.audio_kbps)).show_ui(ui, |ui| {
                        for k in AUDIO_KBPS.into_iter().filter(|k| if stereo { *k >= 128 } else { *k <= 192 }) {
                            ui.selectable_value(&mut e.audio_kbps, k, format!("{k} kbit/s"));
                        }
                    });
                });
            }
        });
        ui.separator();
        ui.strong("Transport stream");
        egui::Grid::new("vg-ts").num_columns(2).show(ui, |ui| {
            row(ui, "TS mux rate", "The total rate of the stream: video, audio, tables, and null packets that fill it to a constant rate. Keep it at or below the net bitrate of the link. Auto uses the estimate plus 3 %.", |ui| {
                ui.checkbox(&mut e.auto_mux, "Auto");
                if e.auto_mux {
                    e.mux_kbps = estimate(e).suggested_mux;
                }
                ui.add_enabled(!e.auto_mux, DragValue::new(&mut e.mux_kbps).range(100..=200_000).speed(10).suffix(" kbit/s"));
            });
            row(ui, "Service ID", "The programme number in the PAT and the PMT, and the service ID in the SDT.", |ui| {
                ui.add(DragValue::new(&mut e.service_id).range(1..=65535));
            });
            row(ui, "Service name", "What a receiver shows in its channel list (SDT).", |ui| {
                ui.add(egui::TextEdit::singleline(&mut e.service_name).char_limit(60).desired_width(180.0));
            });
            row(ui, "Provider", "", |ui| {
                ui.add(egui::TextEdit::singleline(&mut e.provider).char_limit(60).desired_width(180.0));
            });
            row(ui, "PIDs", "Automatic: PMT 0x1000, video 0x100, audio 0x101 (more tracks follow). Set them yourself to test how a receiver handles particular PIDs.", |ui| {
                ui.checkbox(&mut e.auto_pids, "Automatic");
                if !e.auto_pids {
                    for (name, pid, max) in [("PMT", &mut e.pmt_pid, 0x1FFE), ("video", &mut e.video_pid, 0x1FFE), ("audio", &mut e.audio_pid, 0x1FFA)] {
                        let name_lbl = ui.label(name);
                        ui.add(DragValue::new(pid).range(0x20..=max).hexadecimal(4, false, true)).labelled_by(name_lbl.id);
                    }
                }
            });
        });
    }
}

/// The right side of the tab: what each part of the stream adds, and the bar of the mux rate.
fn estimate_panel(ui: &mut Ui, s: &Settings, b: &Budget) {
    ui.strong("Estimated bitrate");
    let rows = [
        ("Video", b.video, Color32::from_rgb(70, 130, 220)),
        ("Audio", b.audio, Color32::from_rgb(80, 180, 110)),
        (
            "PES and TS headers, PCR",
            b.pes_ts,
            Color32::from_rgb(210, 160, 60),
        ),
        ("PAT, PMT, SDT", b.psi_si, Color32::from_rgb(170, 110, 200)),
    ];
    egui::Grid::new("vg-estimate")
        .num_columns(2)
        .show(ui, |ui| {
            for (name, v, col) in rows {
                ui.horizontal(|ui| {
                    let (r, _) = ui.allocate_exact_size(vec2(10.0, 10.0), Sense::hover());
                    ui.painter().rect_filled(r, 2.0, col);
                    ui.label(name);
                });
                ui.label(kbps_text(v));
                ui.end_row();
            }
            ui.strong("Total");
            ui.strong(kbps_text(b.total));
            ui.end_row();
            ui.label("Suggested mux rate");
            ui.label(kbps_text(b.suggested_mux as f64));
            ui.end_row();
            ui.label("Mux rate used");
            ui.label(kbps_text(b.mux as f64));
            ui.end_row();
        });
    // the bar: how the mux rate is divided; the empty end is null packets
    let (rect, resp) = ui.allocate_exact_size(vec2(280.0, 18.0), Sense::hover());
    let p = ui.painter();
    p.rect_filled(rect, 3.0, ui.visuals().extreme_bg_color);
    let full = (b.mux as f64).max(1.0);
    let mut x = rect.left();
    for (_, v, col) in rows {
        let w = (v / full) as f32 * rect.width();
        let seg = Rect::from_min_max(
            pos2(x, rect.top()),
            pos2((x + w).min(rect.right()), rect.bottom()),
        );
        if seg.width() > 0.0 {
            p.rect_filled(seg, 0.0, col);
        }
        x += w;
    }
    let short = (b.mux as f64) < b.total;
    let outline = if short {
        Stroke::new(2.0, Color32::from_rgb(230, 60, 60))
    } else {
        Stroke::new(1.0, ui.visuals().weak_text_color())
    };
    p.rect_stroke(rect, 3.0, outline, StrokeKind::Inside);
    resp.on_hover_text("How the mux rate is divided. The empty part at the end is null packets. A red outline: the mux rate is lower than the streams need.");
    for w in check_settings(s, b) {
        ui.colored_label(ui.visuals().warn_fg_color, w);
    }
    ui.add_space(6.0);
    ui.weak("The suggested video bitrate is a rule of thumb: 0.32 bit for each pixel of each picture for MPEG-2, times 1.15 for I/P and 2.5 for I-only. A still picture needs much less.");
}
