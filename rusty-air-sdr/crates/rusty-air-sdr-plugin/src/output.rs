// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! What a plugin reported during one call, with a limit on each item. A
//! plugin cannot fill the memory of the program or put control characters
//! into the tables: text is cut and cleaned, counts are limited, numbers
//! that are not finite are dropped.

use rusty_air_sdr_core::{AudioBlock, Decode, ImageOut, ModeId, RxOutput, TableOut, TextOut};
use std::collections::BTreeMap;

pub const MAX_DECODES: usize = 256;
pub const MAX_FIELDS: usize = 32;
pub const MAX_CELL: usize = 512;
pub const MAX_KEY: usize = 64;
const MAX_TEXT_BYTES: usize = 64 << 10;
const MAX_AUDIO_SECONDS: usize = 2;
const MAX_TABLES: usize = 8;
const MAX_COLUMNS: usize = 24;
const MAX_ROWS: usize = 2000;
const MAX_IMAGES: usize = 4;
const MAX_IMAGE_SIDE: u32 = 4096;
pub const MAX_IMAGE_BYTES: usize = 4 << 20;
const MAX_LOG_LINES: usize = 20;

/// At most `max` bytes (on a character boundary), control characters as spaces.
pub fn clean(s: &str, max: usize) -> String {
    let mut end = s.len().min(max);
    while !s.is_char_boundary(end) {
        end -= 1;
    }
    s[..end]
        .chars()
        .map(|c| if c.is_control() { ' ' } else { c })
        .collect()
}

/// The output of a plugin instance that the receiver has not taken yet.
#[derive(Default)]
pub struct Pending {
    pub decodes: Vec<Decode>,
    open_decode: Option<Decode>,
    text: Vec<TextOut>,
    text_bytes: usize,
    audio: Vec<f32>,
    audio_rate: u32,
    tables: BTreeMap<String, TableOut>,
    changed: Vec<String>,
    images: Vec<ImageOut>,
    image_keys: Vec<String>,
    pub status: String,
    pub locked: bool,
    pub snr_db: Option<f32>,
    log_lines: usize,
    /// Items that were dropped because a limit was reached.
    pub dropped: u64,
}

impl Pending {
    pub fn decode_begin(&mut self, mode: ModeId, summary: &str) {
        self.open_decode = Some(Decode::new(mode, clean(summary, MAX_CELL)));
    }

    pub fn decode_field(&mut self, key: &str, value: &str) {
        if let Some(d) = &mut self.open_decode
            && d.fields.len() < MAX_FIELDS
        {
            d.fields.push((clean(key, MAX_KEY), clean(value, MAX_CELL)));
        }
    }

    pub fn decode_position(&mut self, lat: f64, lon: f64) {
        if let Some(d) = self.open_decode.take() {
            // `at` refuses a position that is not on the Earth
            self.open_decode = Some(d.at(lat, lon));
        }
    }

    pub fn decode_end(&mut self) {
        if let Some(d) = self.open_decode.take() {
            if self.decodes.len() < MAX_DECODES {
                self.decodes.push(d);
            } else {
                self.dropped += 1;
            }
        }
    }

    pub fn text(&mut self, channel: &str, text: &str) {
        if self.text_bytes + text.len() > MAX_TEXT_BYTES {
            self.dropped += 1;
            return;
        }
        self.text_bytes += text.len();
        let channel = if channel.is_empty() {
            "plugin".to_owned()
        } else {
            clean(channel, MAX_KEY)
        };
        // running text keeps its new lines, nothing else
        let text = text
            .chars()
            .map(|c| if c.is_control() && c != '\n' { ' ' } else { c })
            .collect();
        self.text.push(TextOut { channel, text });
    }

    /// Mono audio. A block with another rate than the block before it in the same call is dropped.
    pub fn audio(&mut self, samples: impl Iterator<Item = f32>, rate: u32) {
        if !(4000..=192_000).contains(&rate) || (!self.audio.is_empty() && rate != self.audio_rate)
        {
            self.dropped += 1;
            return;
        }
        self.audio_rate = rate;
        let room = (rate as usize * MAX_AUDIO_SECONDS).saturating_sub(self.audio.len());
        self.audio.extend(samples.take(room).map(|x| {
            if x.is_finite() {
                x.clamp(-1.0, 1.0)
            } else {
                0.0
            }
        }));
    }

    pub fn table_define(&mut self, key: &str, title: &str, columns: &str) {
        let key = clean(key, MAX_KEY);
        if !self.tables.contains_key(&key) && self.tables.len() >= MAX_TABLES {
            self.dropped += 1;
            return;
        }
        let columns = columns
            .split('\t')
            .take(MAX_COLUMNS)
            .map(|c| clean(c, MAX_KEY))
            .collect();
        let t = TableOut {
            key: key.clone(),
            title: clean(title, 128),
            columns,
            rows: Vec::new(),
        };
        self.tables.insert(key.clone(), t);
        self.changed.push(key);
    }

    /// A new row at the top of a table that was defined before.
    pub fn table_row(&mut self, key: &str, cells: &str) {
        let key = clean(key, MAX_KEY);
        let Some(t) = self.tables.get_mut(&key) else {
            self.dropped += 1;
            return;
        };
        let mut row: Vec<String> = cells
            .split('\t')
            .take(t.columns.len())
            .map(|c| clean(c, MAX_CELL))
            .collect();
        row.resize(t.columns.len(), String::new());
        t.rows.insert(0, row);
        t.rows.truncate(MAX_ROWS);
        self.changed.push(key);
    }

    pub fn table_clear(&mut self, key: &str) {
        let key = clean(key, MAX_KEY);
        if let Some(t) = self.tables.get_mut(&key) {
            t.rows.clear();
            self.changed.push(key);
        }
    }

    /// True when an image of this size is permitted (the host then reads the pixels).
    pub fn image_ok(&self, width: i32, height: i32) -> Option<usize> {
        let (w, h) = (u32::try_from(width).ok()?, u32::try_from(height).ok()?);
        let bytes = (w as usize).checked_mul(h as usize)?.checked_mul(4)?;
        (w > 0 && h > 0 && w <= MAX_IMAGE_SIDE && h <= MAX_IMAGE_SIDE && bytes <= MAX_IMAGE_BYTES)
            .then_some(bytes)
    }

    pub fn image(
        &mut self,
        key: &str,
        title: &str,
        width: u32,
        height: u32,
        rgba: Vec<u8>,
        partial: bool,
    ) {
        let key = clean(key, MAX_KEY);
        if !self.image_keys.contains(&key) {
            if self.image_keys.len() >= MAX_IMAGES {
                self.dropped += 1;
                return;
            }
            self.image_keys.push(key.clone());
        }
        self.images.retain(|i| i.key != key);
        self.images.push(ImageOut {
            key,
            title: clean(title, 128),
            width,
            height,
            rgba,
            partial,
        });
    }

    /// True when the plugin can write one more log line in this call.
    pub fn log_ok(&mut self) -> bool {
        self.log_lines += 1;
        self.log_lines <= MAX_LOG_LINES
    }

    /// Forgets the tables and the status (after a reset or a new start of the plugin).
    pub fn forget(&mut self) {
        *self = Pending {
            dropped: self.dropped,
            ..Pending::default()
        };
    }

    /// Moves what the plugin reported into the output of the receiver. Returns the count of decodes.
    pub fn drain_into(&mut self, out: &mut RxOutput) -> u64 {
        let n = self.decodes.len() as u64;
        out.decodes.append(&mut self.decodes);
        out.text.append(&mut self.text);
        self.text_bytes = 0;
        self.log_lines = 0;
        self.open_decode = None;
        out.images.append(&mut self.images);
        if !self.audio.is_empty() {
            let samples = std::mem::take(&mut self.audio);
            match &mut out.audio {
                Some(a) if a.rate == self.audio_rate && a.channels == 1 => {
                    a.samples.extend(samples)
                }
                _ => {
                    out.audio = Some(AudioBlock {
                        rate: self.audio_rate,
                        channels: 1,
                        samples,
                    })
                }
            }
        }
        // each changed table one time, in the order in which the plugin changed them
        let changed = std::mem::take(&mut self.changed);
        for (i, key) in changed.iter().enumerate() {
            if !changed[..i].contains(key)
                && let Some(t) = self.tables.get(key)
            {
                out.tables.push(t.clone());
            }
        }
        n
    }
}
