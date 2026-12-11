// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! `--screenshot <path.png>`: render some frames, save one as PNG, quit.
//! For checking the look under xvfb.

use egui::{ColorImage, Context, ViewportCommand};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

/// Set when the screenshot could not be saved (main returns an error code).
pub static FAILED: AtomicBool = AtomicBool::new(false);

pub struct Shot {
    path: PathBuf,
    after_frames: u64,
    frames: u64,
    requested: bool,
    image: Arc<Mutex<Option<Arc<ColorImage>>>>,
}

impl Shot {
    pub fn new(path: PathBuf, after_frames: u64) -> Self {
        Shot {
            path,
            after_frames: after_frames.max(1),
            frames: 0,
            requested: false,
            image: Arc::default(),
        }
    }

    /// Call once at the end of each frame.
    pub fn tick(&mut self, ctx: &Context) {
        self.frames += 1;
        ctx.request_repaint();
        if !self.requested && self.frames >= self.after_frames {
            let slot = Arc::clone(&self.image);
            ctx.request_screenshot(move |img| {
                if let Ok(mut s) = slot.lock() {
                    *s = Some(img);
                }
            });
            self.requested = true;
        }
        let img = self.image.lock().ok().and_then(|mut s| s.take());
        if let Some(img) = img {
            match save_png(&self.path, &img) {
                Ok(()) => println!(
                    "screenshot saved: {} ({}x{})",
                    self.path.display(),
                    img.width(),
                    img.height()
                ),
                Err(e) => {
                    eprintln!("screenshot failed: {e}");
                    FAILED.store(true, Ordering::Relaxed);
                }
            }
            ctx.send_viewport_cmd(ViewportCommand::Close);
        } else if self.requested && self.frames > self.after_frames + 600 {
            eprintln!("screenshot failed: no image after 600 frames");
            FAILED.store(true, Ordering::Relaxed);
            ctx.send_viewport_cmd(ViewportCommand::Close);
        }
    }
}

/// Save an image as 8-bit RGBA PNG.
pub fn save_png(path: &Path, img: &ColorImage) -> Result<(), String> {
    let f = std::fs::File::create(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut enc = png::Encoder::new(
        std::io::BufWriter::new(f),
        img.width() as u32,
        img.height() as u32,
    );
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    let mut w = enc.write_header().map_err(|e| e.to_string())?;
    w.write_image_data(img.as_raw())
        .map_err(|e| e.to_string())?;
    w.finish().map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;
    use egui::Color32;

    #[test]
    fn png_round_trip() {
        let path = std::env::temp_dir().join(format!("rusty-air-sdr-shot-test-{}.png", std::process::id()));
        let img = ColorImage::new(
            [3, 2],
            vec![
                Color32::RED,
                Color32::GREEN,
                Color32::BLUE,
                Color32::WHITE,
                Color32::BLACK,
                Color32::RED,
            ],
        );
        save_png(&path, &img).unwrap();
        let dec = png::Decoder::new(std::io::BufReader::new(std::fs::File::open(&path).unwrap()));
        let mut r = dec.read_info().unwrap();
        let mut buf = vec![0; r.output_buffer_size().unwrap()];
        let info = r.next_frame(&mut buf).unwrap();
        assert_eq!((info.width, info.height), (3, 2));
        assert_eq!(&buf[..4], &[255, 0, 0, 255]);
        let _ = std::fs::remove_file(&path);
        assert!(save_png(Path::new("/nonexistent-dir/x.png"), &img).is_err());
    }
}
