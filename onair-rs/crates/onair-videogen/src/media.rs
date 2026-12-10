// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Picture files of the generator: PNG, JPEG and BMP through the `image` crate, and the files of a folder.
use std::path::Path;

/// The picture formats this build reads.
pub const PICTURE_EXTENSIONS: [&str; 4] = ["png", "jpg", "jpeg", "bmp"];

/// True when the file name has the extension of a picture this build reads.
pub fn is_picture(path: &str) -> bool {
    Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| PICTURE_EXTENSIONS.contains(&e.to_ascii_lowercase().as_str()))
}

/// The pictures of a folder, sorted by name (not case sensitive); a file gives just itself; empty when nothing fits.
pub fn list_pictures(path: &str) -> Vec<String> {
    if path.is_empty() {
        return Vec::new();
    }
    let p = Path::new(path);
    if p.is_dir() {
        let mut out: Vec<String> = std::fs::read_dir(p)
            .into_iter()
            .flatten()
            .flatten()
            .filter(|e| e.file_type().is_ok_and(|t| t.is_file()))
            .filter_map(|e| e.path().to_str().map(str::to_string))
            .filter(|f| is_picture(f))
            .collect();
        let key = |x: &String| {
            Path::new(x)
                .file_name()
                .map(|n| n.to_string_lossy().to_lowercase())
                .unwrap_or_default()
        };
        out.sort_by_key(key);
        out
    } else if p.exists() {
        vec![path.to_string()]
    } else {
        Vec::new()
    }
}

/// The most pixels of a picture file that is read (a safeguard against a file that asks for all the memory).
const MAX_PIXELS: u64 = 64_000_000;

/// A picture file as (width, height, RGBA with straight alpha).
pub fn load_picture(path: &str) -> Result<(usize, usize, Vec<u8>), String> {
    let mut reader = image::ImageReader::open(path)
        .and_then(|r| r.with_guessed_format())
        .map_err(|e| format!("Cannot read {path}: {e}"))?;
    let mut limits = image::Limits::default();
    limits.max_alloc = Some(MAX_PIXELS * 4);
    reader.limits(limits);
    let img = reader
        .decode()
        .map_err(|e| format!("Cannot read {path}: {e}"))?
        .into_rgba8();
    let (w, h) = (img.width() as usize, img.height() as usize);
    if w == 0 || h == 0 {
        return Err(format!("{path} is an empty picture."));
    }
    Ok((w, h, img.into_raw()))
}
