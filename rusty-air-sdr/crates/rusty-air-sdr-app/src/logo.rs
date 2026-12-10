// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The logo of RustyAirSDR (`rusty-air-sdr/assets/logo.svg`): the icon of the
//! program window and the picture of the About window. The PNG file is in
//! the program, so no file is read when the program runs.

/// The logo, 256 x 256 pixels (`tools/make_logo.sh` makes it from the SVG).
const PNG: &[u8] = include_bytes!("../../../assets/logo-256.png");

/// The pixels of the logo: (RGBA bytes, width, height). `None` when the
/// file in the program is not a correct 8-bit RGBA picture.
fn pixels() -> Option<(Vec<u8>, u32, u32)> {
    let mut reader = png::Decoder::new(std::io::Cursor::new(PNG)).read_info().ok()?;
    let mut buf = vec![0; reader.output_buffer_size()?];
    let info = reader.next_frame(&mut buf).ok()?;
    if info.color_type != png::ColorType::Rgba || info.bit_depth != png::BitDepth::Eight {
        return None;
    }
    buf.truncate(info.buffer_size());
    Some((buf, info.width, info.height))
}

/// The icon of the program window.
pub fn window_icon() -> Option<egui::IconData> {
    let (rgba, width, height) = pixels()?;
    Some(egui::IconData { rgba, width, height })
}

/// The logo as a texture, made once for each egui context.
pub fn texture(ctx: &egui::Context) -> Option<egui::TextureHandle> {
    let id = egui::Id::unique("rustyairsdr-logo");
    if let Some(t) = ctx.data(|d| d.get_temp::<egui::TextureHandle>(id)) {
        return Some(t);
    }
    let (rgba, w, h) = pixels()?;
    let image = egui::ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba);
    let t = ctx.load_texture("rustyairsdr-logo", image, egui::TextureOptions::LINEAR);
    ctx.data_mut(|d| d.insert_temp(id, t.clone()));
    Some(t)
}

#[cfg(test)]
mod tests {
    #[test]
    fn the_logo_in_the_program_is_a_square_picture() {
        let (rgba, w, h) = super::pixels().expect("the logo decodes");
        assert_eq!((w, h), (256, 256));
        assert_eq!(rgba.len(), 256 * 256 * 4);
        // the corner is transparent (the background has round corners), the middle is not
        assert_eq!(rgba[3], 0);
        assert_eq!(rgba[(128 * 256 + 128) * 4 + 3], 255);
    }
}
