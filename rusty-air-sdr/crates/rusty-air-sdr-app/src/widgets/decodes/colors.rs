// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The colours of the mode groups (the mode column of the table, the mode list).

use egui::Color32;

/// The accent of each group of the mode list, in `rusty_air_sdr_core::GROUPS` order
/// (`kGroupCols` of the C++ app's `app/ui/mode_table.cpp`).
const GROUP_COLORS: [(u8, u8, u8); 36] = [
    (95, 196, 221),
    (115, 201, 163),
    (152, 179, 245),
    (135, 176, 237),
    (237, 155, 151),
    (170, 181, 251),
    (119, 189, 238),
    (207, 160, 222),
    (203, 170, 237),
    (209, 151, 205),
    (231, 161, 205),
    (182, 168, 239),
    (163, 166, 236),
    (200, 170, 239),
    (201, 157, 221),
    (149, 196, 133),
    (236, 157, 136),
    (180, 187, 111),
    (99, 200, 194),
    (99, 194, 175),
    (104, 205, 212),
    (118, 203, 172),
    (96, 193, 213),
    (226, 154, 196),
    (226, 162, 214),
    (225, 147, 177),
    (236, 153, 166),
    (204, 177, 116),
    (205, 167, 112),
    (201, 187, 123),
    (175, 181, 188),
    (168, 175, 181),
    (182, 187, 195),
    (169, 178, 219),
    (233, 163, 101),
    (147, 191, 179),
];

/// The colour of a group heading, darker on the light theme.
pub fn group_color(group: &str, dark: bool) -> Color32 {
    let i = rusty_air_sdr_modes::registry::group_index(group);
    let (r, g, b) = GROUP_COLORS.get(i).copied().unwrap_or((170, 170, 170));
    if dark {
        Color32::from_rgb(r, g, b)
    } else {
        Color32::from_rgb(r / 2, g / 2, b / 2)
    }
}

/// A colour per mode: the colour of its group (like the C++ app's mode list).
pub fn mode_color(m: rusty_air_sdr_core::ModeId, dark: bool) -> Color32 {
    group_color(
        rusty_air_sdr_modes::registry::info(m).map_or("", |i| i.group),
        dark,
    )
}
