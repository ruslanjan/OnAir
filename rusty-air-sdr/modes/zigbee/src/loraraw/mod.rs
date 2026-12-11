// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! LoRa (raw): plain point-to-point LoRa frames as bytes, with the spreading factor and bandwidth set or searched. The LoRa PHY
//! is the one of the mesh modes (rusty-air-sdr-mode-mesh, after tapparelj/gr-lora_sdr). Port of core/src/loraraw/loraraw_rx.cpp and
//! loraraw_gen.cpp.

pub mod rx;
pub mod testsig;

#[cfg(test)]
mod tests;
