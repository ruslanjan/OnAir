// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The gain stages of the RX888 MkII one by one. The HF input has the
//! attenuator and the IF amplifier; the VHF input has the tuner's LNA with
//! its mixer and the tuner's VGA. The list follows the input in use.

use super::*;

impl Rx888Source {
    /// The settings in use: the stages set one by one, else the split of the gain.
    pub fn gains_in_use(&self) -> Gains {
        self.stages
            .unwrap_or_else(|| gains(self.cfg.gain, self.cfg.hf_att))
    }

    /// The IF amplifier's table position of the value sent to the radio.
    fn if_index(ad8340: u16) -> i32 {
        if ad8340 & 0x80 != 0 {
            i32::from(ad8340 & 0x7f) - 3 + SWEET
        } else {
            i32::from(ad8340) - 1
        }
    }

    pub(super) fn stage_list(&self) -> Vec<GainStage> {
        let g = self.gains_in_use();
        let st =
            |key, label, max, step, unit, v| GainStage::new(key, label, (0.0, max), step, unit, v);
        if self.cfg.vhf_for(self.center.max(0.0)) {
            vec![
                st("rx888.lna", "LNA + mixer", 28.0, 1.0, "", f32::from(g.lna)),
                st("rx888.vga", "VGA", 15.0, 1.0, "", f32::from(g.vga)),
            ]
        } else {
            let top = (AD8340_STEPS - 1) as f32;
            vec![
                st(
                    "rx888.att",
                    "Attenuator",
                    31.5,
                    0.5,
                    "dB",
                    f32::from(g.dat31) / 2.0,
                ),
                st(
                    "rx888.if",
                    "IF gain",
                    top,
                    1.0,
                    "",
                    Self::if_index(g.ad8340) as f32,
                ),
            ]
        }
    }

    /// Sets one stage of the input in use; the others keep their values.
    pub(super) fn set_stage(&mut self, key: &str, value: f32) -> Result<()> {
        let stages = self.stage_list();
        let Some(st) = stages.iter().find(|s| s.key == key) else {
            return Err(Error::Unsupported(format!(
                "RX888 MkII: gain stage {key} is not on this input"
            )));
        };
        let v = st.snap(value);
        let mut g = self.gains_in_use();
        match key {
            "rx888.lna" => g.lna = v as u16,
            "rx888.vga" => g.vga = v as u16,
            "rx888.att" => g.dat31 = (v * 2.0).round() as u16,
            _ => {
                g.if_index = v as i32;
                g.ad8340 = if g.if_index > SWEET {
                    0x80 | (g.if_index - SWEET + 3)
                } else {
                    g.if_index + 1
                } as u16;
            }
        }
        let before = self.stages.replace(g);
        self.apply().inspect_err(|_| self.stages = before)
    }
}
