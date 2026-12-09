// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

// Mode S uplink receiver (C++ `uplink_rx.cpp`): the interrogations ground radars and ACAS aircraft send on 1030 MHz.
//
// Pulses are cut from the envelope (runs over a threshold 3.5 sigma over the noise, short dips merged, edges at half
// amplitude), then grouped from each candidate P1:
// * Mode A/C: P3 8 us (A) or 21 us (C) after P1 at the same level; P2 2 us after P1 is the sidelobe suppression
//   pulse: none or well below P1 is the main beam, P2 at P1 or above a sidelobe. A P4 2 us after P3 makes it an
//   intermode all-call (1.6 us: A/C/S, 0.8 us: A/C only).
// * Mode S: P2 2 us after P1 at P1's level, then P6 from 3.5 us, 16.25 or 30.25 us long. The sync phase reversal
//   1.25 us into P6 is found to a fraction of a sample, every 0.25 us chip after it is compared in phase with the
//   one before (DPSK, 4 Mchip/s) with the carrier offset taken out (squared chip products), 56 or 112 bits. A P5
//   over the sync reversal (sidelobe) hides it: counted, not decoded.

use super::*;

impl UplinkRx {
    pub(super) fn tables(&mut self, out: &mut RxOutput) {
        let now = self.time_sec();
        let ints = self.interrogators();
        let rate_of = |k: i32, ints: &BTreeMap<i32, IntState>| {
            ints.get(&k)
                .map(|s| s.recent.iter().filter(|&&t| t >= now - 10.0).count() as f32 / 10.0)
                .unwrap_or(0.0)
        };
        let keys: Vec<i32> = self.ints.keys().copied().collect();
        let rows = ints
            .iter()
            .zip(keys)
            .map(|(i, k)| {
                let name = match i.kind {
                    1 => "Mode A/C".to_owned(),
                    2 => "intermode all-calls".to_owned(),
                    _ => key_text(k),
                };
                vec![
                    name,
                    match i.kind {
                        0 => "Mode S",
                        1 => "Mode A/C",
                        _ => "Mode A/C/S",
                    }
                    .to_owned(),
                    i.count.to_string(),
                    i.all_calls.to_string(),
                    i.roll_calls.to_string(),
                    i.mode_a.to_string(),
                    i.mode_c.to_string(),
                    i.intermode.to_string(),
                    i.sidelobe.to_string(),
                    format!("{:.1}", rate_of(k, &self.ints)),
                    if i.period_sec > 0.0 {
                        format!("{:.2}", i.period_sec)
                    } else {
                        "-".into()
                    },
                    format!("{:.1}", i.level_db),
                    format!("{:.1}", now - i.last_sec),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "interrogators".into(),
            title: "Interrogators".into(),
            columns: [
                "Interrogator",
                "Type",
                "Count",
                "All-calls",
                "Roll-calls",
                "Mode A",
                "Mode C",
                "Intermode",
                "Sidelobe",
                "Rate /s",
                "Rotation s",
                "Level dBFS",
                "Age s",
            ]
            .map(String::from)
            .to_vec(),
            rows,
        });
        let rows = self
            .aircraft()
            .iter()
            .take(400)
            .map(|a| {
                let ufs: Vec<String> =
                    a.uf.iter()
                        .enumerate()
                        .filter(|x| *x.1 > 0)
                        .map(|(u, n)| format!("UF{u}x{n}"))
                        .collect();
                vec![
                    format!("{:06X}", a.addr),
                    a.count.to_string(),
                    ufs.join(" "),
                    a.registers.join(" "),
                    a.interrogators.clone(),
                    if a.confirmed { "yes" } else { "once" }.to_owned(),
                    format!("{:.1}", a.level_db),
                    format!("{:.1}", now - a.last_sec),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "aircraft".into(),
            title: "Aircraft interrogated".into(),
            columns: [
                "Address",
                "Count",
                "Formats",
                "Registers asked",
                "Interrogators",
                "Confirmed",
                "Level dBFS",
                "Age s",
            ]
            .map(String::from)
            .to_vec(),
            rows,
        });
        let rows = self
            .tcas
            .iter()
            .rev()
            .take(100)
            .map(|t| {
                vec![
                    format!("{:.3}", t.sec),
                    format!("UF{}", t.uf),
                    if t.from != 0 {
                        format!("{:06X}", t.from)
                    } else {
                        String::new()
                    },
                    format!("{:06X}", t.to),
                    t.text.clone(),
                ]
            })
            .collect();
        out.tables.push(TableOut {
            key: "tcas".into(),
            title: "TCAS / ACAS".into(),
            columns: ["Time s", "Format", "From", "To", "Message"]
                .map(String::from)
                .to_vec(),
            rows,
        });
        let c = &self.counts;
        let mut rows = vec![
            vec!["Mode S decoded".into(), c.mode_s.to_string()],
            vec!["Mode S not decoded".into(), c.bad.to_string()],
            vec!["Mode S sidelobe (P5)".into(), c.mode_s_sidelobe.to_string()],
            vec!["Mode A".into(), c.mode_a.to_string()],
            vec!["Mode C".into(), c.mode_c.to_string()],
            vec![
                "Mode A/C sidelobe (suppressed)".into(),
                c.mode_ac_sidelobe.to_string(),
            ],
            vec!["Intermode A/C/S".into(), c.intermode_acs.to_string()],
            vec!["Intermode A/C only".into(), c.intermode_ac.to_string()],
            vec!["Pulses (P1 candidates)".into(), c.pulses.to_string()],
            vec!["Noise dBFS".into(), format!("{:.1}", self.noise_db())],
            vec![
                "Mean carrier offset Hz".into(),
                format!("{:.0}", self.mean_cfo()),
            ],
        ];
        for (u, n) in c.uf.iter().enumerate() {
            if *n > 0 {
                rows.push(vec![format!("UF{u}"), n.to_string()]);
            }
        }
        out.tables.push(TableOut {
            key: "counts".into(),
            title: "Counts".into(),
            columns: vec!["What".into(), "Count".into()],
            rows,
        });
    }
}
