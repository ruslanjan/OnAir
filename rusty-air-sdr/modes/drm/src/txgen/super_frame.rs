// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Transmitter {
    /// Append one transmission super frame to `out`.
    pub fn super_frame(&mut self, out: &mut Vec<Complex32>) {
        let mode = self.cfg.mode;
        let e = mode == MODE_E;
        let mp = mode_params(mode);
        let l = self.l.clone();
        let w = l.width();
        let nsym = l.symbols();
        let mut grid = vec![Complex32::default(); nsym * w];
        for (s, ps) in l.pilots.iter().enumerate() {
            for p in ps {
                grid[s * w + (p.k - l.kmin) as usize] = p.r;
            }
        }
        for f in 0..l.frames {
            let mut fi = FacInfo {
                identity: if e { f as i32 } else { f.min(2) as i32 },
                mode_e: e as u8,
                occupancy: self.cfg.occupancy,
                interleaver: (!self.cfg.long_interleave) as i32,
                msc_mode: if (e && self.cfg.msc_qam == 16) || (!e && self.cfg.msc_qam == 64) {
                    0
                } else {
                    3
                },
                sdc_mode: self.cfg.sdc_mode,
                num_services_code: if self.data_len > 0 { 5 } else { 4 },
                ..Default::default()
            };
            fi.svc[0].id = self.cfg.service_id;
            fi.svc[0].language = self.cfg.language;
            fi.svc[0].descriptor = self.cfg.programme_type;
            fi.svc[1] = fi.svc[0];
            if self.data_len > 0 && f % 2 == 1 {
                fi.svc[0].id = self.cfg.service_id + 1;
                fi.svc[0].short_id = 1;
                fi.svc[0].data = 1;
                fi.svc[0].descriptor = 0;
                fi.svc[0].language = 0;
            }
            let mut bits = fac_build(&fi);
            scramble(&mut bits);
            let mut cells = Vec::new();
            self.fac.encode(&bits, &mut cells);
            for (i, &(s, k)) in l.fac_cells.iter().enumerate() {
                grid[(f * mp.ns + s) * w + (k - l.kmin) as usize] = cells[i];
            }
        }
        {
            let field = self.sdc_field();
            let mut bits = sdc_build_bits(0, &field, self.sdc_field_bytes);
            bits.resize(self.sdc.info_bits(), 0);
            scramble(&mut bits);
            let mut cells = Vec::new();
            self.sdc.encode(&bits, &mut cells);
            for (i, &(s, k)) in l.sdc_cells.iter().enumerate() {
                grid[s * w + (k - l.kmin) as usize] = cells[i];
            }
        }
        {
            let mut seq = Vec::with_capacity(l.n_sfa);
            for _ in 0..l.frames {
                let z = self.mux_frame();
                seq.extend_from_slice(&z);
            }
            let a = qam_norm(self.levels);
            if seq.len() < l.n_sfa {
                seq.push(Complex32::new(a, a));
            }
            if seq.len() < l.n_sfa {
                seq.push(Complex32::new(a, -a));
            }
            seq.resize(l.n_sfa, Complex32::default());
            for (i, &(s, k)) in l.msc_cells.iter().enumerate() {
                grid[s * w + (k - l.kmin) as usize] = seq[i];
            }
        }
        let (n, g) = (self.n, self.g);
        let mut bins = vec![Complex32::default(); n];
        out.reserve(nsym * (n + g));
        for s in 0..nsym {
            bins.iter_mut().for_each(|b| *b = Complex32::default());
            for k in l.kmin..=l.kmax {
                bins[k.rem_euclid(n as i32) as usize] = grid[s * w + (k - l.kmin) as usize];
            }
            self.fft.process(&mut bins);
            let sc = self.scale / n as f32;
            out.extend(bins[n - g..].iter().map(|v| v * sc));
            out.extend(bins.iter().map(|v| v * sc));
        }
        self.elapsed += l.frames as f64 * mp.frame_secs();
    }
}
