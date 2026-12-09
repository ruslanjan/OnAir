// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl Default for CarrierCfg {
    fn default() -> Self {
        CarrierCfg {
            step_hz: 12_500.0,
            grid_origin_hz: 0.0,
            on_db: 9.0,
            off_db: 5.0,
            hold_sec: 8.0,
            debounce_sec: 0.3,
            min_snr_db: 0.0,
            max_carriers: 8,
            avg_sec: 0.1,
            skirt_db: 30.0,
            edge_frac: 0.04,
            local_cells: 12,
            floor_sec: 1.0,
            merge_split: true,
            track_drift: true,
            reject_tones: false,
            prior_hz: Vec::new(),
            prior_db: 3.0,
            prior_only: false,
        }
    }
}

impl Default for CarrierFinder {
    fn default() -> Self {
        CarrierFinder {
            cfg: CarrierCfg::default(),
            rate: 0.0,
            noise_db: -200.0,
            nfft: 0,
            fill: 0,
            n_avg: 0,
            avg_target: 1,
            win: Vec::new(),
            acc: Vec::new(),
            buf: Vec::new(),
            work: Vec::new(),
            fft: None,
            trk: Vec::new(),
            cars: Vec::new(),
            removed: Vec::new(),
            floor_db: Vec::new(),
            floor_kmin: 0,
            excl: Vec::new(),
            next_id: 1,
            cap: 0,
            keep: 0,
            updates: 0,
            noise_init: false,
        }
    }
}

pub(super) fn db(p: f64) -> f64 {
    10.0 * p.max(1e-20).log10()
}

pub(super) fn lin(d: f64) -> f64 {
    10f64.powf(d / 10.0)
}

impl CarrierFinder {
    pub fn new(span_rate: f64, cfg: CarrierCfg) -> CarrierFinder {
        let mut f = CarrierFinder::default();
        f.configure(span_rate, cfg);
        f
    }
    pub fn configure(&mut self, span_rate: f64, cfg: CarrierCfg) {
        self.rate = if span_rate.is_finite() && span_rate > 0.0 {
            span_rate
        } else {
            0.0
        };
        self.cfg = cfg;
        self.cfg.step_hz = if self.cfg.step_hz.is_finite() && self.cfg.step_hz > 1.0 {
            self.cfg.step_hz
        } else {
            12_500.0
        };
        if self.rate <= 0.0 {
            self.nfft = 0;
            self.fft = None;
            self.reset();
            return;
        }
        // about 24 bins across a raster cell
        let want = self.rate / (self.cfg.step_hz / 24.0).max(1.0);
        let mut n = 256;
        while (n as f64) < want && n < 65_536 {
            n <<= 1;
        }
        self.nfft = n;
        self.win = (0..n)
            .map(|i| 0.5 - 0.5 * (std::f64::consts::TAU * (i as f64 + 0.5) / n as f64).cos() as f32)
            .collect();
        self.fft = Some(FftPlanner::new().plan_fft_forward(n));
        self.avg_target = ((self.cfg.avg_sec * self.rate / n as f64).round() as usize).max(2);
        self.reset();
    }
    /// Forget the carriers and the averages.
    pub fn reset(&mut self) {
        self.acc = vec![0.0; self.nfft];
        self.buf = vec![Complex32::default(); self.nfft];
        self.work = vec![Complex32::default(); self.nfft];
        self.fill = 0;
        self.n_avg = 0;
        self.trk.clear();
        self.cars.clear();
        self.removed.clear();
        self.noise_db = -200.0;
        self.noise_init = false;
        self.floor_db.clear();
    }
    pub fn cfg(&self) -> &CarrierCfg {
        &self.cfg
    }
    pub fn rate(&self) -> f64 {
        self.rate
    }
    /// The reported carriers, lowest frequency first.
    pub fn carriers(&self) -> &[Carrier] {
        &self.cars
    }
    /// The ids of carriers removed since the last call.
    pub fn take_removed(&mut self) -> Vec<u32> {
        std::mem::take(&mut self.removed)
    }
    /// Noise floor of the span, dB full scale per cell.
    pub fn noise_db(&self) -> f64 {
        self.noise_db
    }
    /// Spectrum estimates so far.
    pub fn updates(&self) -> u64 {
        self.updates
    }
    /// A lower cap than `max_carriers` (0: `max_carriers`).
    pub fn set_cap(&mut self, n: usize) {
        self.cap = n;
    }
    pub fn cap(&self) -> usize {
        if self.cap > 0 && self.cap < self.cfg.max_carriers {
            self.cap
        } else {
            self.cfg.max_carriers
        }
    }
    /// This carrier is never pushed out by the cap (0: none).
    pub fn set_keep(&mut self, id: u32) {
        self.keep = id;
    }
    pub fn set_priors(&mut self, hz: Vec<f64>, only: bool) {
        self.cfg.prior_hz = hz;
        self.cfg.prior_only = only;
    }
    pub fn set_max_carriers(&mut self, n: usize) {
        self.cfg.max_carriers = n.max(1);
    }
    pub fn set_thresholds(
        &mut self,
        on_db: f64,
        off_db: f64,
        min_snr_db: f64,
        debounce_sec: f64,
        hold_sec: f64,
    ) {
        self.cfg.on_db = on_db;
        self.cfg.off_db = off_db.min(on_db - 0.5);
        self.cfg.min_snr_db = min_snr_db;
        self.cfg.debounce_sec = debounce_sec.max(0.0);
        self.cfg.hold_sec = hold_sec.max(0.0);
    }
    /// Parts of the span with something wide in them (a TV channel), (low,
    /// high) Hz from the centre: not searched, not in the noise floor.
    pub fn set_exclusions(&mut self, zones: Vec<(f64, f64)>) {
        self.excl = zones;
    }
    /// Stop tracking a carrier (no removal report). False if not tracked.
    pub fn forget(&mut self, id: u32) -> bool {
        if let Some(i) = self.trk.iter().position(|t| t.reported && t.c.id == id) {
            self.trk.remove(i);
            self.cars.retain(|c| c.id != id);
            true
        } else {
            false
        }
    }
    /// The radio moved by `delta_hz`: every tracked carrier moves by
    /// `-delta_hz` (same id); the ones that left the span are removed. The
    /// averages and the noise floor start again.
    pub fn shift(&mut self, delta_hz: f64) {
        if self.rate <= 0.0 {
            return;
        }
        let step = self.cfg.step_hz;
        let half = self.rate / 2.0 * (1.0 - self.cfg.edge_frac) - step / 2.0;
        let g = self.cfg.grid_origin_hz;
        let mut i = self.trk.len();
        while i > 0 {
            i -= 1;
            let t = &mut self.trk[i];
            t.c.hz -= delta_hz;
            t.c.cell_hz = g + ((t.c.hz - g) / step).round() * step;
            if t.c.cell_hz.abs() > half {
                if t.reported {
                    self.removed.push(t.c.id);
                }
                self.trk.remove(i);
            }
        }
        // two carriers in one cell: the older one stays
        let mut i = 0;
        while i < self.trk.len() {
            let mut j = self.trk.len();
            while j > i + 1 {
                j -= 1;
                if (self.trk[j].c.cell_hz - self.trk[i].c.cell_hz).abs() < 1.0 {
                    if self.trk[j].reported {
                        self.removed.push(self.trk[j].c.id);
                    }
                    self.trk.remove(j);
                }
            }
            i += 1;
        }
        self.acc.iter_mut().for_each(|v| *v = 0.0);
        self.fill = 0;
        self.n_avg = 0;
        self.floor_db.clear();
        self.noise_init = false;
        self.publish();
    }
    pub fn feed(&mut self, x: &[Complex32]) {
        let Some(fft) = self.fft.clone() else {
            return;
        };
        let n = self.nfft;
        let mut i = 0;
        while i < x.len() {
            let take = (x.len() - i).min(n - self.fill);
            self.buf[self.fill..self.fill + take].copy_from_slice(&x[i..i + take]);
            self.fill += take;
            i += take;
            if self.fill == n {
                for k in 0..n {
                    let v = self.buf[k] * self.win[k];
                    // a NaN or an infinity from the source must not poison the averages
                    self.work[k] = if v.re.is_finite() && v.im.is_finite() {
                        v
                    } else {
                        Complex32::default()
                    };
                }
                fft.process(&mut self.work);
                for (a, w) in self.acc.iter_mut().zip(&self.work) {
                    *a += (w.re * w.re + w.im * w.im) as f64;
                }
                self.fill = 0;
                self.n_avg += 1;
                if self.n_avg >= self.avg_target {
                    self.update();
                    self.acc.iter_mut().for_each(|v| *v = 0.0);
                    self.n_avg = 0;
                }
            }
        }
    }
    pub(super) fn publish(&mut self) {
        self.cars = self
            .trk
            .iter()
            .filter(|t| t.reported)
            .map(|t| t.c.clone())
            .collect();
        self.cars.sort_by(|a, b| a.hz.total_cmp(&b.hz));
    }
}
