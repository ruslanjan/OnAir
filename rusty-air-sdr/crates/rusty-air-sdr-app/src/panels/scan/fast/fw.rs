// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! "HackRF firmware sweep" of the Sweep tab: the receiver stops, a thread
//! opens the HackRF in the sweep mode of its firmware and gives the blocks
//! to a scan tap of its own ([`rusty_air_sdr_scan::fastscan::run_firmware_sweep`]).
//! When the sweep ends the receiver starts again. When the radio does not
//! open in the sweep mode (old firmware, busy), the normal sweep runs.

use super::*;
use rusty_air_sdr_core::Complex32;
use rusty_air_sdr_scan::fastscan::{FastScanTap, SweepBlocks, firmware_sweep_applies, plan_firmware_sweep, run_firmware_sweep};
use rusty_air_sdr_sdr::args::Args;
use rusty_air_sdr_sdr::hackrf::RxConfig;
use rusty_air_sdr_sdr::hackrf::sweep::{HackRfSweep, SweepConfig};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;

/// How long the thread tries to open the radio (the receiver lets it go).
const OPEN_WAIT: Duration = Duration::from_secs(3);

/// A firmware sweep that runs.
pub(super) struct FwRun {
    pub handle: FastScanHandle,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<Result<(), String>>>,
    /// The scan to start on the receiver when the radio does not sweep.
    pub fallback: FastScanStart,
    /// The sweep got blocks from the radio.
    ran: Arc<AtomicBool>,
}

impl FwRun {
    /// The user stopped the sweep.
    pub fn cancel(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

impl Drop for FwRun {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}

struct Blocks {
    sw: HackRfSweep,
    ran: Arc<AtomicBool>,
}

impl SweepBlocks for Blocks {
    fn next_block(&mut self, wait: Duration) -> Result<Option<(f64, Vec<Complex32>)>, String> {
        let b = self.sw.next(wait).map_err(|e| e.to_string())?;
        if b.is_some() {
            self.ran.store(true, Ordering::Relaxed);
        }
        Ok(b)
    }
}

/// The driver arguments when the source is a HackRF.
pub(super) fn hackrf_args(source: Option<&SourceKind>) -> Option<&str> {
    match source {
        Some(SourceKind::Device { driver, args }) if driver == "hackrf" => Some(args),
        _ => None,
    }
}

impl FastPanel {
    /// Start `s` as a firmware sweep when the box is on and the radio and
    /// the range permit it. False: the caller starts the normal sweep.
    pub(super) fn start_fw(&mut self, cx: &mut PanelCtx<'_>, s: &FastScanStart) -> bool {
        if !self.saved.fw_sweep || !firmware_sweep_applies(s) {
            return false;
        }
        let Some(args) = hackrf_args(cx.source).map(str::to_owned) else { return false };
        let Some((plan, f)) = plan_firmware_sweep(s) else { return false };
        let a = Args::parse(&args);
        let gain = RxConfig::from_args(&a, 20e6).ok().and_then(|c| c.gain).unwrap_or_else(|| rusty_air_sdr_sdr::gain::gain_for_total(40, false));
        let cfg = SweepConfig::linear(plan.lo_mhz, plan.hi_mhz, gain);
        #[cfg(test)]
        if cfg.gain.amp || crate::hw_guard::unsafe_args(&args) {
            crate::hw_guard::refuse("a firmware sweep with the amp or the bias-tee on");
        }
        let (mut tap, handle) = FastScanTap::new();
        handle.start(f);
        let before = rusty_air_sdr_engine::Tuning {
            mode: cx.mode,
            center: cx.center,
            offset: cx.offset,
            source_rate: 0.0,
            channel_rate: 0.0,
            dc_shift: 0.0,
        };
        let stop = Arc::new(AtomicBool::new(false));
        let ran = Arc::new(AtomicBool::new(false));
        let (st, rn) = (stop.clone(), ran.clone());
        let thread = std::thread::Builder::new()
            .name("fw-sweep".into())
            .spawn(move || {
                let t0 = Instant::now();
                let sw = loop {
                    match HackRfSweep::open(&a, &cfg) {
                        Ok(sw) => break sw,
                        Err(e) if t0.elapsed() > OPEN_WAIT || st.load(Ordering::Relaxed) => return Err(e.to_string()),
                        Err(_) => std::thread::sleep(Duration::from_millis(200)),
                    }
                };
                run_firmware_sweep(&mut tap, &mut Blocks { sw, ran: rn }, before, &st)
            })
            .ok();
        let Some(thread) = thread else { return false };
        // the receiver lets the radio go
        cx.requests.commands.push(rusty_air_sdr_engine::Command::Stop);
        self.fw = Some(FwRun { handle, stop, thread: Some(thread), fallback: s.clone(), ran });
        self.msg = "HackRF firmware sweep (receive only).".into();
        true
    }

    /// The firmware sweep ended: start the receiver again (and the normal
    /// sweep when the radio did not sweep).
    pub(super) fn poll_fw(&mut self, cx: &mut PanelCtx<'_>) {
        let done = self.fw.as_ref().is_some_and(|f| f.thread.as_ref().is_none_or(|t| t.is_finished()));
        if !done {
            return;
        }
        let Some(mut f) = self.fw.take() else { return };
        let r = f.thread.take().map_or(Ok(()), |t| t.join().unwrap_or_else(|_| Err("the sweep thread failed".into())));
        self.snap = f.handle.snapshot();
        cx.start_receiver();
        match r {
            Err(e) if !f.ran.load(Ordering::Relaxed) && !f.stop.load(Ordering::Relaxed) => {
                self.msg = format!("The firmware sweep is not available, the sweep tunes step by step: {e}");
                self.pending_start = Some((f.fallback.clone(), Instant::now()));
            }
            Err(e) => self.msg = format!("The firmware sweep stopped: {e}"),
            Ok(()) => {}
        }
    }

    /// The "HackRF firmware sweep" box.
    pub(super) fn fw_sweep_ui(&mut self, ui: &mut egui::Ui, run: bool) {
        ui.add_enabled(!run, egui::Checkbox::new(&mut self.saved.fw_sweep, "HackRF firmware sweep")).on_hover_text(
            "On a HackRF the firmware does the tuning (as hackrf_sweep), several times faster than a retune from the computer. \
             Receive only; ranges wider than 15 MHz; not with \"record hits\". The receiver stops while it runs.",
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_a_hackrf_source_gives_arguments() {
        let h = SourceKind::Device { driver: "hackrf".into(), args: "serial=ab12".into() };
        assert_eq!(hackrf_args(Some(&h)), Some("serial=ab12"));
        let a = SourceKind::Device { driver: "airspy".into(), args: String::new() };
        assert_eq!(hackrf_args(Some(&a)), None);
        assert_eq!(hackrf_args(None), None);
    }

    #[test]
    fn the_constants_of_the_scan_match_the_driver() {
        use rusty_air_sdr_scan::fastscan::{FW_BLOCK_SAMPLES, FW_OFFSET_HZ, FW_RATE_HZ, FW_STEP_HZ};
        use rusty_air_sdr_sdr::hackrf::sweep::{SWEEP_BLOCK_SAMPLES, SWEEP_RATE_HZ};
        let c = SweepConfig::linear(1, 31, rusty_air_sdr_sdr::gain::gain_for_total(40, false));
        assert_eq!(FW_BLOCK_SAMPLES, SWEEP_BLOCK_SAMPLES);
        assert_eq!(FW_RATE_HZ, SWEEP_RATE_HZ);
        assert_eq!(FW_STEP_HZ, f64::from(c.step_hz));
        assert_eq!(FW_OFFSET_HZ, f64::from(c.offset_hz));
    }
}
