// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

use super::*;

impl SchedRunner {
    /// Start the thread. `waker` is called when a request is queued (the
    /// panel uses it to ask for a repaint).
    pub fn spawn(sched: Scheduler, waker: Option<Arc<dyn Fn() + Send + Sync>>) -> SchedRunner {
        let (cmd_tx, cmd_rx) = crossbeam_channel::bounded::<SchedCmd>(64);
        let (req_tx, req_rx) = crossbeam_channel::bounded(64);
        let radio = Arc::new(Mutex::new(RadioState::default()));
        let view = Arc::new(Mutex::new(SchedView::default()));
        let stop = Arc::new(AtomicBool::new(false));
        let (r2, v2, s2) = (radio.clone(), view.clone(), stop.clone());
        let thread = std::thread::Builder::new()
            .name("rusty-air-sdr-sched".into())
            .spawn(move || {
                let mut s = sched;
                let mut host = ChannelHost {
                    tx: req_tx,
                    radio: r2,
                    waker,
                };
                let now = || crate::util::wall_now() as i64;
                let mut next_tick = 0i64;
                while !s2.load(Ordering::Relaxed) {
                    let mut changed = false;
                    for c in cmd_rx.try_iter() {
                        changed = true;
                        match c {
                            SchedCmd::SetJobs(j) => {
                                s.jobs = j;
                                s.reschedule();
                            }
                            SchedCmd::SetSettings(st) => {
                                let last = s.settings.last_seen;
                                s.settings = st;
                                s.settings.last_seen = last;
                                s.reschedule();
                            }
                            SchedCmd::RunNow(id) => {
                                s.run_now(&id, now(), &mut host);
                            }
                            SchedCmd::StopActive => {
                                s.stop_active(now(), &mut host, RunResult::Stopped)
                            }
                            SchedCmd::ClearHistory => s.history.clear(),
                        }
                    }
                    let t = now();
                    if t >= next_tick {
                        s.tick(t, &mut host);
                        next_tick = t + s.settings.tick_s.clamp(1, 60);
                        changed = true;
                    }
                    if changed {
                        let up = s.upcoming(t, 24 * 3600, &mut host);
                        if let Ok(mut v) = v2.lock() {
                            v.jobs = s.jobs.clone();
                            v.history = s.history.clone();
                            v.upcoming = up;
                            v.active = s
                                .active()
                                .then(|| (s.active_job_id().to_owned(), s.active_end()));
                            v.warning = s.last_warning().to_owned();
                            v.settings = s.settings.clone();
                        }
                    }
                    std::thread::sleep(std::time::Duration::from_millis(100));
                }
            })
            .ok();
        SchedRunner {
            cmd: cmd_tx,
            req: req_rx,
            radio,
            view,
            stop,
            thread,
        }
    }

    pub fn send(&self, c: SchedCmd) -> bool {
        self.cmd.try_send(c).is_ok()
    }
    /// The requests since the last call.
    pub fn take_requests(&self) -> Vec<HostRequest> {
        self.req.try_iter().take(64).collect()
    }
    /// The panel writes the radio state each frame.
    pub fn set_radio(&self, r: RadioState) {
        if let Ok(mut g) = self.radio.try_lock() {
            *g = r;
        }
    }
    pub fn view(&self) -> SchedView {
        self.view.lock().map(|v| v.clone()).unwrap_or_default()
    }
}

impl Drop for SchedRunner {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            let _ = t.join();
        }
    }
}
