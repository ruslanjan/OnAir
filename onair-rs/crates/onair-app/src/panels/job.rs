// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! Start of a background job of a panel.

/// Run `f` on a new thread. `std::thread::spawn` panics when the system
/// cannot make a thread (a small computer with little memory); this
/// function writes a warning and gives `false`. `f` is then dropped, so a
/// channel sender that it holds closes.
pub(crate) fn spawn_job(f: impl FnOnce() + Send + 'static) -> bool {
    match std::thread::Builder::new()
        .name("onair-job".into())
        .spawn(f)
    {
        Ok(_) => true,
        Err(e) => {
            log::warn!("cannot start a background job: {e}");
            false
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_job_runs_and_a_dropped_job_closes_its_channel() {
        let (tx, rx) = std::sync::mpsc::channel();
        assert!(spawn_job(move || {
            let _ = tx.send(7);
        }));
        assert_eq!(rx.recv().unwrap(), 7);
        assert!(rx.recv().is_err());
    }
}
