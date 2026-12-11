// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The file picker of Android. The picker is another activity, and its
//! answer comes later, so it cannot be a call that waits (the thread of the
//! window must go on with the events of Android). The app starts the picker
//! with [`start`] and asks for the answer once for each frame with [`poll`].
//! The Java class of the APK (`android/java/.../MainActivity.java`) shows the
//! picker and copies the picked file into the files folder of the app.
//!
//! On a desktop computer there is no such picker: [`start`] gives false.

use std::path::PathBuf;
use std::sync::Mutex;

/// What the picked file is for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PickFor {
    /// Voice codec plug-ins: a `.so` file or a `.zip` of them.
    Codecs,
    /// An IQ recording to play.
    IqFile,
}

/// The answer of the picker: the path of the file, `None` when the user
/// picked nothing, or the reason of an error.
pub type Answer = Result<Option<PathBuf>, String>;

/// The purpose of the picker that is open.
static PENDING: Mutex<Option<PickFor>> = Mutex::new(None);

fn pending_slot() -> std::sync::MutexGuard<'static, Option<PickFor>> {
    PENDING.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
}

#[cfg(target_os = "android")]
use crate::android::{pick_file as backend_start, take_picked as backend_take};

#[cfg(not(target_os = "android"))]
fn backend_start() -> Result<(), String> {
    Err("this system has no file picker of this kind".to_owned())
}

#[cfg(not(target_os = "android"))]
fn backend_take() -> Option<String> {
    None
}

/// Opens the picker. An error says why it did not open; the text is also
/// left as a notice for the user (`filedlg::take_notice`).
pub fn start(what: PickFor) -> Result<(), String> {
    let mut slot = pending_slot();
    let r = if slot.is_some() { Err("a file picker is open already".to_owned()) } else { backend_start() };
    match &r {
        Ok(()) => *slot = Some(what),
        Err(why) => crate::filedlg::set_notice(format!("The file picker did not open: {why}.")),
    }
    r
}

/// Forgets the picker that is open. For Android, when the activity that
/// opened it is not the current one any more: its answer does not come to the
/// new activity, and without this no picker could open again.
pub fn reset() {
    *pending_slot() = None;
}

/// True while a picker is open or its file is being copied.
pub fn pending() -> bool {
    pending_slot().is_some()
}

/// The answer of the picker, once.
pub fn poll() -> Option<(PickFor, Answer)> {
    let mut slot = pending_slot();
    let what = (*slot)?;
    let text = backend_take()?;
    *slot = None;
    Some((what, parse(&text)))
}

/// Reads the answer text of the Java class: "" = nothing picked, "!text" =
/// an error, else the path of the file.
pub fn parse(text: &str) -> Answer {
    match text.strip_prefix('!') {
        Some(why) => Err(why.trim().to_owned()),
        None if text.is_empty() => Ok(None),
        None => Ok(Some(PathBuf::from(text))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The two tests use the same place (`PENDING`).
    static TEST_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn the_answer_text_is_read() {
        let _one_at_a_time = TEST_LOCK.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        assert_eq!(parse(""), Ok(None));
        assert_eq!(parse("! the file is too large"), Err("the file is too large".to_owned()));
        assert_eq!(parse("/data/picked/a.zip"), Ok(Some(PathBuf::from("/data/picked/a.zip"))));
        // a desktop computer has no picker
        assert!(start(PickFor::Codecs).is_err() && !pending() && poll().is_none());
        assert!(crate::filedlg::take_notice().unwrap().contains("did not open"));
    }

    #[test]
    fn a_picker_of_an_older_activity_is_forgotten() {
        let _one_at_a_time = TEST_LOCK.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        *pending_slot() = Some(PickFor::IqFile);
        assert!(pending());
        reset();
        assert!(!pending() && poll().is_none());
    }
}
