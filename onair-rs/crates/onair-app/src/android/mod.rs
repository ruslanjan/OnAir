// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The Android app. Android's `NativeActivity` loads the library of
//! `crates/onair-android`, and its `android_main` calls [`android_main`]
//! here on a thread of its own.
//!
//! What is different from the desktop program:
//! * the data, the settings and the logs are in the app's own folder (the
//!   internal storage of the app), because Android has no home folder;
//! * USB radios come from the USB service of Android (`usb`);
//! * the log also goes to `logcat` (tag `RustyAirSDR`);
//! * the window is the whole screen, and the app starts with the phone
//!   layout and the touch interface (`app::mobile`).

mod insets;
mod usb;

pub use android_activity::AndroidApp;

use crate::app::Options;
use std::ffi::CString;
use std::path::Path;

/// The names of the environment variables that the app reads for its folders.
const DATA_DIR_ENV: &str = "RUSTYAIRSDR_DATA_DIR";
const STATE_DIR_ENV: &str = "XDG_STATE_HOME";
const TMP_DIR_ENV: &str = "TMPDIR";

/// Priorities of `android/log.h`.
const ANDROID_LOG_INFO: libc::c_int = 4;
const ANDROID_LOG_WARN: libc::c_int = 5;
const ANDROID_LOG_ERROR: libc::c_int = 6;

#[link(name = "log")]
unsafe extern "C" {
    fn __android_log_write(prio: libc::c_int, tag: *const libc::c_char, text: *const libc::c_char) -> libc::c_int;
}

/// The activity, for the insets of the screen.
static APP: std::sync::OnceLock<AndroidApp> = std::sync::OnceLock::new();

/// Most height of a system bar that the app leaves free, points.
const MAX_INSET: f32 = 96.0;

/// The height of the parts of the window that the system bars cover: (top,
/// bottom) in points. `window_px`: the height of the window in pixels;
/// `content`: the top and the bottom of the free part in pixels (Android's
/// content rectangle; all zero before Android has set it).
pub(crate) fn insets_of(window_px: f32, content: (i32, i32), pixels_per_point: f32) -> (f32, f32) {
    let (top, bottom) = (content.0 as f32, content.1 as f32);
    if pixels_per_point <= 0.0 || bottom <= top || window_px <= 0.0 {
        return (0.0, 0.0);
    }
    let pt = |px: f32| (px / pixels_per_point).clamp(0.0, MAX_INSET);
    (pt(top), pt(window_px - bottom))
}

/// Keeps the status bar and the navigation bar of Android free: an empty
/// panel at the top and at the bottom of the window.
pub(crate) fn inset_panels(ui: &mut egui::Ui) {
    let Some(app) = APP.get() else {
        return;
    };
    let r = app.content_rect();
    let ppp = ui.ctx().pixels_per_point();
    let window_px = ui.ctx().viewport_rect().height() * ppp;
    let (top, bottom) = insets::insets(insets_of(window_px, (r.top, r.bottom), ppp), ppp, MAX_INSET);
    if top > 0.0 {
        egui::Panel::top("android-inset-top").exact_size(top).show_separator_line(false).show(ui, |_| {});
    }
    if bottom > 0.0 {
        egui::Panel::bottom("android-inset-bottom").exact_size(bottom).show_separator_line(false).show(ui, |_| {});
    }
}

/// Writes one line to `logcat`.
pub(crate) fn logcat(level: log::Level, text: &str) {
    let prio = match level {
        log::Level::Error => ANDROID_LOG_ERROR,
        log::Level::Warn => ANDROID_LOG_WARN,
        _ => ANDROID_LOG_INFO,
    };
    let Ok(text) = CString::new(text.replace('\0', " ")) else {
        return;
    };
    // SAFETY: the two pointers are C strings that live until the call returns.
    unsafe {
        __android_log_write(prio, c"RustyAirSDR".as_ptr(), text.as_ptr());
    }
}

/// Points the app's folders into `dir` (the internal storage of the app).
/// `files`: the files folder of the app on the shared storage.
fn set_folders(dir: &Path, files: Option<&Path>) {
    let set = |key: &str, sub: &str| {
        let p = dir.join(sub);
        let _ = std::fs::create_dir_all(&p);
        // SAFETY: `android_main` calls this before it starts a thread, so no
        // other thread reads or writes the environment at this time.
        unsafe { std::env::set_var(key, &p) };
    };
    set(DATA_DIR_ENV, "data");
    set(STATE_DIR_ENV, "state");
    set(TMP_DIR_ENV, "tmp");
    let files = files.map_or_else(|| dir.join("files"), Path::to_path_buf);
    let _ = std::fs::create_dir_all(&files);
    // SAFETY: as above.
    unsafe { std::env::set_var(crate::filedlg::FILES_DIR_ENV, &files) };
    // The user cannot open the internal storage, so the plugins are read
    // from the files folder (a plugin is data: docs/PLUGINS.md).
    let plugins = files.join("plugins");
    let _ = std::fs::create_dir_all(&plugins);
    // SAFETY: as above.
    unsafe { std::env::set_var("RUSTYAIRSDR_PLUGIN_DIR", &plugins) };
    import_codecs(&files.join("codecs"), &dir.join("data").join("codecs"));
}

/// Copies the native codec files (`onair-codec-<id>.so`) from the files
/// folder into the internal storage: Android does not load program code
/// from the shared storage. Returns the number of files that were copied.
fn import_codecs(from: &Path, to: &Path) -> usize {
    let _ = std::fs::create_dir_all(from);
    let Ok(list) = std::fs::read_dir(from) else {
        return 0;
    };
    let mut n = 0;
    for e in list.flatten() {
        let name = e.file_name();
        let text = name.to_string_lossy();
        if !(text.starts_with("onair-codec-") && text.ends_with(".so")) {
            continue;
        }
        let same = matches!((e.metadata(), std::fs::metadata(to.join(&name))), (Ok(a), Ok(b)) if a.len() == b.len() && a.modified().ok() <= b.modified().ok());
        if !same && std::fs::create_dir_all(to).is_ok() && std::fs::copy(e.path(), to.join(&name)).is_ok() {
            n += 1;
        }
    }
    n
}

/// The Android app: sets the folders, the log and the USB service, then
/// runs the window until Android closes the activity.
pub fn android_main(app: AndroidApp) {
    let dir = app.internal_data_path();
    if let Some(d) = &dir {
        set_folders(d, app.external_data_path().as_deref());
    }
    crate::applog::init();
    let _ = APP.set(app.clone());
    onair_source::usbhost::set_host(Box::new(usb::AndroidUsb));
    // the plugins (docs/PLUGINS.md), before the first use of the mode list
    onair_plugin::install_system();
    let mut native = crate::native_options(false, None);
    native.android_app = Some(app);
    // eframe has no default folder for its settings file on Android
    native.persistence_path = dir.map(|d| d.join("settings").join("app.ron"));
    if let Some(p) = native.persistence_path.as_ref().and_then(|p| p.parent()) {
        let _ = std::fs::create_dir_all(p);
    }
    let code = crate::run_window(native, Options::default());
    log::info!("the Android activity closed ({code:?})");
    log::logger().flush();
}
