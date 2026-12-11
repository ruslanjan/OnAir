// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The system bars of Android. The surface of a `NativeActivity` is the
//! whole window, so the status bar and the navigation bar are on top of the
//! picture. Android tells the free part in two ways: the content rectangle
//! of the activity (not set on each phone) and the insets of the window,
//! which this module reads through JNI. The larger value is used.

use super::usb::with_env;
use jni::errors::Result as JResult;
use jni::objects::JObject;
use jni::{Env, jni_sig, jni_str};
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// The height of the status bar when Android gives no value, points.
const DEFAULT_TOP: f32 = 28.0;
/// The time between two reads (the insets change when the screen turns).
const REFRESH: Duration = Duration::from_millis(700);

/// The insets of the window, (top, bottom) in pixels (`None`: Android gave none).
type WindowInsets = Option<(i32, i32)>;

/// The last read: its time, the number of the activity that it is from, and
/// the value.
static LAST: Mutex<Option<(Instant, u64, WindowInsets)>> = Mutex::new(None);

/// Forgets the last read (the activity is not the same any more).
pub(super) fn forget() {
    *LAST.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = None;
}

/// True when a read is good to use again: it is from the same activity and
/// not older than [`REFRESH`].
fn fresh(read_activity: u64, age: Duration, activity: u64) -> bool {
    read_activity == activity && age < REFRESH
}

/// `activity.getWindow().getDecorView().getRootWindowInsets()`: the top and
/// the bottom inset in pixels. `None` before the window is attached.
fn window_insets<'j>(env: &mut Env<'j>, activity: &JObject<'j>) -> JResult<Option<(i32, i32)>> {
    let window = env.call_method(activity, jni_str!("getWindow"), jni_sig!("()Landroid/view/Window;"), &[])?.l()?;
    if window.is_null() {
        return Ok(None);
    }
    let view = env.call_method(&window, jni_str!("getDecorView"), jni_sig!("()Landroid/view/View;"), &[])?.l()?;
    if view.is_null() {
        return Ok(None);
    }
    let insets = env.call_method(&view, jni_str!("getRootWindowInsets"), jni_sig!("()Landroid/view/WindowInsets;"), &[])?.l()?;
    if insets.is_null() {
        return Ok(None);
    }
    let top = env.call_method(&insets, jni_str!("getSystemWindowInsetTop"), jni_sig!("()I"), &[])?.i()?;
    let bottom = env.call_method(&insets, jni_str!("getSystemWindowInsetBottom"), jni_sig!("()I"), &[])?.i()?;
    Ok(Some((top, bottom)))
}

/// The insets of the window of the activity `activity` in pixels, read again
/// after [`REFRESH`] and for each new activity.
fn read(activity: u64) -> Option<(i32, i32)> {
    let mut last = LAST.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    if let Some((at, of, v)) = *last
        && fresh(of, at.elapsed(), activity)
    {
        return v;
    }
    let v = with_env(window_insets).ok().flatten();
    *last = Some((Instant::now(), activity, v));
    v
}

/// Puts the two sources together: (top, bottom) in points. `content`: the
/// insets from the content rectangle, points; `window`: the insets of the
/// window, pixels (`None` when Android gave none).
pub(super) fn combine(content: (f32, f32), window: Option<(i32, i32)>, pixels_per_point: f32, max: f32) -> (f32, f32) {
    let pt = |px: i32| if pixels_per_point > 0.0 { (px as f32 / pixels_per_point).clamp(0.0, max) } else { 0.0 };
    match window {
        Some((t, b)) => (content.0.max(pt(t)), content.1.max(pt(b))),
        // no value at all: keep the usual height of a status bar free
        None if content.0 <= 0.0 => (DEFAULT_TOP, content.1),
        None => content,
    }
}

/// The parts of the window that the system bars cover: (top, bottom), points.
/// `activity`: the number of the current activity (`super::current`).
pub(super) fn insets(activity: u64, content: (f32, f32), pixels_per_point: f32, max: f32) -> (f32, f32) {
    combine(content, read(activity), pixels_per_point, max)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_larger_source_wins() {
        assert_eq!(combine((0.0, 0.0), Some((90, 60)), 3.0, 96.0), (30.0, 20.0));
        assert_eq!(combine((40.0, 0.0), Some((90, 0)), 3.0, 96.0), (40.0, 0.0));
        assert_eq!(combine((0.0, 0.0), None, 3.0, 96.0), (DEFAULT_TOP, 0.0));
        assert_eq!(combine((24.0, 10.0), None, 3.0, 96.0), (24.0, 10.0));
        assert_eq!(combine((0.0, 0.0), Some((9000, 0)), 3.0, 96.0), (96.0, 0.0));
    }

    #[test]
    fn a_read_of_an_older_activity_is_not_used() {
        assert!(fresh(1, Duration::from_millis(10), 1));
        assert!(!fresh(1, Duration::from_millis(10), 2));
        assert!(!fresh(2, REFRESH, 2));
    }
}
