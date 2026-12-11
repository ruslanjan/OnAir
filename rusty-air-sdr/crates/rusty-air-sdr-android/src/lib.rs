// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
//
// Based on OnAir by Kristijonas Adomaitis - https://on-air.dev

//! The native library of the Android app. Android's `NativeActivity` loads
//! it and the activity glue of `winit` calls `android_main` on a thread of
//! its own. All the code is in `rusty-air-sdr-app`; see `docs/ANDROID.md`.

/// The entry point that the activity glue (`android-activity`) calls.
#[cfg(target_os = "android")]
#[unsafe(no_mangle)]
fn android_main(app: rusty_air_sdr_app::AndroidApp) {
    rusty_air_sdr_app::android_main(app);
}
