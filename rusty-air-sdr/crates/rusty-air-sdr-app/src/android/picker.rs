// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! The calls to the Java class of the APK (`MainActivity`): the file picker
//! of the system. See `crate::picker`.

use super::usb::with_env;
use jni::objects::JString;
use jni::{jni_sig, jni_str};

/// `activity.pickFile()`: opens the picker. An error says why it did not open.
pub(crate) fn pick_file() -> Result<(), String> {
    match with_env(|env, activity| env.call_method(activity, jni_str!("pickFile"), jni_sig!("()Z"), &[])?.z()) {
        Ok(true) => Ok(()),
        Ok(false) => Err("a file picker is open already".to_owned()),
        Err(e) => {
            log::warn!("file picker: {e}");
            Err(e)
        }
    }
}

/// `activity.takePicked()`: the answer text, `None` while there is none.
pub(crate) fn take_picked() -> Option<String> {
    with_env(|env, activity| {
        let o = env.call_method(activity, jni_str!("takePicked"), jni_sig!("()Ljava/lang/String;"), &[])?.l()?;
        if o.is_null() {
            return Ok(None);
        }
        // SAFETY: the method returns a java.lang.String.
        let s = unsafe { JString::from_raw(env, o.into_raw()) };
        Ok(s.try_to_string(env).ok())
    })
    .ok()
    .flatten()
}
