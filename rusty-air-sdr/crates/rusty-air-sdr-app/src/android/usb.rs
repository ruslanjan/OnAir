// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

//! USB radios on Android. An app cannot open a USB device file by itself:
//! it asks `android.hardware.usb.UsbManager` for the devices, the user
//! allows access in a system dialog, and `UsbManager.openDevice` gives a
//! `UsbDeviceConnection` whose file descriptor the drivers use (`nusb` on
//! the descriptor, see `rusty_air_sdr_source::usbhost`).
//!
//! The Java calls go through JNI from the thread that opens the radio, so
//! the USB part needs no Java code of its own.

use jni::errors::Result as JResult;
use jni::objects::{JObject, JObjectArray, JString};
use jni::{Env, JavaVM, jni_sig, jni_str};
use rusty_air_sdr_source::usbhost::{HostDevice, UsbHost};
use std::os::fd::{FromRawFd, OwnedFd};

/// `PendingIntent.FLAG_MUTABLE` (Android 12 and later need it: the system
/// adds the answer of the user to the intent).
const FLAG_MUTABLE: i32 = 0x0200_0000;
/// The action of the intent that Android sends after the dialog. Nothing
/// listens for it: the app reads `hasPermission` at the next open.
const PERMISSION_ACTION: &str = "io.github.ruslanjan.rustyairsdr.USB_PERMISSION";

/// The USB service of Android, for [`rusty_air_sdr_source::usbhost::set_host`].
pub struct AndroidUsb;

/// Runs `f` with the JNI environment of this thread and the activity.
pub(super) fn with_env<R>(f: impl for<'j> FnOnce(&mut Env<'j>, &JObject<'j>) -> JResult<R>) -> Result<R, String> {
    let ctx = ndk_context::android_context();
    // The context of `ndk_context` is the Application object (android-activity
    // 0.6), which has no window and none of the methods of `MainActivity`.
    // The activity itself comes from the `AndroidApp` of the activity that is
    // current at this call (Android can make the activity again). `app` is
    // held until the end of the function.
    let Some((_, app)) = super::current() else {
        return Err("the Android activity is not available".to_owned());
    };
    let activity_raw = app.activity_as_ptr() as jni::sys::jobject;
    if ctx.vm().is_null() || activity_raw.is_null() {
        return Err("the Android activity is not available".to_owned());
    }
    // SAFETY: `android-activity` set the pointer of the Java VM at the start
    // of the app, and it lives as long as the process. The reference to the
    // activity is a global reference of the `AndroidApp`: it is valid while
    // an `AndroidApp` lives, and `app` lives longer than the calls below.
    let vm = unsafe { JavaVM::from_raw(ctx.vm().cast()) };
    // the text of a Java exception (`toString`), for the message of the error
    let mut thrown = None;
    vm.attach_current_thread(|env: &mut Env<'_>| {
        // SAFETY: see above. A `JObject` does not delete its reference when
        // it is dropped, so the global reference of the activity stays.
        let activity = unsafe { JObject::from_raw(env, activity_raw) };
        let r = f(env, &activity);
        if r.is_err() && env.exception_check() {
            let exception = env.exception_occurred();
            env.exception_clear();
            if let Some(e) = exception {
                let e: &JObject<'_> = &e;
                thrown = string_of(env, e, jni_str!("toString"));
            }
        }
        r
    })
    .map_err(|e: jni::errors::Error| match thrown {
        Some(t) => format!("Android service: {e} ({t})"),
        None => format!("Android service: {e}"),
    })
}

/// A Java `String` result as text (`None` for null or an error).
fn string_of<'j>(env: &mut Env<'j>, obj: &JObject<'j>, method: &'static jni::strings::JNIStr) -> Option<String> {
    let r = env.call_method(obj, method, jni_sig!("()Ljava/lang/String;"), &[]).and_then(|v| v.l());
    match r {
        Ok(o) if !o.is_null() => {
            // SAFETY: the method returns a java.lang.String.
            let s = unsafe { JString::from_raw(env, o.into_raw()) };
            s.try_to_string(env).ok().map(|t| t.trim().to_owned()).filter(|t| !t.is_empty())
        }
        Ok(_) => None,
        Err(_) => {
            // getSerialNumber throws SecurityException before the user allows access
            if env.exception_check() {
                env.exception_clear();
            }
            None
        }
    }
}

fn int_of<'j>(env: &mut Env<'j>, obj: &JObject<'j>, method: &'static jni::strings::JNIStr) -> JResult<i32> {
    env.call_method(obj, method, jni_sig!("()I"), &[])?.i()
}

/// `activity.getSystemService("usb")`.
fn manager<'j>(env: &mut Env<'j>, activity: &JObject<'j>) -> JResult<JObject<'j>> {
    let name = env.new_string("usb")?;
    env.call_method(activity, jni_str!("getSystemService"), jni_sig!("(Ljava/lang/String;)Ljava/lang/Object;"), &[(&name).into()])?.l()
}

/// The `UsbDevice` objects of `manager.getDeviceList()`.
fn devices<'j>(env: &mut Env<'j>, manager: &JObject<'j>) -> JResult<Vec<JObject<'j>>> {
    let map = env.call_method(manager, jni_str!("getDeviceList"), jni_sig!("()Ljava/util/HashMap;"), &[])?.l()?;
    let values = env.call_method(&map, jni_str!("values"), jni_sig!("()Ljava/util/Collection;"), &[])?.l()?;
    let array = env.call_method(&values, jni_str!("toArray"), jni_sig!("()[Ljava/lang/Object;"), &[])?.l()?;
    // SAFETY: toArray returns an Object[].
    let array = unsafe { JObjectArray::<JObject<'j>>::from_raw(env, array.into_raw()) };
    let n = array.len(env)?;
    let mut v = Vec::with_capacity(n);
    for i in 0..n {
        v.push(array.get_element(env, i)?);
    }
    Ok(v)
}

fn describe<'j>(env: &mut Env<'j>, dev: &JObject<'j>) -> JResult<HostDevice> {
    Ok(HostDevice {
        name: string_of(env, dev, jni_str!("getDeviceName")).unwrap_or_default(),
        vendor_id: int_of(env, dev, jni_str!("getVendorId"))? as u16,
        product_id: int_of(env, dev, jni_str!("getProductId"))? as u16,
        manufacturer: string_of(env, dev, jni_str!("getManufacturerName")),
        product: string_of(env, dev, jni_str!("getProductName")),
        serial: string_of(env, dev, jni_str!("getSerialNumber")),
    })
}

/// Shows the system dialog "Allow RustyAirSDR to access the USB device?".
fn ask_permission<'j>(env: &mut Env<'j>, activity: &JObject<'j>, manager: &JObject<'j>, dev: &JObject<'j>) -> JResult<()> {
    let sdk = env.get_static_field(jni_str!("android/os/Build$VERSION"), jni_str!("SDK_INT"), jni_sig!("I"))?.i()?;
    let action = env.new_string(PERMISSION_ACTION)?;
    let intent = env.new_object(jni_str!("android/content/Intent"), jni_sig!("(Ljava/lang/String;)V"), &[(&action).into()])?;
    // an intent for this app only (Android 14 refuses a mutable intent for all apps)
    let package = env.call_method(activity, jni_str!("getPackageName"), jni_sig!("()Ljava/lang/String;"), &[])?.l()?;
    env.call_method(&intent, jni_str!("setPackage"), jni_sig!("(Ljava/lang/String;)Landroid/content/Intent;"), &[(&package).into()])?;
    let flags = if sdk >= 31 { FLAG_MUTABLE } else { 0 };
    let pending = env
        .call_static_method(
            jni_str!("android/app/PendingIntent"),
            jni_str!("getBroadcast"),
            jni_sig!("(Landroid/content/Context;ILandroid/content/Intent;I)Landroid/app/PendingIntent;"),
            &[activity.into(), 0i32.into(), (&intent).into(), flags.into()],
        )?
        .l()?;
    env.call_method(
        manager,
        jni_str!("requestPermission"),
        jni_sig!("(Landroid/hardware/usb/UsbDevice;Landroid/app/PendingIntent;)V"),
        &[dev.into(), (&pending).into()],
    )?;
    Ok(())
}

/// What `open` found.
enum Opened {
    Fd(i32),
    NotFound,
    AskedUser,
    Refused,
}

fn open_device<'j>(env: &mut Env<'j>, activity: &JObject<'j>, name: &str) -> JResult<Opened> {
    let manager = manager(env, activity)?;
    let mut found = None;
    for dev in devices(env, &manager)? {
        if string_of(env, &dev, jni_str!("getDeviceName")).as_deref() == Some(name) {
            found = Some(dev);
            break;
        }
    }
    let Some(dev) = found else {
        return Ok(Opened::NotFound);
    };
    let allowed = env.call_method(&manager, jni_str!("hasPermission"), jni_sig!("(Landroid/hardware/usb/UsbDevice;)Z"), &[(&dev).into()])?.z()?;
    if !allowed {
        ask_permission(env, activity, &manager, &dev)?;
        return Ok(Opened::AskedUser);
    }
    let conn = env
        .call_method(
            &manager,
            jni_str!("openDevice"),
            jni_sig!("(Landroid/hardware/usb/UsbDevice;)Landroid/hardware/usb/UsbDeviceConnection;"),
            &[(&dev).into()],
        )?
        .l()?;
    if conn.is_null() {
        return Ok(Opened::Refused);
    }
    let fd = int_of(env, &conn, jni_str!("getFileDescriptor"))?;
    // The connection closes its descriptor when Java frees it. The driver
    // gets a copy, which stays open until the driver closes it.
    // SAFETY: `dup` only reads the descriptor number.
    let copy = if fd >= 0 { unsafe { libc::dup(fd) } } else { -1 };
    env.call_method(&conn, jni_str!("close"), jni_sig!("()V"), &[])?;
    Ok(if copy >= 0 { Opened::Fd(copy) } else { Opened::Refused })
}

impl UsbHost for AndroidUsb {
    fn list(&self) -> Result<Vec<HostDevice>, String> {
        with_env(|env, activity| {
            let manager = manager(env, activity)?;
            let mut v = Vec::new();
            for dev in devices(env, &manager)? {
                let d = describe(env, &dev)?;
                if !d.name.is_empty() {
                    v.push(d);
                }
            }
            Ok(v)
        })
    }

    fn open(&self, name: &str) -> Result<OwnedFd, String> {
        match with_env(|env, activity| open_device(env, activity, name))? {
            // SAFETY: `copy` is a new descriptor that only this value owns.
            Opened::Fd(copy) => Ok(unsafe { OwnedFd::from_raw_fd(copy) }),
            Opened::NotFound => Err("the radio is not connected".to_owned()),
            Opened::AskedUser => Err("Android asks if RustyAirSDR may use the radio. Allow it, then press Start again".to_owned()),
            Opened::Refused => Err("Android did not open the radio".to_owned()),
        }
    }
}
