# RustyAirSDR on Android

RustyAirSDR for Android is the same Rust program as on the desktop: the same engine, the same modes and the same egui
user interface, in a phone layout. It is not a port of the upstream Android app (Kotlin and Jetpack Compose on the C++
core, `legacy/android/`); that app is the reference for the features only.

State: the app compiles for Android, and CI makes an APK for each pull request. **No person has run the APK on a phone
yet.** The parts that need a phone for a test are in "Not tested yet" below.

![The phone layout: the Spectrum, Radio and More tabs](screenshot-phone.png)

## Install

1. Download `rustyairsdr-<version>-android-arm64.apk` from the [releases](https://github.com/ruslanjan/RustyAirSDR/releases),
   or the `rustyairsdr-android-arm64` artifact of a CI run of the "Rust" workflow.
2. Open the file on the phone and allow the installation.

The APK needs Android 8.0 or later and a 64-bit ARM phone.

## Radios

| Radio | How |
|---|---|
| RTL-SDR on USB | Connect the dongle with a USB OTG adapter. Android asks if RustyAirSDR may open it. On the **Radio** tab, set the source to the RTL-SDR and press Start. If Android shows its dialog at this time, allow access and press Start again. |
| HackRF, Airspy, Airspy HF+, RX888 on USB | The same steps; the source is the radio's driver. |
| `rtl_tcp` | On the **Radio** tab, set the source to rtl_tcp and type the host and the port. The server can be a computer on the network (`rtl_tcp -a 0.0.0.0`) or a driver app on the phone. |
| SpyServer, KiwiSDR, OpenWebRX, HPSDR, TCI | The source is the network radio's driver. |
| IQ recordings | Copy the files to `Android/data/io.github.ruslanjan.rustyairsdr/files` on the phone. **More > Open IQ file** lists them. |

A dongle takes its power from the phone. If the phone does not find it, use a USB hub with its own power supply.

## The phone layout

The phone layout is on when the app runs on Android, and on the desktop when the window is narrower than 600 points or
lower than 480 points. **View > Phone layout** (Automatic, On, Off) changes this; on the phone, the View menu is on the
**More** tab.

- **Top bar:** Start/Stop, the frequency (tap the upper or the lower half of a digit to step it), the star, the mode, the
  mute button, the volume and the audio clean-up.
- **Tabs at the bottom:** Spectrum, Radio (source, gain, tuner, display), Modes, Decodes, and More (Transmit, Ham, Scan,
  Memory, Settings, the menus).
- **Fingers on the spectrum and the waterfall:**
  - a tap tunes;
  - a drag with one finger moves the view, and at the edge of the band it moves the radio's centre frequency;
  - a pinch zooms, and two fingers move the view;
  - a double tap shows the whole band;
  - a long press opens the menu.
- The `<` and `>` buttons tune one step. `−`, `+` and `All` zoom.

Only the page of the selected tab is drawn, so a phone has less work than a desktop window. **View > Power and system >
Low power** draws the screen 10 times per second.

## Files

The file dialogs of the desktop program do not exist on Android. The app has the file picker of the system for two
tasks: **Open IQ file > Pick a file on the phone…** and **Help > Voice codecs > Import .so or .zip…**. The picked file
is copied into the folder `picked` of the app (an older copy is deleted first), because the program reads files by
their path. For all other tasks the app uses one folder that needs no permission:
`Android/data/io.github.ruslanjan.rustyairsdr/files`. "Save" writes there and shows the path; "choose a folder" gives
that folder; "open" works for IQ recordings (the list of **Open IQ file**). Settings, data and logs are in the internal
storage of the app. The log also goes to `logcat` with the tag `RustyAirSDR`.

## Windows

In the phone layout a window (Settings, About, a panel) is a sheet over the page: it has the size of the page, its
content scrolls, and its Close button stays on the screen. A tap on a tab of the tab row closes the sheets. The
Settings sheet has one column and a **Close settings** button.

## Voice codecs and plugins

The app ships no speech codec ([`CODECS.md`](CODECS.md)). On Android there are two ways to add one. The two need a
computer to build the file.

- A plugin (a WebAssembly module, [`PLUGINS.md`](PLUGINS.md)): copy the plugin folder into
  `Android/data/io.github.ruslanjan.rustyairsdr/files/plugins` and start the app again. This is the recommended way:
  one plugin file runs on each system.
- Native files, as the upstream Android app accepts them: `libmbe-neo.so` or `libmbe.so` (they give DMR, NXDN, dPMR,
  P25, D-STAR and Yaesu voice), and the plug-ins `rusty-air-sdr-codec-<id>.so`, built for 64-bit ARM Android with the NDK, or
  a `.zip` of them. Push **More > Help > Voice codecs > Import .so or .zip…** and pick the file. A second way: copy
  the files or the zip into `Android/data/io.github.ruslanjan.rustyairsdr/files/codecs` and start the app again. The
  app checks each library (the name, 64-bit ARM, built for Android and not for desktop Linux) and copies the good ones
  read-only into its internal storage, because Android does not load program code from the shared storage. A line at
  the bottom of the screen tells which files were installed and which were refused, with the reason. Other files in a
  zip are ignored.
- The codec set of OnAir SDR for Android (`OnAir-codecs-android-arm64.zip`) imports without change. RustyAirSDR
  installs the eight `rusty-air-sdr-codec-<id>.so` plug-ins, `libmbe-neo.so` and `libmp3lame.so` (MP3 recording) from it. It
  does not load `libfaad.so`, `libfaad_hdc.so`, `libonair_dra.so`, `libfdk-aac.so` and `libcodec2.so`; the import
  names them as "not used".

[`CODECS.md`](CODECS.md), "Build the plug-ins for Android", tells how to build the files on a computer.

**More > Help > Voice codecs** shows the status of each codec.

## Build

Needs: the Android SDK (one platform and one build-tools version), the NDK, a JDK 11 or later, `zip`, and Rust with the Android target.

```sh
rustup target add aarch64-linux-android
export ANDROID_HOME=~/Android/Sdk            # the NDK is found in $ANDROID_HOME/ndk, or set ANDROID_NDK_HOME
rusty-air-sdr/android/build-apk.sh                # -> rusty-air-sdr/android/build/rustyairsdr-<version>.apk
adb install -r rusty-air-sdr/android/build/rustyairsdr-*.apk
```

The script has no Gradle step: `cargo` builds `librustyairsdr_android.so` (`crates/rusty-air-sdr-android`), `javac` and `d8`
build the one Java class (`android/java`: the activity with the file picker), `aapt2` links the manifest and the resources (`android/`), and `zipalign` and `apksigner`
finish the file. `ABIS="arm64-v8a x86_64"` adds the library for an emulator. `PROFILE=ci` builds faster (no LTO).

### Signing

Without a key, the script signs with a debug key that it makes in `android/build/`. Such an APK installs, but an APK
with another key cannot update it: remove the app first.

For releases, make one key and keep it (a lost key means that no update is possible):

```sh
keytool -genkeypair -keystore rustyairsdr-release.jks -alias rustyairsdr -keyalg RSA -keysize 4096 -validity 10000
```

Then add these repository secrets (Settings > Secrets and variables > Actions). The release workflow uses them:

| Secret | Value |
|---|---|
| `ANDROID_KEYSTORE_BASE64` | `base64 -w0 rustyairsdr-release.jks` |
| `ANDROID_KEYSTORE_PASSWORD` | the store password |
| `ANDROID_KEY_ALIAS` | `rustyairsdr` |
| `ANDROID_KEY_PASSWORD` | the key password (the store password is used if this is empty) |

For a local build, set `ANDROID_KEYSTORE` (the path of the file) and the same three other variables.

## How it works

- `crates/rusty-air-sdr-android` is the library of the APK. Android's `NativeActivity` loads it, and `rusty_air_sdr_app::android_main`
  runs the same window as the desktop program (`eframe` with the `android-native-activity` feature).
- **USB.** An Android app cannot read the USB bus. `rusty_air_sdr_source::usbhost` is the one place that lists and opens USB
  devices. On Android, `rusty-air-sdr-app/src/android/usb.rs` asks `UsbManager` through JNI: the device list, the permission
  dialog, and `openDevice`. The pure-Rust drivers (`nusb`) then run on the file descriptor of the connection. The
  drivers themselves did not change.
- **Folders.** `android_main` points the data, state and temporary folders into the app's internal storage.
- **System bars.** The app leaves the status bar and the navigation bar free (`android::inset_panels`).

## Not tested yet (needs a phone)

- The USB permission dialog and the sample stream of an RTL-SDR through the file descriptor.
- Sound output (cpal uses AAudio).
- The screen keyboard in text fields.
- The size of the system bar insets (the app reads them from the window through JNI).
- Plugins and native codec files from the files folder.
- The file picker (the activity stops while the picker is open, and starts again after it).

## Limits

- On a desktop system each codec plug-in runs in a helper process, so a fault in it stops only that codec. An Android
  app cannot start a program from its data folder, so on Android the plug-ins and mbelib are loaded into the app (as
  in OnAir SDR for Android). A fault in a codec file stops the app.
- The app stops receiving when Android stops the activity in the background. A foreground service is not made yet.
- "Open" dialogs other than **Open IQ file** give no file on Android.
- When Android destroys the activity, the process of the app ends, and the next start of the app is a new process
  (`MainActivity.onDestroy`): the window loop of the native code runs only once in a process. The native code does
  not keep the activity of the start: the file picker, the USB service and the screen insets use the activity that
  is current at each call (`android/mod.rs`, `APP`).
- One APK for 64-bit ARM. 32-bit ARM is not built.
- All modes are in the library, so the APK is large. Cargo features for groups of modes can make it smaller (see the
  codebase audit).
- The update check and the crash report upload of the upstream Android app are not ported
  (`NOT_PORTED_SERVER_FEATURES.md`).
