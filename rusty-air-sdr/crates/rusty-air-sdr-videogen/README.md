# rusty-air-sdr-videogen

Digital video generator: a test picture or a still picture becomes an MPEG transport stream with an overlay of your
own (a logo, the encoding parameters, free text, rolling text). The stream goes to a `.ts` file or to the network as
UDP or RTP. The crate also has the bitrate estimate of the settings and the Digital Television Mode Selector.

It is the Rust port of the C++ tool (`core/src/tv/videogen*.cpp`, `core/src/tv/dvb_modes.cpp`,
`app/panels/videogen_ui.cpp`, `app/panels/videogen_modes_ui.cpp`; the user guide is `docs/VIDEO-GENERATOR.md`).
The window is `crates/rusty-air-sdr-app/src/panels/videogen/` (menu Tools > Digital video generator).

The C++ tool uses FFmpeg for the encoders, the muxer and the inputs. This crate uses no FFmpeg and no other C
library, so it builds and runs the same on a small single-board computer. The encoder is small and has no motion
search: a moving picture needs more bitrate than with x264, a still picture needs almost none.

## Modules

| Module | What it does | C++ it replaces |
|---|---|---|
| `params` | Settings, bitrate estimate, checks, parameter texts, `videogen.txt` text. | `videogen_params.cpp` |
| `dvb_modes`, `t2profile` | Every DVB-T, DVB-T2, DVB-T2 1.7 MHz, DVB-S, DVB-S2 and DVB-S2X mode (bandwidth, bitrate, minimum C/N) and the fit to a link. Same tables, same known answers. | `dvb_modes.cpp`, `t2profile.cpp` |
| `picture` | YUV 4:2:0 frame, the test generator (test card, colour bars, grey ramp), fit (stretch, letterbox, crop), scaling. | `drawTestCard`, `fitPlan`, swscale |
| `media` | PNG, JPEG and BMP files (crate `image`), the pictures of a folder. | FFmpeg decoders |
| `overlay`, `overlay_draw` | The overlay layout, its text file, magnetic snapping, drawing (text with `fontdue`). | `videogen_overlay.cpp` (stb_truetype) |
| `mpeg2` | MPEG-2 video encoder, Main Profile, progressive 4:2:0. I-pictures, and P-pictures that send only the macroblocks that changed. A cache for the rows of a still picture. Rate control with the quantiser; when that is not enough, a picture is repeated. | FFmpeg `mpeg2video` |
| `mp2tone` | MPEG-1 Layer II at 48 kHz, mono or stereo: a tone (to 2.2 kHz) or silence. | FFmpeg `mp2` |
| `mux` | Transport stream at a constant rate: PAT and PMT 10 times a second, SDT twice, PCR each 40 ms, null packets. | FFmpeg `mpegts` muxer |
| `output` | `.ts` file, UDP, RTP (payload type 33), 7 packets in each datagram. | `Sink`, `OutputManager` |
| `generator` | The worker thread: picture, overlay, encoder, sound, muxer, output, statistics, preview. | `VideoGenerator` |

## Not ported

These parts of the C++ tool need FFmpeg or the transmitter. They are not in this port.

| C++ feature | Reason | What to use |
|---|---|---|
| Input: camera, video file, RTMP server (OBS Studio) | FFmpeg decoders and FFmpeg's RTMP protocol. | Test generator or still picture. |
| Sound: microphone, sound file, sound of a video file | FFmpeg decoders and encoders for arbitrary sound. | Test tone or silence. |
| Video codecs H.264 and H.265, hardware encoders, presets, CRF, constrained VBR, B-frames, free-text FFmpeg arguments | x264, x265 and the hardware encoders are C libraries. | MPEG-2, I/P or I-only, constant bitrate. |
| Audio codecs AAC and AC-3, sample rates other than 48 kHz | FFmpeg encoders. | MPEG-1 Layer II, 48 kHz. |
| Picture formats other than PNG, JPEG, BMP | FFmpeg decoders. | Convert the picture. |
| Output "Transmitter", several generators as the programmes of one multiplex, generator numbers 1 to 8 | They connect to the C++ transmitter. The Rust transmitter (`rusty-air-sdr-tx`) takes a `.ts` file. | Write a `.ts` file and give it to the transmitter. |
| Drag and drop of files on the window | Not made yet. | The File and Folder buttons. |

The tool uses no OnAir server (the RTMP server of the C++ tool is a listener on the local computer). No network
feature was removed for that reason.

## Differences that you can see

- The settings file `videogen.txt` has the same keys. A file of the C++ program can be read: its encoder names are
  ignored, and "I/P/B" becomes "I/P". The input and output settings of this port have keys that start with `rs.`.
- `videogen_overlay.txt` and `videogen_modes.txt` have the same format.
- The default output is a UDP stream to `udp://127.0.0.1:5000`. The default service name is "RustyAirSDR video".
- MPEG-2 can signal only some frame rates. The window offers those (1 to 50 fps).
- The estimate has no "video peak": the rate control is constant bitrate only.

## Tests

`cargo test -p rusty-air-sdr-videogen` (29 tests) and `cargo test -p rusty-air-sdr-app videogen` (3 tests). The known answers of the
mode selector are those of `tests/tv/test_dvb_modes.cpp`. When the programs `ffmpeg` and `ffprobe` are installed, the
tests also decode the output of the encoder and of the muxer with them, and compare the short coefficient codes with
the escape codes. Without these programs those tests do nothing.
