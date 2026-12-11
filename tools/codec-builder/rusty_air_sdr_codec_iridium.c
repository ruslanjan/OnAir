// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

/* RustyAirSDR speech codec plug-in wrapper "iridium" for the build helper (tools/codec-builder). This file contains no codec: it only
 * calls the Iridium voice decoder of osmo-ir77 (codec/ambe.h, AGPL-3.0-or-later, (C) Sylvain Munaut), which the helper script
 * downloads and compiles on the user's own computer. RustyAirSDR ships neither osmo-ir77 nor any binary built from this.
 * ABI: docs/CODECS.md "Speech codec plug-ins".
 *
 * One frame in: the 39 bytes (312 bits) of an Iridium voice field as received. That is one superframe of two voice frames.
 * Out: 720 samples (2 x 360) at 8 kHz, 16 bit, one channel. A fill superframe (first and last byte 0xff) gives no samples. */
#include <stddef.h>
#include <stdint.h>
#include "ambe.h"

#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API __attribute__((visibility("default")))
#endif

enum { FRAME_BYTES = 39, FRAME_SAMPLES = 720 };

API void* rusty_air_sdr_speech_open(void) { return ir77_ambe_decode_alloc(); }

API void rusty_air_sdr_speech_close(void* state) {
    if (state) ir77_ambe_decode_release((struct ir77_ambe_decoder*)state);
}

API int rusty_air_sdr_speech_sample_rate(void) { return 8000; }

API int rusty_air_sdr_speech_decode(void* state, const uint8_t* coded, size_t nbytes, int16_t* pcm, size_t max_samples) {
    if (!state || !coded || !pcm || nbytes != FRAME_BYTES || max_samples < FRAME_SAMPLES) return -1;
    if (coded[0] == 0xff && coded[FRAME_BYTES - 1] == 0xff) return 0;
    if (ir77_ambe_decode_superframe((struct ir77_ambe_decoder*)state, pcm, FRAME_SAMPLES, coded) < 0) return -1;
    return FRAME_SAMPLES;
}
