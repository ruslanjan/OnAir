/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors */

/* The example plugin in C (onair-rs/docs/PLUGINS.md): a mode that reports when a carrier comes on. */
#include "onair_plugin.h"

static unsigned char heap[1 << 16];
static size_t used;

int32_t onair_abi(void) { return ONAIR_PLUGIN_ABI; }

void* onair_alloc(size_t size) {
    size = (size + 7) & ~(size_t)7;
    if (used + size > sizeof heap) return 0;
    void* p = heap + used;
    used += size;
    return p;
}

static double threshold = 0.25;
static int loud;

int32_t onair_mode_open(int32_t index, double sample_rate) {
    (void)index; (void)sample_rate;
    return 0;
}

/* Reports "carrier on" when the mean power of a block goes above the threshold. */
void onair_mode_process(const float* iq, size_t count) {
    double power = 0;
    for (size_t i = 0; i < count; i++) power += iq[2 * i] * iq[2 * i] + iq[2 * i + 1] * iq[2 * i + 1];
    int now = count > 0 && power / count > threshold;
    if (now && !loud) {
        onair_decode_begin("carrier on", 10);
        onair_decode_field("kind", 4, "carrier", 7);
        onair_decode_end();
    }
    loud = now;
    onair_status(now ? "carrier" : "no signal", now ? 7 : 9, now, 0.0f / 0.0f);
}
