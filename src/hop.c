// Copyright 2026 Roman Kuzmitskii (@damex)
// SPDX-License-Identifier: MIT

/*
 * Shared channel layer for the hop engine.
 * Owns the channel table and the radio retune; the per-role engines (hop_central.c,
 * hop_peripheral.c) set hop_index and call apply_hop_channel.
 */
#define DT_DRV_COMPAT zmk_split_esb

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <esb.h>

#include "hop.h"
#include "hop_internal.h"

LOG_MODULE_DECLARE(zmk_split_esb, CONFIG_ZMK_SPLIT_ESB_LOG_LEVEL);

static const uint8_t hop_channels[] = DT_INST_PROP(0, hop_channels);
BUILD_ASSERT(HOP_COUNT >= 1, "hop-channels needs at least one channel");
uint8_t hop_index;

/* Retune with the ISR masked: esb_stop_rx() briefly nulls the radio disabled-callback,
 * and a DISABLED event landing there mid-reconfigure faults the device.
 * Skip the work when the channel is unchanged, so a redundant retune never tears down RX. */
static uint8_t applied_index;
void apply_hop_channel(void) {
    if (hop_index == applied_index) {
        return;
    }
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    applied_index = hop_index;
    unsigned int key = irq_lock();
    esb_stop_rx();
    esb_set_rf_channel(hop_channels[hop_index]);
    esb_start_rx();
    irq_unlock(key);
#else
    /* PTX: esb_set_rf_channel refuses with -EBUSY unless the radio is idle, and at
     * high report rates the radio is mid-TX much of the time. A silently lost retune
     * strands the radio on the old channel while the hop engine believes it moved,
     * killing the link until traffic stops. Retry across TX gaps without irq_lock
     * (masking the radio ISR would keep the state from ever reaching idle); on
     * persistent busy leave applied_index stale so the next window retries. */
    for (int attempt = 0; attempt < 50; attempt++) {
        if (esb_set_rf_channel(hop_channels[hop_index]) == 0) {
            applied_index = hop_index;
            return;
        }
        k_busy_wait(100);
    }
    LOG_WRN("hop retune deferred, radio stayed busy (index %u)", hop_index);
#endif
}

uint8_t hop_current_channel(void) {
    return hop_channels[hop_index];
}
