// Copyright 2026 Roman Kuzmitskii (@damex)
// SPDX-License-Identifier: MIT

/*
 * Peripheral half of the ESB radio layer: uplink send and keepalive.
 */
#include <errno.h>
#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <esb.h>

#include "esb_keepalive.h"
#include "esb_link.h"
#include "esb_link_internal.h"
#include "hop.h"

LOG_MODULE_DECLARE(zmk_split_esb, CONFIG_ZMK_SPLIT_ESB_LOG_LEVEL);

BUILD_ASSERT(ESB_KEEPALIVE_LENGTH <= CONFIG_ZMK_SPLIT_ESB_MAX_PAYLOAD,
             "keepalive does not fit in one ESB payload");

BUILD_ASSERT(DT_HAS_CHOSEN(zmk_esb_self), "peripheral needs a chosen zmk,esb-self");
static const uint8_t self_pipe = DT_PROP(DT_CHOSEN(zmk_esb_self), pipe);

static atomic_t fifo_full_drops;

/* esb_write_payload checks FIFO space before its internal irq_lock, so two
 * submitters racing at a near-full FIFO can overflow the ring. Input thread and
 * system workqueue both submit here: extend esb.c's own lock domain over the
 * unlocked pre-check. */
static int submit_payload(const struct esb_payload *payload) {
    unsigned int key = irq_lock();
    int error = esb_write_payload(payload);
    irq_unlock(key);
    if (error == -ENOMEM) {
        atomic_inc(&fifo_full_drops);
    }
    return error;
}

/* Wedge watchdog, one sample per keepalive window: FIFO-full failures with zero
 * TX completions over consecutive windows mean the ESB state machine is stuck
 * (a healthy radio completes or fails packets while the FIFO holds any), and
 * only reinitialization gets it back. Congestion never trips this: it produces
 * completions continuously. */
void esb_link_check_health(void) {
    static uint32_t last_tx_events;
    static uint8_t wedged_windows;
    uint32_t events = esb_link_tx_events();
    uint32_t drops = (uint32_t)atomic_set(&fifo_full_drops, 0);
    bool wedged = drops > 0 && events == last_tx_events;
    last_tx_events = events;
    if (!wedged) {
        wedged_windows = 0;
        return;
    }
    if (++wedged_windows < 3) {
        return;
    }
    wedged_windows = 0;
    LOG_ERR("radio wedged: TX FIFO full with no TX completions for 3 windows, reinitializing");
    (void)esb_link_radio_recover();
}

int esb_link_send(const uint8_t *data, size_t length, bool ack) {
    if (length > CONFIG_ZMK_SPLIT_ESB_MAX_PAYLOAD) {
        return -EMSGSIZE;
    }
    hop_note_data_sent();
    struct esb_payload payload = {0};
    payload.pipe = self_pipe;
    payload.noack = !ack;
    payload.length = (uint8_t)length;
    memcpy(payload.data, data, length);
    int error = submit_payload(&payload);
    if (error) {
        /* For lossy (no-ack) packets, FIFO-full is an expected transient drop at high
         * rates — log at DBG and return success so the batch resets cleanly.
         * For ack-required packets, propagate the error so callers can see it. */
        if (error == -ENOMEM && !ack) {
            LOG_DBG("uplink drop (FIFO full), noack packet");
            return 0;
        }
        LOG_WRN("uplink event dropped, esb_write_payload returned %d", error);
    }
    return error;
}

void esb_link_send_keepalive(uint8_t state, const uint8_t *position_bitmap) {
    struct esb_payload keepalive = {0};
    keepalive.pipe = self_pipe;
    keepalive.length = ESB_KEEPALIVE_LENGTH;
    esb_keepalive_encode(keepalive.data, state, position_bitmap);
    (void)submit_payload(&keepalive);
}

int esb_link_role_start(void) {
    return 0;
}

void esb_link_role_rx_done(void) {
}
