// SPDX-License-Identifier: BSD-2-Clause-Patent
// Pure, host-testable state machine for FuxiSleep pending-edge consumption and dark-wake promotion.
#ifndef FUXI_SLEEP_PENDING_H
#define FUXI_SLEEP_PENDING_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
    FUXI_SLEEP_WAKE_NONE  = 0u,
    FUXI_SLEEP_WAKE_POWER = 1u,
    FUXI_SLEEP_WAKE_TOUCH = 2u,
};

struct fuxi_sleep_pending_state {
    volatile uint32_t power_edges_seen;
    volatile uint32_t pending_user_wake;
};

static inline void fuxi_sleep_pending_begin_sleep(struct fuxi_sleep_pending_state *s, uint32_t current_edges) {
    if (!s) return;
    __atomic_store_n(&s->power_edges_seen, current_edges, __ATOMIC_RELEASE);
    __atomic_store_n(&s->pending_user_wake, FUXI_SLEEP_WAKE_NONE, __ATOMIC_RELEASE);
}

// Consumes any new power-key edge exactly once so DarkWake retries cannot spin forever on the same edge.
static inline int fuxi_sleep_pending_check(struct fuxi_sleep_pending_state *s,
                                           uint32_t current_edges,
                                           int rsc_busy,
                                           int rtc_rc,
                                           volatile int *wake_source) {
    if (!s) return (rsc_busy || rtc_rc) ? 1 : 0;
    const uint32_t seen = __atomic_load_n(&s->power_edges_seen, __ATOMIC_ACQUIRE);
    const int key = (current_edges != seen);
    if (!key && !rsc_busy && !rtc_rc) return 0;
    if (key) {
        __atomic_store_n(&s->power_edges_seen, current_edges, __ATOMIC_RELEASE);
        if (wake_source) *wake_source = (int)FUXI_SLEEP_WAKE_POWER;
        __atomic_store_n(&s->pending_user_wake, FUXI_SLEEP_WAKE_POWER, __ATOMIC_RELEASE);
    }
    return 1;
}

static inline void fuxi_sleep_pending_note_wake(struct fuxi_sleep_pending_state *s, int wake_source) {
    if (!s) return;
    if (wake_source == (int)FUXI_SLEEP_WAKE_POWER || wake_source == (int)FUXI_SLEEP_WAKE_TOUCH) {
        __atomic_store_n(&s->pending_user_wake, (uint32_t)wake_source, __ATOMIC_RELEASE);
    }
}

static inline uint32_t fuxi_sleep_pending_peek_user_wake(const struct fuxi_sleep_pending_state *s) {
    return s ? __atomic_load_n(&s->pending_user_wake, __ATOMIC_ACQUIRE) : (uint32_t)FUXI_SLEEP_WAKE_NONE;
}

static inline uint32_t fuxi_sleep_pending_take_user_wake(struct fuxi_sleep_pending_state *s) {
    return s ? __atomic_exchange_n(&s->pending_user_wake, (uint32_t)FUXI_SLEEP_WAKE_NONE, __ATOMIC_ACQ_REL) : (uint32_t)FUXI_SLEEP_WAKE_NONE;
}

#ifdef __cplusplus
}
#endif

#endif
