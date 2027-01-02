// SPDX-License-Identifier: BSD-2-Clause-Patent
// Host test for package/FuxiSleepPending.h.
#include <stdio.h>
#include <stdlib.h>
#include "../FuxiSleepPending.h"

static unsigned gChecks, gFailed;
#define CHECK(cond) do { \
    ++gChecks; \
    if (!(cond)) { \
        ++gFailed; \
        fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #cond); \
    } \
} while (0)

int main(void) {
    struct fuxi_sleep_pending_state s = {0, 0};
    volatile int wake = 0;

    // 1. Clean sleep entry with no pending edge, RSC idle, RTC ok.
    fuxi_sleep_pending_begin_sleep(&s, 10u);
    CHECK(fuxi_sleep_pending_check(&s, 10u, 0, 0, &wake) == 0);
    CHECK(wake == 0);
    CHECK(fuxi_sleep_pending_peek_user_wake(&s) == FUXI_SLEEP_WAKE_NONE);

    // 2. Single power-key edge wakes once, consumes the edge, and arms user-wake promotion.
    CHECK(fuxi_sleep_pending_check(&s, 11u, 0, 0, &wake) == 1);
    CHECK(wake == (int)FUXI_SLEEP_WAKE_POWER);
    CHECK(fuxi_sleep_pending_peek_user_wake(&s) == FUXI_SLEEP_WAKE_POWER);

    // 3. Immediate DarkWake retry with the same edge MUST NOT spin in ArmcpuWakePending.
    wake = 0;
    CHECK(fuxi_sleep_pending_check(&s, 11u, 0, 0, &wake) == 0);
    CHECK(wake == 0);

    // 4. Consuming user wake returns it exactly once (prevents double requestUserActive).
    CHECK(fuxi_sleep_pending_take_user_wake(&s) == FUXI_SLEEP_WAKE_POWER);
    CHECK(fuxi_sleep_pending_take_user_wake(&s) == FUXI_SLEEP_WAKE_NONE);

    // 5. A subsequent press triggers again, including across 32-bit wraparound.
    fuxi_sleep_pending_begin_sleep(&s, 0xffffffffu);
    wake = 0;
    CHECK(fuxi_sleep_pending_check(&s, 0u, 0, 0, &wake) == 1);
    CHECK(wake == (int)FUXI_SLEEP_WAKE_POWER);
    wake = 0;
    CHECK(fuxi_sleep_pending_check(&s, 0u, 0, 0, &wake) == 0);
    CHECK(fuxi_sleep_pending_take_user_wake(&s) == FUXI_SLEEP_WAKE_POWER);

    // 6. RSC busy / RTC error still block sleep without fabricating a power-key wake.
    wake = 0;
    CHECK(fuxi_sleep_pending_check(&s, 0u, 1, 0, &wake) == 1);
    CHECK(wake == 0);
    CHECK(fuxi_sleep_pending_peek_user_wake(&s) == FUXI_SLEEP_WAKE_NONE);
    CHECK(fuxi_sleep_pending_check(&s, 0u, 0, -5, &wake) == 1);
    CHECK(wake == 0);
    CHECK(fuxi_sleep_pending_peek_user_wake(&s) == FUXI_SLEEP_WAKE_NONE);

    // 7. Only power and touch wakes arm user-wake promotion; alarm/modem/wifi stay dark wakes.
    fuxi_sleep_pending_note_wake(&s, 3);
    fuxi_sleep_pending_note_wake(&s, 4);
    fuxi_sleep_pending_note_wake(&s, 5);
    CHECK(fuxi_sleep_pending_peek_user_wake(&s) == FUXI_SLEEP_WAKE_NONE);
    fuxi_sleep_pending_note_wake(&s, (int)FUXI_SLEEP_WAKE_TOUCH);
    CHECK(fuxi_sleep_pending_take_user_wake(&s) == FUXI_SLEEP_WAKE_TOUCH);
    CHECK(fuxi_sleep_pending_peek_user_wake(&s) == FUXI_SLEEP_WAKE_NONE);

    // 8. begin_sleep clears any stale pending user wake before entering a new sleep.
    fuxi_sleep_pending_note_wake(&s, (int)FUXI_SLEEP_WAKE_POWER);
    fuxi_sleep_pending_begin_sleep(&s, 42u);
    CHECK(fuxi_sleep_pending_peek_user_wake(&s) == FUXI_SLEEP_WAKE_NONE);
    CHECK(fuxi_sleep_pending_check(&s, 42u, 0, 0, &wake) == 0);

    if (gFailed) {
        fprintf(stderr, "FAIL (%u checks, %u failed)\n", gChecks, gFailed);
        return 1;
    }
    printf("PASS (%u checks, 0 failed)\n", gChecks);
    return 0;
}
