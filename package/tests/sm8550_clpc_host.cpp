// SPDX-License-Identifier: BSD-2-Clause-Patent
// Comprehensive ASan + UBSan host unit tests for package/Sm8550ClpcPolicy.h:
//   1. Constants, topology masks, and WI create_flags decoding
//   2. PMUv3 IPC/CPI Q10 stall modulator & monotonic demand multiplier
//   3. Per-domain piecewise-linear asymmetric utilization PI controller
//   4. Work Interval variance-aware EWMA deadline control effort & decay
//   5. UI vs Non-UI scheduler latency PI controller
//   6. Thread Group cluster preference policy & hysteresis
//   7. Dynamic Edge matrix policy & XNU non-decreasing QoS strictness verifier
//   8. Exhaustive P-cluster dynamic core rotation & disjointness invariants
//   9. Exhaustive native iOS SFI policy & min-on-time invariants
//  10. Composable 3-domain DVFS arbitrator & end-to-end closed-loop integration
//
// Build & run:
//   clang++ -std=c++17 -O1 -g -fsanitize=address,undefined -Wall -Wextra -Werror \
//     -I/home/allenwdk/UniXNU-nuwa/UniXNU-nuwa/package \
//     /home/allenwdk/UniXNU-nuwa/UniXNU-nuwa/package/tests/sm8550_clpc_host.cpp \
//     -o /tmp/sm8550_clpc_host && /tmp/sm8550_clpc_host

#include <cassert>
#include <climits>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "Sm8550ClpcPolicy.h"

namespace {

constexpr uint64_t kUs = 1000ULL;
constexpr uint64_t kMs = 1000000ULL;

void test_constants_and_wi_flags() {
    static_assert(SM8550_CLPC_DOMAINS == 3u, "SM8550 has 3 EPSS domains");
    static_assert(SM8550_CLPC_CPUS == 8u, "SM8550 has 8 CPUs");
    static_assert(SM8550_CLPC_PSETS == 2u, "SM8550 2-pset fallback count");
    static_assert(SM8550_CLPC_MAX_PSETS == 3u, "SM8550 Tier-A max psets = 3");
    static_assert(SM8550_CLPC_PSET_E == 0u, "pset0 = E");
    static_assert(SM8550_CLPC_PSET_P == 1u, "pset1 = P (2-pset alias)");
    static_assert(SM8550_CLPC_PSET_GOLD == 1u, "pset1 = Gold-P (3-pset)");
    static_assert(SM8550_CLPC_PSET_PRIME == 2u, "pset2 = Prime-P (3-pset)");
    static_assert(SM8550_CLPC_PERFCTL_CLASSES == 10u, "XNU PERFCONTROL_CLASS_MAX=10");
    static_assert(SM8550_WI_MAX == 8u, "8 WI classes");

    static_assert(SM8550_TG_FLAG_EFFICIENT == 0x1u, "");
    static_assert(SM8550_TG_FLAG_APPLICATION == 0x2u, "");
    static_assert(SM8550_TG_FLAG_CRITICAL == 0x4u, "");
    static_assert(SM8550_TG_FLAG_BEST_EFFORT == 0x8u, "");
    static_assert(SM8550_TG_FLAG_UI_APP == 0x100u, "");
    static_assert(SM8550_TG_FLAG_MANAGED == 0x200u, "");
    static_assert(SM8550_TG_FLAG_STRICT_TIMERS == 0x400u, "");
    static_assert(SM8550_TG_FLAG_GAME_MODE == 0x800u, "");
    static_assert(SM8550_TG_FLAG_CARPLAY_MODE == 0x1000u, "");

    // Valid WI classes 0..7 with arbitrary low 28 flag bits set.
    for (uint32_t cls = 0u; cls < 8u; cls++) {
        uint32_t flags = (cls << 28) | 0x0ABCDEF1u;
        assert(sm8550_clpc_wi_class_from_flags(flags) == cls);
    }
    // Invalid upper nibbles 8..15 must safely map to SM8550_WI_DEFAULT (0).
    for (uint32_t cls = 8u; cls <= 15u; cls++) {
        uint32_t flags = (cls << 28) | 0x0FFFFFFFu;
        assert(sm8550_clpc_wi_class_from_flags(flags) == SM8550_WI_DEFAULT);
    }
}

void test_ipc_modulator() {
    // Tiny windows below 10000 cycles must return 0 (noise suppression).
    assert(sm8550_clpc_ipc_q10(0ULL, 0ULL) == 0u);
    assert(sm8550_clpc_ipc_q10(5000ULL, 1ULL) == 0u);
    assert(sm8550_clpc_ipc_q10(9999ULL, 9999ULL) == 0u);

    // Threshold and exact ratios.
    assert(sm8550_clpc_ipc_q10(10000ULL, 10000ULL) == 1024u);
    assert(sm8550_clpc_ipc_q10(5000ULL, 10000ULL) == 512u);
    assert(sm8550_clpc_ipc_q10(20000ULL, 10000ULL) == 2048u);
    assert(sm8550_clpc_ipc_q10(40000ULL, 10000ULL) == 4096u);
    assert(sm8550_clpc_ipc_q10(100000ULL, 10000ULL) == 4096u); // clamped

    // Extreme UINT64_MAX overflow immunity.
    assert(sm8550_clpc_ipc_q10(UINT64_MAX, 10000ULL) == 4096u);
    assert(sm8550_clpc_ipc_q10(UINT64_MAX, UINT64_MAX) == 1024u);
    assert(sm8550_clpc_ipc_q10(UINT64_MAX / 2ULL, UINT64_MAX) == 512u);
    assert(sm8550_clpc_ipc_q10(UINT64_MAX, UINT64_MAX / 2ULL) == 2048u);
    assert(sm8550_clpc_ipc_q10(UINT64_MAX - 10ULL, UINT64_MAX) >= 1023u);
    assert(sm8550_clpc_ipc_q10(0ULL, UINT64_MAX) == 0u);

    // PMU disabled (ipc == 0) -> neutral 1000 in all modes.
    for (uint8_t u = 0u; u <= 1u; u++) {
        for (uint8_t e = 0u; e <= 1u; e++) {
            assert(sm8550_clpc_ipc_scale_pm(0u, u, e) == 1000u);
        }
    }

    // Memory-stalled (< 350): 850 when not urgent, 1000 when urgent.
    assert(sm8550_clpc_ipc_scale_pm(1u, 0u, 0u) == 850u);
    assert(sm8550_clpc_ipc_scale_pm(349u, 0u, 1u) == 850u);
    assert(sm8550_clpc_ipc_scale_pm(200u, 1u, 0u) == 1000u);
    assert(sm8550_clpc_ipc_scale_pm(349u, 1u, 1u) == 1000u);

    // Key landmarks across ramp.
    assert(sm8550_clpc_ipc_scale_pm(350u, 0u, 0u) == 850u);
    assert(sm8550_clpc_ipc_scale_pm(850u, 0u, 0u) == 1000u);
    assert(sm8550_clpc_ipc_scale_pm(1150u, 0u, 0u) == 1050u);
    assert(sm8550_clpc_ipc_scale_pm(1200u, 0u, 0u) > 1050u);
    assert(sm8550_clpc_ipc_scale_pm(2048u, 0u, 0u) == 1120u); // P domain peak
    assert(sm8550_clpc_ipc_scale_pm(4096u, 0u, 0u) == 1120u);
    assert(sm8550_clpc_ipc_scale_pm(2048u, 0u, 1u) == 1080u); // E domain peak
    assert(sm8550_clpc_ipc_scale_pm(4096u, 0u, 1u) == 1080u);

    // Strict monotonicity and range check over all IPC values [1..4096].
    for (uint8_t u = 0u; u <= 1u; u++) {
        for (uint8_t e = 0u; e <= 1u; e++) {
            uint32_t prev = sm8550_clpc_ipc_scale_pm(1u, u, e);
            for (uint32_t ipc = 1u; ipc <= 4096u; ipc++) {
                uint32_t cur = sm8550_clpc_ipc_scale_pm(ipc, u, e);
                assert(cur >= prev);
                assert(cur >= (u ? 1000u : 850u));
                assert(cur <= (e ? 1080u : 1120u));
                prev = cur;
            }
        }
    }
}

void test_util_pi_controller() {
    // NULL and zero max_freq guards.
    assert(sm8550_clpc_util_pi_step(nullptr, 500u, 1000000u, 2000000u, 1000u, 2ULL * kMs, 0u) == 0u);
    sm8550_clpc_util_pi pi;
    sm8550_clpc_util_pi_init(&pi);
    assert(sm8550_clpc_util_pi_step(&pi, 500u, 1000000u, 0u, 1000u, 2ULL * kMs, 0u) == 0u);

    // 1. Instant hispeed jump when busy_pm >= 900.
    sm8550_clpc_util_pi_init(&pi);
    uint32_t eff = sm8550_clpc_util_pi_step(&pi, 900u, 600000u, 3187200u, 850u, 2ULL * kMs, SM8550_CLPC_DOMAIN_PRIME);
    assert(eff == 1000u);
    assert(pi.integral_pm == 1000);
    assert(pi.below_hold_ns == 0ULL);

    // 2. Fast upward convergence within 1-2 windows of 2 ms.
    sm8550_clpc_util_pi_init(&pi);
    // d0 target=800; cur==max, busy=640 => raw_need = 640 * 1000 / 800 = 800 pm.
    uint32_t s1 = sm8550_clpc_util_pi_step(&pi, 640u, 2016000u, 2016000u, 1000u, 2ULL * kMs, SM8550_CLPC_DOMAIN_E);
    uint32_t s2 = sm8550_clpc_util_pi_step(&pi, 640u, 2016000u, 2016000u, 1000u, 2ULL * kMs, SM8550_CLPC_DOMAIN_E);
    assert(s1 >= 600u && s1 <= 800u);
    assert(s2 >= 750u && s2 <= 800u);

    // 3. Domain target ordering (d2 target=750 > d1 target=780 > d0 target=800 demand).
    sm8550_clpc_util_pi pi0, pi1, pi2;
    sm8550_clpc_util_pi_init(&pi0);
    sm8550_clpc_util_pi_init(&pi1);
    sm8550_clpc_util_pi_init(&pi2);
    uint32_t e0 = sm8550_clpc_util_pi_step(&pi0, 600u, 2000000u, 2000000u, 1000u, 10ULL * kMs, SM8550_CLPC_DOMAIN_E);
    uint32_t e1 = sm8550_clpc_util_pi_step(&pi1, 600u, 2000000u, 2000000u, 1000u, 10ULL * kMs, SM8550_CLPC_DOMAIN_GOLD);
    uint32_t e2 = sm8550_clpc_util_pi_step(&pi2, 600u, 2000000u, 2000000u, 1000u, 10ULL * kMs, SM8550_CLPC_DOMAIN_PRIME);
    assert(e0 == 750u); // 600 / 0.80
    assert(e1 == 769u); // 600 / 0.78
    assert(e2 == 800u); // 600 / 0.75
    assert(e2 > e1 && e1 > e0);

    // 4. IPC modulation scales demand proportionally.
    sm8550_clpc_util_pi_init(&pi0);
    sm8550_clpc_util_pi_init(&pi1);
    uint32_t low_ipc = sm8550_clpc_util_pi_step(&pi0, 600u, 2000000u, 2000000u, 850u, 10ULL * kMs, SM8550_CLPC_DOMAIN_GOLD);
    uint32_t high_ipc = sm8550_clpc_util_pi_step(&pi1, 600u, 2000000u, 2000000u, 1120u, 10ULL * kMs, SM8550_CLPC_DOMAIN_GOLD);
    assert(low_ipc < e1 && high_ipc > e1);

    // 5. Micro-step-down hysteresis: 700 us on d0, 500 us on d1/d2.
    sm8550_clpc_util_pi_init(&pi0);
    sm8550_clpc_util_pi_init(&pi1);
    sm8550_clpc_util_pi_init(&pi2);
    pi0.integral_pm = 1000;
    pi1.integral_pm = 1000;
    pi2.integral_pm = 1000;

    // 300 us idle: all 3 domains must hold at 1000.
    assert(sm8550_clpc_util_pi_step(&pi0, 0u, 2000000u, 2000000u, 1000u, 300ULL * kUs, SM8550_CLPC_DOMAIN_E) == 1000u);
    assert(sm8550_clpc_util_pi_step(&pi1, 0u, 2800000u, 2800000u, 1000u, 300ULL * kUs, SM8550_CLPC_DOMAIN_GOLD) == 1000u);
    assert(sm8550_clpc_util_pi_step(&pi2, 0u, 3187200u, 3187200u, 1000u, 300ULL * kUs, SM8550_CLPC_DOMAIN_PRIME) == 1000u);

    // Another 300 us idle (total 600 us): d0 (< 700 us) MUST still hold 1000; d1/d2 (>= 500 us) begin decaying!
    assert(sm8550_clpc_util_pi_step(&pi0, 0u, 2000000u, 2000000u, 1000u, 300ULL * kUs, SM8550_CLPC_DOMAIN_E) == 1000u);
    assert(sm8550_clpc_util_pi_step(&pi1, 0u, 2800000u, 2800000u, 1000u, 300ULL * kUs, SM8550_CLPC_DOMAIN_GOLD) < 1000u);
    assert(sm8550_clpc_util_pi_step(&pi2, 0u, 3187200u, 3187200u, 1000u, 300ULL * kUs, SM8550_CLPC_DOMAIN_PRIME) < 1000u);

    // Another 300 us idle on d0 (total 900 us >= 700 us): d0 now begins decaying!
    assert(sm8550_clpc_util_pi_step(&pi0, 0u, 2000000u, 2000000u, 1000u, 300ULL * kUs, SM8550_CLPC_DOMAIN_E) < 1000u);

    // 6. Smooth slow decay (~1/16 per 2 ms) glides cleanly to 0 without oscillation.
    sm8550_clpc_util_pi_init(&pi);
    pi.integral_pm = 1000;
    uint32_t prev = 1000u;
    uint32_t first_step = sm8550_clpc_util_pi_step(&pi, 0u, 2800000u, 2800000u, 1000u, 2ULL * kMs, SM8550_CLPC_DOMAIN_GOLD);
    // ~6.25% drop => 937 (allow small rounding tolerance).
    assert(first_step >= 930u && first_step <= 945u);
    prev = first_step;
    for (int i = 0; i < 120; i++) {
        uint32_t cur = sm8550_clpc_util_pi_step(&pi, 0u, 2800000u, 2800000u, 1000u, 2ULL * kMs, SM8550_CLPC_DOMAIN_GOLD);
        assert(cur <= prev);
        prev = cur;
    }
    assert(prev == 0u);

    // 7. Extreme inputs / overflow / dt=0 / negative integral recovery.
    pi.integral_pm = -500;
    pi.below_hold_ns = UINT64_MAX - 5ULL;
    assert(sm8550_clpc_util_pi_step(&pi, 0u, UINT32_MAX, UINT32_MAX, 1000u, 0ULL, 0u) == 0u);
    uint32_t huge = sm8550_clpc_util_pi_step(&pi, 500u, UINT32_MAX, UINT32_MAX, 1200u, UINT64_MAX, 1u);
    assert(huge <= 1000u && huge > 0u);
    pi.below_hold_ns = UINT64_MAX - 5ULL;
    uint32_t sat_down = sm8550_clpc_util_pi_step(&pi, 0u, UINT32_MAX, UINT32_MAX, 1000u, UINT64_MAX, 1u);
    assert(sat_down == 0u);
    assert(pi.below_hold_ns == UINT64_MAX);
}

void test_wi_tracker() {
    assert(sm8550_clpc_wi_notify(nullptr, SM8550_WI_CA_RENDER, 0, 0, 0, 0, 0) == 0u);
    assert(sm8550_clpc_wi_decay(nullptr, 0, 0) == 0u);

    // 1. CA_RENDER: steady 8 ms work in 16 ms deadline (target=850 pm -> budget=13600 us).
    // Expected effort = 8000 * 1000 / 13600 = 588 pm, gpu_effort == effort.
    sm8550_clpc_wi_tracker tr;
    sm8550_clpc_wi_tracker_init(&tr);
    uint64_t t = 100ULL * kMs;
    uint32_t eff = sm8550_clpc_wi_notify(
        &tr, SM8550_WI_CA_RENDER,
        t + 8ULL * kMs, t, t + 8ULL * kMs, t + 16ULL * kMs, 0ULL);
    assert(eff == 588u);
    assert(tr.gpu_effort_pm == 588u);
    assert(tr.notify_count == 1u);
    assert(tr.overrun_count == 0u);
    assert(tr.overrun_streak == 0u);

    // 2. Variance awareness: jittery frames (alternating 4 ms / 12 ms, mean ~8 ms)
    // must demand strictly MORE effort than steady 8 ms frames!
    sm8550_clpc_wi_tracker jitter;
    sm8550_clpc_wi_tracker_init(&jitter);
    for (int i = 0; i < 8; i++) {
        uint64_t w = (i & 1) ? (12ULL * kMs) : (4ULL * kMs);
        uint64_t start = (uint64_t)(i + 1) * 16ULL * kMs;
        sm8550_clpc_wi_notify(&jitter, SM8550_WI_CA_RENDER, start + w, start, start + w, start + 16ULL * kMs, 0ULL);
    }
    assert(jitter.ewma_dev_us > 1000ULL);
    assert(jitter.effort_pm > eff);
    assert(jitter.gpu_effort_pm == jitter.effort_pm);

    // 3. Overrun streak bonus (+150 pm per overrun, capped) and recovery.
    sm8550_clpc_wi_tracker ov;
    sm8550_clpc_wi_tracker_init(&ov);
    // Start with light frame 3 ms / 16 ms (base effort ~220 pm).
    uint32_t base = sm8550_clpc_wi_notify(&ov, SM8550_WI_CA_RENDER, 103ULL * kMs, 100ULL * kMs, 103ULL * kMs, 116ULL * kMs, 0ULL);
    assert(base < 300u);
    // Now finish > deadline (overrun!): 17 ms work in 16 ms deadline.
    uint32_t after_ov1 = sm8550_clpc_wi_notify(&ov, SM8550_WI_CA_RENDER, 137ULL * kMs, 120ULL * kMs, 137ULL * kMs, 136ULL * kMs, 0ULL);
    assert(ov.overrun_count == 1u);
    assert(ov.overrun_streak == 1u);
    assert(after_ov1 > base + 150u);
    // Second consecutive overrun pushes higher (capped <= 1000).
    uint32_t after_ov2 = sm8550_clpc_wi_notify(&ov, SM8550_WI_CA_RENDER, 157ULL * kMs, 140ULL * kMs, 157ULL * kMs, 156ULL * kMs, 0ULL);
    assert(ov.overrun_count == 2u);
    assert(ov.overrun_streak == 2u);
    assert(after_ov2 >= after_ov1 && after_ov2 <= 1000u);
    // Clean frame decrements overrun_streak.
    sm8550_clpc_wi_notify(&ov, SM8550_WI_CA_RENDER, 165ULL * kMs, 160ULL * kMs, 165ULL * kMs, 176ULL * kMs, 0ULL);
    assert(ov.overrun_streak == 1u);

    // 4. COREAUDIO: tighter target (500 pm) & min_constraint (1000 us), does NOT export gpu_effort.
    sm8550_clpc_wi_tracker audio;
    sm8550_clpc_wi_tracker_init(&audio);
    // 1 ms work in 4 ms deadline -> budget = 2000 us -> effort = 500 pm.
    uint32_t aeff = sm8550_clpc_wi_notify(&audio, SM8550_WI_COREAUDIO, 11ULL * kMs, 10ULL * kMs, 11ULL * kMs, 14ULL * kMs, 0ULL);
    assert(aeff == 500u);
    assert(audio.gpu_effort_pm == 0u);

    // 5. GPU export policy across all 8 WI classes.
    const uint8_t expected_gpu[SM8550_WI_MAX] = { 0u, 0u, 1u, 1u, 0u, 1u, 1u, 1u };
    for (uint8_t cls = 0u; cls < SM8550_WI_MAX; cls++) {
        sm8550_clpc_wi_tracker ct;
        sm8550_clpc_wi_tracker_init(&ct);
        uint32_t e = sm8550_clpc_wi_notify(&ct, cls, 14ULL * kMs, 10ULL * kMs, 14ULL * kMs, 20ULL * kMs, 1ULL);
        assert(e > 0u && e <= 1000u);
        if (expected_gpu[cls]) {
            assert(ct.gpu_effort_pm == e);
        } else {
            assert(ct.gpu_effort_pm == 0u);
        }
    }

    // 6. HID_DELIVERY synthetic constraint (deadline_ns <= start_ns).
    sm8550_clpc_wi_tracker hid2, hid1;
    sm8550_clpc_wi_tracker_init(&hid2);
    sm8550_clpc_wi_tracker_init(&hid1);
    // complexity == 2 -> 1000 us constraint, measured 400 us work -> budget = 500 us -> 800 pm.
    uint32_t h2 = sm8550_clpc_wi_notify(&hid2, SM8550_WI_HID_DELIVERY, 50ULL * kMs, 50ULL * kMs, 50ULL * kMs + 400ULL * kUs, 0ULL, 2ULL);
    assert(hid2.ewma_constraint_us == 1000ULL);
    assert(h2 == 800u);
    assert(hid2.gpu_effort_pm == 0u);

    // complexity == 1 -> 2400 us constraint, measured 600 us work -> budget = 1200 us -> 500 pm.
    uint32_t h1 = sm8550_clpc_wi_notify(&hid1, SM8550_WI_HID_DELIVERY, 50ULL * kMs, 50ULL * kMs, 50ULL * kMs + 600ULL * kUs, 0ULL, 1ULL);
    assert(hid1.ewma_constraint_us == 2400ULL);
    assert(h1 == 500u);

    // Synthetic pulse (finish == start, deadline == 0) still yields nonzero HID effort.
    sm8550_clpc_wi_tracker hid_pulse;
    sm8550_clpc_wi_tracker_init(&hid_pulse);
    uint32_t hp = sm8550_clpc_wi_notify(&hid_pulse, SM8550_WI_HID_DELIVERY, 50ULL * kMs, 50ULL * kMs, 50ULL * kMs, 0ULL, 2ULL);
    assert(hid_pulse.ewma_constraint_us == 1000ULL);
    assert(hp == 1000u);

    // 7. Default timeout helper and smooth decay to 0.
    assert(sm8550_clpc_wi_default_timeout_ns(&hid2, SM8550_WI_HID_DELIVERY) == 100ULL * kMs);
    assert(sm8550_clpc_wi_default_timeout_ns(&tr, SM8550_WI_CA_RENDER) == 40ULL * kMs); // max(2*16ms, 40ms) = 40ms
    sm8550_clpc_wi_tracker slow30;
    sm8550_clpc_wi_tracker_init(&slow30);
    sm8550_clpc_wi_notify(&slow30, SM8550_WI_CA_RENDER, 100ULL * kMs, 85ULL * kMs, 100ULL * kMs, 118ULL * kMs, 0ULL);
    assert(sm8550_clpc_wi_default_timeout_ns(&slow30, SM8550_WI_CA_RENDER) == 66ULL * kMs); // 2 * 33ms

    // Backwards timestamp & within timeout: no decay.
    uint32_t before_decay = tr.effort_pm;
    assert(sm8550_clpc_wi_decay(&tr, tr.last_update_ns - 1ULL, 40ULL * kMs) == before_decay);
    assert(sm8550_clpc_wi_decay(&tr, tr.last_update_ns + 40ULL * kMs, 40ULL * kMs) == before_decay);
    // Past timeout: decays smoothly.
    uint32_t mid = sm8550_clpc_wi_decay(&tr, tr.last_update_ns + 55ULL * kMs, 40ULL * kMs);
    assert(mid < before_decay && mid > 0u);
    assert(tr.gpu_effort_pm == mid);
    // Far past timeout: reaches 0 cleanly.
    uint32_t end = sm8550_clpc_wi_decay(&tr, tr.last_update_ns + 100ULL * kMs, 40ULL * kMs);
    assert(end == 0u);
    assert(tr.gpu_effort_pm == 0u);
    assert(tr.overrun_streak == 0u);

    // Invalid wi_class and extreme timestamps do not crash or overflow.
    sm8550_clpc_wi_tracker bad;
    sm8550_clpc_wi_tracker_init(&bad);
    uint32_t be = sm8550_clpc_wi_notify(&bad, 99u, UINT64_MAX, 10ULL, UINT64_MAX, UINT64_MAX, 42ULL);
    assert(be <= 1000u);
    assert(sm8550_clpc_wi_decay(&bad, UINT64_MAX, 0ULL) <= 1000u);
}

void test_latency_pi() {
    sm8550_clpc_lat_pi_update(nullptr, 5000ULL, 10000ULL, 2ULL * kMs);

    sm8550_clpc_lat_pi lat;
    sm8550_clpc_lat_pi_init(&lat);

    // Calm: stays 0.
    sm8550_clpc_lat_pi_update(&lat, 300ULL, 1000ULL, 2ULL * kMs);
    assert(lat.ui_effort_pm == 0u && lat.nonui_effort_pm == 0u);
    assert(lat.last_ui_spike_ns == 2ULL * kMs);
    assert(lat.last_nonui_spike_ns == 2ULL * kMs);

    // UI spike > 1000 us raises ui_effort_pm rapidly; nonui stays 0.
    sm8550_clpc_lat_pi_update(&lat, 2500ULL, 1000ULL, 2ULL * kMs);
    assert(lat.ui_effort_pm > 350u && lat.ui_effort_pm <= 1000u);
    assert(lat.nonui_effort_pm == 0u);
    assert(lat.last_ui_spike_ns == 0ULL);

    // Deadband (500..1000 us) holds ui_effort_pm steady.
    uint32_t held = lat.ui_effort_pm;
    sm8550_clpc_lat_pi_update(&lat, 800ULL, 3000ULL, 2ULL * kMs);
    assert(lat.ui_effort_pm == held);

    // Severe UI spike >= 4000 us hits 1000 immediately.
    sm8550_clpc_lat_pi_update(&lat, 4000ULL, 1000ULL, 2ULL * kMs);
    assert(lat.ui_effort_pm == 1000u);
    assert(lat.last_ui_spike_ns == 0ULL);

    // Non-UI spike > 4000 us raises nonui_effort_pm independently; >= 16000 us hits 1000.
    sm8550_clpc_lat_pi_update(&lat, 800ULL, 8000ULL, 2ULL * kMs);
    assert(lat.nonui_effort_pm > 250u && lat.nonui_effort_pm < 1000u);
    assert(lat.last_nonui_spike_ns == 0ULL);
    sm8550_clpc_lat_pi_update(&lat, 800ULL, 16000ULL, 2ULL * kMs);
    assert(lat.nonui_effort_pm == 1000u);

    // Smooth recovery when UI < 500 us and Non-UI < 2000 us.
    uint32_t prev_ui = lat.ui_effort_pm;
    uint32_t prev_nonui = lat.nonui_effort_pm;
    for (int i = 0; i < 120; i++) {
        sm8550_clpc_lat_pi_update(&lat, 200ULL, 500ULL, 2ULL * kMs);
        assert(lat.ui_effort_pm <= prev_ui);
        assert(lat.nonui_effort_pm <= prev_nonui);
        prev_ui = lat.ui_effort_pm;
        prev_nonui = lat.nonui_effort_pm;
    }
    assert(lat.ui_effort_pm == 0u && lat.nonui_effort_pm == 0u);
    assert(lat.last_ui_spike_ns == 244ULL * kMs); // 2x2ms deadband + 120x2ms recovery
    assert(lat.last_nonui_spike_ns == 240ULL * kMs);

    // Extreme values do not overflow.
    sm8550_clpc_lat_pi_update(&lat, UINT64_MAX, UINT64_MAX, UINT64_MAX);
    assert(lat.ui_effort_pm == 1000u && lat.nonui_effort_pm == 1000u);
    sm8550_clpc_lat_pi_update(&lat, 0ULL, 0ULL, UINT64_MAX);
    assert(lat.ui_effort_pm == 0u && lat.nonui_effort_pm == 0u);
}

void test_tg_cluster_policy() {
    sm8550_clpc_tg_pref_out out;
    sm8550_clpc_tg_eval(nullptr, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    sm8550_clpc_tg_eval(nullptr, nullptr);

    // 1. EFFICIENT / BEST_EFFORT without urgent WI/GPU -> E, RT & ABOVEUI overridden to P.
    sm8550_clpc_tg_policy_in in = {};
    in.tg_flags = SM8550_TG_FLAG_EFFICIENT;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_UTILITY] == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_NONUI] == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_REALTIME] == SM8550_CLPC_PSET_P);
    assert(out.class_pset[SM8550_PERFCTL_ABOVEUI] == SM8550_CLPC_PSET_P);
    assert(out.class_pset[SM8550_PERFCTL_USER_INITIATED] == SM8550_CLPC_PSET_INHERIT);
    assert(out.migrate_running == 0u && out.migrate_runnable == 0u);

    in = {};
    in.tg_flags = SM8550_TG_FLAG_BEST_EFFORT;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_REALTIME] == SM8550_CLPC_PSET_P);

    // EFFICIENT WITH active urgent WI or GPU -> promoted to P!
    in.has_active_wi = 1u;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_P);
    assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_UTILITY] == SM8550_CLPC_PSET_E);
    assert(out.migrate_running == 1u && out.migrate_runnable == 1u);

    // 2. UI_APP / CRITICAL / GAME_MODE / STRICT_TIMERS / active GPU work -> P (BG & UT stay on E).
    const uint32_t promo_cases[4] = {
        SM8550_TG_FLAG_UI_APP,
        SM8550_TG_FLAG_CRITICAL,
        SM8550_TG_FLAG_GAME_MODE,
        SM8550_TG_FLAG_STRICT_TIMERS
    };
    for (uint32_t f : promo_cases) {
        in = {};
        in.tg_flags = f;
        sm8550_clpc_tg_eval(&in, &out);
        assert(out.default_pset == SM8550_CLPC_PSET_P);
        assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);
        assert(out.class_pset[SM8550_PERFCTL_UTILITY] == SM8550_CLPC_PSET_E);
        assert(out.migrate_running == 1u && out.migrate_runnable == 1u);
    }

    in = {};
    in.has_active_gpu_work = 1u;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_P);
    assert(out.migrate_running == 1u && out.migrate_runnable == 1u);

    // 3. System exempt stays on P even under panel_off / thermal_level=3 / LPM.
    in = {};
    in.is_system_exempt = 1u;
    in.panel_off = 1u;
    in.thermal_level = 3u;
    in.power_mode = SM8550_CLPC_PM_LOW_POWER;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_P);
    assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);

    // 4. Normal non-UI TG under panel_off / thermal >= 3 / LPM (< 700 util).
    in = {};
    in.panel_off = 1u;
    in.recent_util_pm = 800u;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_UI] == SM8550_CLPC_PSET_P);
    assert(out.class_pset[SM8550_PERFCTL_ABOVEUI] == SM8550_CLPC_PSET_P);
    assert(out.class_pset[SM8550_PERFCTL_REALTIME] == SM8550_CLPC_PSET_P);

    in = {};
    in.thermal_level = 3u;
    in.recent_util_pm = 800u;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);

    in = {};
    in.power_mode = SM8550_CLPC_PM_LOW_POWER;
    in.recent_util_pm = 650u;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);

    // LPM with util >= 700 and healthy IPC promotes to P!
    in.recent_util_pm = 700u;
    in.recent_ipc_q10 = 800u;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_P);
    assert(out.migrate_running == 1u);

    // 5. Normal non-UI TG active compute promote vs DRAM-stalled reject.
    in = {};
    in.recent_util_pm = 450u;
    in.recent_ipc_q10 = 0u; // PMU unavailable allowed
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_P);
    assert(out.migrate_running == 1u);

    in.recent_ipc_q10 = 399u; // DRAM-stalled (< 400) -> demoted to E!
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_UI] == SM8550_CLPC_PSET_P);

    // 6. 100 ms hysteresis: < 100 ms holds P; >= 100 ms demotes NONUI back to E.
    in = {};
    in.recent_util_pm = 100u;
    in.idle_or_low_ns = 99ULL * kMs;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_P);
    assert(out.migrate_running == 0u && out.migrate_runnable == 0u);

    in.idle_or_low_ns = 100ULL * kMs;
    sm8550_clpc_tg_eval(&in, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_NONUI] == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_UI] == SM8550_CLPC_PSET_P);
}

void test_tg_cluster_policy_3pset() {
    sm8550_clpc_tg_pref_out out, out2;
    sm8550_clpc_tg_eval_ex(nullptr, 3u, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    sm8550_clpc_tg_eval_ex(nullptr, 3u, nullptr);

    // 0. 2-pset delegation: num_psets < 3 matches sm8550_clpc_tg_eval identically.
    sm8550_clpc_tg_policy_in in = {};
    in.has_active_gpu_work = 1u;
    in.tg_flags = SM8550_TG_FLAG_GAME_MODE;
    sm8550_clpc_tg_eval(&in, &out);
    sm8550_clpc_tg_eval_ex(&in, 2u, &out2);
    assert(std::memcmp(&out, &out2, sizeof(out)) == 0);
    assert(out2.default_pset == SM8550_CLPC_PSET_P);

    // 1. EFFICIENT / BEST_EFFORT (no urgent WI/GPU, not exempt) -> E(0), RT/ABOVEUI -> Gold(1).
    in = {};
    in.tg_flags = SM8550_TG_FLAG_EFFICIENT;
    sm8550_clpc_tg_eval_ex(&in, 3u, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_UTILITY] == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_NONUI] == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_REALTIME] == SM8550_CLPC_PSET_GOLD);
    assert(out.class_pset[SM8550_PERFCTL_ABOVEUI] == SM8550_CLPC_PSET_GOLD);
    assert(out.migrate_running == 0u && out.migrate_runnable == 0u);

    in = {};
    in.tg_flags = SM8550_TG_FLAG_BEST_EFFORT;
    sm8550_clpc_tg_eval_ex(&in, 3u, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_REALTIME] == SM8550_CLPC_PSET_GOLD);

    // 2. Cool active GPU work / GAME_MODE -> default Prime(2), NONUI -> Gold(1), BG/UT -> E(0).
    for (int mode = 0; mode < 2; mode++) {
        in = {};
        if (mode == 0) in.has_active_gpu_work = 1u;
        else in.tg_flags = SM8550_TG_FLAG_GAME_MODE;
        in.thermal_level = 1u; // < 2 still cool enough for Prime
        sm8550_clpc_tg_eval_ex(&in, 3u, &out);
        assert(out.default_pset == SM8550_CLPC_PSET_PRIME);
        assert(out.class_pset[SM8550_PERFCTL_NONUI] == SM8550_CLPC_PSET_GOLD);
        assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);
        assert(out.class_pset[SM8550_PERFCTL_UTILITY] == SM8550_CLPC_PSET_E);
        assert(out.class_pset[SM8550_PERFCTL_UI] == SM8550_CLPC_PSET_INHERIT);
        assert(out.migrate_running == 1u && out.migrate_runnable == 1u);
    }

    // 3. Cool CRITICAL / wi_is_audio_or_render (no GPU/GAME_MODE) -> default Gold(1),
    //    UI/ABOVEUI/REALTIME -> Prime(2), BG/UT -> E(0).
    for (int mode = 0; mode < 2; mode++) {
        in = {};
        if (mode == 0) in.tg_flags = SM8550_TG_FLAG_CRITICAL;
        else in.wi_is_audio_or_render = 1u;
        sm8550_clpc_tg_eval_ex(&in, 3u, &out);
        assert(out.default_pset == SM8550_CLPC_PSET_GOLD);
        assert(out.class_pset[SM8550_PERFCTL_UI] == SM8550_CLPC_PSET_PRIME);
        assert(out.class_pset[SM8550_PERFCTL_ABOVEUI] == SM8550_CLPC_PSET_PRIME);
        assert(out.class_pset[SM8550_PERFCTL_REALTIME] == SM8550_CLPC_PSET_PRIME);
        assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);
        assert(out.class_pset[SM8550_PERFCTL_UTILITY] == SM8550_CLPC_PSET_E);
        assert(out.migrate_running == 1u && out.migrate_runnable == 1u);
    }

    // 4. Prime hard-gating: LPM / thermal >= 2 / d2_clipped / panel_off MUST cap at Gold(1),
    //    NEVER assigning Prime(2) to default_pset or any class_pset!
    for (int trig = 0; trig < 4; trig++) {
        for (int gate = 0; gate < 4; gate++) {
            in = {};
            if (trig == 0) in.has_active_gpu_work = 1u;
            else if (trig == 1) in.tg_flags = SM8550_TG_FLAG_GAME_MODE;
            else if (trig == 2) in.tg_flags = SM8550_TG_FLAG_CRITICAL;
            else in.wi_is_audio_or_render = 1u;

            if (gate == 0) in.power_mode = SM8550_CLPC_PM_LOW_POWER;
            else if (gate == 1) in.thermal_level = 2u;
            else if (gate == 2) in.d2_clipped = 1u;
            else in.panel_off = 1u;

            sm8550_clpc_tg_eval_ex(&in, 3u, &out);
            assert(out.default_pset == SM8550_CLPC_PSET_GOLD);
            assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);
            assert(out.class_pset[SM8550_PERFCTL_UTILITY] == SM8550_CLPC_PSET_E);
            assert(out.migrate_running == 1u && out.migrate_runnable == 1u);
            for (uint32_t c = 0u; c < SM8550_CLPC_PERFCTL_CLASSES; c++) {
                assert(out.class_pset[c] != SM8550_CLPC_PSET_PRIME);
            }
        }
    }

    // 5. UI_APP / STRICT_TIMERS / has_active_wi (non-game) -> Gold(1), BG/UT -> E(0), migrate=1.
    for (int k = 0; k < 3; k++) {
        in = {};
        if (k == 0) in.tg_flags = SM8550_TG_FLAG_UI_APP;
        else if (k == 1) in.tg_flags = SM8550_TG_FLAG_STRICT_TIMERS;
        else in.has_active_wi = 1u;
        sm8550_clpc_tg_eval_ex(&in, 3u, &out);
        assert(out.default_pset == SM8550_CLPC_PSET_GOLD);
        assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);
        assert(out.class_pset[SM8550_PERFCTL_UTILITY] == SM8550_CLPC_PSET_E);
        assert(out.migrate_running == 1u && out.migrate_runnable == 1u);
    }

    // 6. System exempt -> Gold(1), BG/UT -> E(0).
    in = {};
    in.is_system_exempt = 1u;
    in.panel_off = 1u;
    in.thermal_level = 3u;
    in.power_mode = SM8550_CLPC_PM_LOW_POWER;
    sm8550_clpc_tg_eval_ex(&in, 3u, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_GOLD);
    assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);
    assert(out.migrate_running == 0u && out.migrate_runnable == 0u);

    // 7. Normal non-UI TG in 3-pset mode (panel_off / thermal>=3 / LPM / stalled / active / hysteresis).
    in = {};
    in.recent_util_pm = 500u;
    in.recent_ipc_q10 = 600u;
    sm8550_clpc_tg_eval_ex(&in, 3u, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_GOLD);
    assert(out.class_pset[SM8550_PERFCTL_BACKGROUND] == SM8550_CLPC_PSET_E);
    assert(out.migrate_running == 1u && out.migrate_runnable == 1u);

    in.recent_ipc_q10 = 350u; // DRAM-stalled -> E(0), UI/ABOVEUI/RT -> Gold(1)
    sm8550_clpc_tg_eval_ex(&in, 3u, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_UI] == SM8550_CLPC_PSET_GOLD);
    assert(out.class_pset[SM8550_PERFCTL_ABOVEUI] == SM8550_CLPC_PSET_GOLD);
    assert(out.class_pset[SM8550_PERFCTL_REALTIME] == SM8550_CLPC_PSET_GOLD);

    in = {};
    in.recent_util_pm = 100u;
    in.idle_or_low_ns = 50ULL * kMs;
    sm8550_clpc_tg_eval_ex(&in, 3u, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_GOLD);
    assert(out.migrate_running == 0u && out.migrate_runnable == 0u);

    in.idle_or_low_ns = 100ULL * kMs;
    sm8550_clpc_tg_eval_ex(&in, 3u, &out);
    assert(out.default_pset == SM8550_CLPC_PSET_E);
    assert(out.class_pset[SM8550_PERFCTL_UI] == SM8550_CLPC_PSET_GOLD);
}

void test_edge_matrix_and_verifier() {
    assert(sm8550_clpc_verify_edge_matrix(nullptr) == 0);
    sm8550_clpc_build_edge_matrix(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, nullptr);

    sm8550_clpc_edge_cell mat[SM8550_CLPC_PSETS][SM8550_CLPC_PSETS][SM8550_CLPC_PERFCTL_CLASSES];

    // All 4 regimes x gold_shed_active={0,1} MUST pass XNU non-decreasing strictness!
    const sm8550_clpc_edge_regime regimes[4] = {
        SM8550_CLPC_EDGE_REGIME_NORMAL,
        SM8550_CLPC_EDGE_REGIME_GPU_RENDER,
        SM8550_CLPC_EDGE_REGIME_THERMAL_LPM,
        SM8550_CLPC_EDGE_REGIME_QUIET_IDLE
    };
    for (sm8550_clpc_edge_regime r : regimes) {
        for (uint8_t shed = 0u; shed <= 1u; shed++) {
            sm8550_clpc_build_edge_matrix(r, shed, mat);
            assert(sm8550_clpc_verify_edge_matrix(mat) == 1);
        }
    }

    // Verify NORMAL specifics (matching fuxi-edge-matrix.patch).
    sm8550_clpc_build_edge_matrix(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, mat);
    assert(mat[SM8550_CLPC_PSET_P][SM8550_CLPC_PSET_E][SM8550_PERFCTL_KERNEL].migration_allowed == 0u);
    assert(mat[SM8550_CLPC_PSET_P][SM8550_CLPC_PSET_E][SM8550_PERFCTL_BACKGROUND].steal_allowed == 0u);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_KERNEL].migration_allowed == 1u);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_KERNEL].steal_allowed == 1u);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_KERNEL].migration_weight_us == 64u);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_UI].migration_allowed == 0u);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_UI].steal_allowed == 1u);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_BACKGROUND].steal_allowed == 1u);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_BACKGROUND].migration_weight_us == 64u);

    // Verify GPU_RENDER closes both cross-cluster edges (even with gold_shed_active=1).
    sm8550_clpc_build_edge_matrix(SM8550_CLPC_EDGE_REGIME_GPU_RENDER, 1u, mat);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_KERNEL].migration_allowed == 0u);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_KERNEL].steal_allowed == 0u);
    assert(mat[SM8550_CLPC_PSET_P][SM8550_CLPC_PSET_E][SM8550_PERFCTL_BACKGROUND].migration_allowed == 0u);

    // Verify THERMAL_LPM opens weighted P->E spill (weight=128) and closes E->P.
    sm8550_clpc_build_edge_matrix(SM8550_CLPC_EDGE_REGIME_THERMAL_LPM, 0u, mat);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_KERNEL].steal_allowed == 0u);
    assert(mat[SM8550_CLPC_PSET_P][SM8550_CLPC_PSET_E][SM8550_PERFCTL_KERNEL].migration_allowed == 1u);
    assert(mat[SM8550_CLPC_PSET_P][SM8550_CLPC_PSET_E][SM8550_PERFCTL_BACKGROUND].migration_allowed == 1u);
    assert(mat[SM8550_CLPC_PSET_P][SM8550_CLPC_PSET_E][SM8550_PERFCTL_BACKGROUND].steal_allowed == 1u);
    assert(mat[SM8550_CLPC_PSET_P][SM8550_CLPC_PSET_E][SM8550_PERFCTL_BACKGROUND].migration_weight_us == 128u);

    // Verify QUIET_IDLE closes both cross-cluster edges.
    sm8550_clpc_build_edge_matrix(SM8550_CLPC_EDGE_REGIME_QUIET_IDLE, 0u, mat);
    assert(mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_KERNEL].steal_allowed == 0u);
    assert(mat[SM8550_CLPC_PSET_P][SM8550_CLPC_PSET_E][SM8550_PERFCTL_KERNEL].migration_allowed == 0u);

    // Negative verifier tests: MUST catch every class of XNU invariant violation!
    // (a) Opening P->E migration for BG/DF while FG/UI is closed.
    sm8550_clpc_build_edge_matrix(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, mat);
    mat[SM8550_CLPC_PSET_P][SM8550_CLPC_PSET_E][SM8550_PERFCTL_NONUI].migration_allowed = 1u;
    assert(sm8550_clpc_verify_edge_matrix(mat) == 0);

    // (b) Opening steal for UT while IN is closed.
    sm8550_clpc_build_edge_matrix(SM8550_CLPC_EDGE_REGIME_QUIET_IDLE, 0u, mat);
    mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_UTILITY].steal_allowed = 1u;
    assert(sm8550_clpc_verify_edge_matrix(mat) == 0);

    // (c) Weight inversion: higher-priority UI has larger weight than lower-priority BG.
    sm8550_clpc_build_edge_matrix(SM8550_CLPC_EDGE_REGIME_THERMAL_LPM, 0u, mat);
    mat[SM8550_CLPC_PSET_P][SM8550_CLPC_PSET_E][SM8550_PERFCTL_BACKGROUND].migration_weight_us = 64u;
    assert(sm8550_clpc_verify_edge_matrix(mat) == 0);

    // (d) Out-of-range flag value (> 1).
    sm8550_clpc_build_edge_matrix(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, mat);
    mat[SM8550_CLPC_PSET_E][SM8550_CLPC_PSET_P][SM8550_PERFCTL_KERNEL].migration_allowed = 2u;
    assert(sm8550_clpc_verify_edge_matrix(mat) == 0);
}

void test_edge_matrix_3pset_and_transitivity() {
    // Bounds & NULL safety.
    sm8550_clpc_edge_cell flat3[SM8550_CLPC_MAX_PSETS * SM8550_CLPC_MAX_PSETS * SM8550_CLPC_PERFCTL_CLASSES];
    assert(sm8550_clpc_verify_edge_matrix_ex(nullptr, 3u) == 0);
    assert(sm8550_clpc_verify_edge_matrix_ex(flat3, 0u) == 0);
    assert(sm8550_clpc_verify_edge_matrix_ex(flat3, 1u) == 0);
    assert(sm8550_clpc_verify_edge_matrix_ex(flat3, 4u) == 0);
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, 3u, nullptr);
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, 1u, flat3);
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, 4u, flat3);

    auto cell = [&](uint32_t s, uint32_t d, uint32_t c) -> sm8550_clpc_edge_cell & {
        return flat3[(s * 3u * 10u) + (d * 10u) + c];
    };

    const sm8550_clpc_edge_regime regimes[4] = {
        SM8550_CLPC_EDGE_REGIME_NORMAL,
        SM8550_CLPC_EDGE_REGIME_GPU_RENDER,
        SM8550_CLPC_EDGE_REGIME_THERMAL_LPM,
        SM8550_CLPC_EDGE_REGIME_QUIET_IDLE
    };
    const uint8_t active_classes[8] = {
        SM8550_PERFCTL_KERNEL,
        SM8550_PERFCTL_REALTIME,
        SM8550_PERFCTL_ABOVEUI,
        SM8550_PERFCTL_UI,
        SM8550_PERFCTL_USER_INITIATED,
        SM8550_PERFCTL_NONUI,
        SM8550_PERFCTL_UTILITY,
        SM8550_PERFCTL_BACKGROUND
    };

    // 1. 2-pset flat equivalence against 2D wrapper.
    sm8550_clpc_edge_cell mat2[SM8550_CLPC_PSETS][SM8550_CLPC_PSETS][SM8550_CLPC_PERFCTL_CLASSES];
    sm8550_clpc_edge_cell flat2[SM8550_CLPC_PSETS * SM8550_CLPC_PSETS * SM8550_CLPC_PERFCTL_CLASSES];
    for (sm8550_clpc_edge_regime r : regimes) {
        sm8550_clpc_build_edge_matrix(r, 0u, mat2);
        sm8550_clpc_build_edge_matrix_ex(r, 0u, 2u, flat2);
        assert(std::memcmp(&mat2[0][0][0], flat2, sizeof(flat2)) == 0);
        assert(sm8550_clpc_verify_edge_matrix_ex(flat2, 2u) == 1);
    }

    // 2. All 4 regimes x gold_shed_active={0,1} in 3-pset mode MUST pass strictness + transitivity!
    for (sm8550_clpc_edge_regime r : regimes) {
        for (uint8_t shed = 0u; shed <= 1u; shed++) {
            sm8550_clpc_build_edge_matrix_ex(r, shed, 3u, flat3);
            assert(sm8550_clpc_verify_edge_matrix_ex(flat3, 3u) == 1);
            // Verify self-edges (0->0, 1->1, 2->2) are always open with weight 0.
            for (uint32_t p = 0u; p < 3u; p++) {
                for (uint8_t cls : active_classes) {
                    assert(cell(p, p, cls).migration_allowed == 1u);
                    assert(cell(p, p, cls).steal_allowed == 1u);
                    assert(cell(p, p, cls).migration_weight_us == 0u);
                }
            }
        }
    }

    // 3. Detailed 3-pset regime checks:
    // (a) NORMAL: Prime->Gold open (1,1,0); Gold->Prime (1,1,0) on FIXPRI/FG/IN and (0,1,64) on DF/UT/BG;
    //             E->Gold (1,1,64) on FIXPRI/FG/IN/DF and (0,1,64) on UT/BG;
    //             E->Prime (1,1,128) on FIXPRI/FG/IN and (0,0,0) on DF/UT/BG; Gold/Prime->E closed.
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, 3u, flat3);
    for (uint8_t cls : active_classes) {
        const bool is_hi = (cls == SM8550_PERFCTL_KERNEL || cls == SM8550_PERFCTL_REALTIME ||
                            cls == SM8550_PERFCTL_ABOVEUI || cls == SM8550_PERFCTL_UI ||
                            cls == SM8550_PERFCTL_USER_INITIATED);
        const bool is_e_spill = is_hi || (cls == SM8550_PERFCTL_NONUI);
        assert(cell(2u, 1u, cls).migration_allowed == 1u && cell(2u, 1u, cls).steal_allowed == 1u && cell(2u, 1u, cls).migration_weight_us == 0u);
        assert(cell(1u, 2u, cls).migration_allowed == (is_hi ? 1u : 0u) && cell(1u, 2u, cls).steal_allowed == 1u && cell(1u, 2u, cls).migration_weight_us == (is_hi ? 0u : 64u));
        assert(cell(0u, 1u, cls).migration_allowed == (is_e_spill ? 1u : 0u) && cell(0u, 1u, cls).steal_allowed == 1u && cell(0u, 1u, cls).migration_weight_us == 64u);
        assert(cell(1u, 0u, cls).migration_allowed == 0u && cell(1u, 0u, cls).steal_allowed == 0u);
        assert(cell(2u, 0u, cls).migration_allowed == 0u && cell(2u, 0u, cls).steal_allowed == 0u);
        if (is_hi) {
            assert(cell(0u, 2u, cls).migration_allowed == 1u && cell(0u, 2u, cls).steal_allowed == 1u && cell(0u, 2u, cls).migration_weight_us == 128u);
        } else {
            assert(cell(0u, 2u, cls).migration_allowed == 0u && cell(0u, 2u, cls).steal_allowed == 0u);
        }
    }

    // (b) GPU_RENDER: Prime->Gold (1,1,32); Gold->Prime closed; all E<->Gold/Prime closed.
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_GPU_RENDER, 0u, 3u, flat3);
    for (uint8_t cls : active_classes) {
        assert(cell(2u, 1u, cls).migration_allowed == 1u && cell(2u, 1u, cls).steal_allowed == 1u && cell(2u, 1u, cls).migration_weight_us == 32u);
        assert(cell(1u, 2u, cls).migration_allowed == 0u && cell(1u, 2u, cls).steal_allowed == 0u);
        assert(cell(0u, 1u, cls).migration_allowed == 0u && cell(0u, 1u, cls).steal_allowed == 0u);
        assert(cell(1u, 0u, cls).migration_allowed == 0u && cell(1u, 0u, cls).steal_allowed == 0u);
        assert(cell(0u, 2u, cls).migration_allowed == 0u && cell(0u, 2u, cls).steal_allowed == 0u);
        assert(cell(2u, 0u, cls).migration_allowed == 0u && cell(2u, 0u, cls).steal_allowed == 0u);
    }

    // (c) THERMAL_LPM: Prime->Gold (1,1,0); Gold->Prime closed; Gold->E & Prime->E (1,1,128); E->Gold/Prime closed.
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_THERMAL_LPM, 0u, 3u, flat3);
    for (uint8_t cls : active_classes) {
        assert(cell(2u, 1u, cls).migration_allowed == 1u && cell(2u, 1u, cls).steal_allowed == 1u && cell(2u, 1u, cls).migration_weight_us == 0u);
        assert(cell(1u, 2u, cls).migration_allowed == 0u && cell(1u, 2u, cls).steal_allowed == 0u);
        assert(cell(1u, 0u, cls).migration_allowed == 1u && cell(1u, 0u, cls).steal_allowed == 1u && cell(1u, 0u, cls).migration_weight_us == 128u);
        assert(cell(2u, 0u, cls).migration_allowed == 1u && cell(2u, 0u, cls).steal_allowed == 1u && cell(2u, 0u, cls).migration_weight_us == 128u);
        assert(cell(0u, 1u, cls).migration_allowed == 0u && cell(0u, 1u, cls).steal_allowed == 0u);
        assert(cell(0u, 2u, cls).migration_allowed == 0u && cell(0u, 2u, cls).steal_allowed == 0u);
    }

    // (d) QUIET_IDLE: Prime->Gold (1,1,0); all other cross-pset edges closed.
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_QUIET_IDLE, 0u, 3u, flat3);
    for (uint8_t cls : active_classes) {
        assert(cell(2u, 1u, cls).migration_allowed == 1u && cell(2u, 1u, cls).steal_allowed == 1u && cell(2u, 1u, cls).migration_weight_us == 0u);
        assert(cell(1u, 2u, cls).migration_allowed == 0u && cell(1u, 2u, cls).steal_allowed == 0u);
        assert(cell(0u, 1u, cls).migration_allowed == 0u && cell(0u, 1u, cls).steal_allowed == 0u);
        assert(cell(1u, 0u, cls).migration_allowed == 0u && cell(1u, 0u, cls).steal_allowed == 0u);
        assert(cell(0u, 2u, cls).migration_allowed == 0u && cell(0u, 2u, cls).steal_allowed == 0u);
        assert(cell(2u, 0u, cls).migration_allowed == 0u && cell(2u, 0u, cls).steal_allowed == 0u);
    }

    // 4. Negative XNU transitivity tests (MUST catch broken 0->1->2, 2->1->0, 0->2->1!).
    // (a) Broken 0->1->2: mig(0->1, RT)=1 && mig(1->2, RT)=1, but mig(0->2, RT)=0.
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, 3u, flat3);
    cell(0u, 2u, SM8550_PERFCTL_REALTIME).migration_allowed = 0u;
    assert(sm8550_clpc_verify_edge_matrix_ex(flat3, 3u) == 0);

    // (b) Broken 0->1->2 steal requirement: mig(0->2, RT)=1, but steal(0->2, RT)=0.
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, 3u, flat3);
    cell(0u, 2u, SM8550_PERFCTL_REALTIME).steal_allowed = 0u;
    assert(sm8550_clpc_verify_edge_matrix_ex(flat3, 3u) == 0);

    // (c) Broken 2->1->0: mig(2->1, BG)=1 && mig(1->0, BG)=1, but mig(2->0, BG)=0.
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_THERMAL_LPM, 0u, 3u, flat3);
    cell(2u, 0u, SM8550_PERFCTL_BACKGROUND).migration_allowed = 0u;
    assert(sm8550_clpc_verify_edge_matrix_ex(flat3, 3u) == 0);

    // (d) Broken 2->1->0 steal requirement: mig(2->0, BG)=1, but steal(2->0, BG)=0.
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_THERMAL_LPM, 0u, 3u, flat3);
    cell(2u, 0u, SM8550_PERFCTL_BACKGROUND).steal_allowed = 0u;
    assert(sm8550_clpc_verify_edge_matrix_ex(flat3, 3u) == 0);

    // (e) Broken 0->2->1: mig(0->2, RT)=1 && mig(2->1, RT)=1, but mig(0->1, RT)=0.
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_NORMAL, 0u, 3u, flat3);
    cell(0u, 1u, SM8550_PERFCTL_REALTIME).migration_allowed = 0u;
    assert(sm8550_clpc_verify_edge_matrix_ex(flat3, 3u) == 0);

    // (f) QoS strictness violation in 3-pset mode (weight inversion on 2->1).
    sm8550_clpc_build_edge_matrix_ex(SM8550_CLPC_EDGE_REGIME_GPU_RENDER, 0u, 3u, flat3);
    cell(2u, 1u, SM8550_PERFCTL_KERNEL).migration_weight_us = 64u;
    assert(sm8550_clpc_verify_edge_matrix_ex(flat3, 3u) == 0);
}

void test_core_rotation_policy() {
    uint64_t pref = 0ULL, mig = 0ULL;

    // NULL output pointer safety.
    sm8550_clpc_compute_rotation_masks(0u, 0u, 0u, 0u, 0u, 0u, 0xFFu, nullptr, nullptr);

    // Targeted functional checks on full 8-core mask (0xFF).
    // 1. Panel off -> both 0.
    sm8550_clpc_compute_rotation_masks(0u, 0u, 0u, 0u, 1u, 0u, 0xFFu, &pref, &mig);
    assert(pref == 0ULL && mig == 0ULL);

    // 2. Cool interactive rotates (cpu7|cpu3) <-> (cpu7|cpu4), mig=0.
    sm8550_clpc_compute_rotation_masks(0u, 0u, 0u, 0u, 0u, 0u, 0xFFu, &pref, &mig);
    assert(pref == ((1ULL << 7) | (1ULL << 3)) && mig == 0ULL);
    sm8550_clpc_compute_rotation_masks(0u, 0u, 0u, 0u, 0u, 1u, 0xFFu, &pref, &mig);
    assert(pref == ((1ULL << 7) | (1ULL << 4)) && mig == 0ULL);
    sm8550_clpc_compute_rotation_masks(0u, 0u, 0u, 0u, 0u, 2u, 0xFFu, &pref, &mig);
    assert(pref == ((1ULL << 7) | (1ULL << 3)) && mig == 0ULL);

    // 3. GPU render -> prefer A715 (cpu3|cpu4), mig=0.
    sm8550_clpc_compute_rotation_masks(1u, 0u, 0u, 0u, 0u, 0u, 0xFFu, &pref, &mig);
    assert(pref == ((1ULL << 3) | (1ULL << 4)) && mig == 0ULL);

    // 4. LPM / thermal >= 2 / d2_clipped -> prefer A710 (cpu5|cpu6), avoid cpu7.
    sm8550_clpc_compute_rotation_masks(0u, 0u, 0u, SM8550_CLPC_PM_LOW_POWER, 0u, 0u, 0xFFu, &pref, &mig);
    assert(pref == ((1ULL << 5) | (1ULL << 6)) && mig == (1ULL << 7));
    sm8550_clpc_compute_rotation_masks(0u, 0u, 2u, 0u, 0u, 0u, 0xFFu, &pref, &mig);
    assert(pref == ((1ULL << 5) | (1ULL << 6)) && mig == (1ULL << 7));
    sm8550_clpc_compute_rotation_masks(0u, 1u, 0u, 0u, 0u, 0u, 0xFFu, &pref, &mig);
    assert(pref == ((1ULL << 5) | (1ULL << 6)) && mig == (1ULL << 7));

    // 5. Fallback when A710 offline (cpu3,4,7 recommended -> mask 0x9F): prefer A715, avoid cpu7.
    sm8550_clpc_compute_rotation_masks(0u, 1u, 0u, 0u, 0u, 0u, 0x9Fu, &pref, &mig);
    assert(pref == ((1ULL << 3) | (1ULL << 4)) && mig == (1ULL << 7));

    // 6. Only Prime online on P (mask 0x87): MUST NOT avoid cpu7!
    sm8550_clpc_compute_rotation_masks(0u, 1u, 3u, SM8550_CLPC_PM_LOW_POWER, 0u, 0u, 0x87u, &pref, &mig);
    assert(mig == 0ULL);
    assert((pref & mig) == 0ULL);

    // 7. Exhaustive invariant sweep over all 256 rec_masks and state combinations.
    for (uint32_t rec = 0u; rec <= 0xFFu; rec++) {
        uint64_t p_rec = ((uint64_t)rec) & SM8550_CLPC_CPU_MASK_P;
        uint64_t gold_rec = p_rec & SM8550_CLPC_CPU_MASK_GOLD;
        for (uint8_t gpu = 0u; gpu <= 1u; gpu++) {
            for (uint8_t clip = 0u; clip <= 1u; clip++) {
                for (uint32_t therm = 0u; therm <= 3u; therm++) {
                    for (uint32_t pm = 0u; pm <= 2u; pm++) {
                        for (uint8_t poff = 0u; poff <= 1u; poff++) {
                            for (uint32_t tick = 0u; tick < 2u; tick++) {
                                sm8550_clpc_compute_rotation_masks(
                                    gpu, clip, therm, pm, poff, tick, rec, &pref, &mig);
                                assert((pref & ~p_rec) == 0ULL);
                                assert((mig & ~p_rec) == 0ULL);
                                assert((pref & mig) == 0ULL);
                                if (poff) {
                                    assert(pref == 0ULL && mig == 0ULL);
                                }
                                if ((mig & SM8550_CLPC_CPU_MASK_PRIME) != 0ULL) {
                                    assert((gold_rec & ~mig) != 0ULL);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

void test_core_rotation_policy_3pset() {
    uint64_t pref = 0ULL, mig = 0ULL;
    uint64_t pref2 = 0ULL, mig2 = 0ULL;

    // NULL output pointer safety.
    sm8550_clpc_compute_rotation_masks_ex(0u, 0u, 0u, 0u, 0u, 0u, 0xFFu, 3u, nullptr, nullptr);

    // 2-pset delegation check (num_psets < 3 matches sm8550_clpc_compute_rotation_masks).
    sm8550_clpc_compute_rotation_masks(0u, 0u, 0u, 0u, 0u, 0u, 0xFFu, &pref, &mig);
    sm8550_clpc_compute_rotation_masks_ex(0u, 0u, 0u, 0u, 0u, 0u, 0xFFu, 2u, &pref2, &mig2);
    assert(pref == pref2 && mig == mig2);
    assert(pref2 == ((1ULL << 7) | (1ULL << 3)));

    // 1. Panel off or no Gold cores recommended (mask 0x87 = E + Prime only) -> 0, 0.
    sm8550_clpc_compute_rotation_masks_ex(0u, 0u, 0u, 0u, 1u, 0u, 0xFFu, 3u, &pref, &mig);
    assert(pref == 0ULL && mig == 0ULL);
    sm8550_clpc_compute_rotation_masks_ex(0u, 0u, 0u, 0u, 0u, 0u, 0x87u, 3u, &pref, &mig);
    assert(pref == 0ULL && mig == 0ULL);

    // 2. Cool interactive rotates cpu3 <-> cpu4 (A715 wear-leveling), mig=0, never touches cpu7.
    sm8550_clpc_compute_rotation_masks_ex(0u, 0u, 0u, 0u, 0u, 0u, 0xFFu, 3u, &pref, &mig);
    assert(pref == (1ULL << 3) && mig == 0ULL);
    sm8550_clpc_compute_rotation_masks_ex(0u, 0u, 0u, 0u, 0u, 1u, 0xFFu, 3u, &pref, &mig);
    assert(pref == (1ULL << 4) && mig == 0ULL);
    sm8550_clpc_compute_rotation_masks_ex(0u, 0u, 0u, 0u, 0u, 2u, 0xFFu, 3u, &pref, &mig);
    assert(pref == (1ULL << 3) && mig == 0ULL);

    // 3. GPU render -> prefer A715 (cpu3|cpu4), mig=0.
    sm8550_clpc_compute_rotation_masks_ex(1u, 0u, 0u, 0u, 0u, 0u, 0xFFu, 3u, &pref, &mig);
    assert(pref == ((1ULL << 3) | (1ULL << 4)) && mig == 0ULL);

    // 4. LPM / thermal >= 2 / d2_clipped -> prefer A710 (cpu5|cpu6), avoid A715 (cpu3|cpu4).
    sm8550_clpc_compute_rotation_masks_ex(0u, 0u, 0u, SM8550_CLPC_PM_LOW_POWER, 0u, 0u, 0xFFu, 3u, &pref, &mig);
    assert(pref == ((1ULL << 5) | (1ULL << 6)) && mig == ((1ULL << 3) | (1ULL << 4)));
    sm8550_clpc_compute_rotation_masks_ex(0u, 0u, 2u, 0u, 0u, 0u, 0xFFu, 3u, &pref, &mig);
    assert(pref == ((1ULL << 5) | (1ULL << 6)) && mig == ((1ULL << 3) | (1ULL << 4)));
    sm8550_clpc_compute_rotation_masks_ex(0u, 1u, 0u, 0u, 0u, 0u, 0xFFu, 3u, &pref, &mig);
    assert(pref == ((1ULL << 5) | (1ULL << 6)) && mig == ((1ULL << 3) | (1ULL << 4)));

    // 5. Fallback when A710 offline (rec_mask 0x9F: cpu3,4 Gold online, no A710):
    //    prefer A715 and MUST NOT set migration_mask to A715!
    sm8550_clpc_compute_rotation_masks_ex(0u, 1u, 3u, SM8550_CLPC_PM_LOW_POWER, 0u, 0u, 0x9Fu, 3u, &pref, &mig);
    assert(pref == ((1ULL << 3) | (1ULL << 4)) && mig == 0ULL);

    // 6. Exhaustive 256-mask invariant sweep for 3-pset Gold rotation (pset1 = 0x78).
    for (uint32_t rec = 0u; rec <= 0xFFu; rec++) {
        uint64_t gold_rec = ((uint64_t)rec) & SM8550_CLPC_CPU_MASK_GOLD;
        uint64_t a710_rec = gold_rec & SM8550_CLPC_CPU_MASK_A710;
        for (uint8_t gpu = 0u; gpu <= 1u; gpu++) {
            for (uint8_t clip = 0u; clip <= 1u; clip++) {
                for (uint32_t therm = 0u; therm <= 3u; therm++) {
                    for (uint32_t pm = 0u; pm <= 2u; pm++) {
                        for (uint8_t poff = 0u; poff <= 1u; poff++) {
                            for (uint32_t tick = 0u; tick < 2u; tick++) {
                                sm8550_clpc_compute_rotation_masks_ex(
                                    gpu, clip, therm, pm, poff, tick, rec, 3u, &pref, &mig);
                                assert((pref & ~gold_rec) == 0ULL);
                                assert((mig & ~gold_rec) == 0ULL);
                                assert((pref & mig) == 0ULL);
                                if (poff || gold_rec == 0ULL) {
                                    assert(pref == 0ULL && mig == 0ULL);
                                } else {
                                    assert(pref != 0ULL);
                                }
                                if ((mig & SM8550_CLPC_CPU_MASK_A715) != 0ULL) {
                                    assert((a710_rec & ~mig) != 0ULL);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}

void test_sfi_policy() {
    uint64_t win = 1ULL, bg = 1ULL, ut = 1ULL;

    // NULL safety.
    sm8550_clpc_compute_sfi(1u, 1u, 3u, 1u, 0u, nullptr, nullptr, nullptr);

    // Quiet & panel-off quiet -> disabled (0, 0, 0).
    sm8550_clpc_compute_sfi(0u, 0u, 0u, 0u, 0u, &win, &bg, &ut);
    assert(win == 0ULL && bg == 0ULL && ut == 0ULL);
    sm8550_clpc_compute_sfi(0u, 0u, 1u, 0u, 1u, &win, &bg, &ut);
    assert(win == 0ULL && bg == 0ULL && ut == 0ULL);

    // UI/WI active -> 100 ms window, 35 ms BG, 0 Utility.
    sm8550_clpc_compute_sfi(1u, 0u, 0u, 0u, 0u, &win, &bg, &ut);
    assert(win == 100000ULL && bg == 35000ULL && ut == 0ULL);

    // GPU render (cool) -> 60 ms BG, 0 Utility.
    sm8550_clpc_compute_sfi(0u, 1u, 0u, 0u, 0u, &win, &bg, &ut);
    assert(win == 100000ULL && bg == 60000ULL && ut == 0ULL);

    // LPM -> 60 ms BG, 25 ms Utility.
    sm8550_clpc_compute_sfi(0u, 0u, 0u, SM8550_CLPC_PM_LOW_POWER, 0u, &win, &bg, &ut);
    assert(win == 100000ULL && bg == 60000ULL && ut == 25000ULL);

    // Thermal level 2 -> 60 ms BG, 0 Utility.
    sm8550_clpc_compute_sfi(0u, 0u, 2u, 0u, 0u, &win, &bg, &ut);
    assert(win == 100000ULL && bg == 60000ULL && ut == 0ULL);

    // GPU render + thermal >= 1 -> 75 ms BG, 25 ms Utility.
    sm8550_clpc_compute_sfi(1u, 1u, 1u, 0u, 0u, &win, &bg, &ut);
    assert(win == 100000ULL && bg == 75000ULL && ut == 25000ULL);

    // Thermal level >= 3 -> 75 ms BG (max 75%), 50 ms Utility.
    sm8550_clpc_compute_sfi(0u, 0u, 3u, 0u, 0u, &win, &bg, &ut);
    assert(win == 100000ULL && bg == 75000ULL && ut == 50000ULL);

    // Exhaustive invariant sweep: bg < window and util < window whenever window > 0.
    for (uint8_t ui = 0u; ui <= 1u; ui++) {
        for (uint8_t gpu = 0u; gpu <= 1u; gpu++) {
            for (uint32_t therm = 0u; therm <= 5u; therm++) {
                for (uint32_t pm = 0u; pm <= 2u; pm++) {
                    for (uint8_t poff = 0u; poff <= 1u; poff++) {
                        sm8550_clpc_compute_sfi(ui, gpu, therm, pm, poff, &win, &bg, &ut);
                        if (win == 0ULL) {
                            assert(bg == 0ULL && ut == 0ULL);
                        } else {
                            assert(win == SM8550_CLPC_SFI_WINDOW_US);
                            assert(bg < win);
                            assert(ut < win);
                            assert(bg <= 75000ULL); // >= 25% min-on preserved
                        }
                    }
                }
            }
        }
    }
}

void test_dvfs_arbitrator_and_integration() {
    assert(sm8550_clpc_arbitrate_domain_khz(nullptr) == 0u);

    sm8550_clpc_dvfs_arb_in in = {};
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == 0u); // eff_max_khz == 0

    // Base Gold domain (d1): min 499200, max 2803200.
    in.domain = SM8550_CLPC_DOMAIN_GOLD;
    in.display_on = 1u;
    in.min_floor_khz = 499200u;
    in.eff_max_khz = 2803200u;
    in.e_floor_khz = 1113600u; // must be ignored on d1!

    // Zero effort -> clamps to min_floor_khz (NOT e_floor_khz on d1!).
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == 499200u);

    // Each of the 5 floor effort inputs wins when largest.
    in.util_pi_effort_pm = 400u;
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == (uint32_t)((2803200ULL * 400ULL) / 1000ULL));
    in.wi_effort_pm = 550u;
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == (uint32_t)((2803200ULL * 550ULL) / 1000ULL));
    in.lat_effort_pm = 700u;
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == (uint32_t)((2803200ULL * 700ULL) / 1000ULL));
    in.iopc_serial_effort_pm = 800u;
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == (uint32_t)((2803200ULL * 800ULL) / 1000ULL));
    in.hid_floor_effort_pm = 900u;
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == (uint32_t)((2803200ULL * 900ULL) / 1000ULL));
    // Over-1000 effort clamps cleanly to eff_max_khz.
    in.hid_floor_effort_pm = 2500u;
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == 2803200u);

    // Hard ceilings: smallest nonzero cap wins.
    in.thermal_cap_khz = 2400000u;
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == 2400000u);
    in.lmh_cap_khz = 2200000u;
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == 2200000u);
    in.game_knee_cap_khz = 1900000u;
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == 1900000u);
    in.anti_lmh_cap_khz = 1700000u;
    assert(sm8550_clpc_arbitrate_domain_khz(&in) == 1700000u);

    // d0 display-on e_floor_khz protection.
    sm8550_clpc_dvfs_arb_in d0 = {};
    d0.domain = SM8550_CLPC_DOMAIN_E;
    d0.display_on = 1u;
    d0.min_floor_khz = 307200u;
    d0.eff_max_khz = 2016000u;
    d0.e_floor_khz = 1113600u;
    d0.thermal_cap_khz = 900000u; // below e_floor_khz
    // Strictly respects e_floor_khz on d0 when display is on!
    assert(sm8550_clpc_arbitrate_domain_khz(&d0) == 1113600u);
    // When display is off, e_floor_khz is NOT enforced.
    d0.display_on = 0u;
    assert(sm8550_clpc_arbitrate_domain_khz(&d0) == 307200u);
    // Even if e_floor_khz exceeds eff_max_khz, clamps to eff_max_khz.
    d0.display_on = 1u;
    d0.e_floor_khz = 3000000u;
    assert(sm8550_clpc_arbitrate_domain_khz(&d0) == 2016000u);

    // End-to-end closed-loop composition: PMU IPC + Util PI + WI + Latency PI -> Arbitrator.
    sm8550_clpc_util_pi pi_d2;
    sm8550_clpc_util_pi_init(&pi_d2);
    sm8550_clpc_wi_tracker wi_render;
    sm8550_clpc_wi_tracker_init(&wi_render);
    sm8550_clpc_lat_pi lat;
    sm8550_clpc_lat_pi_init(&lat);

    // High-IPC burst (1.8 IPC) on Prime (d2) with active 120 Hz CA_RENDER frame (6 ms / 8.33 ms).
    uint32_t ipc_q10 = sm8550_clpc_ipc_q10(180000ULL, 100000ULL);
    uint32_t ipc_scale = sm8550_clpc_ipc_scale_pm(ipc_q10, 1u, 0u);
    assert(ipc_scale > 1080u);
    uint32_t util_eff = sm8550_clpc_util_pi_step(&pi_d2, 700u, 2200000u, 3187200u, ipc_scale, 2ULL * kMs, SM8550_CLPC_DOMAIN_PRIME);
    uint32_t wi_eff = sm8550_clpc_wi_notify(&wi_render, SM8550_WI_CA_RENDER, 16ULL * kMs, 10ULL * kMs, 16ULL * kMs, 18333ULL * kUs, 0ULL);
    sm8550_clpc_lat_pi_update(&lat, 1500ULL, 2000ULL, 2ULL * kMs);

    sm8550_clpc_dvfs_arb_in d2 = {};
    d2.domain = SM8550_CLPC_DOMAIN_PRIME;
    d2.display_on = 1u;
    d2.min_floor_khz = 691200u;
    d2.eff_max_khz = 3187200u;
    d2.util_pi_effort_pm = util_eff;
    d2.wi_effort_pm = wi_eff;
    d2.lat_effort_pm = lat.ui_effort_pm;
    d2.anti_lmh_cap_khz = 2841600u;

    uint32_t freq_d2 = sm8550_clpc_arbitrate_domain_khz(&d2);
    assert(freq_d2 > 2200000u && freq_d2 <= 2841600u);
}

void test_apple_clpc_user_client_modes() {
    sm8550_clpc_mode_state st = {};
    uint64_t out = 99ULL;
    int pm_changed = 0;

    // 1. Initial query for Game Mode (2) and LPM (1) returns 0, pm_changed=0.
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_GAME, SM8550_CLPC_OP_QUERY, 0ULL, &out, &pm_changed) == 1);
    assert(out == 0ULL && pm_changed == 0);
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_LPM, SM8550_CLPC_OP_QUERY, 0ULL, &out, &pm_changed) == 1);
    assert(out == 0ULL && pm_changed == 0);

    // 2. Enable Game Mode (mode 2, op 2, options 0x5) -> sets bit, pm_changed=1, effective mode = HIGH_POWER(2).
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_GAME, SM8550_CLPC_OP_ENABLE, 0x5ULL, &out, &pm_changed) == 1);
    assert(out == 1ULL && pm_changed == 1 && st.game_options == 0x5ULL);
    assert((st.mode_mask & SM8550_CLPC_MODE_BIT_GAME) != 0u);
    assert(sm8550_clpc_effective_power_mode(SM8550_CLPC_PM_AUTO, st.mode_mask) == SM8550_CLPC_PM_HIGH_POWER);

    // 3. Query Game Mode now returns 1.
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_GAME, SM8550_CLPC_OP_QUERY, 0ULL, &out, &pm_changed) == 1);
    assert(out == 1ULL && pm_changed == 0);

    // 4. Enable Sustainable Mode (mode 3, op 2, options 0x1) -> sets bit, does not flip pm_changed.
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_SUSTAINABLE, SM8550_CLPC_OP_ENABLE, 0x1ULL, &out, &pm_changed) == 1);
    assert(out == 1ULL && pm_changed == 0 && st.sustainable_options == 0x1ULL);
    assert((st.mode_mask & SM8550_CLPC_MODE_BIT_SUSTAINABLE) != 0u);

    // 5. Game Mode SFI (display on, cool) -> 75 ms BG, 25 ms Utility.
    uint64_t win = 0ULL, bg = 0ULL, ut = 0ULL;
    sm8550_clpc_compute_sfi_ex(0u, 0u, 0u, SM8550_CLPC_PM_HIGH_POWER, 0u, st.mode_mask, &win, &bg, &ut);
    assert(win == 100000ULL && bg == 75000ULL && ut == 25000ULL);

    // 6. Enable LPM while Game Mode is active -> LPM wins over Game Mode (matches real iPhone!).
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_LPM, SM8550_CLPC_OP_ENABLE, 0ULL, &out, &pm_changed) == 1);
    assert(out == 1ULL && pm_changed == 1);
    assert(sm8550_clpc_effective_power_mode(SM8550_CLPC_PM_AUTO, st.mode_mask) == SM8550_CLPC_PM_LOW_POWER);

    // 7. Disable LPM while Game Mode still active -> returns to HIGH_POWER.
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_LPM, SM8550_CLPC_OP_DISABLE, 0ULL, &out, &pm_changed) == 1);
    assert(out == 0ULL && pm_changed == 1);
    assert(sm8550_clpc_effective_power_mode(SM8550_CLPC_PM_AUTO, st.mode_mask) == SM8550_CLPC_PM_HIGH_POWER);

    // 8. Disable Game Mode -> returns to AUTO.
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_GAME, SM8550_CLPC_OP_DISABLE, 0ULL, &out, &pm_changed) == 1);
    assert(out == 0ULL && pm_changed == 1 && st.game_options == 0ULL);
    assert(sm8550_clpc_effective_power_mode(SM8550_CLPC_PM_AUTO, st.mode_mask) == SM8550_CLPC_PM_AUTO);

    // 9. Camera Mode (selector 9, sub_id=1) + SFI boost.
    assert(sm8550_clpc_mode_handle_camera(&st, 1ULL, SM8550_CLPC_OP_ENABLE, 0x2ULL, &out) == 1);
    assert(out == 1ULL && (st.mode_mask & SM8550_CLPC_MODE_BIT_CAMERA) != 0u && st.camera_options == 0x2ULL);
    sm8550_clpc_compute_sfi_ex(0u, 0u, 0u, SM8550_CLPC_PM_AUTO, 0u, st.mode_mask, &win, &bg, &ut);
    assert(win == 100000ULL && bg == 50000ULL && ut == 0ULL);
    assert(sm8550_clpc_mode_handle_camera(&st, 1ULL, SM8550_CLPC_OP_DISABLE, 0ULL, &out) == 1);
    assert(out == 0ULL && (st.mode_mask & SM8550_CLPC_MODE_BIT_CAMERA) == 0u);
    assert(sm8550_clpc_mode_handle_camera(&st, 2ULL, SM8550_CLPC_OP_QUERY, 0ULL, &out) == 0);

    // 10. Value modes: Orientation (10) and Thermal Mode (11).
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_ORIENTATION, SM8550_CLPC_OP_ENABLE, 3ULL, &out, &pm_changed) == 1);
    assert(out == 3ULL && pm_changed == 0);
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_ORIENTATION, SM8550_CLPC_OP_QUERY, 0ULL, &out, &pm_changed) == 1);
    assert(out == 3ULL);
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_THERMAL_MODE, SM8550_CLPC_OP_ENABLE, 2ULL, &out, &pm_changed) == 1);
    assert(out == 2ULL);
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_THERMAL_MODE, SM8550_CLPC_OP_QUERY, 0ULL, &out, &pm_changed) == 1);
    assert(out == 2ULL);

    // 11. Invalid mode ID & invalid op rejected cleanly.
    assert(sm8550_clpc_mode_handle_policy(&st, 0ULL, SM8550_CLPC_OP_QUERY, 0ULL, &out, &pm_changed) == 0);
    assert(sm8550_clpc_mode_handle_policy(&st, 99ULL, SM8550_CLPC_OP_QUERY, 0ULL, &out, &pm_changed) == 0);
    assert(sm8550_clpc_mode_handle_policy(&st, SM8550_CLPC_POL_GAME, 9ULL, 0ULL, &out, &pm_changed) == 0);
}

} // namespace

int main() {
    test_constants_and_wi_flags();
    test_ipc_modulator();
    test_util_pi_controller();
    test_wi_tracker();
    test_latency_pi();
    test_tg_cluster_policy();
    test_tg_cluster_policy_3pset();
    test_edge_matrix_and_verifier();
    test_edge_matrix_3pset_and_transitivity();
    test_core_rotation_policy();
    test_core_rotation_policy_3pset();
    test_sfi_policy();
    test_dvfs_arbitrator_and_integration();
    test_apple_clpc_user_client_modes();
    std::printf("sm8550_clpc_host: all tests passed!\n");
    return 0;
}
