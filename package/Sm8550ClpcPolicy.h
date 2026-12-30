/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/* Pure, host-testable integer/fixed-point CLPC algorithmic core for SM8550 (nuwa).
 * Mirrors stock iOS 27 AppleT8150CLPC policies tailored for SM8550's 3 EPSS domains:
 *   d0: 3x Cortex-A510  (cpu0..2, pset0 = E)
 *   d1: 4x Gold         (cpu3..4 A715 + cpu5..6 A710, pset1 = Gold-P / P)
 *   d2: 1x Cortex-X3    (cpu7 Prime, pset2 = Prime-P in Tier-A 3-pset mode,
 *                                    or pset1 = P in 2-pset fallback mode)
 *
 * Strictly zero floating-point / NEON instructions and zero XNU/IOKit header
 * dependencies so this header compiles identically in arm64e IRQ/csw kernel
 * context (-Oz -Wall -Wextra -Werror) and host ASan+UBSan unit tests (C11/C++17).
 */
#ifndef SM8550_CLPC_POLICY_H
#define SM8550_CLPC_POLICY_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================================
 * 1. Constants & Types
 * ============================================================================ */

enum {
    SM8550_CLPC_DOMAINS = 3u,
    SM8550_CLPC_CPUS = 8u,
    SM8550_CLPC_PSETS = 2u,
    SM8550_CLPC_MAX_PSETS = 3u,
    SM8550_CLPC_PERFCTL_CLASSES = 10u
};

/* Domain indices (EPSS LUT domains). */
enum {
    SM8550_CLPC_DOMAIN_E = 0u,     /* d0: 3x A510 (cpu0..2) */
    SM8550_CLPC_DOMAIN_GOLD = 1u,  /* d1: 4x Gold (cpu3..6: 2x A715 + 2x A710) */
    SM8550_CLPC_DOMAIN_PRIME = 2u  /* d2: 1x X3   (cpu7) */
};

/* XNU Edge processor set indices. */
enum {
    SM8550_CLPC_PSET_E = 0u,
    SM8550_CLPC_PSET_P = 1u,      /* 2-pset fallback alias */
    SM8550_CLPC_PSET_GOLD = 1u,   /* 3-pset mode: cpu3..6 (Gold-P) */
    SM8550_CLPC_PSET_PRIME = 2u,  /* 3-pset mode: cpu7 (Prime-P) */
    SM8550_CLPC_PSET_INHERIT = 0xFFu
};

/* Power mode mirrors (matching ShengPowerPolicy / GpuDcvsPolicy). */
enum {
    SM8550_CLPC_PM_AUTO = 0u,
    SM8550_CLPC_PM_LOW_POWER = 1u,
    SM8550_CLPC_PM_HIGH_POWER = 2u
};

/* Fixed-point scale constants (Q10 and per-mille). */
enum {
    SM8550_CLPC_Q10_ONE = 1024u,
    SM8550_CLPC_Q10_IPC_MAX = 4096u,
    SM8550_CLPC_PM_ONE = 1000u
};

/* CPU bitmasks for SM8550 topology. */
#define SM8550_CLPC_CPU_MASK_E     0x07ULL /* cpu0..2 (A510) */
#define SM8550_CLPC_CPU_MASK_A715  0x18ULL /* cpu3..4 (A715) */
#define SM8550_CLPC_CPU_MASK_A710  0x60ULL /* cpu5..6 (A710) */
#define SM8550_CLPC_CPU_MASK_GOLD  0x78ULL /* cpu3..6 (Gold) */
#define SM8550_CLPC_CPU_MASK_PRIME 0x80ULL /* cpu7    (X3)   */
#define SM8550_CLPC_CPU_MASK_P     0xF8ULL /* cpu3..7 (P)    */

/* XNU perfcontrol_class_t mirrors (PERFCONTROL_CLASS_MAX = 10). */
enum {
    SM8550_PERFCTL_NONE = 0u,
    SM8550_PERFCTL_IDLE = 1u,
    SM8550_PERFCTL_KERNEL = 2u,
    SM8550_PERFCTL_REALTIME = 3u,
    SM8550_PERFCTL_BACKGROUND = 4u,
    SM8550_PERFCTL_UTILITY = 5u,
    SM8550_PERFCTL_NONUI = 6u,
    SM8550_PERFCTL_UI = 7u,
    SM8550_PERFCTL_ABOVEUI = 8u,
    SM8550_PERFCTL_USER_INITIATED = 9u
};

/* XNU Thread Group flag mirrors. */
enum {
    SM8550_TG_FLAG_EFFICIENT = 0x1u,
    SM8550_TG_FLAG_APPLICATION = 0x2u,
    SM8550_TG_FLAG_CRITICAL = 0x4u,
    SM8550_TG_FLAG_BEST_EFFORT = 0x8u,
    SM8550_TG_FLAG_UI_APP = 0x100u,
    SM8550_TG_FLAG_MANAGED = 0x200u,
    SM8550_TG_FLAG_STRICT_TIMERS = 0x400u,
    SM8550_TG_FLAG_GAME_MODE = 0x800u,
    SM8550_TG_FLAG_CARPLAY_MODE = 0x1000u
};

/* Work Interval class enum matching bsd/sys/work_interval.h. */
typedef enum sm8550_clpc_wi_class {
    SM8550_WI_DEFAULT = 0u,
    SM8550_WI_COREAUDIO = 1u,
    SM8550_WI_CA_RENDER = 2u,
    SM8550_WI_CA_CLIENT = 3u,
    SM8550_WI_HID_DELIVERY = 4u,
    SM8550_WI_COREMEDIA = 5u,
    SM8550_WI_ARKIT = 6u,
    SM8550_WI_FRAME_COMP = 7u,
    SM8550_WI_MAX = 8u
} sm8550_clpc_wi_class;

/* Thread-group hysteresis timeout (#clpc-tg-rec-timeout-ms = 100 ms). */
#define SM8550_CLPC_TG_REC_TIMEOUT_NS 100000000ULL

/* Native iOS SFI window (#cpu-sfi-window-time-us = 100 ms). */
#define SM8550_CLPC_SFI_WINDOW_US 100000ULL

static inline uint8_t sm8550_clpc_wi_class_from_flags(uint32_t create_flags)
{
    uint32_t raw = (create_flags >> 28) & 0xFu;
    if (raw < (uint32_t)SM8550_WI_MAX) {
        return (uint8_t)raw;
    }
    return (uint8_t)SM8550_WI_DEFAULT;
}

static inline uint64_t sm8550_clpc_sat_add_u64(uint64_t a, uint64_t b)
{
    if (UINT64_MAX - a < b) {
        return UINT64_MAX;
    }
    return a + b;
}

static inline uint32_t sm8550_clpc_clamp_u32(uint32_t v, uint32_t lo, uint32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* ============================================================================
 * 2. PMUv3 IPC/CPI Stall Modulator
 * ============================================================================ */

/* Returns Q10 IPC (1024 = 1.0 IPC), 0 when delta_cycles < 10000, clamped to 4096. */
static inline uint32_t sm8550_clpc_ipc_q10(uint64_t delta_instrs, uint64_t delta_cycles)
{
    if (delta_cycles < 10000ULL) {
        return 0u;
    }

    uint64_t whole = delta_instrs / delta_cycles;
    if (whole >= 4ULL) {
        return (uint32_t)SM8550_CLPC_Q10_IPC_MAX;
    }

    uint64_t rem = delta_instrs % delta_cycles;
    uint64_t frac_q10;
    if (rem <= (UINT64_MAX >> 10)) {
        frac_q10 = (rem << 10) / delta_cycles;
    } else {
        /* delta_cycles >= 10000 so (delta_cycles >> 10) >= 9, zero div-by-0 risk. */
        frac_q10 = rem / (delta_cycles >> 10);
        if (frac_q10 > 1023ULL) {
            frac_q10 = 1023ULL;
        }
    }

    uint64_t q10 = (whole << 10) + frac_q10;
    if (q10 > (uint64_t)SM8550_CLPC_Q10_IPC_MAX) {
        q10 = (uint64_t)SM8550_CLPC_Q10_IPC_MAX;
    }
    return (uint32_t)q10;
}

/* Returns per-mille frequency demand multiplier in [850, 1120] (P) / [850, 1080] (E).
 * - ipc_q10 == 0 (PMU unavailable): neutral 1000.
 * - ipc_q10 < 350 (< 0.34 IPC, DRAM-stalled): 850 unless has_urgent_wi (1000).
 * - 350..1150: smooth piecewise-linear ramp 850 -> 1000 (at 850) -> 1050 (at 1150).
 * - 1150..1200: smooth bridge 1050 -> 1060.
 * - >= 1200 (>= 1.17 IPC): ramps up to 1120 on P domains (d1/d2), 1080 on d0.
 */
static inline uint32_t sm8550_clpc_ipc_scale_pm(
    uint32_t ipc_q10,
    uint8_t has_urgent_wi,
    uint8_t is_domain_e)
{
    if (ipc_q10 == 0u) {
        return 1000u;
    }

    if (ipc_q10 < 350u) {
        return has_urgent_wi ? 1000u : 850u;
    }

    if (ipc_q10 < 850u) {
        if (has_urgent_wi) {
            return 1000u;
        }
        return 850u + ((ipc_q10 - 350u) * 150u) / 500u;
    }

    if (ipc_q10 < 1150u) {
        return 1000u + ((ipc_q10 - 850u) * 50u) / 300u;
    }

    if (ipc_q10 < 1200u) {
        return 1050u + ((ipc_q10 - 1150u) * 10u) / 50u;
    }

    uint32_t peak_pm = is_domain_e ? 1080u : 1120u;
    if (ipc_q10 >= 2048u) {
        return peak_pm;
    }
    return 1060u + ((ipc_q10 - 1200u) * (peak_pm - 1060u)) / (2048u - 1200u);
}

/* ============================================================================
 * 3. Piecewise-Linear Asymmetric Utilization PI Controller (per domain)
 * ============================================================================ */

typedef struct sm8550_clpc_util_pi {
    int32_t integral_pm;    /* [0..1000] */
    uint32_t last_effort_pm;/* [0..1000] */
    uint64_t below_hold_ns; /* elapsed ns with raw_need < integral */
} sm8550_clpc_util_pi;

static inline void sm8550_clpc_util_pi_init(sm8550_clpc_util_pi *pi)
{
    if (pi == NULL) {
        return;
    }
    pi->integral_pm = 0;
    pi->last_effort_pm = 0u;
    pi->below_hold_ns = 0ULL;
}

/* Steps per-domain asymmetric utilization PI controller.
 * Returns normalized effort floor [0..1000] (per-mille of domain eff_max_khz).
 */
static inline uint32_t sm8550_clpc_util_pi_step(
    sm8550_clpc_util_pi *pi,
    uint32_t busy_pm,
    uint32_t cur_freq_khz,
    uint32_t max_freq_khz,
    uint32_t ipc_scale_pm,
    uint64_t dt_ns,
    uint8_t domain)
{
    if (pi == NULL || max_freq_khz == 0u) {
        return 0u;
    }

    if (pi->integral_pm < 0) pi->integral_pm = 0;
    if (pi->integral_pm > 1000) pi->integral_pm = 1000;

    if (busy_pm > 1000u) busy_pm = 1000u;
    if (cur_freq_khz > max_freq_khz) cur_freq_khz = max_freq_khz;
    if (ipc_scale_pm == 0u) {
        ipc_scale_pm = 1000u;
    } else {
        ipc_scale_pm = sm8550_clpc_clamp_u32(ipc_scale_pm, 500u, 1500u);
    }

    /* Domain utilization targets: d0=800 pm, d1=780 pm, d2=750 pm. */
    uint32_t target_pm;
    uint64_t hold_thresh_ns;
    if (domain == (uint8_t)SM8550_CLPC_DOMAIN_E) {
        target_pm = 800u;
        hold_thresh_ns = 700000ULL; /* 700 us micro-step-down hysteresis on A510 */
    } else if (domain == (uint8_t)SM8550_CLPC_DOMAIN_GOLD) {
        target_pm = 780u;
        hold_thresh_ns = 500000ULL; /* 500 us on Gold */
    } else {
        target_pm = 750u;
        hold_thresh_ns = 500000ULL; /* 500 us on Prime */
    }

    /* Instant hispeed jump to 1000 when busy_pm >= 900. */
    if (busy_pm >= 900u) {
        pi->below_hold_ns = 0ULL;
        pi->integral_pm = 1000;
        pi->last_effort_pm = 1000u;
        return 1000u;
    }

    /* Frequency-scaled demand:
     *   raw_need_pm = (cur_freq_khz * busy_pm * 1000 / target_pm) / max_freq_khz
     *   (for target_pm=800, 1000/800 == 1.25 == 1250/1000),
     * modulated by ipc_scale_pm / 1000.
     * Overflow check: cur_freq_khz <= UINT32_MAX, busy_pm <= 1000 ->
     *   cur_freq_khz * busy_pm * 1000 <= 4.29e15 << UINT64_MAX (1.84e19).
     */
    uint64_t scaled_freq = ((uint64_t)cur_freq_khz * (uint64_t)busy_pm * 1000ULL) / (uint64_t)target_pm;
    uint64_t raw_need = scaled_freq / (uint64_t)max_freq_khz;
    raw_need = (raw_need * (uint64_t)ipc_scale_pm) / 1000ULL;
    if (raw_need > 1000ULL) {
        raw_need = 1000ULL;
    }
    int32_t need_pm = (int32_t)raw_need;

    if (dt_ns == 0ULL) {
        pi->last_effort_pm = (uint32_t)pi->integral_pm;
        return pi->last_effort_pm;
    }

    /* Cap effective integration dt to 100 ms so wakeups after sleep stay bounded. */
    uint64_t dt_eff_ns = (dt_ns > 100000000ULL) ? 100000000ULL : dt_ns;

    if (need_pm > pi->integral_pm) {
        /* Aggressive upward step (ki_up): closes ~75% of gap per 2 ms window
         * so effort converges within 1-2 windows of 2 ms. */
        pi->below_hold_ns = 0ULL;
        uint32_t err = (uint32_t)(need_pm - pi->integral_pm);
        uint64_t gain_pm = (dt_eff_ns * 750ULL) / 2000000ULL;
        if (gain_pm < 50ULL) gain_pm = 50ULL;
        if (gain_pm > 1000ULL) gain_pm = 1000ULL;
        uint64_t step = ((uint64_t)err * gain_pm + 999ULL) / 1000ULL;
        if (step > (uint64_t)err) {
            step = (uint64_t)err;
        }
        pi->integral_pm += (int32_t)step;
    } else if (need_pm < pi->integral_pm) {
        /* Micro-step-down hysteresis followed by slow decay (~1/16 per 2 ms). */
        pi->below_hold_ns = sm8550_clpc_sat_add_u64(pi->below_hold_ns, dt_ns);
        if (pi->below_hold_ns >= hold_thresh_ns) {
            uint32_t err = (uint32_t)(pi->integral_pm - need_pm);
            /* 1/16 per 2 ms => denominator = 2,000,000 * 16 = 32,000,000 ns. */
            uint64_t decay_num = (uint64_t)err * dt_eff_ns;
            uint64_t step = (decay_num + 31999999ULL) / 32000000ULL;
            if (step > (uint64_t)err) {
                step = (uint64_t)err;
            }
            pi->integral_pm -= (int32_t)step;
        }
    } else {
        pi->below_hold_ns = 0ULL;
    }

    if (pi->integral_pm < 0) pi->integral_pm = 0;
    if (pi->integral_pm > 1000) pi->integral_pm = 1000;
    pi->last_effort_pm = (uint32_t)pi->integral_pm;
    return pi->last_effort_pm;
}

/* ============================================================================
 * 4. Work Interval Deadline Control Effort Tracker
 * ============================================================================ */

typedef struct sm8550_clpc_wi_tracker {
    uint64_t ewma_work_us;
    uint64_t ewma_dev_us;
    uint64_t ewma_constraint_us;
    uint64_t last_update_ns;
    uint64_t active_deadline_ns;
    uint32_t effort_pm;      /* [0..1000] */
    uint32_t gpu_effort_pm;  /* [0..1000], exported to GpuPowerProbe */
    uint32_t overrun_streak;
    uint32_t notify_count;
    uint32_t overrun_count;
} sm8550_clpc_wi_tracker;

typedef struct sm8550_clpc_wi_class_cfg {
    uint32_t target_pm;
    uint64_t min_constraint_us;
    uint32_t dev_mult;
    uint8_t exports_gpu;
} sm8550_clpc_wi_class_cfg;

static inline sm8550_clpc_wi_class_cfg sm8550_clpc_wi_class_config(uint8_t wi_class)
{
    sm8550_clpc_wi_class_cfg cfg;
    switch (wi_class) {
    case SM8550_WI_COREAUDIO:
        cfg.target_pm = 500u;
        cfg.min_constraint_us = 1000ULL;
        cfg.dev_mult = 2u;
        cfg.exports_gpu = 0u;
        break;
    case SM8550_WI_CA_RENDER:
    case SM8550_WI_FRAME_COMP:
        cfg.target_pm = 850u;
        cfg.min_constraint_us = 4000ULL;
        cfg.dev_mult = 2u;
        cfg.exports_gpu = 1u;
        break;
    case SM8550_WI_CA_CLIENT:
        cfg.target_pm = 550u;
        cfg.min_constraint_us = 4000ULL;
        cfg.dev_mult = 2u;
        cfg.exports_gpu = 1u;
        break;
    case SM8550_WI_HID_DELIVERY:
        cfg.target_pm = 500u;
        cfg.min_constraint_us = 500ULL;
        cfg.dev_mult = 2u;
        cfg.exports_gpu = 0u;
        break;
    case SM8550_WI_COREMEDIA:
    case SM8550_WI_ARKIT:
        cfg.target_pm = 700u;
        cfg.min_constraint_us = 4000ULL;
        cfg.dev_mult = 2u;
        cfg.exports_gpu = 1u;
        break;
    case SM8550_WI_DEFAULT:
    default:
        cfg.target_pm = 750u;
        cfg.min_constraint_us = 2000ULL;
        cfg.dev_mult = 2u;
        cfg.exports_gpu = 0u;
        break;
    }
    return cfg;
}

static inline void sm8550_clpc_wi_tracker_init(sm8550_clpc_wi_tracker *tr)
{
    if (tr == NULL) {
        return;
    }
    memset(tr, 0, sizeof(*tr));
}

/* Default idle timeout matching AppleCLPC:
 * - HID_DELIVERY: 100 ms
 * - Frame/other WIs: max(2 * ewma_constraint_us, 40 ms)
 */
static inline uint64_t sm8550_clpc_wi_default_timeout_ns(
    const sm8550_clpc_wi_tracker *tr,
    uint8_t wi_class)
{
    if (wi_class == (uint8_t)SM8550_WI_HID_DELIVERY) {
        return 100000000ULL; /* 100 ms */
    }
    uint64_t two_c_ns = 0ULL;
    if (tr != NULL && tr->ewma_constraint_us > 0ULL) {
        if (tr->ewma_constraint_us <= (UINT64_MAX / 2000ULL)) {
            two_c_ns = tr->ewma_constraint_us * 2000ULL;
        } else {
            two_c_ns = UINT64_MAX;
        }
    }
    return (two_c_ns > 40000000ULL) ? two_c_ns : 40000000ULL;
}

static inline uint32_t sm8550_clpc_wi_notify(
    sm8550_clpc_wi_tracker *tr,
    uint8_t wi_class,
    uint64_t now_ns,
    uint64_t start_ns,
    uint64_t finish_ns,
    uint64_t deadline_ns,
    uint64_t complexity)
{
    if (tr == NULL) {
        return 0u;
    }
    if (wi_class >= (uint8_t)SM8550_WI_MAX) {
        wi_class = (uint8_t)SM8550_WI_DEFAULT;
    }

    sm8550_clpc_wi_class_cfg cfg = sm8550_clpc_wi_class_config(wi_class);

    /* Work duration in microseconds, capped at 5 s to resist bad timestamps. */
    uint64_t work_us = 0ULL;
    if (finish_ns > start_ns) {
        uint64_t diff_ns = finish_ns - start_ns;
        work_us = (diff_ns >= 5000000000ULL) ? 5000000ULL : ((diff_ns + 500ULL) / 1000ULL);
        if (work_us == 0ULL) {
            work_us = 1ULL;
        }
    }

    /* Constraint duration & overrun detection. */
    uint64_t constraint_us;
    uint8_t overrun = 0u;
    if (wi_class == (uint8_t)SM8550_WI_HID_DELIVERY && deadline_ns <= start_ns) {
        /* AppleCLPC synthetic HID delivery constraint. */
        constraint_us = (complexity == 2ULL) ? 1000ULL : 2400ULL;
        if (work_us == 0ULL) {
            /* Synthetic pulse without finish > start: ensure responsive HID floor. */
            work_us = (complexity == 2ULL) ? 500ULL : 720ULL;
        }
        overrun = (work_us > constraint_us) ? 1u : 0u;
        tr->active_deadline_ns = sm8550_clpc_sat_add_u64(now_ns, constraint_us * 1000ULL);
    } else if (deadline_ns > start_ns) {
        uint64_t c_ns = deadline_ns - start_ns;
        constraint_us = (c_ns >= 2000000000ULL) ? 2000000ULL : (c_ns / 1000ULL);
        overrun = (finish_ns > deadline_ns) ? 1u : 0u;
        tr->active_deadline_ns = deadline_ns;
    } else {
        constraint_us = (tr->ewma_constraint_us > 0ULL)
            ? tr->ewma_constraint_us
            : cfg.min_constraint_us;
        tr->active_deadline_ns = deadline_ns;
    }

    if (constraint_us < cfg.min_constraint_us) {
        constraint_us = cfg.min_constraint_us;
    }
    if (constraint_us > 2000000ULL) {
        constraint_us = 2000000ULL;
    }

    /* Fast-rise (alpha = 1/2) / slow-decay (alpha = 1/8) EWMAs. */
    if (tr->notify_count == 0u) {
        tr->ewma_work_us = work_us;
        tr->ewma_dev_us = 0ULL;
        tr->ewma_constraint_us = constraint_us;
    } else {
        uint64_t abs_dev = (work_us >= tr->ewma_work_us)
            ? (work_us - tr->ewma_work_us)
            : (tr->ewma_work_us - work_us);

        if (work_us >= tr->ewma_work_us) {
            tr->ewma_work_us += ((work_us - tr->ewma_work_us) + 1ULL) / 2ULL;
        } else {
            tr->ewma_work_us -= ((tr->ewma_work_us - work_us) + 7ULL) / 8ULL;
        }

        if (abs_dev >= tr->ewma_dev_us) {
            tr->ewma_dev_us += ((abs_dev - tr->ewma_dev_us) + 1ULL) / 2ULL;
        } else {
            tr->ewma_dev_us -= ((tr->ewma_dev_us - abs_dev) + 7ULL) / 8ULL;
        }

        /* Tighter constraint reacts fast (1/2); looser constraint relaxes slowly (1/8). */
        if (constraint_us < tr->ewma_constraint_us) {
            tr->ewma_constraint_us -= ((tr->ewma_constraint_us - constraint_us) + 1ULL) / 2ULL;
        } else if (constraint_us > tr->ewma_constraint_us) {
            tr->ewma_constraint_us += ((constraint_us - tr->ewma_constraint_us) + 7ULL) / 8ULL;
        }
        if (tr->ewma_constraint_us < cfg.min_constraint_us) {
            tr->ewma_constraint_us = cfg.min_constraint_us;
        }
    }

    tr->notify_count++;
    if (overrun) {
        tr->overrun_count++;
        if (tr->overrun_streak < 10u) {
            tr->overrun_streak++;
        }
    } else if (tr->overrun_streak > 0u) {
        tr->overrun_streak--;
    }

    /* Variance-aware work estimate & deadline control effort. */
    uint64_t est_work_us = sm8550_clpc_sat_add_u64(
        tr->ewma_work_us,
        ((uint64_t)cfg.dev_mult * tr->ewma_dev_us) / 2ULL);

    uint64_t budget_us = (tr->ewma_constraint_us * (uint64_t)cfg.target_pm) / 1000ULL;
    if (budget_us == 0ULL) {
        budget_us = 1ULL;
    }

    uint32_t base_effort_pm;
    if (est_work_us >= budget_us) {
        base_effort_pm = 1000u;
    } else {
        base_effort_pm = (uint32_t)((est_work_us * 1000ULL) / budget_us);
    }

    /* Overrun headroom bonus: +150 pm per consecutive overrun, capped at +450 pm. */
    uint32_t bonus_pm = tr->overrun_streak * 150u;
    if (bonus_pm > 450u) {
        bonus_pm = 450u;
    }

    uint32_t effort = base_effort_pm + bonus_pm;
    if (effort > 1000u) {
        effort = 1000u;
    }

    tr->effort_pm = effort;
    tr->gpu_effort_pm = cfg.exports_gpu ? effort : 0u;
    tr->last_update_ns = now_ns;
    return tr->effort_pm;
}

/* Decays WI effort_pm and gpu_effort_pm smoothly to 0 after timeout_ns.
 * If timeout_ns == 0, defaults to max(2 * ewma_constraint_us, 40 ms).
 */
static inline uint32_t sm8550_clpc_wi_decay(
    sm8550_clpc_wi_tracker *tr,
    uint64_t now_ns,
    uint64_t timeout_ns)
{
    if (tr == NULL) {
        return 0u;
    }
    if (tr->effort_pm == 0u && tr->gpu_effort_pm == 0u) {
        tr->overrun_streak = 0u;
        return 0u;
    }

    if (timeout_ns == 0ULL) {
        timeout_ns = sm8550_clpc_wi_default_timeout_ns(tr, (uint8_t)SM8550_WI_DEFAULT);
    }

    if (now_ns <= tr->last_update_ns) {
        return tr->effort_pm;
    }

    uint64_t age_ns = now_ns - tr->last_update_ns;
    if (age_ns <= timeout_ns) {
        return tr->effort_pm;
    }

    uint64_t over_ns = age_ns - timeout_ns;
    uint64_t ramp_ns = timeout_ns;
    if (ramp_ns < 20000000ULL) ramp_ns = 20000000ULL;
    if (ramp_ns > 200000000ULL) ramp_ns = 200000000ULL;

    if (over_ns >= ramp_ns) {
        tr->effort_pm = 0u;
        tr->gpu_effort_pm = 0u;
        tr->overrun_streak = 0u;
        return 0u;
    }

    uint64_t keep_pm = ((ramp_ns - over_ns) * 1000ULL) / ramp_ns;
    tr->effort_pm = (uint32_t)(((uint64_t)tr->effort_pm * keep_pm) / 1000ULL);
    tr->gpu_effort_pm = (uint32_t)(((uint64_t)tr->gpu_effort_pm * keep_pm) / 1000ULL);
    if (tr->effort_pm == 0u) {
        tr->overrun_streak = 0u;
    }
    return tr->effort_pm;
}

/* ============================================================================
 * 5. UI vs Non-UI Scheduler Latency PI Controller
 * ============================================================================ */

typedef struct sm8550_clpc_lat_pi {
    uint32_t ui_effort_pm;      /* [0..1000] */
    uint32_t nonui_effort_pm;   /* [0..1000] */
    uint64_t last_ui_spike_ns;  /* ns elapsed since last UI spike (0 on spike) */
    uint64_t last_nonui_spike_ns;/* ns elapsed since last Non-UI spike (0 on spike) */
} sm8550_clpc_lat_pi;

static inline void sm8550_clpc_lat_pi_init(sm8550_clpc_lat_pi *lat)
{
    if (lat == NULL) {
        return;
    }
    memset(lat, 0, sizeof(*lat));
}

static inline uint32_t sm8550_clpc_lat_channel_step(
    uint32_t cur_effort_pm,
    uint64_t *since_spike_ns,
    uint64_t lat_us,
    uint64_t target_us,
    uint64_t full_us,
    uint64_t decay_below_us,
    uint64_t dt_ns)
{
    if (cur_effort_pm > 1000u) {
        cur_effort_pm = 1000u;
    }

    uint64_t dt_eff_ns = (dt_ns > 100000000ULL) ? 100000000ULL : dt_ns;

    if (lat_us > target_us) {
        *since_spike_ns = 0ULL;
        if (lat_us >= full_us) {
            return 1000u;
        }
        uint64_t span = full_us - target_us;
        uint32_t target_effort = (uint32_t)(150ULL + ((lat_us - target_us) * 850ULL) / span);
        if (target_effort > 1000u) {
            target_effort = 1000u;
        }
        if (target_effort > cur_effort_pm) {
            if (dt_eff_ns == 0ULL) {
                return target_effort;
            }
            uint32_t err = target_effort - cur_effort_pm;
            uint64_t gain_pm = (dt_eff_ns * 750ULL) / 2000000ULL;
            if (gain_pm < 250ULL) gain_pm = 250ULL;
            if (gain_pm > 1000ULL) gain_pm = 1000ULL;
            uint64_t step = ((uint64_t)err * gain_pm + 999ULL) / 1000ULL;
            if (step > (uint64_t)err) step = (uint64_t)err;
            return cur_effort_pm + (uint32_t)step;
        }
        return cur_effort_pm;
    }

    if (lat_us < decay_below_us) {
        *since_spike_ns = sm8550_clpc_sat_add_u64(*since_spike_ns, dt_ns);
        if (cur_effort_pm == 0u || dt_eff_ns == 0ULL) {
            return cur_effort_pm;
        }
        /* Smooth decay (~1/16 per 2 ms window). */
        uint64_t step = ((uint64_t)cur_effort_pm * dt_eff_ns + 31999999ULL) / 32000000ULL;
        if (step > (uint64_t)cur_effort_pm) {
            step = (uint64_t)cur_effort_pm;
        }
        return cur_effort_pm - (uint32_t)step;
    }

    /* Deadband [decay_below_us .. target_us]: hold current effort without oscillation. */
    *since_spike_ns = sm8550_clpc_sat_add_u64(*since_spike_ns, dt_ns);
    return cur_effort_pm;
}

/* UI target = 1000 us (full 1000 pm at >= 4000 us, smooth decay when < 500 us).
 * Non-UI / E target = 4000 us (full 1000 pm at >= 16000 us, smooth decay when < 2000 us).
 */
static inline void sm8550_clpc_lat_pi_update(
    sm8550_clpc_lat_pi *lat,
    uint64_t ui_lat_us,
    uint64_t nonui_lat_us,
    uint64_t dt_ns)
{
    if (lat == NULL) {
        return;
    }
    lat->ui_effort_pm = sm8550_clpc_lat_channel_step(
        lat->ui_effort_pm,
        &lat->last_ui_spike_ns,
        ui_lat_us,
        1000ULL,
        4000ULL,
        500ULL,
        dt_ns);
    lat->nonui_effort_pm = sm8550_clpc_lat_channel_step(
        lat->nonui_effort_pm,
        &lat->last_nonui_spike_ns,
        nonui_lat_us,
        4000ULL,
        16000ULL,
        2000ULL,
        dt_ns);
}

/* ============================================================================
 * 6. Thread Group Cluster Preference Policy
 * ============================================================================ */

typedef struct sm8550_clpc_tg_policy_in {
    uint32_t tg_flags;
    uint8_t is_system_exempt;
    uint8_t has_active_wi;
    uint8_t wi_is_audio_or_render;
    uint8_t has_active_gpu_work;
    uint32_t recent_util_pm;
    uint32_t recent_ipc_q10;
    uint64_t idle_or_low_ns;
    uint32_t power_mode;
    uint32_t thermal_level;
    uint8_t panel_off;
    uint8_t d2_clipped;
} sm8550_clpc_tg_policy_in;

typedef struct sm8550_clpc_tg_pref_out {
    uint8_t default_pset; /* 0 = E, 1 = P / Gold-P, 2 = Prime-P (3-pset mode) */
    uint8_t class_pset[SM8550_CLPC_PERFCTL_CLASSES]; /* 0xFF = inherit default_pset */
    uint8_t migrate_running;
    uint8_t migrate_runnable;
} sm8550_clpc_tg_pref_out;

static inline void sm8550_clpc_tg_eval_ex(
    const sm8550_clpc_tg_policy_in *in,
    uint32_t num_psets,
    sm8550_clpc_tg_pref_out *out)
{
    if (out == NULL) {
        return;
    }
    for (uint32_t i = 0u; i < (uint32_t)SM8550_CLPC_PERFCTL_CLASSES; i++) {
        out->class_pset[i] = (uint8_t)SM8550_CLPC_PSET_INHERIT;
    }
    out->default_pset = (uint8_t)SM8550_CLPC_PSET_E;
    out->migrate_running = 0u;
    out->migrate_runnable = 0u;

    if (in == NULL) {
        return;
    }

    const uint8_t three_pset = (uint8_t)(num_psets >= 3u);
    const uint8_t urgent_wi_or_gpu = (uint8_t)(
        in->has_active_wi || in->wi_is_audio_or_render || in->has_active_gpu_work);

    const uint32_t promote_flags =
        (uint32_t)SM8550_TG_FLAG_UI_APP |
        (uint32_t)SM8550_TG_FLAG_CRITICAL |
        (uint32_t)SM8550_TG_FLAG_GAME_MODE |
        (uint32_t)SM8550_TG_FLAG_STRICT_TIMERS;

    const uint32_t efficient_flags =
        (uint32_t)SM8550_TG_FLAG_EFFICIENT |
        (uint32_t)SM8550_TG_FLAG_BEST_EFFORT;

    /* Rule 1: EFFICIENT or BEST_EFFORT (without urgent WI/GPU and not exempt). */
    if (!in->is_system_exempt &&
        !urgent_wi_or_gpu &&
        (in->tg_flags & efficient_flags) != 0u &&
        (in->tg_flags & promote_flags) == 0u) {
        out->default_pset = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_NONUI] = (uint8_t)SM8550_CLPC_PSET_E;
        /* Override RT & AboveUI to P/Gold so audio/UI callbacks never stall on A510. */
        out->class_pset[SM8550_PERFCTL_REALTIME] = (uint8_t)SM8550_CLPC_PSET_GOLD;
        out->class_pset[SM8550_PERFCTL_ABOVEUI] = (uint8_t)SM8550_CLPC_PSET_GOLD;
        return;
    }

    /* Rule 2: High-priority / interactive / active WI or GPU work. */
    if (three_pset) {
        const uint32_t prime_flags =
            (uint32_t)SM8550_TG_FLAG_GAME_MODE |
            (uint32_t)SM8550_TG_FLAG_CRITICAL;
        if (in->has_active_gpu_work ||
            (in->tg_flags & prime_flags) != 0u ||
            in->wi_is_audio_or_render) {
            const uint8_t prime_ok = (uint8_t)(
                in->power_mode != (uint32_t)SM8550_CLPC_PM_LOW_POWER &&
                !in->panel_off &&
                !in->d2_clipped &&
                in->thermal_level < 2u);
            if (prime_ok) {
                if (in->has_active_gpu_work ||
                    (in->tg_flags & (uint32_t)SM8550_TG_FLAG_GAME_MODE) != 0u) {
                    out->default_pset = (uint8_t)SM8550_CLPC_PSET_PRIME;
                    /* Steer worker threads onto 4x Gold instead of crowding single Prime X3. */
                    out->class_pset[SM8550_PERFCTL_NONUI] = (uint8_t)SM8550_CLPC_PSET_GOLD;
                    out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
                    out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
                } else {
                    out->default_pset = (uint8_t)SM8550_CLPC_PSET_GOLD;
                    out->class_pset[SM8550_PERFCTL_UI] = (uint8_t)SM8550_CLPC_PSET_PRIME;
                    out->class_pset[SM8550_PERFCTL_ABOVEUI] = (uint8_t)SM8550_CLPC_PSET_PRIME;
                    out->class_pset[SM8550_PERFCTL_REALTIME] = (uint8_t)SM8550_CLPC_PSET_PRIME;
                    out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
                    out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
                }
            } else {
                /* Thermally constrained, d2_clipped, panel_off, or LPM: cap at Gold, never Prime. */
                out->default_pset = (uint8_t)SM8550_CLPC_PSET_GOLD;
                out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
                out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
            }
            out->migrate_running = 1u;
            out->migrate_runnable = 1u;
            return;
        }

        const uint32_t gold_promo_flags =
            (uint32_t)SM8550_TG_FLAG_UI_APP |
            (uint32_t)SM8550_TG_FLAG_STRICT_TIMERS;
        if (in->has_active_wi || (in->tg_flags & gold_promo_flags) != 0u) {
            out->default_pset = (uint8_t)SM8550_CLPC_PSET_GOLD;
            out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
            out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
            out->migrate_running = 1u;
            out->migrate_runnable = 1u;
            return;
        }
    } else if (urgent_wi_or_gpu || (in->tg_flags & promote_flags) != 0u) {
        out->default_pset = (uint8_t)SM8550_CLPC_PSET_P;
        out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
        out->migrate_running = 1u;
        out->migrate_runnable = 1u;
        return;
    }

    /* System-exempt TGs stay on P/Gold (with BG/UT on E) without idle/LPM demotion. */
    if (in->is_system_exempt) {
        out->default_pset = (uint8_t)SM8550_CLPC_PSET_GOLD;
        out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
        return;
    }

    /* Rule 3: Normal non-UI TG. */
    const uint8_t lpm_constrained = (uint8_t)(
        in->power_mode == (uint32_t)SM8550_CLPC_PM_LOW_POWER &&
        in->recent_util_pm < 700u);

    if (in->panel_off || in->thermal_level >= 3u || lpm_constrained) {
        out->default_pset = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_NONUI] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_UI] = (uint8_t)SM8550_CLPC_PSET_GOLD;
        out->class_pset[SM8550_PERFCTL_ABOVEUI] = (uint8_t)SM8550_CLPC_PSET_GOLD;
        out->class_pset[SM8550_PERFCTL_REALTIME] = (uint8_t)SM8550_CLPC_PSET_GOLD;
        return;
    }

    /* Active non-stalled compute -> promote to P/Gold. */
    if (in->recent_util_pm >= 450u &&
        (in->recent_ipc_q10 == 0u || in->recent_ipc_q10 >= 400u)) {
        out->default_pset = (uint8_t)SM8550_CLPC_PSET_GOLD;
        out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
        out->migrate_running = 1u;
        out->migrate_runnable = 1u;
        return;
    }

    /* Memory-stalled non-UI TG (known low IPC < 400) or 100 ms idle/low hysteresis -> demote to E. */
    if ((in->recent_ipc_q10 > 0u && in->recent_ipc_q10 < 400u) ||
        in->idle_or_low_ns >= SM8550_CLPC_TG_REC_TIMEOUT_NS) {
        out->default_pset = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_NONUI] = (uint8_t)SM8550_CLPC_PSET_E;
        out->class_pset[SM8550_PERFCTL_UI] = (uint8_t)SM8550_CLPC_PSET_GOLD;
        out->class_pset[SM8550_PERFCTL_ABOVEUI] = (uint8_t)SM8550_CLPC_PSET_GOLD;
        out->class_pset[SM8550_PERFCTL_REALTIME] = (uint8_t)SM8550_CLPC_PSET_GOLD;
        return;
    }

    /* Within < 100 ms hysteresis window: hold P/Gold placement without forcing migration. */
    out->default_pset = (uint8_t)SM8550_CLPC_PSET_GOLD;
    out->class_pset[SM8550_PERFCTL_BACKGROUND] = (uint8_t)SM8550_CLPC_PSET_E;
    out->class_pset[SM8550_PERFCTL_UTILITY] = (uint8_t)SM8550_CLPC_PSET_E;
}

static inline void sm8550_clpc_tg_eval(
    const sm8550_clpc_tg_policy_in *in,
    sm8550_clpc_tg_pref_out *out)
{
    sm8550_clpc_tg_eval_ex(in, (uint32_t)SM8550_CLPC_PSETS, out);
}

/* ============================================================================
 * 7. Dynamic Edge Matrix Policy + Built-in XNU Invariant Verifier
 * ============================================================================ */

typedef struct sm8550_clpc_edge_cell {
    uint8_t migration_allowed;
    uint8_t steal_allowed;
    uint32_t migration_weight_us;
} sm8550_clpc_edge_cell;

typedef enum sm8550_clpc_edge_regime {
    SM8550_CLPC_EDGE_REGIME_NORMAL = 0u,
    SM8550_CLPC_EDGE_REGIME_GPU_RENDER = 1u,
    SM8550_CLPC_EDGE_REGIME_THERMAL_LPM = 2u,
    SM8550_CLPC_EDGE_REGIME_QUIET_IDLE = 3u
} sm8550_clpc_edge_regime;

static inline size_t sm8550_clpc_edge_idx(
    uint32_t src,
    uint32_t dst,
    uint32_t cls,
    uint32_t num_psets)
{
    return ((size_t)src * (size_t)num_psets * (size_t)SM8550_CLPC_PERFCTL_CLASSES) +
           ((size_t)dst * (size_t)SM8550_CLPC_PERFCTL_CLASSES) +
           (size_t)cls;
}

/* Verifies BOTH XNU sched_edge_config_verify() conditions on a flat edge matrix
 * indexed as (src * num_psets * 10u) + (dst * 10u) + cls:
 * 1. sched_edge_config_verify_non_decreasing_qos_strictness:
 *    For every directed edge (src, dst), across descending QoS bucket priority:
 *      FIXPRI (KERNEL=2, REALTIME=3) > FG (ABOVEUI=8, UI=7) >
 *      IN (USER_INITIATED=9) > DF (NONUI=6) > UT (UTILITY=5) > BG (BACKGROUND=4)
 *    a higher-priority class must be at least as open as any lower-priority class:
 *      - mig_allowed[hi] >= mig_allowed[lo]
 *      - steal_allowed[hi] >= steal_allowed[lo]
 *      - if both allow migration: migration_weight_us[hi] <= migration_weight_us[lo]
 * 2. sched_edge_config_verify_transitive:
 *    For every active class cls and distinct (src, mid, dst):
 *      if mig(src->mid, cls) && mig(mid->dst, cls), then
 *      REQUIRE mig(src->dst, cls) && steal(src->dst, cls).
 */
static inline int sm8550_clpc_verify_edge_matrix_ex(
    const sm8550_clpc_edge_cell *flat_matrix,
    uint32_t num_psets)
{
    if (flat_matrix == NULL ||
        num_psets < 2u ||
        num_psets > (uint32_t)SM8550_CLPC_MAX_PSETS) {
        return 0;
    }

    static const uint8_t kQosOrder[8] = {
        (uint8_t)SM8550_PERFCTL_KERNEL,
        (uint8_t)SM8550_PERFCTL_REALTIME,
        (uint8_t)SM8550_PERFCTL_ABOVEUI,
        (uint8_t)SM8550_PERFCTL_UI,
        (uint8_t)SM8550_PERFCTL_USER_INITIATED,
        (uint8_t)SM8550_PERFCTL_NONUI,
        (uint8_t)SM8550_PERFCTL_UTILITY,
        (uint8_t)SM8550_PERFCTL_BACKGROUND
    };

    /* Condition 1: non-decreasing QoS strictness on every (src, dst). */
    for (uint32_t src = 0u; src < num_psets; src++) {
        for (uint32_t dst = 0u; dst < num_psets; dst++) {
            for (uint32_t i = 0u; i < 8u; i++) {
                const sm8550_clpc_edge_cell *hi =
                    &flat_matrix[sm8550_clpc_edge_idx(src, dst, kQosOrder[i], num_psets)];
                if (hi->migration_allowed > 1u || hi->steal_allowed > 1u) {
                    return 0;
                }
                for (uint32_t j = i + 1u; j < 8u; j++) {
                    const sm8550_clpc_edge_cell *lo =
                        &flat_matrix[sm8550_clpc_edge_idx(src, dst, kQosOrder[j], num_psets)];
                    if (hi->migration_allowed < lo->migration_allowed) {
                        return 0;
                    }
                    if (hi->steal_allowed < lo->steal_allowed) {
                        return 0;
                    }
                    if (hi->migration_allowed != 0u &&
                        lo->migration_allowed != 0u &&
                        hi->migration_weight_us > lo->migration_weight_us) {
                        return 0;
                    }
                }
            }
        }
    }

    /* Condition 2: exact XNU transitive closure for num_psets <= 3. */
    for (uint32_t k = 0u; k < 8u; k++) {
        uint32_t cls = kQosOrder[k];
        for (uint32_t src = 0u; src < num_psets; src++) {
            for (uint32_t mid = 0u; mid < num_psets; mid++) {
                if (mid == src) {
                    continue;
                }
                const sm8550_clpc_edge_cell *e_sm =
                    &flat_matrix[sm8550_clpc_edge_idx(src, mid, cls, num_psets)];
                if (e_sm->migration_allowed == 0u) {
                    continue;
                }
                for (uint32_t dst = 0u; dst < num_psets; dst++) {
                    if (dst == src || dst == mid) {
                        continue;
                    }
                    const sm8550_clpc_edge_cell *e_md =
                        &flat_matrix[sm8550_clpc_edge_idx(mid, dst, cls, num_psets)];
                    if (e_md->migration_allowed == 0u) {
                        continue;
                    }
                    const sm8550_clpc_edge_cell *e_sd =
                        &flat_matrix[sm8550_clpc_edge_idx(src, dst, cls, num_psets)];
                    if (e_sd->migration_allowed == 0u || e_sd->steal_allowed == 0u) {
                        return 0;
                    }
                }
            }
        }
    }

    return 1;
}

static inline int sm8550_clpc_verify_edge_matrix(
    const sm8550_clpc_edge_cell matrix[SM8550_CLPC_PSETS][SM8550_CLPC_PSETS][SM8550_CLPC_PERFCTL_CLASSES])
{
    if (matrix == NULL) {
        return 0;
    }
    return sm8550_clpc_verify_edge_matrix_ex(&matrix[0][0][0], (uint32_t)SM8550_CLPC_PSETS);
}

static inline void sm8550_clpc_build_edge_matrix_ex(
    sm8550_clpc_edge_regime regime,
    uint8_t gold_shed_active,
    uint32_t num_psets,
    sm8550_clpc_edge_cell *flat_matrix)
{
    if (flat_matrix == NULL ||
        num_psets < 2u ||
        num_psets > (uint32_t)SM8550_CLPC_MAX_PSETS) {
        return;
    }
    /* Gold shedding in GPU_RENDER is handled by fuxi-edge-prime-cpu.patch's R9
     * overflow for role==0 while keeping P->E closed to uphold XNU QoS strictness. */
    (void)gold_shed_active;

    memset(flat_matrix, 0, sizeof(sm8550_clpc_edge_cell) *
           (size_t)num_psets * (size_t)num_psets * (size_t)SM8550_CLPC_PERFCTL_CLASSES);

    static const uint8_t kActiveClasses[8] = {
        (uint8_t)SM8550_PERFCTL_KERNEL,
        (uint8_t)SM8550_PERFCTL_REALTIME,
        (uint8_t)SM8550_PERFCTL_ABOVEUI,
        (uint8_t)SM8550_PERFCTL_UI,
        (uint8_t)SM8550_PERFCTL_USER_INITIATED,
        (uint8_t)SM8550_PERFCTL_NONUI,
        (uint8_t)SM8550_PERFCTL_UTILITY,
        (uint8_t)SM8550_PERFCTL_BACKGROUND
    };

    /* Same-cluster edges (p -> p): free spill across all active QoS buckets. */
    for (uint32_t p = 0u; p < num_psets; p++) {
        for (uint32_t k = 0u; k < 8u; k++) {
            uint32_t cls = kActiveClasses[k];
            sm8550_clpc_edge_cell *c =
                &flat_matrix[sm8550_clpc_edge_idx(p, p, cls, num_psets)];
            c->migration_allowed = 1u;
            c->steal_allowed = 1u;
            c->migration_weight_us = 0u;
        }
    }

    if (num_psets == 2u) {
        switch (regime) {
        case SM8550_CLPC_EDGE_REGIME_NORMAL:
            /* P->E stays closed (all zeroes).
             * E->P opens steal across all buckets (weight=64 us) and opens migration on
             * FIXPRI (KERNEL/REALTIME) so XNU's steal gate opens (matching fuxi-edge-matrix.patch). */
            for (uint32_t k = 0u; k < 8u; k++) {
                uint32_t cls = kActiveClasses[k];
                sm8550_clpc_edge_cell *c = &flat_matrix[sm8550_clpc_edge_idx(
                    (uint32_t)SM8550_CLPC_PSET_E, (uint32_t)SM8550_CLPC_PSET_P, cls, num_psets)];
                c->steal_allowed = 1u;
                c->migration_weight_us = 64u;
                if (cls == (uint32_t)SM8550_PERFCTL_KERNEL ||
                    cls == (uint32_t)SM8550_PERFCTL_REALTIME) {
                    c->migration_allowed = 1u;
                }
            }
            break;

        case SM8550_CLPC_EDGE_REGIME_THERMAL_LPM:
            /* E->P closed (keep E work off hot VDD_APC1).
             * P->E weighted spill (mig=1, steal=1, weight=128 us) across all buckets. */
            for (uint32_t k = 0u; k < 8u; k++) {
                uint32_t cls = kActiveClasses[k];
                sm8550_clpc_edge_cell *c = &flat_matrix[sm8550_clpc_edge_idx(
                    (uint32_t)SM8550_CLPC_PSET_P, (uint32_t)SM8550_CLPC_PSET_E, cls, num_psets)];
                c->migration_allowed = 1u;
                c->steal_allowed = 1u;
                c->migration_weight_us = 128u;
            }
            break;

        case SM8550_CLPC_EDGE_REGIME_GPU_RENDER:
        case SM8550_CLPC_EDGE_REGIME_QUIET_IDLE:
        default:
            /* Both E->P and P->E remain closed. */
            break;
        }
        return;
    }

    /* Tier-A 3-pset mode: 0 = E(A510), 1 = Gold-P(cpu3..6), 2 = Prime-P(cpu7). */
    switch (regime) {
    case SM8550_CLPC_EDGE_REGIME_NORMAL:
        for (uint32_t k = 0u; k < 8u; k++) {
            uint32_t cls = kActiveClasses[k];
            const uint8_t is_high_prio = (uint8_t)(
                cls == (uint32_t)SM8550_PERFCTL_KERNEL ||
                cls == (uint32_t)SM8550_PERFCTL_REALTIME ||
                cls == (uint32_t)SM8550_PERFCTL_ABOVEUI ||
                cls == (uint32_t)SM8550_PERFCTL_UI ||
                cls == (uint32_t)SM8550_PERFCTL_USER_INITIATED);
            const uint8_t is_e_spill_gold = (uint8_t)(
                is_high_prio || cls == (uint32_t)SM8550_PERFCTL_NONUI);

            /* Prime(2) -> Gold(1): free drain across all 8 classes. */
            sm8550_clpc_edge_cell *p2g = &flat_matrix[sm8550_clpc_edge_idx(
                (uint32_t)SM8550_CLPC_PSET_PRIME, (uint32_t)SM8550_CLPC_PSET_GOLD, cls, num_psets)];
            p2g->migration_allowed = 1u;
            p2g->steal_allowed = 1u;
            p2g->migration_weight_us = 0u;

            /* Gold(1) -> Prime(2): migrate FIXPRI/FG/IN freely; keep DF/UT/BG off single Prime X3. */
            sm8550_clpc_edge_cell *g2p = &flat_matrix[sm8550_clpc_edge_idx(
                (uint32_t)SM8550_CLPC_PSET_GOLD, (uint32_t)SM8550_CLPC_PSET_PRIME, cls, num_psets)];
            g2p->migration_allowed = is_high_prio ? 1u : 0u;
            g2p->steal_allowed = 1u;
            g2p->migration_weight_us = is_high_prio ? 0u : 64u;

            /* E(0) -> Gold(1): allow FIXPRI/FG/IN/DF to spill onto idle Gold when E is saturated,
             * preventing 3x A510 boot/daemon congestion while Gold sits idle. */
            sm8550_clpc_edge_cell *e2g = &flat_matrix[sm8550_clpc_edge_idx(
                (uint32_t)SM8550_CLPC_PSET_E, (uint32_t)SM8550_CLPC_PSET_GOLD, cls, num_psets)];
            e2g->migration_allowed = is_e_spill_gold ? 1u : 0u;
            e2g->steal_allowed = 1u;
            e2g->migration_weight_us = 64u;

            /* E(0) -> Prime(2): satisfy XNU transitivity (0->1->2) for FIXPRI/FG/IN with higher
             * weight (128 > 64) so E prefers Gold first; keep DF/UT/BG completely off Prime X3. */
            if (is_high_prio) {
                sm8550_clpc_edge_cell *e2p = &flat_matrix[sm8550_clpc_edge_idx(
                    (uint32_t)SM8550_CLPC_PSET_E, (uint32_t)SM8550_CLPC_PSET_PRIME, cls, num_psets)];
                e2p->migration_allowed = 1u;
                e2p->steal_allowed = 1u;
                e2p->migration_weight_us = 128u;
            }
            /* Gold(1)->E(0) and Prime(2)->E(0) remain closed. */
        }
        break;

    case SM8550_CLPC_EDGE_REGIME_GPU_RENDER:
        /* Prime(2) -> Gold(1): overflow from X3 spills onto Gold (weight=32).
         * Gold(1) -> Prime(2) and all E<->Gold/Prime edges remain closed. */
        for (uint32_t k = 0u; k < 8u; k++) {
            uint32_t cls = kActiveClasses[k];
            sm8550_clpc_edge_cell *p2g = &flat_matrix[sm8550_clpc_edge_idx(
                (uint32_t)SM8550_CLPC_PSET_PRIME, (uint32_t)SM8550_CLPC_PSET_GOLD, cls, num_psets)];
            p2g->migration_allowed = 1u;
            p2g->steal_allowed = 1u;
            p2g->migration_weight_us = 32u;
        }
        break;

    case SM8550_CLPC_EDGE_REGIME_THERMAL_LPM:
        /* Prime(2) -> Gold(1): free drain off hot X3 (weight=0).
         * Gold(1) -> E(0) & Prime(2) -> E(0): weighted shed (weight=128, satisfies 2->1->0).
         * Gold(1)->Prime(2) and E(0)->Gold/Prime remain closed. */
        for (uint32_t k = 0u; k < 8u; k++) {
            uint32_t cls = kActiveClasses[k];
            sm8550_clpc_edge_cell *p2g = &flat_matrix[sm8550_clpc_edge_idx(
                (uint32_t)SM8550_CLPC_PSET_PRIME, (uint32_t)SM8550_CLPC_PSET_GOLD, cls, num_psets)];
            p2g->migration_allowed = 1u;
            p2g->steal_allowed = 1u;
            p2g->migration_weight_us = 0u;

            sm8550_clpc_edge_cell *g2e = &flat_matrix[sm8550_clpc_edge_idx(
                (uint32_t)SM8550_CLPC_PSET_GOLD, (uint32_t)SM8550_CLPC_PSET_E, cls, num_psets)];
            g2e->migration_allowed = 1u;
            g2e->steal_allowed = 1u;
            g2e->migration_weight_us = 128u;

            sm8550_clpc_edge_cell *p2e = &flat_matrix[sm8550_clpc_edge_idx(
                (uint32_t)SM8550_CLPC_PSET_PRIME, (uint32_t)SM8550_CLPC_PSET_E, cls, num_psets)];
            p2e->migration_allowed = 1u;
            p2e->steal_allowed = 1u;
            p2e->migration_weight_us = 128u;
        }
        break;

    case SM8550_CLPC_EDGE_REGIME_QUIET_IDLE:
    default:
        /* Prime(2) -> Gold(1): free drain (weight=0); all other cross-pset edges closed. */
        for (uint32_t k = 0u; k < 8u; k++) {
            uint32_t cls = kActiveClasses[k];
            sm8550_clpc_edge_cell *p2g = &flat_matrix[sm8550_clpc_edge_idx(
                (uint32_t)SM8550_CLPC_PSET_PRIME, (uint32_t)SM8550_CLPC_PSET_GOLD, cls, num_psets)];
            p2g->migration_allowed = 1u;
            p2g->steal_allowed = 1u;
            p2g->migration_weight_us = 0u;
        }
        break;
    }
}

static inline void sm8550_clpc_build_edge_matrix(
    sm8550_clpc_edge_regime regime,
    uint8_t gold_shed_active,
    sm8550_clpc_edge_cell matrix[SM8550_CLPC_PSETS][SM8550_CLPC_PSETS][SM8550_CLPC_PERFCTL_CLASSES])
{
    if (matrix == NULL) {
        return;
    }
    sm8550_clpc_build_edge_matrix_ex(
        regime, gold_shed_active, (uint32_t)SM8550_CLPC_PSETS, &matrix[0][0][0]);
}

/* ============================================================================
 * 8. Dynamic Core Rotation Policy (P = pset 1, cpu3..7)
 * ============================================================================ */

/* Computes preferred & migration (avoid) CPU masks for P cluster (cpu3..7).
 * Guarantees:
 *   - both masks are subsets of (rec_mask & 0xF8ULL)
 *   - (*preferred_out & *migration_out) == 0ULL
 *   - cpu7 is placed in migration_out only if at least one non-avoided Gold core is recommended.
 */
static inline void sm8550_clpc_compute_rotation_masks(
    uint8_t has_gpu_render,
    uint8_t d2_clipped,
    uint32_t thermal_level,
    uint32_t power_mode,
    uint8_t panel_off,
    uint32_t rotation_tick,
    uint32_t rec_mask,
    uint64_t *preferred_out,
    uint64_t *migration_out)
{
    uint64_t pref = 0ULL;
    uint64_t mig = 0ULL;

    const uint64_t p_rec = ((uint64_t)rec_mask) & SM8550_CLPC_CPU_MASK_P;
    const uint64_t a715_rec = p_rec & SM8550_CLPC_CPU_MASK_A715;
    const uint64_t a710_rec = p_rec & SM8550_CLPC_CPU_MASK_A710;
    const uint64_t gold_rec = p_rec & SM8550_CLPC_CPU_MASK_GOLD;
    const uint64_t prime_rec = p_rec & SM8550_CLPC_CPU_MASK_PRIME;

    if (panel_off || p_rec == 0ULL) {
        pref = 0ULL;
        mig = 0ULL;
    } else if (power_mode == (uint32_t)SM8550_CLPC_PM_LOW_POWER ||
               thermal_level >= 2u ||
               d2_clipped) {
        /* Prefer recommended A710 (cpu5|cpu6), fallback A715 (cpu3|cpu4). */
        if (a710_rec != 0ULL) {
            pref = a710_rec;
        } else if (a715_rec != 0ULL) {
            pref = a715_rec;
        } else {
            pref = prime_rec;
        }
        /* Avoid cpu7 only when at least one recommended Gold core remains non-avoided. */
        if (prime_rec != 0ULL && gold_rec != 0ULL) {
            mig = prime_rec;
        }
    } else if (has_gpu_render) {
        /* Prefer A715 (cpu3|cpu4) for non-render threads (complementing Prime reservation). */
        pref = (a715_rec != 0ULL) ? a715_rec : a710_rec;
        mig = 0ULL;
    } else {
        /* Cool interactive: rotate between (cpu7|cpu3) and (cpu7|cpu4) each tick. */
        uint64_t pair = ((rotation_tick & 1u) == 0u)
            ? ((1ULL << 7) | (1ULL << 3))
            : ((1ULL << 7) | (1ULL << 4));
        pref = pair & p_rec;
        if (pref == 0ULL) {
            pref = (a715_rec != 0ULL) ? a715_rec : p_rec;
        }
        mig = 0ULL;
    }

    /* Enforce hard invariants: subset of recommended P cores and strictly disjoint. */
    pref &= p_rec;
    mig &= p_rec;
    mig &= ~pref;

    if (preferred_out != NULL) {
        *preferred_out = pref;
    }
    if (migration_out != NULL) {
        *migration_out = mig;
    }
}

/* Computes preferred & migration (avoid) CPU masks for pset 1:
 *   - num_psets < 3u (2-pset mode): delegates to 2-pset P cluster (cpu3..7, 0xF8).
 *   - num_psets >= 3u (Tier-A 3-pset mode): pset1 holds ONLY Gold (cpu3..6, 0x78);
 *     pset2 holds single-core Prime (cpu7, 0x80) which does not need rotation (0, 0).
 * Guarantees in 3-pset mode:
 *   - both masks are subsets of (rec_mask & 0x78ULL)
 *   - (*preferred_out & *migration_out) == 0ULL
 *   - A715 (cpu3|cpu4) is placed in migration_out only if at least one A710 core is recommended.
 */
static inline void sm8550_clpc_compute_rotation_masks_ex(
    uint8_t has_gpu_render,
    uint8_t d2_clipped,
    uint32_t thermal_level,
    uint32_t power_mode,
    uint8_t panel_off,
    uint32_t rotation_tick,
    uint32_t rec_mask,
    uint32_t num_psets,
    uint64_t *preferred_out,
    uint64_t *migration_out)
{
    if (num_psets < 3u) {
        sm8550_clpc_compute_rotation_masks(
            has_gpu_render, d2_clipped, thermal_level, power_mode,
            panel_off, rotation_tick, rec_mask, preferred_out, migration_out);
        return;
    }

    uint64_t pref = 0ULL;
    uint64_t mig = 0ULL;

    const uint64_t gold_rec = ((uint64_t)rec_mask) & SM8550_CLPC_CPU_MASK_GOLD;
    const uint64_t a715_rec = gold_rec & SM8550_CLPC_CPU_MASK_A715;
    const uint64_t a710_rec = gold_rec & SM8550_CLPC_CPU_MASK_A710;

    if (panel_off || gold_rec == 0ULL) {
        pref = 0ULL;
        mig = 0ULL;
    } else if (power_mode == (uint32_t)SM8550_CLPC_PM_LOW_POWER ||
               thermal_level >= 2u ||
               d2_clipped) {
        /* Prefer cooler A710 (cpu5|cpu6); steer away from A715 ONLY if A710 is recommended. */
        if (a710_rec != 0ULL) {
            pref = a710_rec;
            mig = a715_rec;
        } else {
            pref = a715_rec;
            mig = 0ULL;
        }
    } else if (has_gpu_render) {
        /* Prefer A715 (cpu3|cpu4) for render worker threads, mig = 0. */
        pref = (a715_rec != 0ULL) ? a715_rec : a710_rec;
        mig = 0ULL;
    } else {
        /* Cool interactive: rotate between cpu3 and cpu4 (A715 wear-leveling), mig = 0. */
        uint64_t pick = ((rotation_tick & 1u) == 0u) ? (1ULL << 3) : (1ULL << 4);
        pref = pick & gold_rec;
        if (pref == 0ULL) {
            pref = (a715_rec != 0ULL) ? a715_rec : gold_rec;
        }
        mig = 0ULL;
    }

    /* Enforce hard invariants: subset of recommended Gold cores (0x78) and strictly disjoint. */
    pref &= gold_rec;
    mig &= gold_rec;
    mig &= ~pref;

    if (preferred_out != NULL) {
        *preferred_out = pref;
    }
    if (migration_out != NULL) {
        *migration_out = mig;
    }
}

/* ============================================================================
 * 9. Native iOS SFI Policy
 * ============================================================================ */

/* Computes SFI window and BG/Utility offtimes in microseconds, incorporating
 * iOS AppleCLPCUserClient modes (Game Mode, Camera Mode, Adaptive Power / IBL, Hot In Pocket).
 * Strictly guarantees bg_offtime < window and util_offtime < window whenever window > 0.
 */
enum sm8550_clpc_mode_bit {
    SM8550_CLPC_MODE_BIT_LPM           = (1u << 0),
    SM8550_CLPC_MODE_BIT_GAME          = (1u << 1),
    SM8550_CLPC_MODE_BIT_SUSTAINABLE   = (1u << 2),
    SM8550_CLPC_MODE_BIT_HOT_IN_POCKET = (1u << 3),
    SM8550_CLPC_MODE_BIT_DOCK          = (1u << 4),
    SM8550_CLPC_MODE_BIT_TASKING       = (1u << 5),
    SM8550_CLPC_MODE_BIT_CONTEXTUAL    = (1u << 6),
    SM8550_CLPC_MODE_BIT_IBL           = (1u << 7),
    SM8550_CLPC_MODE_BIT_ASSISTANT     = (1u << 8),
    SM8550_CLPC_MODE_BIT_CAMERA        = (1u << 9),
};

static inline void sm8550_clpc_compute_sfi_ex(
    uint8_t ui_or_wi_active,
    uint8_t has_gpu_render,
    uint32_t thermal_level,
    uint32_t power_mode,
    uint8_t panel_off,
    uint32_t clpc_mode_mask,
    uint64_t *window_us_out,
    uint64_t *bg_offtime_us_out,
    uint64_t *util_offtime_us_out)
{
    uint64_t window_us = 0ULL;
    uint64_t bg_us = 0ULL;
    uint64_t util_us = 0ULL;

    const uint8_t is_lpm = (uint8_t)(power_mode == (uint32_t)SM8550_CLPC_PM_LOW_POWER ||
                                     (clpc_mode_mask & (uint32_t)SM8550_CLPC_MODE_BIT_LPM) != 0u);
    const uint8_t is_game = (uint8_t)((clpc_mode_mask & (uint32_t)SM8550_CLPC_MODE_BIT_GAME) != 0u);
    const uint8_t is_cam = (uint8_t)((clpc_mode_mask & (uint32_t)SM8550_CLPC_MODE_BIT_CAMERA) != 0u);
    const uint8_t is_save = (uint8_t)((clpc_mode_mask & ((uint32_t)SM8550_CLPC_MODE_BIT_IBL |
                                                         (uint32_t)SM8550_CLPC_MODE_BIT_HOT_IN_POCKET)) != 0u);

    if (panel_off && !ui_or_wi_active && !has_gpu_render && thermal_level < 2u && !is_lpm) {
        /* Panel-off quiet: disable SFI window completely. */
        window_us = 0ULL;
        bg_us = 0ULL;
        util_us = 0ULL;
    } else {
        /* BG offtime (max 75000 us -> >= 25% min-on). */
        if (thermal_level >= 3u || (has_gpu_render && thermal_level >= 1u) || (is_game && !panel_off)) {
            bg_us = 75000ULL;
        } else if (has_gpu_render || is_lpm || thermal_level >= 2u) {
            bg_us = 60000ULL;
        } else if ((is_cam && !panel_off) || (is_save && ui_or_wi_active)) {
            bg_us = 50000ULL;
        } else if (ui_or_wi_active) {
            bg_us = 35000ULL;
        } else {
            bg_us = 0ULL;
        }

        /* Utility offtime. */
        if (thermal_level >= 3u) {
            util_us = 50000ULL;
        } else if ((has_gpu_render && thermal_level >= 1u) || is_lpm || (is_game && !panel_off)) {
            util_us = 25000ULL;
        } else {
            util_us = 0ULL;
        }

        if (bg_us > 0ULL || util_us > 0ULL) {
            window_us = SM8550_CLPC_SFI_WINDOW_US;
            if (bg_us >= window_us) bg_us = window_us - 1ULL;
            if (util_us >= window_us) util_us = window_us - 1ULL;
        }
    }

    if (window_us_out != NULL) *window_us_out = window_us;
    if (bg_offtime_us_out != NULL) *bg_offtime_us_out = bg_us;
    if (util_offtime_us_out != NULL) *util_offtime_us_out = util_us;
}

static inline void sm8550_clpc_compute_sfi(
    uint8_t ui_or_wi_active,
    uint8_t has_gpu_render,
    uint32_t thermal_level,
    uint32_t power_mode,
    uint8_t panel_off,
    uint64_t *window_us_out,
    uint64_t *bg_offtime_us_out,
    uint64_t *util_offtime_us_out)
{
    sm8550_clpc_compute_sfi_ex(
        ui_or_wi_active, has_gpu_render, thermal_level, power_mode, panel_off, 0u,
        window_us_out, bg_offtime_us_out, util_offtime_us_out);
}

/* ============================================================================
 * 10. Composable 3-Domain DVFS Arbitrator
 * ============================================================================ */

typedef struct sm8550_clpc_dvfs_arb_in {
    uint8_t domain;                  /* 0=E(A510), 1=Gold, 2=Prime */
    uint8_t display_on;              /* 1 when panel is on */
    uint32_t min_floor_khz;          /* domain minimum frequency floor */
    uint32_t eff_max_khz;            /* domain effective maximum frequency */
    uint32_t e_floor_khz;            /* d0 display-on protective floor */
    uint32_t util_pi_effort_pm;      /* [0..1000] */
    uint32_t wi_effort_pm;           /* [0..1000] */
    uint32_t lat_effort_pm;          /* [0..1000] */
    uint32_t iopc_serial_effort_pm;  /* [0..1000] */
    uint32_t hid_floor_effort_pm;    /* [0..1000] */
    uint32_t thermal_cap_khz;        /* 0 = uncapped */
    uint32_t lmh_cap_khz;            /* 0 = uncapped */
    uint32_t game_knee_cap_khz;      /* 0 = uncapped */
    uint32_t anti_lmh_cap_khz;       /* 0 = uncapped */
} sm8550_clpc_dvfs_arb_in;

static inline uint32_t sm8550_clpc_arbitrate_domain_khz(const sm8550_clpc_dvfs_arb_in *in)
{
    if (in == NULL || in->eff_max_khz == 0u) {
        return 0u;
    }

    uint32_t max_khz = in->eff_max_khz;
    uint32_t min_khz = (in->min_floor_khz > max_khz) ? max_khz : in->min_floor_khz;

    /* Combine all floor efforts via max(). */
    uint32_t effort_pm = in->util_pi_effort_pm;
    if (in->wi_effort_pm > effort_pm) effort_pm = in->wi_effort_pm;
    if (in->lat_effort_pm > effort_pm) effort_pm = in->lat_effort_pm;
    if (in->iopc_serial_effort_pm > effort_pm) effort_pm = in->iopc_serial_effort_pm;
    if (in->hid_floor_effort_pm > effort_pm) effort_pm = in->hid_floor_effort_pm;
    if (effort_pm > 1000u) effort_pm = 1000u;

    /* Map normalized effort [0..1000] (per-mille of eff_max_khz) into [min_khz, max_khz]. */
    uint32_t want_khz = (uint32_t)(((uint64_t)max_khz * (uint64_t)effort_pm) / 1000ULL);
    if (want_khz < min_khz) {
        want_khz = min_khz;
    }
    if (want_khz > max_khz) {
        want_khz = max_khz;
    }

    /* Enforce hard ceilings (0 = no cap). */
    uint32_t cap_khz = max_khz;
    if (in->thermal_cap_khz > 0u && in->thermal_cap_khz < cap_khz) {
        cap_khz = in->thermal_cap_khz;
    }
    if (in->lmh_cap_khz > 0u && in->lmh_cap_khz < cap_khz) {
        cap_khz = in->lmh_cap_khz;
    }
    if (in->game_knee_cap_khz > 0u && in->game_knee_cap_khz < cap_khz) {
        cap_khz = in->game_knee_cap_khz;
    }
    if (in->anti_lmh_cap_khz > 0u && in->anti_lmh_cap_khz < cap_khz) {
        cap_khz = in->anti_lmh_cap_khz;
    }

    if (want_khz > cap_khz) {
        want_khz = cap_khz;
    }

    /* Strictly respect e_floor_khz on d0 when display is on. */
    if (in->domain == (uint8_t)SM8550_CLPC_DOMAIN_E &&
        in->display_on &&
        in->e_floor_khz > 0u) {
        uint32_t e_floor = (in->e_floor_khz > max_khz) ? max_khz : in->e_floor_khz;
        if (want_khz < e_floor) {
            want_khz = e_floor;
        }
    }

    return want_khz;
}

/* ============================================================================
 * 11. iOS 27 AppleCLPCUserClient Policy State Machine
 *     ABI verified against 24A446 PerformanceControlKit.framework:
 *       Selector 4 (in=6, out=1): policy mode get/set (in[0]=mode_id 1..11,
 *           in[1]=op 0=disable/1=query/2=enable|set, in[2]=options|value)
 *       Selector 5 (in=0, out=4): getReportingObfuscationData
 *       Selector 8 (in=3, out=0): setPowerBudget(milliwatts, zone, flags)
 *       Selector 9 (in=6, out=1): camera mode (in[0]=1, in[1]=0/1/2, in[2]=opts)
 * ============================================================================ */

enum sm8550_clpc_uc_selector {
    SM8550_CLPC_UC_SEL_POLICY      = 4u,
    SM8550_CLPC_UC_SEL_OBFUSCATION = 5u,
    SM8550_CLPC_UC_SEL_BUDGET      = 8u,
    SM8550_CLPC_UC_SEL_CAMERA      = 9u,
    SM8550_CLPC_UC_SEL_COUNT       = 10u,
};

enum sm8550_clpc_uc_policy_id {
    SM8550_CLPC_POL_LPM           = 1u,
    SM8550_CLPC_POL_GAME          = 2u,
    SM8550_CLPC_POL_SUSTAINABLE   = 3u,
    SM8550_CLPC_POL_HOT_IN_POCKET = 4u,
    SM8550_CLPC_POL_DOCK          = 5u,
    SM8550_CLPC_POL_TASKING       = 6u,
    SM8550_CLPC_POL_CONTEXTUAL    = 7u,
    SM8550_CLPC_POL_IBL           = 8u,
    SM8550_CLPC_POL_ASSISTANT     = 9u,
    SM8550_CLPC_POL_ORIENTATION   = 10u,
    SM8550_CLPC_POL_THERMAL_MODE  = 11u,
};

enum sm8550_clpc_uc_op {
    SM8550_CLPC_OP_DISABLE = 0u,
    SM8550_CLPC_OP_QUERY   = 1u,
    SM8550_CLPC_OP_ENABLE  = 2u,
};

typedef struct sm8550_clpc_mode_state {
    uint32_t mode_mask;
    uint32_t calls;
    uint32_t set_calls;
    uint32_t bad_calls;
    uint64_t game_options;
    uint64_t sustainable_options;
    uint64_t camera_options;
    uint64_t orientation_mode;
    uint64_t thermal_mode;
    uint64_t power_budget_mw;
    int64_t  power_budget_zone;
    uint64_t power_budget_flags;
} sm8550_clpc_mode_state;

static inline uint32_t sm8550_clpc_policy_id_to_bit(uint64_t mode_id)
{
    switch (mode_id) {
    case SM8550_CLPC_POL_LPM:           return (uint32_t)SM8550_CLPC_MODE_BIT_LPM;
    case SM8550_CLPC_POL_GAME:          return (uint32_t)SM8550_CLPC_MODE_BIT_GAME;
    case SM8550_CLPC_POL_SUSTAINABLE:   return (uint32_t)SM8550_CLPC_MODE_BIT_SUSTAINABLE;
    case SM8550_CLPC_POL_HOT_IN_POCKET: return (uint32_t)SM8550_CLPC_MODE_BIT_HOT_IN_POCKET;
    case SM8550_CLPC_POL_DOCK:          return (uint32_t)SM8550_CLPC_MODE_BIT_DOCK;
    case SM8550_CLPC_POL_TASKING:       return (uint32_t)SM8550_CLPC_MODE_BIT_TASKING;
    case SM8550_CLPC_POL_CONTEXTUAL:    return (uint32_t)SM8550_CLPC_MODE_BIT_CONTEXTUAL;
    case SM8550_CLPC_POL_IBL:           return (uint32_t)SM8550_CLPC_MODE_BIT_IBL;
    case SM8550_CLPC_POL_ASSISTANT:     return (uint32_t)SM8550_CLPC_MODE_BIT_ASSISTANT;
    default:                            return 0u;
    }
}

/* Derives effective platform power mode from AppleCLPC modes + base IOPM mode.
 * Real iPhone priority: Low Power Mode > Game Mode (High Power) > Base (Auto/ProMode). */
static inline uint32_t sm8550_clpc_effective_power_mode(uint32_t base_mode, uint32_t clpc_mode_mask)
{
    if ((clpc_mode_mask & (uint32_t)SM8550_CLPC_MODE_BIT_LPM) != 0u ||
        base_mode == (uint32_t)SM8550_CLPC_PM_LOW_POWER) {
        return (uint32_t)SM8550_CLPC_PM_LOW_POWER;
    }
    if ((clpc_mode_mask & (uint32_t)SM8550_CLPC_MODE_BIT_GAME) != 0u) {
        return (uint32_t)SM8550_CLPC_PM_HIGH_POWER;
    }
    return (base_mode <= (uint32_t)SM8550_CLPC_PM_HIGH_POWER) ? base_mode : (uint32_t)SM8550_CLPC_PM_AUTO;
}

/* Handles AppleCLPCUserClient selector 4 (in[6] -> out[1]).
 * Returns 1 on valid call, 0 on bad argument. Sets *pm_changed_out=1 if LPM or Game bit changed. */
static inline int sm8550_clpc_mode_handle_policy(
    sm8550_clpc_mode_state *st,
    uint64_t mode_id,
    uint64_t op,
    uint64_t arg2,
    uint64_t *out_val,
    int *pm_changed_out)
{
    if (st == NULL || out_val == NULL) return 0;
    if (pm_changed_out != NULL) *pm_changed_out = 0;
    st->calls++;

    if (mode_id == (uint64_t)SM8550_CLPC_POL_ORIENTATION) {
        if (op == (uint64_t)SM8550_CLPC_OP_QUERY) {
            *out_val = st->orientation_mode;
            return 1;
        }
        if (op == (uint64_t)SM8550_CLPC_OP_ENABLE || op == (uint64_t)SM8550_CLPC_OP_DISABLE) {
            st->orientation_mode = (op == (uint64_t)SM8550_CLPC_OP_ENABLE) ? arg2 : 0ULL;
            st->set_calls++;
            *out_val = st->orientation_mode;
            return 1;
        }
        st->bad_calls++;
        return 0;
    }

    if (mode_id == (uint64_t)SM8550_CLPC_POL_THERMAL_MODE) {
        if (op == (uint64_t)SM8550_CLPC_OP_QUERY) {
            *out_val = st->thermal_mode;
            return 1;
        }
        if (op == (uint64_t)SM8550_CLPC_OP_ENABLE || op == (uint64_t)SM8550_CLPC_OP_DISABLE) {
            st->thermal_mode = (op == (uint64_t)SM8550_CLPC_OP_ENABLE) ? arg2 : 0ULL;
            st->set_calls++;
            *out_val = st->thermal_mode;
            return 1;
        }
        st->bad_calls++;
        return 0;
    }

    const uint32_t bit = sm8550_clpc_policy_id_to_bit(mode_id);
    if (bit == 0u) {
        st->bad_calls++;
        return 0;
    }

    if (op == (uint64_t)SM8550_CLPC_OP_QUERY) {
        *out_val = ((st->mode_mask & bit) != 0u) ? 1ULL : 0ULL;
        return 1;
    }
    if (op != (uint64_t)SM8550_CLPC_OP_DISABLE && op != (uint64_t)SM8550_CLPC_OP_ENABLE) {
        st->bad_calls++;
        return 0;
    }

    const uint32_t prev_mask = st->mode_mask;
    const uint8_t en = (op == (uint64_t)SM8550_CLPC_OP_ENABLE) ? 1u : 0u;
    if (en) {
        st->mode_mask |= bit;
    } else {
        st->mode_mask &= ~bit;
    }
    if (mode_id == (uint64_t)SM8550_CLPC_POL_GAME) {
        st->game_options = en ? arg2 : 0ULL;
    } else if (mode_id == (uint64_t)SM8550_CLPC_POL_SUSTAINABLE) {
        st->sustainable_options = en ? arg2 : 0ULL;
    }
    st->set_calls++;
    *out_val = en ? 1ULL : 0ULL;

    const uint32_t pm_bits = (uint32_t)SM8550_CLPC_MODE_BIT_LPM | (uint32_t)SM8550_CLPC_MODE_BIT_GAME;
    if (pm_changed_out != NULL && ((prev_mask ^ st->mode_mask) & pm_bits) != 0u) {
        *pm_changed_out = 1;
    }
    return 1;
}

/* Handles AppleCLPCUserClient selector 9 (Camera Mode: in[0]=1, in[1]=0/1/2, in[2]=options). */
static inline int sm8550_clpc_mode_handle_camera(
    sm8550_clpc_mode_state *st,
    uint64_t sub_id,
    uint64_t op,
    uint64_t arg2,
    uint64_t *out_val)
{
    if (st == NULL || out_val == NULL) return 0;
    st->calls++;
    if (sub_id != 1ULL) {
        st->bad_calls++;
        return 0;
    }
    const uint32_t bit = (uint32_t)SM8550_CLPC_MODE_BIT_CAMERA;
    if (op == (uint64_t)SM8550_CLPC_OP_QUERY) {
        *out_val = ((st->mode_mask & bit) != 0u) ? 1ULL : 0ULL;
        return 1;
    }
    if (op != (uint64_t)SM8550_CLPC_OP_DISABLE && op != (uint64_t)SM8550_CLPC_OP_ENABLE) {
        st->bad_calls++;
        return 0;
    }
    const uint8_t en = (op == (uint64_t)SM8550_CLPC_OP_ENABLE) ? 1u : 0u;
    if (en) {
        st->mode_mask |= bit;
        st->camera_options = arg2;
    } else {
        st->mode_mask &= ~bit;
        st->camera_options = 0ULL;
    }
    st->set_calls++;
    *out_val = en ? 1ULL : 0ULL;
    return 1;
}

#ifdef __cplusplus
}
#endif

#endif /* SM8550_CLPC_POLICY_H */
