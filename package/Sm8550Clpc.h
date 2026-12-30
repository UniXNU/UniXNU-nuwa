// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native XNU PerfControl (v10) + IOPerfControl (v4) CLPC controller bridge for SM8550 (nuwa).
// Connects XNU Edge Scheduler callbacks (csw, state_update, work_interval_notify/ctl,
// thread_group_*, max_runnable_latency, running_timer_expire, deadline_passed) and IOKit
// IOPerfControl work tracking directly to SM8550's 3 EPSS domains (A510 / Gold / X3),
// Tier-A 3-cluster Edge topology, dynamic core rotation, native SFI, and Adreno GPU DCVS.
#ifndef SM8550_CLPC_H
#define SM8550_CLPC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*sm8550_clpc_fast_step_up_fn)(unsigned domain, uint32_t floor_khz);
typedef void (*sm8550_clpc_wake_gov_fn)(void);

typedef struct Sm8550ClpcFastInput {
    uint64_t now_ns;
    uint64_t dt_ns;
    uint32_t busy_pm[3];
    uint32_t cur_khz[3];
    uint32_t eff_max_khz[3];
    uint32_t min_floor_khz[3];
    uint32_t e_floor_khz;
    uint32_t thermal_cap_khz[3];
    uint32_t lmh_cap_khz[3];
    uint32_t game_knee_cap_khz[3];
    uint32_t anti_lmh_cap_khz[3];
    uint32_t hid_floor_effort_pm[3];
    uint32_t power_mode;
    uint32_t thermal_level;
    uint32_t rec_mask;
    uint8_t  display_on;
    uint8_t  has_gpu_render;
    uint8_t  d2_clipped;
    uint8_t  gold_shed_active;
    uint8_t  bright_quiet;
    uint8_t  hid_boost_active;
} Sm8550ClpcFastInput;

typedef struct Sm8550ClpcFastOutput {
    uint32_t want_khz[3];
    uint32_t util_effort_pm[3];
    uint32_t wi_effort_pm[3];
    uint32_t lat_effort_pm[3];
    uint32_t iopc_effort_pm[3];
    uint32_t ipc_q10[3];
    uint32_t gpu_deadline_effort_pm;
    uint8_t  active_hint;
} Sm8550ClpcFastOutput;

// Exported GPU deadline control effort (0..1000, mirrors AppleCLPC SetCLPCDeadlineControlEffort).
extern volatile uint32_t sheng_clpc_gpu_deadline_effort_pm;

// Initializes and registers Sm8550CLPC with XNU sched_perfcontrol (v10) and IOPerfControl (v4).
// Returns false if disabled via boot-arg `clpc=0`.
bool sm8550_clpc_init(sm8550_clpc_fast_step_up_fn fast_step_up, sm8550_clpc_wake_gov_fn wake_gov);
bool sm8550_clpc_is_active(void);

// Quiesces SFI/rotation/state before system sleep.
void sm8550_clpc_quiesce(void);

// Fast (~2 ms active / 16 ms idle) DVFS arbitration pass.
void sm8550_clpc_fast_tick(const Sm8550ClpcFastInput *in, Sm8550ClpcFastOutput *out);

// Slow (~16 ms) preemptible scheduler control plane:
// pushes dirty-tracked TG preferred psets, Edge Matrix (2x2 or 3x3), Core Rotation, and SFI.
void sm8550_clpc_slow_tick(const Sm8550ClpcFastInput *in);

// Bidirectional GPU telemetry hook called from GpuPowerProbe.
void sm8550_clpc_gpu_telemetry(uint32_t gpu_busy_pm, uint32_t active, uint32_t submits_changed);

// Power mode change notification called from ShengPowerPolicy (iOS IOPMrootDomain / sysctl).
void sm8550_clpc_power_mode_notify(uint32_t mode);

// Current bitmask of active iOS AppleCLPCUserClient modes (SM8550_CLPC_MODE_BIT_*).
uint32_t sm8550_clpc_mode_mask(void);

// Diagnostic formatters (hw.unixnu_clpc_diag & compact status line).
size_t sm8550_clpc_snapshot_text(char *out, size_t capacity);
size_t sm8550_clpc_compact_line(char *out, size_t capacity);

#ifdef __cplusplus
}
#endif

#endif /* SM8550_CLPC_H */
