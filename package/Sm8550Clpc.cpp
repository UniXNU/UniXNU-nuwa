// SPDX-License-Identifier: BSD-2-Clause-Patent
// Native XNU PerfControl (v10) + IOPerfControl (v4) CLPC controller for SM8550 (nuwa).
//
// Connects real iOS 27 XNU scheduler events (csw, state_update, work_interval_notify/ctl,
// thread_group_*, max_runnable_latency, running_timer_expire, deadline_passed) and IOKit
// IOPerfControl work tracking directly to SM8550's 3 EPSS domains (A510 / Gold / X3),
// Tier-A 3-cluster Edge topology (or 2-cluster fallback), dynamic core rotation, native
// iOS SFI throttling, and Adreno GPU DCVS deadline effort.
//
// IRQ/Hot-path safety:
//   - Zero floating-point / NEON instructions anywhere in this translation unit.
//   - Zero heap allocations or mutex locks inside csw / state_update / running_timer_expire
//     / deadline_passed / thread_group_{init,deinit,flags_update} / work_interval / IOPerfControl.
//   - Preemptible XNU control plane pushes (preferred_psets, edge_matrix, rotation, SFI)
//     run strictly from sm8550_clpc_slow_tick() on the governor worker thread.
#include <IOKit/IOKitKeys.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IOService.h>
#include <IOKit/IOUserClient.h>
#include <IOKit/perfcontrol/IOPerfControl.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSNumber.h>
#include <libkern/c++/OSSymbol.h>
#include <arm/machine_routines.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <mach/kmod.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <stdint.h>
#include <string.h>

#include "ShengPowerPolicy.h"
#include "Sm8550Clpc.h"
#include "Sm8550ClpcPolicy.h"

extern kmod_info_t g_kernel_kmod_info;

extern "C" {
volatile uint32_t sheng_clpc_gpu_deadline_effort_pm = 0u;

extern volatile uint32_t armcpu_cpu_init_completed __attribute__((weak_import));
extern int nuwa_sched_num_clusters(void) __attribute__((weak_import));
extern bool sheng_sched_tg_is_gpu_render(uint64_t tg_id) __attribute__((weak_import));
extern void nuwa_pmuv3_read_current(uint64_t *cycles_out, uint64_t *instrs_out) __attribute__((weak_import));
extern volatile uint32_t nuwa_pmuv3_status[4] __attribute__((weak_import));
int proc_selfpid(void);
void sm8550_clpc_static_init(void) __asm__("__GLOBAL__sub_I_Sm8550Clpc.cpp");
}

namespace {

#ifdef __APPLE__
#define CLPC_RO_CONST __attribute__((section("__DATA_CONST,__const")))
#else
#define CLPC_RO_CONST
#endif

static const uint8_t kCpuDomain[SM8550_CLPC_CPUS] CLPC_RO_CONST = {0, 0, 0, 1, 1, 1, 1, 2};
constexpr uint32_t kMaxTgSlots = 256u;
constexpr uint32_t kTgHandleMagic = 0x434C5043u; // "CLPC"
constexpr uint32_t kIopcDevTypes = 8u;
constexpr uint64_t kEndOfAllTime = ~0ULL;

// Per-thread opaque state stored inside XNU thread->machine.perfctrl_state (max 64 bytes).
struct Sm8550ClpcThreadState {
    uint64_t oncore_ts;
    uint64_t oncore_cycles;
    uint64_t oncore_instrs;
    uint64_t total_work_ns;
    uint64_t last_tg_id;
    uint64_t wi_start_ts;
    uint32_t last_cpu;
    uint32_t last_class;
    uint32_t wi_class;
    uint32_t reserved;
};
static_assert(sizeof(Sm8550ClpcThreadState) <= 64, "perfcontrol_state size limit");

// Inline 16-byte handle stored directly inside XNU tg->tg_machine_data (default 16 bytes).
struct Sm8550ClpcTgHandle {
    uint32_t magic;
    uint32_t slot;
    uint64_t tg_id;
};
static_assert(sizeof(Sm8550ClpcTgHandle) == 16, "tg_machine_data inline handle size");

struct alignas(64) ClpcCpuState {
    uint64_t oncore_ts;
    uint64_t last_cycles;
    uint64_t last_instrs;
    uint64_t acc_cycles;
    uint64_t acc_instrs;
    uint64_t acc_busy_ns;
    uint64_t active_tg_id;
    uint64_t max_sched_lat_ns;
    uint32_t active_class;
    uint32_t running_is_idle;
    uint32_t csw_count;
    uint32_t state_upd_count;
    uint32_t timer_count;
    uint32_t fast_stepup_count;
};

struct ClpcTgSlot {
    volatile uint32_t in_use;
    volatile uint32_t dying;
    volatile uint32_t busy_count;
    volatile uint32_t dirty;
    uint64_t tg_id;
    void *tg_machine_data;
    volatile uint32_t flags;
    uint8_t is_system_exempt;
    volatile uint8_t applied_valid;
    uint8_t applied_default_pset;
    uint8_t applied_class_pset[SM8550_CLPC_PERFCTL_CLASSES];
    volatile uint64_t last_active_ns;
    volatile uint64_t last_wi_ns;
    volatile uint8_t last_wi_class;
    volatile uint8_t has_iopc_gpu;
    volatile uint64_t win_busy_ns;
    volatile uint64_t win_cycles;
    volatile uint64_t win_instrs;
    uint64_t quiet_ns;
};

// Runtime configuration flags (parsed from boot-args in sm8550_clpc_init).
bool gClpcActive = false;
bool gClpcDebug = false;
bool gDisableTgPref = false;
bool gDisableEdge = false;
bool gDisableRotation = false;
bool gDisableSfi = false;
bool gDisableIopc = false;
bool gDisableFastEpss = false;

sm8550_clpc_fast_step_up_fn gFastStepUp = nullptr;
sm8550_clpc_wake_gov_fn gWakeGov = nullptr;
uint64_t gFastTimerTicks = 0ULL; // 2 ms in mach_absolute_time ticks

ClpcCpuState gCpu[SM8550_CLPC_CPUS];
ClpcTgSlot gTgPool[kMaxTgSlots];

// Domain fast-path cached ceilings/floors (published by fast_tick, read lock-free in csw/WI).
volatile uint32_t gDomEffMaxKHz[SM8550_CLPC_DOMAINS] = {0u, 0u, 0u};
volatile uint32_t gDomMinFloorKHz[SM8550_CLPC_DOMAINS] = {0u, 0u, 0u};
volatile uint64_t gDomLastFastUpNs[SM8550_CLPC_DOMAINS] = {0ULL, 0ULL, 0ULL};
volatile uint32_t gDomPanelOff = 0u;
volatile uint32_t gDomPowerMode = 0u;
volatile uint32_t gDomThermalLevel = 0u;

// Work Interval trackers (per WI class 0..7), protected by tiny IRQ-safe atomic spinlock.
volatile uint32_t gWiLock = 0u;
sm8550_clpc_wi_tracker gWiTrackers[SM8550_WI_MAX];
uint64_t gWiPendingStartNs[SM8550_WI_MAX];
uint64_t gWiPendingDeadlineNs[SM8550_WI_MAX];
volatile uint32_t gWiTotalNotifies = 0u;
volatile uint32_t gWiTotalOverruns = 0u;
volatile uint32_t gWiCtlCalls = 0u;
volatile uint32_t gWiStartCalls = 0u;
volatile uint32_t gWiFinishCalls = 0u;

// Scheduler latency snapshots fed by max_runnable_latency & csw.
volatile uint64_t gMaxUiLatUs = 0ULL;
volatile uint64_t gMaxNonUiLatUs = 0ULL;
volatile uint32_t gLatCallbackCount = 0u;
volatile uint32_t gDeadlinePassedCount = 0u;

// IOPerfControl v4 work tracking (lock-free atomics).
volatile uint32_t gIopcRegistered = 0u;
volatile uint32_t gIopcDevices = 0u;
volatile int32_t  gIopcInFlight[kIopcDevTypes];
volatile uint32_t gIopcSubmits = 0u;
volatile uint32_t gIopcEnds = 0u;
volatile uint64_t gIopcLastWorkNs = 0ULL;
volatile uint32_t gGpuBusyPm = 0u;
volatile uint32_t gGpuActive = 0u;
volatile uint64_t gGpuLastSubmitNs = 0ULL;

// Fast-loop PI states & last PMUv3 snapshot per domain (owned by governor worker thread).
sm8550_clpc_util_pi gUtilPi[SM8550_CLPC_DOMAINS];
sm8550_clpc_lat_pi gLatPi;
uint64_t gPrevCpuCycles[SM8550_CLPC_CPUS];
uint64_t gPrevCpuInstrs[SM8550_CLPC_CPUS];

// Slow-loop control plane state (owned by governor worker thread).
uint32_t gAppliedNumPsets = 0u;
uint32_t gAppliedRegime = 0xFFFFFFFFu;
uint8_t  gAppliedGoldShed = 0xFFu;
uint64_t gAppliedRotPref = 0ULL;
uint64_t gAppliedRotMig = 0ULL;
bool     gAppliedRotValid = false;
uint32_t gRotationTick = 0u;
uint64_t gRotationAccumNs = 0ULL;
uint64_t gAppliedSfiWindowUs = 0ULL;
uint64_t gAppliedSfiBgUs = 0ULL;
uint64_t gAppliedSfiUtilUs = 0ULL;
uint64_t gSfiZeroAccumNs = 0ULL;
bool     gAppliedSfiValid = false;

// Telemetry counters for hw.unixnu_clpc_diag.
volatile uint32_t gTgInitCount = 0u;
volatile uint32_t gTgDeinitCount = 0u;
volatile uint32_t gTgPrefUpdates = 0u;
volatile uint32_t gEdgePushes = 0u;
volatile uint32_t gRotPushes = 0u;
volatile uint32_t gSfiPushes = 0u;
volatile uint32_t gLastDomIpcQ10[SM8550_CLPC_DOMAINS];
volatile uint32_t gLastDomUtilEff[SM8550_CLPC_DOMAINS];
volatile uint32_t gLastDomWiEff[SM8550_CLPC_DOMAINS];
volatile uint32_t gLastDomLatEff[SM8550_CLPC_DOMAINS];
volatile uint32_t gLastDomIopcEff[SM8550_CLPC_DOMAINS];
volatile uint32_t gLastDomWantKHz[SM8550_CLPC_DOMAINS];

static inline uint64_t absToNs(uint64_t ticks) {
    uint64_t ns = 0ULL;
    absolutetime_to_nanoseconds(ticks, &ns);
    return ns;
}

static inline uint64_t nowNs() {
    return absToNs(mach_absolute_time());
}

static inline void cpuYieldHint() {
#if defined(__aarch64__)
    __asm__ volatile("yield" ::: "memory");
#endif
}

static inline bool tryLockSpin(volatile uint32_t *lock) {
    uint32_t expected = 0u;
    return __atomic_compare_exchange_n(lock, &expected, 1u, false, __ATOMIC_ACQUIRE, __ATOMIC_RELAXED);
}

static inline void unlockSpin(volatile uint32_t *lock) {
    __atomic_store_n(lock, 0u, __ATOMIC_RELEASE);
}

static inline bool isSystemExemptTg(uint64_t tgId) {
    // THREAD_GROUP_SYSTEM(0), VM(3), IO_STORAGE(4), PERF_CONTROLLER(5), CELLULAR(6).
    return tgId == 0ULL || (tgId >= 3ULL && tgId <= 6ULL);
}

static inline uint32_t resolveTgSlot(void *tgData, uint64_t tgId) {
    if (!tgData) return kMaxTgSlots;
    const auto *h = reinterpret_cast<const Sm8550ClpcTgHandle *>(tgData);
    if (h->magic == kTgHandleMagic && h->slot < kMaxTgSlots && h->tg_id == tgId) {
        ClpcTgSlot &s = gTgPool[h->slot];
        if (__atomic_load_n(&s.in_use, __ATOMIC_ACQUIRE) != 0u &&
            __atomic_load_n(&s.dying, __ATOMIC_ACQUIRE) == 0u &&
            s.tg_id == tgId) {
            return h->slot;
        }
    }
    return kMaxTgSlots;
}

static inline void atomicMaxU64(volatile uint64_t *dst, uint64_t val) {
    uint64_t cur = __atomic_load_n(dst, __ATOMIC_RELAXED);
    while (val > cur) {
        if (__atomic_compare_exchange_n(dst, &cur, val, true, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
            break;
        }
    }
}

static inline bool triggerFastStepUp(unsigned domain, uint32_t effortPm, uint64_t now_ns) {
    if (gDisableFastEpss || !gFastStepUp || domain >= SM8550_CLPC_DOMAINS) return false;
    if (__atomic_load_n(&gDomPanelOff, __ATOMIC_RELAXED) != 0u) return false;
    if (__atomic_load_n(&gDomThermalLevel, __ATOMIC_RELAXED) >= 3u) return false;
    // Rate-limit per-domain IRQ fast step-ups (4 ms) so microsecond transient threads
    // cannot hammer EPSS registers or pin Prime X3 at peak frequency during idle.
    const uint64_t prevNs = __atomic_load_n(&gDomLastFastUpNs[domain], __ATOMIC_RELAXED);
    if (now_ns > prevNs && (now_ns - prevNs) < 4000000ULL) return false;
    const uint32_t effMax = __atomic_load_n(&gDomEffMaxKHz[domain], __ATOMIC_RELAXED);
    if (effMax == 0u) return false;
    if (effortPm > 1000u) effortPm = 1000u;
    const uint32_t targetKHz = static_cast<uint32_t>((static_cast<uint64_t>(effMax) * effortPm) / 1000ULL);
    if (targetKHz == 0u) return false;
    __atomic_store_n(&gDomLastFastUpNs[domain], now_ns, __ATOMIC_RELAXED);
    gFastStepUp(domain, targetKHz);
    if (gWakeGov) gWakeGov();
    return true;
}

static inline uint32_t fastRtEffortPm(unsigned domain) {
    // Conservative immediate step-up floor reserved for genuine RT dispatch.
    const bool lpm = __atomic_load_n(&gDomPowerMode, __ATOMIC_RELAXED) == SM8550_CLPC_PM_LOW_POWER;
    if (lpm) return 550u;
    if (domain == SM8550_CLPC_DOMAIN_E) return 600u;
    if (domain == SM8550_CLPC_DOMAIN_GOLD) return 650u;
    return 700u;
}

// ============================================================================
// XNU sched_perfcontrol_callbacks (Version 10)
// ============================================================================

void clpcTgInit(thread_group_data_t data) {
    if (!data) return;
    __atomic_fetch_add(&gTgInitCount, 1u, __ATOMIC_RELAXED);

    // Avoid duplicate slot allocation if thread_group_resync sees an already-tracked TG.
    if (data->thread_group_data && data->thread_group_size >= sizeof(Sm8550ClpcTgHandle)) {
        const uint32_t existing = resolveTgSlot(data->thread_group_data, data->thread_group_id);
        if (existing < kMaxTgSlots) {
            __atomic_store_n(&gTgPool[existing].flags, data->thread_group_flags, __ATOMIC_RELEASE);
            __atomic_store_n(&gTgPool[existing].dirty, 1u, __ATOMIC_RELEASE);
            return;
        }
    }

    const uint32_t start = static_cast<uint32_t>(data->thread_group_id) & (kMaxTgSlots - 1u);
    for (uint32_t probe = 0u; probe < kMaxTgSlots; ++probe) {
        const uint32_t idx = (start + probe) & (kMaxTgSlots - 1u);
        uint32_t expected = 0u;
        if (__atomic_compare_exchange_n(&gTgPool[idx].in_use, &expected, 1u, false,
                                        __ATOMIC_ACQ_REL, __ATOMIC_RELAXED)) {
            ClpcTgSlot &s = gTgPool[idx];
            __atomic_store_n(&s.dying, 0u, __ATOMIC_RELAXED);
            __atomic_store_n(&s.busy_count, 0u, __ATOMIC_RELAXED);
            s.tg_id = data->thread_group_id;
            s.tg_machine_data = data->thread_group_data;
            __atomic_store_n(&s.flags, data->thread_group_flags, __ATOMIC_RELAXED);
            s.is_system_exempt = isSystemExemptTg(data->thread_group_id) ? 1u : 0u;
            s.applied_valid = 0u;
            s.applied_default_pset = SM8550_CLPC_PSET_INHERIT;
            memset(s.applied_class_pset, SM8550_CLPC_PSET_INHERIT, sizeof(s.applied_class_pset));
            s.last_active_ns = 0ULL;
            s.last_wi_ns = 0ULL;
            s.last_wi_class = static_cast<uint8_t>(SM8550_WI_DEFAULT);
            s.has_iopc_gpu = 0u;
            s.win_busy_ns = 0ULL;
            s.win_cycles = 0ULL;
            s.win_instrs = 0ULL;
            s.quiet_ns = 0ULL;
            __atomic_store_n(&s.dirty, 1u, __ATOMIC_RELEASE);

            if (data->thread_group_data && data->thread_group_size >= sizeof(Sm8550ClpcTgHandle)) {
                auto *h = reinterpret_cast<Sm8550ClpcTgHandle *>(data->thread_group_data);
                h->tg_id = data->thread_group_id;
                h->slot = idx;
                __atomic_store_n(&h->magic, kTgHandleMagic, __ATOMIC_RELEASE);
            }
            return;
        }
    }
}

void clpcTgDeinit(thread_group_data_t data) {
    if (!data) return;
    __atomic_fetch_add(&gTgDeinitCount, 1u, __ATOMIC_RELAXED);
    uint32_t idx = kMaxTgSlots;
    if (data->thread_group_data && data->thread_group_size >= sizeof(Sm8550ClpcTgHandle)) {
        auto *h = reinterpret_cast<Sm8550ClpcTgHandle *>(data->thread_group_data);
        if (h->magic == kTgHandleMagic && h->slot < kMaxTgSlots && h->tg_id == data->thread_group_id) {
            idx = h->slot;
            __atomic_store_n(&h->magic, 0u, __ATOMIC_RELEASE);
        }
    }
    if (idx >= kMaxTgSlots) {
        for (uint32_t i = 0u; i < kMaxTgSlots; ++i) {
            if (__atomic_load_n(&gTgPool[i].in_use, __ATOMIC_ACQUIRE) != 0u &&
                gTgPool[i].tg_id == data->thread_group_id) {
                idx = i;
                break;
            }
        }
    }
    if (idx >= kMaxTgSlots) return;

    ClpcTgSlot &s = gTgPool[idx];
    // Mark dying and wait lock-free (no mutexes!) for any in-flight slow-tick preferred_pset push.
    __atomic_store_n(&s.dying, 1u, __ATOMIC_SEQ_CST);
    for (uint32_t spins = 0u; spins < 100000u; ++spins) {
        if (__atomic_load_n(&s.busy_count, __ATOMIC_ACQUIRE) == 0u) break;
        cpuYieldHint();
    }
    s.tg_machine_data = nullptr;
    s.tg_id = 0ULL;
    __atomic_store_n(&s.dirty, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&s.in_use, 0u, __ATOMIC_RELEASE);
}

void clpcTgFlagsUpdate(thread_group_data_t data) {
    if (!data || !data->thread_group_data) return;
    const uint32_t idx = resolveTgSlot(data->thread_group_data, data->thread_group_id);
    if (idx >= kMaxTgSlots) return;
    const uint32_t prev = __atomic_exchange_n(&gTgPool[idx].flags, data->thread_group_flags, __ATOMIC_ACQ_REL);
    if (prev != data->thread_group_flags) {
        __atomic_store_n(&gTgPool[idx].dirty, 1u, __ATOMIC_RELEASE);
    }
}

void clpcTgBlocked(thread_group_data_t, thread_group_data_t, uint32_t, perfcontrol_state_t) {
    // Stock iOS 27 AppleT8150CLPC leaves tg_blocked as a no-op (and XNU 12377 leaves
    // thread_group_flags uninitialized in this callout).
}

void clpcTgUnblocked(thread_group_data_t, thread_group_data_t, uint32_t, perfcontrol_state_t) {
    // Stock iOS 27 AppleT8150CLPC leaves tg_unblocked as a no-op.
}

void clpcCsw(perfcontrol_event event, uint32_t cpu_id, uint64_t timestamp, uint32_t flags,
             struct perfcontrol_thread_data *offcore, struct perfcontrol_thread_data *oncore,
             struct perfcontrol_cpu_counters *cpu_counters, uint64_t *timeout_ticks) {
    (void)flags;
    if (cpu_id >= SM8550_CLPC_CPUS) return;

    ClpcCpuState &cs = gCpu[cpu_id];
    const uint64_t now_ns = absToNs(timestamp);
    const uint64_t cyc = cpu_counters ? cpu_counters->cycles : 0ULL;
    const uint64_t ins = cpu_counters ? cpu_counters->instructions : 0ULL;

    // 1. Account offcore thread work & PMUv3 deltas.
    if (offcore && offcore->perfctl_class != PERFCONTROL_CLASS_IDLE && cs.oncore_ts != 0ULL && timestamp >= cs.oncore_ts) {
        const uint64_t dt_ns = absToNs(timestamp - cs.oncore_ts);
        const uint64_t d_cyc = (cyc >= cs.last_cycles) ? (cyc - cs.last_cycles) : 0ULL;
        const uint64_t d_ins = (ins >= cs.last_instrs) ? (ins - cs.last_instrs) : 0ULL;

        __atomic_fetch_add(&cs.acc_busy_ns, dt_ns, __ATOMIC_RELAXED);
        __atomic_fetch_add(&cs.acc_cycles, d_cyc, __ATOMIC_RELAXED);
        __atomic_fetch_add(&cs.acc_instrs, d_ins, __ATOMIC_RELAXED);

        if (offcore->perfctl_state) {
            auto *ts = reinterpret_cast<Sm8550ClpcThreadState *>(offcore->perfctl_state);
            ts->total_work_ns += dt_ns;
        }
        const uint32_t offSlot = resolveTgSlot(offcore->thread_group_data, offcore->thread_group_id);
        if (offSlot < kMaxTgSlots) {
            ClpcTgSlot &tg = gTgPool[offSlot];
            __atomic_fetch_add(&tg.win_busy_ns, dt_ns, __ATOMIC_RELAXED);
            __atomic_fetch_add(&tg.win_cycles, d_cyc, __ATOMIC_RELAXED);
            __atomic_fetch_add(&tg.win_instrs, d_ins, __ATOMIC_RELAXED);
            __atomic_store_n(&tg.last_active_ns, now_ns, __ATOMIC_RELAXED);
        }
    }

    cs.oncore_ts = timestamp;
    cs.last_cycles = cyc;
    cs.last_instrs = ins;
    __atomic_fetch_add(&cs.csw_count, 1u, __ATOMIC_RELAXED);

    // 2. Inspect incoming oncore thread.
    const bool goingIdle = (event == IDLE) || !oncore || (oncore->perfctl_class == PERFCONTROL_CLASS_IDLE);
    if (goingIdle) {
        __atomic_store_n(&cs.running_is_idle, 1u, __ATOMIC_RELAXED);
        __atomic_store_n(&cs.active_class, static_cast<uint32_t>(PERFCONTROL_CLASS_IDLE), __ATOMIC_RELAXED);
        __atomic_store_n(&cs.active_tg_id, 0ULL, __ATOMIC_RELAXED);
        // Explicitly cancel per-CPU perfcontrol timer so idle cores enter deep PSCI power-collapse.
        if (timeout_ticks) *timeout_ticks = kEndOfAllTime;
        return;
    }

    const uint32_t onClass = static_cast<uint32_t>(oncore->perfctl_class);
    __atomic_store_n(&cs.running_is_idle, 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&cs.active_class, onClass, __ATOMIC_RELAXED);
    __atomic_store_n(&cs.active_tg_id, oncore->thread_group_id, __ATOMIC_RELAXED);

    if (oncore->perfctl_state) {
        auto *ts = reinterpret_cast<Sm8550ClpcThreadState *>(oncore->perfctl_state);
        ts->oncore_ts = timestamp;
        ts->oncore_cycles = cyc;
        ts->oncore_instrs = ins;
        ts->last_cpu = cpu_id;
        ts->last_class = onClass;
        ts->last_tg_id = oncore->thread_group_id;
    }

    // Track per-CPU scheduling latency spikes into UI / Non-UI latency buckets.
    uint64_t latUs = 0ULL;
    if (oncore->scheduling_latency_at_same_basepri > 0ULL) {
        latUs = absToNs(oncore->scheduling_latency_at_same_basepri) / 1000ULL;
        atomicMaxU64(&cs.max_sched_lat_ns, latUs * 1000ULL);
        if (onClass == PERFCONTROL_CLASS_UI || onClass == PERFCONTROL_CLASS_ABOVEUI ||
            onClass == PERFCONTROL_CLASS_REALTIME) {
            atomicMaxU64(&gMaxUiLatUs, latUs);
        } else if (onClass == PERFCONTROL_CLASS_USER_INITIATED || onClass == PERFCONTROL_CLASS_NONUI) {
            atomicMaxU64(&gMaxNonUiLatUs, latUs);
        }
    }

    // Arm 2 ms per-CPU running timer for active non-idle threads so long bursts stay tracked.
    if (timeout_ticks && gFastTimerTicks > 0ULL) {
        *timeout_ticks = gFastTimerTicks;
    }

    // Event-driven immediate EPSS step-up ONLY on genuine high-priority urgency:
    //   1) Real-Time threads (CoreAudio / RenderServer RT);
    //   2) UI/AboveUI threads inside an active Work Interval (< 25 ms) or GAME_MODE TG;
    //   3) UI/AboveUI threads experiencing a real scheduling latency spike (>= 2 ms).
    // Ordinary transient UI/UserInitiated threads rely on 2 ms fast_tick + 1.5 ms running timer,
    // preventing microsecond background/UI wakes from pinning Prime X3 at 2.6-2.95 GHz.
    const unsigned dom = kCpuDomain[cpu_id];
    uint32_t urgentEffort = 0u;
    if (onClass == PERFCONTROL_CLASS_REALTIME) {
        urgentEffort = fastRtEffortPm(dom);
    } else if (onClass == PERFCONTROL_CLASS_UI || onClass == PERFCONTROL_CLASS_ABOVEUI) {
        const uint32_t onSlot = resolveTgSlot(oncore->thread_group_data, oncore->thread_group_id);
        if (onSlot < kMaxTgSlots) {
            const uint64_t wiAge = now_ns >= gTgPool[onSlot].last_wi_ns ? (now_ns - gTgPool[onSlot].last_wi_ns) : UINT64_MAX;
            if (wiAge < 25000000ULL) {
                urgentEffort = 700u;
            } else {
                const uint32_t tgFlags = __atomic_load_n(&gTgPool[onSlot].flags, __ATOMIC_RELAXED);
                if ((tgFlags & SM8550_TG_FLAG_GAME_MODE) != 0u) {
                    urgentEffort = 700u;
                }
            }
        }
        if (latUs >= 2000ULL && urgentEffort < 700u) {
            urgentEffort = 700u;
        }
    }
    if (urgentEffort > 0u && triggerFastStepUp(dom, urgentEffort, now_ns)) {
        __atomic_fetch_add(&cs.fast_stepup_count, 1u, __ATOMIC_RELAXED);
    }
}

void clpcStateUpdate(perfcontrol_event event, uint32_t cpu_id, uint64_t timestamp, uint32_t flags,
                     struct perfcontrol_thread_data *thr_data, uint64_t *timeout_ticks) {
    if (cpu_id >= SM8550_CLPC_CPUS || !thr_data) return;
    // XNU asserts thread_flags_mask == 0 unless event == QUANTUM_EXPIRY (machine_routines_common.c:526).
    thr_data->thread_flags_mask = static_cast<perfcontrol_thread_flags_mask_t>(0);
    thr_data->thread_flags = static_cast<perfcontrol_thread_flags_mask_t>(0);

    ClpcCpuState &cs = gCpu[cpu_id];
    __atomic_fetch_add(&cs.state_upd_count, 1u, __ATOMIC_RELAXED);

    const uint32_t cls = static_cast<uint32_t>(thr_data->perfctl_class);
    __atomic_store_n(&cs.active_class, cls, __ATOMIC_RELAXED);
    __atomic_store_n(&cs.active_tg_id, thr_data->thread_group_id, __ATOMIC_RELAXED);

    if (event == QUANTUM_EXPIRY && cls != PERFCONTROL_CLASS_IDLE) {
        // Refresh ongoing PMUv3 + busy delta at quantum boundary.
        uint64_t cyc = 0ULL, ins = 0ULL;
        if (&nuwa_pmuv3_read_current) nuwa_pmuv3_read_current(&cyc, &ins);
        const uint64_t dt_ns = (timestamp >= cs.oncore_ts && cs.oncore_ts != 0ULL) ? absToNs(timestamp - cs.oncore_ts) : 0ULL;
        const uint64_t d_cyc = (cyc >= cs.last_cycles) ? (cyc - cs.last_cycles) : 0ULL;
        const uint64_t d_ins = (ins >= cs.last_instrs) ? (ins - cs.last_instrs) : 0ULL;
        cs.oncore_ts = timestamp;
        cs.last_cycles = cyc;
        cs.last_instrs = ins;
        __atomic_fetch_add(&cs.acc_busy_ns, dt_ns, __ATOMIC_RELAXED);
        __atomic_fetch_add(&cs.acc_cycles, d_cyc, __ATOMIC_RELAXED);
        __atomic_fetch_add(&cs.acc_instrs, d_ins, __ATOMIC_RELAXED);

        const uint32_t slot = resolveTgSlot(thr_data->thread_group_data, thr_data->thread_group_id);
        if (slot < kMaxTgSlots) {
            __atomic_fetch_add(&gTgPool[slot].win_busy_ns, dt_ns, __ATOMIC_RELAXED);
            __atomic_fetch_add(&gTgPool[slot].win_cycles, d_cyc, __ATOMIC_RELAXED);
            __atomic_fetch_add(&gTgPool[slot].win_instrs, d_ins, __ATOMIC_RELAXED);
            __atomic_store_n(&gTgPool[slot].last_active_ns, absToNs(timestamp), __ATOMIC_RELAXED);
        }
        if (timeout_ticks && gFastTimerTicks > 0ULL) {
            *timeout_ticks = gFastTimerTicks;
        }
    }

    (void)flags;
}

void clpcRunningTimerExpire(uint64_t now, uint32_t flags, uint32_t cpu_id, uint64_t *timeout_ticks) {
    (void)flags;
    if (cpu_id >= SM8550_CLPC_CPUS) return;
    ClpcCpuState &cs = gCpu[cpu_id];
    __atomic_fetch_add(&cs.timer_count, 1u, __ATOMIC_RELAXED);

    if (__atomic_load_n(&cs.running_is_idle, __ATOMIC_RELAXED) != 0u) {
        // Leave *timeout_ticks = EndOfAllTime so XNU clears RUNNING_TIMER_PERFCONTROL.
        if (timeout_ticks) *timeout_ticks = kEndOfAllTime;
        return;
    }

    uint64_t cyc = 0ULL, ins = 0ULL;
    if (&nuwa_pmuv3_read_current) nuwa_pmuv3_read_current(&cyc, &ins);
    const uint64_t dt_ns = (now >= cs.oncore_ts && cs.oncore_ts != 0ULL) ? absToNs(now - cs.oncore_ts) : 0ULL;
    const uint64_t d_cyc = (cyc >= cs.last_cycles) ? (cyc - cs.last_cycles) : 0ULL;
    const uint64_t d_ins = (ins >= cs.last_instrs) ? (ins - cs.last_instrs) : 0ULL;
    cs.oncore_ts = now;
    cs.last_cycles = cyc;
    cs.last_instrs = ins;
    __atomic_fetch_add(&cs.acc_busy_ns, dt_ns, __ATOMIC_RELAXED);
    __atomic_fetch_add(&cs.acc_cycles, d_cyc, __ATOMIC_RELAXED);
    __atomic_fetch_add(&cs.acc_instrs, d_ins, __ATOMIC_RELAXED);

    // Sustained uninterrupted run (>= 1.5 ms) with genuine compute IPC -> nudge EPSS upward.
    if (dt_ns >= 1500000ULL) {
        const uint32_t ipcQ10 = sm8550_clpc_ipc_q10(d_ins, d_cyc);
        const uint32_t cls = __atomic_load_n(&cs.active_class, __ATOMIC_RELAXED);
        if (cls >= PERFCONTROL_CLASS_USER_INITIATED && (ipcQ10 == 0u || ipcQ10 >= 500u)) {
            const unsigned dom = kCpuDomain[cpu_id];
            const uint32_t eff = (cls >= PERFCONTROL_CLASS_UI) ? 780u : 650u;
            if (triggerFastStepUp(dom, eff, absToNs(now))) {
                __atomic_fetch_add(&cs.fast_stepup_count, 1u, __ATOMIC_RELAXED);
            }
        }
    }

    if (timeout_ticks && gFastTimerTicks > 0ULL) {
        *timeout_ticks = gFastTimerTicks;
    }
}

void clpcDeadlinePassed(uint64_t deadline) {
    (void)deadline;
    __atomic_fetch_add(&gDeadlinePassedCount, 1u, __ATOMIC_RELAXED);
    if (gWakeGov) gWakeGov();
}

void clpcBoostForWorkInterval(uint8_t wiClass, uint32_t effort, uint64_t now_ns) {
    if (effort < 400u) return;
    if (wiClass == SM8550_WI_CA_RENDER || wiClass == SM8550_WI_FRAME_COMP ||
        wiClass == SM8550_WI_CA_CLIENT || wiClass == SM8550_WI_HID_DELIVERY) {
        (void)triggerFastStepUp(SM8550_CLPC_DOMAIN_GOLD, effort, now_ns);
        if (effort >= 600u) {
            (void)triggerFastStepUp(SM8550_CLPC_DOMAIN_PRIME, effort, now_ns);
        }
        if (wiClass == SM8550_WI_CA_RENDER || wiClass == SM8550_WI_HID_DELIVERY) {
            (void)triggerFastStepUp(SM8550_CLPC_DOMAIN_E, effort > 700u ? 700u : effort, now_ns);
        }
    } else if (wiClass == SM8550_WI_COREAUDIO) {
        (void)triggerFastStepUp(SM8550_CLPC_DOMAIN_GOLD, effort, now_ns);
        (void)triggerFastStepUp(SM8550_CLPC_DOMAIN_E, effort > 650u ? 650u : effort, now_ns);
    } else {
        (void)triggerFastStepUp(SM8550_CLPC_DOMAIN_GOLD, effort, now_ns);
    }
}

void clpcRecordWorkInterval(uint32_t create_flags, uint64_t start_ticks, uint64_t finish_ticks,
                            uint64_t deadline_ticks, uint64_t complexity,
                            uint64_t tg_id, void *tg_data) {
    const uint8_t wiClass = sm8550_clpc_wi_class_from_flags(create_flags);
    const uint64_t now_ns = nowNs();
    const uint64_t start_ns = start_ticks ? absToNs(start_ticks) : now_ns;
    const uint64_t finish_ns = finish_ticks ? absToNs(finish_ticks) : now_ns;
    const uint64_t deadline_ns = deadline_ticks ? absToNs(deadline_ticks) : 0ULL;

    uint32_t effort = 0u;
    uint32_t gpuEff = 0u;
    const boolean_t prevIrq = ml_set_interrupts_enabled(FALSE);
    while (!tryLockSpin(&gWiLock)) cpuYieldHint();
    const uint32_t prevOverruns = gWiTrackers[wiClass].overrun_count;
    effort = sm8550_clpc_wi_notify(&gWiTrackers[wiClass], wiClass, now_ns, start_ns, finish_ns, deadline_ns, complexity);
    if (gWiTrackers[wiClass].overrun_count > prevOverruns) {
        __atomic_fetch_add(&gWiTotalOverruns, 1u, __ATOMIC_RELAXED);
    }
    gpuEff = gWiTrackers[wiClass].gpu_effort_pm;
    unlockSpin(&gWiLock);
    ml_set_interrupts_enabled(prevIrq);

    __atomic_fetch_add(&gWiTotalNotifies, 1u, __ATOMIC_RELAXED);
    if (gpuEff > 0u) {
        uint32_t curGpu = __atomic_load_n(&sheng_clpc_gpu_deadline_effort_pm, __ATOMIC_RELAXED);
        if (gpuEff > curGpu) {
            __atomic_store_n(&sheng_clpc_gpu_deadline_effort_pm, gpuEff, __ATOMIC_RELEASE);
        }
    }

    const uint32_t slot = resolveTgSlot(tg_data, tg_id);
    if (slot < kMaxTgSlots) {
        __atomic_store_n(&gTgPool[slot].last_wi_ns, now_ns, __ATOMIC_RELEASE);
        __atomic_store_n(&gTgPool[slot].last_wi_class, wiClass, __ATOMIC_RELEASE);
        __atomic_store_n(&gTgPool[slot].dirty, 1u, __ATOMIC_RELEASE);
    }

    clpcBoostForWorkInterval(wiClass, effort, now_ns);
}

void clpcWorkIntervalNotify(perfcontrol_state_t thread_state, perfcontrol_work_interval_t wi) {
    (void)thread_state;
    if (!wi) return;
    clpcRecordWorkInterval(wi->create_flags, wi->start, wi->finish, wi->deadline,
                           0ULL, wi->thread_group_id, wi->thread_group_data);
}

void clpcWorkIntervalCtl(perfcontrol_state_t thread_state, perfcontrol_work_interval_instance_t inst) {
    (void)thread_state;
    if (!inst) return;
    __atomic_fetch_add(&gWiCtlCalls, 1u, __ATOMIC_RELAXED);
    const uint8_t wiClass = sm8550_clpc_wi_class_from_flags(inst->create_flags);
    const uint64_t now_ns = nowNs();

    if (inst->ctl == WORK_INTERVAL_START) {
        __atomic_fetch_add(&gWiStartCalls, 1u, __ATOMIC_RELAXED);
        const uint64_t start_ns = inst->start ? absToNs(inst->start) : now_ns;
        const uint64_t deadline_ns = inst->deadline ? absToNs(inst->deadline) : 0ULL;
        uint32_t prevEff = 0u;

        const boolean_t prevIrq = ml_set_interrupts_enabled(FALSE);
        while (!tryLockSpin(&gWiLock)) cpuYieldHint();
        gWiPendingStartNs[wiClass] = start_ns;
        if (deadline_ns > 0ULL) {
            gWiPendingDeadlineNs[wiClass] = deadline_ns;
            gWiTrackers[wiClass].active_deadline_ns = deadline_ns;
        }
        gWiTrackers[wiClass].last_update_ns = now_ns;
        prevEff = gWiTrackers[wiClass].effort_pm;
        unlockSpin(&gWiLock);
        ml_set_interrupts_enabled(prevIrq);

        const uint32_t slot = resolveTgSlot(inst->thread_group_data, inst->thread_group_id);
        if (slot < kMaxTgSlots) {
            __atomic_store_n(&gTgPool[slot].last_wi_ns, now_ns, __ATOMIC_RELEASE);
            __atomic_store_n(&gTgPool[slot].last_wi_class, wiClass, __ATOMIC_RELEASE);
            __atomic_store_n(&gTgPool[slot].dirty, 1u, __ATOMIC_RELEASE);
        }
        // Pre-warm using learned WI effort (never dilute EWMA with finish==0 on START).
        if (prevEff >= 400u) {
            clpcBoostForWorkInterval(wiClass, prevEff, now_ns);
        } else if (deadline_ns > start_ns && (deadline_ns - start_ns) <= 10000000ULL &&
                   (wiClass == SM8550_WI_CA_RENDER || wiClass == SM8550_WI_FRAME_COMP ||
                    wiClass == SM8550_WI_CA_CLIENT || wiClass == SM8550_WI_HID_DELIVERY)) {
            clpcBoostForWorkInterval(wiClass, 500u, now_ns);
        }
    } else if (inst->ctl == WORK_INTERVAL_UPDATE) {
        const uint64_t deadline_ns = inst->deadline ? absToNs(inst->deadline) : 0ULL;
        const boolean_t prevIrq = ml_set_interrupts_enabled(FALSE);
        while (!tryLockSpin(&gWiLock)) cpuYieldHint();
        if (deadline_ns > 0ULL) {
            gWiPendingDeadlineNs[wiClass] = deadline_ns;
            gWiTrackers[wiClass].active_deadline_ns = deadline_ns;
        }
        gWiTrackers[wiClass].last_update_ns = now_ns;
        unlockSpin(&gWiLock);
        ml_set_interrupts_enabled(prevIrq);
    } else if (inst->ctl == WORK_INTERVAL_FINISH) {
        __atomic_fetch_add(&gWiFinishCalls, 1u, __ATOMIC_RELAXED);
        uint64_t start_ns = inst->start ? absToNs(inst->start) : 0ULL;
        const uint64_t finish_ns = inst->finish ? absToNs(inst->finish) : now_ns;
        uint64_t deadline_ns = inst->deadline ? absToNs(inst->deadline) : 0ULL;

        uint32_t effort = 0u;
        uint32_t gpuEff = 0u;
        const boolean_t prevIrq = ml_set_interrupts_enabled(FALSE);
        while (!tryLockSpin(&gWiLock)) cpuYieldHint();
        if (start_ns == 0ULL) start_ns = gWiPendingStartNs[wiClass];
        if (start_ns == 0ULL || start_ns > finish_ns) start_ns = finish_ns;
        if (deadline_ns == 0ULL) deadline_ns = gWiPendingDeadlineNs[wiClass];
        const uint32_t prevOverruns = gWiTrackers[wiClass].overrun_count;
        effort = sm8550_clpc_wi_notify(&gWiTrackers[wiClass], wiClass, now_ns,
                                       start_ns, finish_ns, deadline_ns, inst->complexity);
        if (gWiTrackers[wiClass].overrun_count > prevOverruns) {
            __atomic_fetch_add(&gWiTotalOverruns, 1u, __ATOMIC_RELAXED);
        }
        gpuEff = gWiTrackers[wiClass].gpu_effort_pm;
        unlockSpin(&gWiLock);
        ml_set_interrupts_enabled(prevIrq);

        __atomic_fetch_add(&gWiTotalNotifies, 1u, __ATOMIC_RELAXED);
        if (gpuEff > 0u) {
            uint32_t curGpu = __atomic_load_n(&sheng_clpc_gpu_deadline_effort_pm, __ATOMIC_RELAXED);
            if (gpuEff > curGpu) {
                __atomic_store_n(&sheng_clpc_gpu_deadline_effort_pm, gpuEff, __ATOMIC_RELEASE);
            }
        }
        const uint32_t slot = resolveTgSlot(inst->thread_group_data, inst->thread_group_id);
        if (slot < kMaxTgSlots) {
            __atomic_store_n(&gTgPool[slot].last_wi_ns, now_ns, __ATOMIC_RELEASE);
            __atomic_store_n(&gTgPool[slot].last_wi_class, wiClass, __ATOMIC_RELEASE);
            __atomic_store_n(&gTgPool[slot].dirty, 1u, __ATOMIC_RELEASE);
        }
        clpcBoostForWorkInterval(wiClass, effort, now_ns);
    }
}

void clpcMaxRunnableLatency(perfcontrol_max_runnable_latency_t lat) {
    if (!lat) return;
    __atomic_fetch_add(&gLatCallbackCount, 1u, __ATOMIC_RELAXED);
    // perfcontrol_max_runnable_latency has 4 entries: 0=NONE, 1=BACKGROUND, 2=NORMAL, 3=REAL_TIME.
    const uint64_t rtUs = absToNs(lat->max_scheduling_latencies[3]) / 1000ULL;
    const uint64_t normUs = absToNs(lat->max_scheduling_latencies[2]) / 1000ULL;
    const uint64_t bgUs = absToNs(lat->max_scheduling_latencies[1]) / 1000ULL;
    if (rtUs > 0ULL) atomicMaxU64(&gMaxUiLatUs, rtUs);
    if (normUs > 0ULL) atomicMaxU64(&gMaxUiLatUs, normUs);
    if (bgUs > 0ULL) atomicMaxU64(&gMaxNonUiLatUs, bgUs);
}

// ============================================================================
// IOKit IOPerfControlClient::PerfControllerInterface (Version 4)
// ============================================================================

using IopcIntf = IOPerfControlClient::PerfControllerInterface;

static inline uint32_t iopcBucketFromWork(const IopcIntf::WorkState *state) {
    if (!state || !state->driver_state || !state->driver_state->has_device_info) return 0u;
    const uint32_t raw = static_cast<uint32_t>(state->driver_state->device_type);
    return raw < kIopcDevTypes ? raw : 0u;
}

IOReturn clpcIopcRegisterDevice(IOService *device) {
    (void)device;
    __atomic_fetch_add(&gIopcDevices, 1u, __ATOMIC_RELAXED);
    return kIOReturnSuccess;
}

IOReturn clpcIopcUnregisterDevice(IOService *device) {
    (void)device;
    uint32_t cur = __atomic_load_n(&gIopcDevices, __ATOMIC_RELAXED);
    if (cur > 0u) __atomic_fetch_sub(&gIopcDevices, 1u, __ATOMIC_RELAXED);
    return kIOReturnSuccess;
}

IOReturn clpcIopcRegisterDriverDevice(IOService *driver, IOService *device, IopcIntf::DriverState *state) {
    (void)driver;
    (void)device;
    if (state) {
        state->resource_accounting = false;
    }
    __atomic_fetch_add(&gIopcDevices, 1u, __ATOMIC_RELAXED);
    return kIOReturnSuccess;
}

IOReturn clpcIopcUnregisterDriverDevice(IOService *driver, IOService *device, IopcIntf::DriverState *state) {
    (void)driver;
    (void)device;
    (void)state;
    uint32_t cur = __atomic_load_n(&gIopcDevices, __ATOMIC_RELAXED);
    if (cur > 0u) __atomic_fetch_sub(&gIopcDevices, 1u, __ATOMIC_RELAXED);
    return kIOReturnSuccess;
}

bool clpcIopcWorkCanSubmit(IOService *device, IopcIntf::WorkState *state, IOPerfControlClient::WorkSubmitArgs *args) {
    (void)device;
    (void)state;
    (void)args;
    return true;
}

void clpcIopcWorkSubmit(IOService *device, uint64_t token, IopcIntf::WorkState *state,
                        IOPerfControlClient::WorkSubmitArgs *args) {
    (void)device;
    (void)token;
    (void)args;
    const uint32_t bucket = iopcBucketFromWork(state);
    __atomic_fetch_add(&gIopcInFlight[bucket], 1, __ATOMIC_RELAXED);
    __atomic_fetch_add(&gIopcSubmits, 1u, __ATOMIC_RELAXED);
    const uint64_t t = nowNs();
    __atomic_store_n(&gIopcLastWorkNs, t, __ATOMIC_RELEASE);

    if (state && state->thread_group_data) {
        const uint32_t slot = resolveTgSlot(state->thread_group_data, state->thread_group_id);
        if (slot < kMaxTgSlots) {
            __atomic_store_n(&gTgPool[slot].last_active_ns, t, __ATOMIC_RELAXED);
            if (state->driver_state && state->driver_state->has_device_info &&
                state->driver_state->device_type == IopcIntf::PerfDeviceID::kGPU) {
                __atomic_store_n(&gTgPool[slot].has_iopc_gpu, 1u, __ATOMIC_RELEASE);
                __atomic_store_n(&gTgPool[slot].dirty, 1u, __ATOMIC_RELEASE);
            }
        }
    }
    if (gWakeGov) gWakeGov();
}

void clpcIopcWorkBegin(IOService *device, uint64_t token, IopcIntf::WorkState *state,
                       IOPerfControlClient::WorkBeginArgs *args) {
    (void)device;
    (void)token;
    (void)state;
    (void)args;
    __atomic_store_n(&gIopcLastWorkNs, nowNs(), __ATOMIC_RELEASE);
}

void clpcIopcWorkEnd(IOService *device, uint64_t token, IopcIntf::WorkState *state,
                     IOPerfControlClient::WorkEndArgs *args, bool done) {
    (void)device;
    (void)token;
    (void)args;
    if (!done) return;
    const uint32_t bucket = iopcBucketFromWork(state);
    int32_t cur = __atomic_load_n(&gIopcInFlight[bucket], __ATOMIC_RELAXED);
    while (cur > 0) {
        if (__atomic_compare_exchange_n(&gIopcInFlight[bucket], &cur, cur - 1, true,
                                        __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {
            break;
        }
    }
    __atomic_fetch_add(&gIopcEnds, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&gIopcLastWorkNs, nowNs(), __ATOMIC_RELEASE);
}

void clpcIopcWorkEndWithResources(IOService *device, uint64_t token, IopcIntf::WorkState *state,
                                  IOPerfControlClient::WorkEndArgs *args,
                                  IopcIntf::ResourceAccounting *resources, bool done) {
    (void)resources;
    clpcIopcWorkEnd(device, token, state, args, done);
}

void clpcIopcWorkUpdate(IOService *device, uint64_t token, IopcIntf::WorkState *state,
                        IOPerfControlClient::WorkUpdateArgs *args) {
    (void)device;
    (void)token;
    (void)state;
    (void)args;
    __atomic_store_n(&gIopcLastWorkNs, nowNs(), __ATOMIC_RELEASE);
}

static struct sched_perfcontrol_callbacks gXnuCallbacks = {
    .version = SCHED_PERFCONTROL_CALLBACKS_VERSION_CURRENT,
    .offcore = nullptr,
    .context_switch = nullptr,
    .oncore = nullptr,
    .max_runnable_latency = clpcMaxRunnableLatency,
    .work_interval_notify = clpcWorkIntervalNotify,
    .thread_group_init = clpcTgInit,
    .thread_group_deinit = clpcTgDeinit,
    .deadline_passed = clpcDeadlinePassed,
    .csw = clpcCsw,
    .state_update = clpcStateUpdate,
    .thread_group_flags_update = clpcTgFlagsUpdate,
    .work_interval_ctl = clpcWorkIntervalCtl,
    .thread_group_blocked = clpcTgBlocked,
    .thread_group_unblocked = clpcTgUnblocked,
    .running_timer_expire = clpcRunningTimerExpire,
};

static IopcIntf gIopcInterface = {
    .version = PERFCONTROL_INTERFACE_VERSION_CURRENT,
    .registerDevice = clpcIopcRegisterDevice,
    .unregisterDevice = clpcIopcUnregisterDevice,
    .workCanSubmit = clpcIopcWorkCanSubmit,
    .workSubmit = clpcIopcWorkSubmit,
    .workBegin = clpcIopcWorkBegin,
    .workEnd = clpcIopcWorkEnd,
    .workUpdate = clpcIopcWorkUpdate,
    .registerDriverDevice = clpcIopcRegisterDriverDevice,
    .unregisterDriverDevice = clpcIopcUnregisterDriverDevice,
    .workEndWithResources = clpcIopcWorkEndWithResources,
};

static uint32_t activeClusterCount() {
    if (&nuwa_sched_num_clusters) {
        const int n = nuwa_sched_num_clusters();
        if (n >= 2 && n <= static_cast<int>(SM8550_CLPC_MAX_PSETS)) {
            return static_cast<uint32_t>(n);
        }
    }
    const ml_topology_info_t *topo = ml_get_topology_info();
    if (topo && topo->num_clusters >= 2u && topo->num_clusters <= SM8550_CLPC_MAX_PSETS) {
        return topo->num_clusters;
    }
    return SM8550_CLPC_PSETS;
}

static void applySfiState(uint64_t windowUs, uint64_t bgUs, uint64_t utilUs, uint64_t dtNs) {
    if (gDisableSfi) return;
    if (gAppliedSfiValid && windowUs == gAppliedSfiWindowUs &&
        bgUs == gAppliedSfiBgUs && utilUs == gAppliedSfiUtilUs) {
        gSfiZeroAccumNs = 0ULL;
        return;
    }
    // 120 ms hold-off before tearing down an active SFI window to prevent boundary chatter.
    if (windowUs == 0ULL && gAppliedSfiValid && gAppliedSfiWindowUs != 0ULL && dtNs > 0ULL) {
        gSfiZeroAccumNs = sm8550_clpc_sat_add_u64(gSfiZeroAccumNs, dtNs);
        if (gSfiZeroAccumNs < 120000000ULL) {
            return;
        }
    }
    gSfiZeroAccumNs = 0ULL;
    if (windowUs == 0ULL) {
        // Always zero offtimes before cancelling window (sfi.c:443 invariant).
        (void)sched_perfcontrol_sfi_set_bg_offtime(0ULL);
        (void)sched_perfcontrol_sfi_set_utility_offtime(0ULL);
        (void)sched_perfcontrol_sfi_set_window(0ULL);
    } else {
        // Always set window > offtimes before raising offtimes.
        if (!gAppliedSfiValid || gAppliedSfiWindowUs != windowUs) {
            (void)sched_perfcontrol_sfi_set_window(windowUs);
        }
        (void)sched_perfcontrol_sfi_set_bg_offtime(bgUs);
        (void)sched_perfcontrol_sfi_set_utility_offtime(utilUs);
    }
    gAppliedSfiWindowUs = windowUs;
    gAppliedSfiBgUs = bgUs;
    gAppliedSfiUtilUs = utilUs;
    gAppliedSfiValid = true;
    __atomic_fetch_add(&gSfiPushes, 1u, __ATOMIC_RELAXED);
}

static void applyEdgeRegime(sm8550_clpc_edge_regime regime, uint8_t goldShed, uint32_t numPsets) {
    if (gDisableEdge) return;
    if (numPsets < 2u || numPsets > SM8550_CLPC_MAX_PSETS) return;
    if (gAppliedNumPsets == numPsets && gAppliedRegime == static_cast<uint32_t>(regime) &&
        gAppliedGoldShed == goldShed) {
        return;
    }

    sm8550_clpc_edge_cell cells[SM8550_CLPC_MAX_PSETS * SM8550_CLPC_MAX_PSETS * SM8550_CLPC_PERFCTL_CLASSES];
    sm8550_clpc_build_edge_matrix_ex(regime, goldShed, numPsets, cells);
    if (!sm8550_clpc_verify_edge_matrix_ex(cells, numPsets)) {
        return;
    }

    const uint32_t total = numPsets * numPsets * PERFCONTROL_CLASS_MAX;
    sched_clutch_edge xnuMatrix[SM8550_CLPC_MAX_PSETS * SM8550_CLPC_MAX_PSETS * PERFCONTROL_CLASS_MAX];
    bool edgeChanged[SM8550_CLPC_MAX_PSETS * SM8550_CLPC_MAX_PSETS * PERFCONTROL_CLASS_MAX];
    for (uint32_t src = 0u; src < numPsets; ++src) {
        for (uint32_t dst = 0u; dst < numPsets; ++dst) {
            for (uint32_t cls = 0u; cls < PERFCONTROL_CLASS_MAX; ++cls) {
                const uint32_t idx = (src * numPsets * PERFCONTROL_CLASS_MAX) + (dst * PERFCONTROL_CLASS_MAX) + cls;
                xnuMatrix[idx].sce_edge_packed = 0ULL;
                xnuMatrix[idx].sce_migration_allowed = cells[idx].migration_allowed ? 1u : 0u;
                xnuMatrix[idx].sce_steal_allowed = cells[idx].steal_allowed ? 1u : 0u;
                xnuMatrix[idx].sce_migration_weight = cells[idx].migration_weight_us;
                // Push all non-self edges (XNU ignores self edges / IDLE / NONE classes cleanly).
                edgeChanged[idx] = (src != dst) && (cls >= PERFCONTROL_CLASS_KERNEL);
            }
        }
    }
    (void)total;
    sched_perfcontrol_edge_matrix_by_qos_set(xnuMatrix, edgeChanged, 0ULL, numPsets, PERFCONTROL_CLASS_MAX);

    gAppliedNumPsets = numPsets;
    gAppliedRegime = static_cast<uint32_t>(regime);
    gAppliedGoldShed = goldShed;
    __atomic_fetch_add(&gEdgePushes, 1u, __ATOMIC_RELAXED);
    if (gClpcDebug) {
        IOLog("[sm8550-clpc] edge regime=%u npsets=%u gold_shed=%u\n",
              static_cast<unsigned>(regime), numPsets, goldShed);
    }
}

static void applyCoreRotation(const Sm8550ClpcFastInput *in, uint32_t numPsets) {
    if (gDisableRotation || !in) return;
    // Pause 30 ms Gold rotation churn when Gold is quiet under normal unconstrained operation.
    const bool goldQuiet = (in->busy_pm[SM8550_CLPC_DOMAIN_GOLD] < 80u) &&
                           (in->power_mode != SM8550_CLPC_PM_LOW_POWER) &&
                           (in->thermal_level == 0u) && !in->has_gpu_render &&
                           !in->d2_clipped && in->display_on;
    if (goldQuiet && gAppliedRotValid) {
        return;
    }
    gRotationAccumNs += in->dt_ns;
    if (gRotationAccumNs >= 30000000ULL) { // 30 ms AppleCLPC #cpu-pref-mask-update-interval
        gRotationAccumNs = 0ULL;
        ++gRotationTick;
    }
    uint64_t pref = 0ULL, mig = 0ULL;
    sm8550_clpc_compute_rotation_masks_ex(
        in->has_gpu_render, in->d2_clipped, in->thermal_level, in->power_mode,
        in->display_on ? 0u : 1u, gRotationTick, in->rec_mask, numPsets, &pref, &mig);
    if (!gAppliedRotValid || pref != gAppliedRotPref || mig != gAppliedRotMig) {
        sched_perfcontrol_edge_cpu_rotation_bitmasks_set(SM8550_CLPC_PSET_GOLD, pref, mig);
        gAppliedRotPref = pref;
        gAppliedRotMig = mig;
        gAppliedRotValid = true;
        __atomic_fetch_add(&gRotPushes, 1u, __ATOMIC_RELAXED);
    }
}

static void applyTgPreferences(const Sm8550ClpcFastInput *in, uint32_t numPsets, uint64_t dtNs) {
    if (gDisableTgPref || !in) return;
    const uint64_t now = in->now_ns;

    for (uint32_t i = 0u; i < kMaxTgSlots; ++i) {
        ClpcTgSlot &s = gTgPool[i];
        if (__atomic_load_n(&s.in_use, __ATOMIC_ACQUIRE) == 0u ||
            __atomic_load_n(&s.dying, __ATOMIC_ACQUIRE) != 0u) {
            continue;
        }
        // Snapshot & reset per-window TG metrics.
        const uint64_t winBusy = __atomic_exchange_n(&s.win_busy_ns, 0ULL, __ATOMIC_RELAXED);
        const uint64_t winCyc = __atomic_exchange_n(&s.win_cycles, 0ULL, __ATOMIC_RELAXED);
        const uint64_t winIns = __atomic_exchange_n(&s.win_instrs, 0ULL, __ATOMIC_RELAXED);
        const uint32_t utilPm = (dtNs > 0ULL)
            ? static_cast<uint32_t>((winBusy * 1000ULL) / dtNs > 1000ULL ? 1000ULL : (winBusy * 1000ULL) / dtNs)
            : 0u;
        const uint32_t ipcQ10 = sm8550_clpc_ipc_q10(winIns, winCyc);
        if (utilPm >= 150u) {
            s.quiet_ns = 0ULL;
        } else {
            s.quiet_ns = sm8550_clpc_sat_add_u64(s.quiet_ns, dtNs);
        }

        const uint64_t lastWi = __atomic_load_n(&s.last_wi_ns, __ATOMIC_ACQUIRE);
        const bool activeWi = (lastWi != 0ULL && now >= lastWi && (now - lastWi) <= 60000000ULL);
        const uint8_t wiCls = __atomic_load_n(&s.last_wi_class, __ATOMIC_RELAXED);
        const bool wiAudioOrRender = activeWi &&
            (wiCls == SM8550_WI_COREAUDIO || wiCls == SM8550_WI_CA_RENDER || wiCls == SM8550_WI_FRAME_COMP);
        const bool gpuRenderTg = (&sheng_sched_tg_is_gpu_render && sheng_sched_tg_is_gpu_render(s.tg_id)) ||
                                 (__atomic_load_n(&s.has_iopc_gpu, __ATOMIC_RELAXED) != 0u && utilPm >= 50u);

        sm8550_clpc_tg_policy_in pin = {};
        pin.tg_flags = __atomic_load_n(&s.flags, __ATOMIC_ACQUIRE);
        pin.is_system_exempt = s.is_system_exempt;
        pin.has_active_wi = activeWi ? 1u : 0u;
        pin.wi_is_audio_or_render = wiAudioOrRender ? 1u : 0u;
        pin.has_active_gpu_work = gpuRenderTg ? 1u : 0u;
        pin.recent_util_pm = utilPm;
        pin.recent_ipc_q10 = ipcQ10;
        pin.idle_or_low_ns = s.quiet_ns;
        pin.power_mode = in->power_mode;
        pin.thermal_level = in->thermal_level;
        pin.panel_off = in->display_on ? 0u : 1u;
        pin.d2_clipped = in->d2_clipped;

        sm8550_clpc_tg_pref_out pout = {};
        sm8550_clpc_tg_eval_ex(&pin, numPsets, &pout);

        bool changed = !s.applied_valid || (s.applied_default_pset != pout.default_pset);
        for (uint32_t c = 0u; !changed && c < SM8550_CLPC_PERFCTL_CLASSES; ++c) {
            if (s.applied_class_pset[c] != pout.class_pset[c]) changed = true;
        }
        if (!changed && __atomic_load_n(&s.dirty, __ATOMIC_RELAXED) == 0u) {
            continue;
        }

        // Acquire per-slot busy_count to prevent concurrent clpcTgDeinit UAF.
        __atomic_fetch_add(&s.busy_count, 1u, __ATOMIC_SEQ_CST);
        if (__atomic_load_n(&s.in_use, __ATOMIC_ACQUIRE) != 0u &&
            __atomic_load_n(&s.dying, __ATOMIC_ACQUIRE) == 0u &&
            s.tg_machine_data != nullptr) {
            pset_id_t overrides[PERFCONTROL_CLASS_MAX];
            for (uint32_t c = 0u; c < PERFCONTROL_CLASS_MAX; ++c) {
                const uint8_t v = pout.class_pset[c];
                overrides[c] = (v == SM8550_CLPC_PSET_INHERIT)
                    ? SCHED_PERFCONTROL_PREFERRED_PSET_OVERRIDE_NONE
                    : static_cast<pset_id_t>(v < numPsets ? v : (numPsets - 1u));
            }
            const pset_id_t defPset = static_cast<pset_id_t>(
                pout.default_pset < numPsets ? pout.default_pset : (numPsets - 1u));
            sched_perfcontrol_preferred_pset_options_t opts = 0ULL;
            if (pout.migrate_running) opts |= SCHED_PERFCONTROL_PREFERRED_PSET_MIGRATE_RUNNING;
            if (pout.migrate_runnable) opts |= SCHED_PERFCONTROL_PREFERRED_PSET_MIGRATE_RUNNABLE;

            sched_perfcontrol_thread_group_preferred_psets_set(s.tg_machine_data, defPset, overrides, opts);

            s.applied_default_pset = pout.default_pset;
            memcpy(s.applied_class_pset, pout.class_pset, sizeof(s.applied_class_pset));
            s.applied_valid = 1u;
            __atomic_store_n(&s.dirty, 0u, __ATOMIC_RELEASE);
            __atomic_fetch_add(&gTgPrefUpdates, 1u, __ATOMIC_RELAXED);
        }
        __atomic_fetch_sub(&s.busy_count, 1u, __ATOMIC_SEQ_CST);
    }
}

static IOPerfControlClient *gIopcClient = nullptr;

// iOS 27 AppleCLPC + AppleCLPCUserClient state (protected by gUcLock for slow/UC paths,
// mirrored to lock-free gClpcModeMask for hot paths).
static IOLock *gUcLock = nullptr;
static sm8550_clpc_mode_state gUcModes = {};
static volatile uint32_t gClpcModeMask = 0u;
static volatile int32_t gUcState = 0; // 0=unpub, 1=published, <0=error
static volatile uint32_t gUcOpens = 0u;
static volatile uint32_t gUcCloses = 0u;
static volatile uint32_t gUcDenied = 0u;
static volatile uint32_t gUcUnsupported = 0u;
static volatile int32_t gUcLastPid = 0;
static volatile uint32_t gSyncingPowerMode = 0u;

static void syncClpcPowerMode(uint32_t mask) {
    const uint32_t base = (sheng_power_read_settings() & SHENG_PM_BIT_PRO_MODE)
        ? SHENG_PM_HIGH_POWER : SHENG_PM_AUTO;
    const uint32_t eff = sm8550_clpc_effective_power_mode(base, mask);
    __atomic_store_n(&gDomPowerMode, eff, __ATOMIC_RELEASE);
    if (&sheng_power_policy_set_mode) {
        __atomic_store_n(&gSyncingPowerMode, 1u, __ATOMIC_RELEASE);
        sheng_power_policy_set_mode(eff, 0);
        __atomic_store_n(&gSyncingPowerMode, 0u, __ATOMIC_RELEASE);
    }
    if (gWakeGov) gWakeGov();
}

} // namespace

// ============================================================================
// iOS 27 Native AppleCLPC + AppleCLPCUserClient IOKit Service
// Allows gamepolicyd, powerd, thermalmonitord, cameracaptured, assistantd, etc.
// (via PerformanceControlKit / CLPCPolicyInterface) to drive Sm8550CLPC directly.
// ============================================================================
class AppleCLPC : public IOService {
    OSDeclareDefaultStructors(AppleCLPC)
public:
    bool publish(uint32_t numClusters) {
        setProperty("IOUserClientClass", "AppleCLPCUserClient");
        setProperty("#cpu-num-clusters", static_cast<unsigned long long>(numClusters), 32u);
        setProperty("#cpu-num-cores", static_cast<unsigned long long>(SM8550_CLPC_CPUS), 32u);
        setProperty("#cpu-num-perf-bands", static_cast<unsigned long long>(SM8550_CLPC_DOMAINS), 32u);
        setProperty("#ane-num-clusters", 0ULL, 32u);
        registerService();
        return true;
    }
};
OSDefineMetaClassAndStructors(AppleCLPC, IOService)

class AppleCLPCUserClient : public IOUserClient {
    OSDeclareDefaultStructors(AppleCLPCUserClient)
    int32_t mPid = 0;

    static IOReturn sPolicyMode(OSObject *target, void *, IOExternalMethodArguments *args) {
        if (!args || !args->scalarInput || !args->scalarOutput ||
            args->scalarInputCount < 6u || args->scalarOutputCount < 1u) {
            return kIOReturnBadArgument;
        }
        auto *self = static_cast<AppleCLPCUserClient *>(target);
        uint64_t outVal = 0ULL;
        int pmChanged = 0;
        int ok = 0;
        IOLockLock(gUcLock);
        ok = sm8550_clpc_mode_handle_policy(
            &gUcModes, args->scalarInput[0], args->scalarInput[1], args->scalarInput[2],
            &outVal, &pmChanged);
        if (ok) {
            __atomic_store_n(&gClpcModeMask, gUcModes.mode_mask, __ATOMIC_RELEASE);
            __atomic_store_n(&gUcLastPid, self ? self->mPid : 0, __ATOMIC_RELAXED);
        }
        const uint32_t modeMaskSnap = gUcModes.mode_mask;
        IOLockUnlock(gUcLock);
        if (!ok) return kIOReturnBadArgument;
        args->scalarOutput[0] = outVal;
        args->scalarOutputCount = 1u;
        if (pmChanged) {
            syncClpcPowerMode(modeMaskSnap);
            IOLog("[apple-clpc] pid=%d mode_id=%llu op=%llu arg=0x%llx -> mask=0x%x pm=%u\n",
                  self ? self->mPid : 0,
                  static_cast<unsigned long long>(args->scalarInput[0]),
                  static_cast<unsigned long long>(args->scalarInput[1]),
                  static_cast<unsigned long long>(args->scalarInput[2]),
                  modeMaskSnap, sheng_power_read_mode());
        } else if (args->scalarInput[1] != SM8550_CLPC_OP_QUERY) {
            if (gWakeGov) gWakeGov();
            IOLog("[apple-clpc] pid=%d mode_id=%llu op=%llu arg=0x%llx -> mask=0x%x\n",
                  self ? self->mPid : 0,
                  static_cast<unsigned long long>(args->scalarInput[0]),
                  static_cast<unsigned long long>(args->scalarInput[1]),
                  static_cast<unsigned long long>(args->scalarInput[2]),
                  modeMaskSnap);
        }
        return kIOReturnSuccess;
    }

    static IOReturn sObfuscationData(OSObject *, void *, IOExternalMethodArguments *args) {
        if (!args || !args->scalarOutput || args->scalarOutputCount < 4u) {
            return kIOReturnBadArgument;
        }
        args->scalarOutput[0] = 0ULL;
        args->scalarOutput[1] = 0ULL;
        args->scalarOutput[2] = 0ULL;
        args->scalarOutput[3] = 0ULL;
        args->scalarOutputCount = 4u;
        return kIOReturnSuccess;
    }

    static IOReturn sPowerBudget(OSObject *target, void *, IOExternalMethodArguments *args) {
        if (!args || !args->scalarInput || args->scalarInputCount < 3u) {
            return kIOReturnBadArgument;
        }
        auto *self = static_cast<AppleCLPCUserClient *>(target);
        IOLockLock(gUcLock);
        gUcModes.calls++;
        gUcModes.set_calls++;
        gUcModes.power_budget_mw = args->scalarInput[0];
        gUcModes.power_budget_zone = static_cast<int64_t>(args->scalarInput[1]);
        gUcModes.power_budget_flags = args->scalarInput[2];
        __atomic_store_n(&gUcLastPid, self ? self->mPid : 0, __ATOMIC_RELAXED);
        IOLockUnlock(gUcLock);
        return kIOReturnSuccess;
    }

    static IOReturn sCameraMode(OSObject *target, void *, IOExternalMethodArguments *args) {
        if (!args || !args->scalarInput || !args->scalarOutput ||
            args->scalarInputCount < 6u || args->scalarOutputCount < 1u) {
            return kIOReturnBadArgument;
        }
        auto *self = static_cast<AppleCLPCUserClient *>(target);
        uint64_t outVal = 0ULL;
        int ok = 0;
        IOLockLock(gUcLock);
        ok = sm8550_clpc_mode_handle_camera(
            &gUcModes, args->scalarInput[0], args->scalarInput[1], args->scalarInput[2], &outVal);
        if (ok) {
            __atomic_store_n(&gClpcModeMask, gUcModes.mode_mask, __ATOMIC_RELEASE);
            __atomic_store_n(&gUcLastPid, self ? self->mPid : 0, __ATOMIC_RELAXED);
        }
        IOLockUnlock(gUcLock);
        if (!ok) return kIOReturnBadArgument;
        args->scalarOutput[0] = outVal;
        args->scalarOutputCount = 1u;
        if (args->scalarInput[1] != SM8550_CLPC_OP_QUERY && gWakeGov) gWakeGov();
        return kIOReturnSuccess;
    }

    static bool hasEntitlement(task_t task, const char *key) {
        OSObject *ent = copyClientEntitlement(task, key);
        const bool ok = (ent == kOSBooleanTrue);
        OSSafeReleaseNULL(ent);
        return ok;
    }

public:
    bool initWithTask(task_t task, void *security, UInt32 type) override {
        if (type != 0u) {
            __atomic_fetch_add(&gUcDenied, 1u, __ATOMIC_RELAXED);
            return false;
        }
        const bool allowed =
            (clientHasPrivilege(task, kIOClientPrivilegeAdministrator) == kIOReturnSuccess) ||
            hasEntitlement(task, "com.apple.private.clpc.policy") ||
            hasEntitlement(task, "com.apple.private.clpc.reporting");
        if (!allowed) {
            __atomic_fetch_add(&gUcDenied, 1u, __ATOMIC_RELAXED);
            return false;
        }
        if (!IOUserClient::initWithTask(task, security, type)) return false;
        mPid = proc_selfpid();
        return true;
    }

    bool start(IOService *provider) override {
        if (!OSDynamicCast(AppleCLPC, provider) || !IOUserClient::start(provider)) return false;
        setProperty(kIOUserClientDefaultLockingKey, kOSBooleanTrue);
        __atomic_fetch_add(&gUcOpens, 1u, __ATOMIC_RELAXED);
        return true;
    }

    IOReturn clientClose() override {
        __atomic_fetch_add(&gUcCloses, 1u, __ATOMIC_RELAXED);
        terminate();
        return kIOReturnSuccess;
    }

    IOReturn externalMethod(uint32_t selector, IOExternalMethodArguments *args,
                            IOExternalMethodDispatch *, OSObject *, void *) override {
        static const IOExternalMethodDispatch kMethods[SM8550_CLPC_UC_SEL_COUNT] = {
            /* 0 */ {nullptr, 0, 0, 0, 0},
            /* 1 */ {nullptr, 0, 0, 0, 0},
            /* 2 */ {nullptr, 0, 0, 0, 0},
            /* 3 */ {nullptr, 0, 0, 0, 0},
            /* 4 */ {&AppleCLPCUserClient::sPolicyMode, 6, 0, 1, 0},
            /* 5 */ {&AppleCLPCUserClient::sObfuscationData, 0, 0, 4, 0},
            /* 6 */ {nullptr, 0, 0, 0, 0},
            /* 7 */ {nullptr, 0, 0, 0, 0},
            /* 8 */ {&AppleCLPCUserClient::sPowerBudget, 3, 0, 0, 0},
            /* 9 */ {&AppleCLPCUserClient::sCameraMode, 6, 0, 1, 0},
        };
        if (selector >= SM8550_CLPC_UC_SEL_COUNT || !kMethods[selector].function) {
            __atomic_fetch_add(&gUcUnsupported, 1u, __ATOMIC_RELAXED);
            return kIOReturnUnsupported;
        }
        return IOUserClient::externalMethod(
            selector, args, const_cast<IOExternalMethodDispatch *>(&kMethods[selector]), this, nullptr);
    }
};
OSDefineMetaClassAndStructors(AppleCLPCUserClient, IOUserClient)

namespace {

static void publishAppleClpcService() {
    IOService *plat = IOService::getPlatform();
    if (!plat) return;
    int32_t expected = 0;
    if (!__atomic_compare_exchange_n(&gUcState, &expected, 2, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE)) {
        return;
    }

    if (!gUcLock) {
        gUcLock = IOLockAlloc();
        if (!gUcLock) {
            __atomic_store_n(&gUcState, -2, __ATOMIC_RELEASE);
            return;
        }
    }

    static const char *const kNames[2] = {"AppleCLPC", "AppleCLPCUserClient"};
    for (const char *name : kNames) {
        const OSSymbol *sym = OSSymbol::withCString(name);
        const bool taken = sym && OSMetaClass::getMetaClassWithName(sym);
        OSSafeReleaseNULL(sym);
        if (taken) {
            __atomic_store_n(&gUcState, -12, __ATOMIC_RELEASE);
            IOLog("[apple-clpc] class %s already registered; skipping UC publish\n", name);
            return;
        }
    }

    void *handle = OSMetaClass::preModLoad(g_kernel_kmod_info.name);
    if (!handle) {
        __atomic_store_n(&gUcState, -10, __ATOMIC_RELEASE);
        return;
    }
    sm8550_clpc_static_init();
    if (OSMetaClass::postModLoad(handle)) {
        __atomic_store_n(&gUcState, -11, __ATOMIC_RELEASE);
        return;
    }

    AppleCLPC *svc = OSTypeAlloc(AppleCLPC);
    if (!svc || !svc->init()) {
        OSSafeReleaseNULL(svc);
        __atomic_store_n(&gUcState, -3, __ATOMIC_RELEASE);
        return;
    }
    if (!svc->attach(plat)) {
        svc->release();
        __atomic_store_n(&gUcState, -4, __ATOMIC_RELEASE);
        return;
    }
    if (!svc->start(plat) || !svc->publish(activeClusterCount())) {
        svc->detach(plat);
        svc->release();
        __atomic_store_n(&gUcState, -5, __ATOMIC_RELEASE);
        return;
    }
    svc->release(); // platform attachment retains it
    __atomic_store_n(&gUcState, 1, __ATOMIC_RELEASE);
    IOLog("[apple-clpc] published AppleCLPC + AppleCLPCUserClient (npsets=%u)\n", activeClusterCount());
}

} // namespace

extern "C" bool sm8550_clpc_init(sm8550_clpc_fast_step_up_fn fast_step_up, sm8550_clpc_wake_gov_fn wake_gov) {
    uint32_t enable = 1u;
    (void)PE_parse_boot_argn("clpc", &enable, sizeof(enable));
    if (enable == 0u) {
        IOLog("[sm8550-clpc] disabled via boot-arg clpc=0\n");
        return false;
    }

    uint32_t tmp = 0u;
    if (PE_parse_boot_argn("clpc-debug", &tmp, sizeof(tmp))) gClpcDebug = (tmp != 0u);
    tmp = 0u;
    if (PE_parse_boot_argn("clpc-disable-tg-pref", &tmp, sizeof(tmp))) gDisableTgPref = (tmp != 0u);
    tmp = 0u;
    if (PE_parse_boot_argn("clpc-disable-edge", &tmp, sizeof(tmp))) gDisableEdge = (tmp != 0u);
    tmp = 0u;
    if (PE_parse_boot_argn("clpc-disable-rotation", &tmp, sizeof(tmp))) gDisableRotation = (tmp != 0u);
    tmp = 0u;
    if (PE_parse_boot_argn("clpc-disable-sfi", &tmp, sizeof(tmp))) gDisableSfi = (tmp != 0u);
    tmp = 0u;
    if (PE_parse_boot_argn("clpc-disable-iopc", &tmp, sizeof(tmp))) gDisableIopc = (tmp != 0u);
    tmp = 0u;
    if (PE_parse_boot_argn("clpc-disable-fast-epss", &tmp, sizeof(tmp))) gDisableFastEpss = (tmp != 0u);

    gFastStepUp = fast_step_up;
    gWakeGov = wake_gov;
    nanoseconds_to_absolutetime(2000000ULL, &gFastTimerTicks); // 2 ms per-CPU running timer

    memset(gCpu, 0, sizeof(gCpu));
    memset(gTgPool, 0, sizeof(gTgPool));
    memset(gPrevCpuCycles, 0, sizeof(gPrevCpuCycles));
    memset(gPrevCpuInstrs, 0, sizeof(gPrevCpuInstrs));
    memset(gWiPendingStartNs, 0, sizeof(gWiPendingStartNs));
    memset(gWiPendingDeadlineNs, 0, sizeof(gWiPendingDeadlineNs));
    for (unsigned d = 0u; d < SM8550_CLPC_DOMAINS; ++d) {
        sm8550_clpc_util_pi_init(&gUtilPi[d]);
        __atomic_store_n(&gDomLastFastUpNs[d], 0ULL, __ATOMIC_RELAXED);
    }
    for (unsigned w = 0u; w < SM8550_WI_MAX; ++w) sm8550_clpc_wi_tracker_init(&gWiTrackers[w]);
    sm8550_clpc_lat_pi_init(&gLatPi);

    sched_perfcontrol_register_callbacks(&gXnuCallbacks, sizeof(Sm8550ClpcThreadState));

    if (!gDisableIopc) {
        IOService *plat = IOService::getPlatform();
        gIopcClient = plat ? IOPerfControlClient::copyClient(plat, 0) : nullptr;
        const IOReturn rc = gIopcClient ? gIopcClient->registerPerformanceController(&gIopcInterface) : kIOReturnNoResources;
        if (rc == kIOReturnSuccess) {
            __atomic_store_n(&gIopcRegistered, 1u, __ATOMIC_RELEASE);
        } else {
            IOLog("[sm8550-clpc] IOPerfControl registerPerformanceController failed (0x%x)\n",
                  static_cast<unsigned>(rc));
        }
    }

    publishAppleClpcService();

    __atomic_store_n(&gClpcActive, true, __ATOMIC_RELEASE);
    IOLog("[sm8550-clpc] registered XNU PerfControl v10 + IOPerfControl v4 (iopc=%u uc=%d npsets=%u)\n",
          __atomic_load_n(&gIopcRegistered, __ATOMIC_ACQUIRE),
          __atomic_load_n(&gUcState, __ATOMIC_ACQUIRE),
          activeClusterCount());
    return true;
}

extern "C" bool sm8550_clpc_is_active(void) {
    return __atomic_load_n(&gClpcActive, __ATOMIC_ACQUIRE);
}

extern "C" void sm8550_clpc_quiesce(void) {
    if (!sm8550_clpc_is_active()) return;
    __atomic_store_n(&gDomPanelOff, 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&sheng_clpc_gpu_deadline_effort_pm, 0u, __ATOMIC_RELEASE);
    if (&armcpu_cpu_init_completed && __atomic_load_n(&armcpu_cpu_init_completed, __ATOMIC_ACQUIRE) != 0u) {
        applySfiState(0ULL, 0ULL, 0ULL, 0ULL);
        if (!gDisableRotation && gAppliedRotValid && (gAppliedRotPref != 0ULL || gAppliedRotMig != 0ULL)) {
            sched_perfcontrol_edge_cpu_rotation_bitmasks_set(SM8550_CLPC_PSET_GOLD, 0ULL, 0ULL);
            gAppliedRotPref = 0ULL;
            gAppliedRotMig = 0ULL;
        }
    }
}

extern "C" void sm8550_clpc_fast_tick(const Sm8550ClpcFastInput *in, Sm8550ClpcFastOutput *out) {
    if (!in || !out) return;
    memset(out, 0, sizeof(*out));

    // Publish domain state for lock-free fast-path step-ups.
    __atomic_store_n(&gDomPanelOff, in->display_on ? 0u : 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&gDomPowerMode, in->power_mode, __ATOMIC_RELEASE);
    __atomic_store_n(&gDomThermalLevel, in->thermal_level, __ATOMIC_RELEASE);
    for (unsigned d = 0u; d < SM8550_CLPC_DOMAINS; ++d) {
        __atomic_store_n(&gDomEffMaxKHz[d], in->eff_max_khz[d], __ATOMIC_RELEASE);
        __atomic_store_n(&gDomMinFloorKHz[d], in->min_floor_khz[d], __ATOMIC_RELEASE);
    }

    // 1. Aggregate per-domain PMUv3 IPC deltas from per-CPU accumulators.
    uint64_t domCyc[SM8550_CLPC_DOMAINS] = {};
    uint64_t domIns[SM8550_CLPC_DOMAINS] = {};
    for (unsigned c = 0u; c < SM8550_CLPC_CPUS; ++c) {
        const uint64_t totCyc = __atomic_load_n(&gCpu[c].acc_cycles, __ATOMIC_RELAXED);
        const uint64_t totIns = __atomic_load_n(&gCpu[c].acc_instrs, __ATOMIC_RELAXED);
        const uint64_t dCyc = (totCyc >= gPrevCpuCycles[c]) ? (totCyc - gPrevCpuCycles[c]) : 0ULL;
        const uint64_t dIns = (totIns >= gPrevCpuInstrs[c]) ? (totIns - gPrevCpuInstrs[c]) : 0ULL;
        gPrevCpuCycles[c] = totCyc;
        gPrevCpuInstrs[c] = totIns;
        const unsigned d = kCpuDomain[c];
        domCyc[d] += dCyc;
        domIns[d] += dIns;
    }

    // 2. Decay & aggregate Work Interval deadline control effort per domain + GPU export.
    uint32_t wiDomEffort[SM8550_CLPC_DOMAINS] = {};
    uint32_t gpuDeadlineEff = 0u;
    bool urgentWiAny = false;
    {
        const boolean_t prevIrq = ml_set_interrupts_enabled(FALSE);
        while (!tryLockSpin(&gWiLock)) cpuYieldHint();
        for (uint8_t w = 0u; w < static_cast<uint8_t>(SM8550_WI_MAX); ++w) {
            const uint64_t timeout = sm8550_clpc_wi_default_timeout_ns(&gWiTrackers[w], w);
            const uint32_t eff = sm8550_clpc_wi_decay(&gWiTrackers[w], in->now_ns, timeout);
            if (eff > 0u) {
                if (eff >= 300u) urgentWiAny = true;
                if (w == SM8550_WI_CA_RENDER || w == SM8550_WI_FRAME_COMP ||
                    w == SM8550_WI_CA_CLIENT || w == SM8550_WI_HID_DELIVERY) {
                    if (eff > wiDomEffort[SM8550_CLPC_DOMAIN_GOLD]) wiDomEffort[SM8550_CLPC_DOMAIN_GOLD] = eff;
                    if (eff > wiDomEffort[SM8550_CLPC_DOMAIN_PRIME]) wiDomEffort[SM8550_CLPC_DOMAIN_PRIME] = eff;
                    const uint32_t eShare = (w == SM8550_WI_CA_RENDER || w == SM8550_WI_HID_DELIVERY)
                        ? (eff > 750u ? 750u : eff) : (eff / 2u);
                    if (eShare > wiDomEffort[SM8550_CLPC_DOMAIN_E]) wiDomEffort[SM8550_CLPC_DOMAIN_E] = eShare;
                } else if (w == SM8550_WI_COREAUDIO) {
                    if (eff > wiDomEffort[SM8550_CLPC_DOMAIN_GOLD]) wiDomEffort[SM8550_CLPC_DOMAIN_GOLD] = eff;
                    const uint32_t eShare = eff > 700u ? 700u : eff;
                    if (eShare > wiDomEffort[SM8550_CLPC_DOMAIN_E]) wiDomEffort[SM8550_CLPC_DOMAIN_E] = eShare;
                } else {
                    if (eff > wiDomEffort[SM8550_CLPC_DOMAIN_GOLD]) wiDomEffort[SM8550_CLPC_DOMAIN_GOLD] = eff;
                }
                if (gWiTrackers[w].gpu_effort_pm > gpuDeadlineEff) {
                    gpuDeadlineEff = gWiTrackers[w].gpu_effort_pm;
                }
            }
        }
        unlockSpin(&gWiLock);
        ml_set_interrupts_enabled(prevIrq);
    }
    __atomic_store_n(&sheng_clpc_gpu_deadline_effort_pm, gpuDeadlineEff, __ATOMIC_RELEASE);
    out->gpu_deadline_effort_pm = gpuDeadlineEff;

    // 3. Update UI vs Non-UI Scheduler Latency PI.
    const uint64_t uiLatUs = __atomic_exchange_n(&gMaxUiLatUs, 0ULL, __ATOMIC_RELAXED);
    const uint64_t nonUiLatUs = __atomic_exchange_n(&gMaxNonUiLatUs, 0ULL, __ATOMIC_RELAXED);
    sm8550_clpc_lat_pi_update(&gLatPi, uiLatUs, nonUiLatUs, in->dt_ns);

    // 4. Compute CPU<->GPU / Storage serialization floor from IOPerfControl + GpuPowerProbe.
    int32_t totalIopcInFlight = 0;
    for (uint32_t b = 0u; b < kIopcDevTypes; ++b) {
        const int32_t v = __atomic_load_n(&gIopcInFlight[b], __ATOMIC_RELAXED);
        if (v > 0) totalIopcInFlight += v;
    }
    const uint64_t lastIopcNs = __atomic_load_n(&gIopcLastWorkNs, __ATOMIC_ACQUIRE);
    const bool iopcRecent = (totalIopcInFlight > 0) ||
                            (lastIopcNs != 0ULL && in->now_ns >= lastIopcNs && (in->now_ns - lastIopcNs) <= 25000000ULL);
    const uint32_t gpuBusy = __atomic_load_n(&gGpuBusyPm, __ATOMIC_RELAXED);
    const uint64_t lastGpuSub = __atomic_load_n(&gGpuLastSubmitNs, __ATOMIC_ACQUIRE);
    const bool gpuSerialActive = in->display_on &&
        ((in->has_gpu_render && gpuBusy >= 120u) ||
         (lastGpuSub != 0ULL && in->now_ns >= lastGpuSub && (in->now_ns - lastGpuSub) <= 20000000ULL && gpuBusy >= 200u));

    uint32_t iopcEffort[SM8550_CLPC_DOMAINS] = {};
    if (in->display_on && in->power_mode != SM8550_CLPC_PM_LOW_POWER) {
        if (gpuSerialActive) {
            iopcEffort[SM8550_CLPC_DOMAIN_GOLD] = (gpuBusy >= 500u) ? 650u : 500u;
            iopcEffort[SM8550_CLPC_DOMAIN_PRIME] = (gpuBusy >= 500u) ? 800u : 600u;
        }
        if (iopcRecent && iopcEffort[SM8550_CLPC_DOMAIN_GOLD] < 450u) {
            iopcEffort[SM8550_CLPC_DOMAIN_GOLD] = 450u;
            iopcEffort[SM8550_CLPC_DOMAIN_E] = 450u;
        }
    }

    // 5. Arbitrate composable Max-of-Floors / Min-of-Ceilings across all 3 EPSS domains.
    bool anyActive = urgentWiAny || gpuSerialActive || iopcRecent || (gLatPi.ui_effort_pm >= 200u);
    for (unsigned d = 0u; d < SM8550_CLPC_DOMAINS; ++d) {
        const uint32_t ipcQ10 = sm8550_clpc_ipc_q10(domIns[d], domCyc[d]);
        const uint32_t ipcScale = sm8550_clpc_ipc_scale_pm(
            ipcQ10, wiDomEffort[d] >= 300u ? 1u : 0u, d == SM8550_CLPC_DOMAIN_E ? 1u : 0u);
        const uint32_t utilEff = sm8550_clpc_util_pi_step(
            &gUtilPi[d], in->busy_pm[d], in->cur_khz[d], in->eff_max_khz[d],
            ipcScale, in->dt_ns, static_cast<uint8_t>(d));
        const uint32_t latEff = (d == SM8550_CLPC_DOMAIN_E)
            ? gLatPi.nonui_effort_pm : gLatPi.ui_effort_pm;

        sm8550_clpc_dvfs_arb_in arb = {};
        arb.domain = static_cast<uint8_t>(d);
        arb.display_on = in->display_on;
        arb.min_floor_khz = in->min_floor_khz[d];
        arb.eff_max_khz = in->eff_max_khz[d];
        arb.e_floor_khz = in->e_floor_khz;
        arb.util_pi_effort_pm = utilEff;
        arb.wi_effort_pm = wiDomEffort[d];
        arb.lat_effort_pm = latEff;
        arb.iopc_serial_effort_pm = iopcEffort[d];
        arb.hid_floor_effort_pm = in->hid_floor_effort_pm[d];
        arb.thermal_cap_khz = in->thermal_cap_khz[d];
        arb.lmh_cap_khz = in->lmh_cap_khz[d];
        arb.game_knee_cap_khz = in->game_knee_cap_khz[d];
        arb.anti_lmh_cap_khz = in->anti_lmh_cap_khz[d];

        const uint32_t wantKHz = sm8550_clpc_arbitrate_domain_khz(&arb);
        out->want_khz[d] = wantKHz;
        out->util_effort_pm[d] = utilEff;
        out->wi_effort_pm[d] = wiDomEffort[d];
        out->lat_effort_pm[d] = latEff;
        out->iopc_effort_pm[d] = iopcEffort[d];
        out->ipc_q10[d] = ipcQ10;

        __atomic_store_n(&gLastDomIpcQ10[d], ipcQ10, __ATOMIC_RELAXED);
        __atomic_store_n(&gLastDomUtilEff[d], utilEff, __ATOMIC_RELAXED);
        __atomic_store_n(&gLastDomWiEff[d], wiDomEffort[d], __ATOMIC_RELAXED);
        __atomic_store_n(&gLastDomLatEff[d], latEff, __ATOMIC_RELAXED);
        __atomic_store_n(&gLastDomIopcEff[d], iopcEffort[d], __ATOMIC_RELAXED);
        __atomic_store_n(&gLastDomWantKHz[d], wantKHz, __ATOMIC_RELAXED);

        if (d > 0u && (in->busy_pm[d] >= 250u || utilEff >= 400u || in->hid_floor_effort_pm[d] > 0u)) {
            anyActive = true;
        }
    }
    out->active_hint = anyActive ? 1u : 0u;
}

extern "C" void sm8550_clpc_slow_tick(const Sm8550ClpcFastInput *in) {
    if (!in || !sm8550_clpc_is_active()) return;
    if (__atomic_load_n(&gUcState, __ATOMIC_ACQUIRE) == 0) {
        publishAppleClpcService();
    }
    if (!&armcpu_cpu_init_completed || __atomic_load_n(&armcpu_cpu_init_completed, __ATOMIC_ACQUIRE) == 0u) {
        return;
    }

    const uint32_t numPsets = activeClusterCount();
    const uint32_t modeMask = __atomic_load_n(&gClpcModeMask, __ATOMIC_ACQUIRE);
    const bool gameModeActive = (modeMask & SM8550_CLPC_MODE_BIT_GAME) != 0u;
    const uint8_t effGpuRender = (in->has_gpu_render != 0u || gameModeActive) ? 1u : 0u;

    // 1. Dynamic Edge Matrix regime selection (2x2 or 3x3 Tier-A).
    sm8550_clpc_edge_regime regime = SM8550_CLPC_EDGE_REGIME_NORMAL;
    if (!in->display_on || (in->bright_quiet && !gameModeActive)) {
        regime = SM8550_CLPC_EDGE_REGIME_QUIET_IDLE;
    } else if (in->power_mode == SM8550_CLPC_PM_LOW_POWER || in->thermal_level >= 2u || in->d2_clipped) {
        regime = SM8550_CLPC_EDGE_REGIME_THERMAL_LPM;
    } else if (effGpuRender) {
        regime = SM8550_CLPC_EDGE_REGIME_GPU_RENDER;
    }
    applyEdgeRegime(regime, in->gold_shed_active, numPsets);

    // 2. Dynamic Core Rotation on Gold (3-pset) or P (2-pset).
    applyCoreRotation(in, numPsets);

    // 3. Per-TG Cluster Preferences (E / Gold / Prime).
    applyTgPreferences(in, numPsets, in->dt_ns);

    // 4. Native iOS SFI background/utility throttling (driven by genuine WI, HID touch boost,
    // or active iOS AppleCLPC modes such as Game Mode / Camera Mode / Adaptive Power).
    // Suppress UI-only SFI during the first 90 s of boot so launch daemons initialize cleanly.
    const bool bootSfiGrace = (in->now_ns < 90000000000ULL) &&
                              (in->power_mode != SM8550_CLPC_PM_LOW_POWER) &&
                              (in->thermal_level < 2u) &&
                              !gameModeActive;
    const bool uiOrWiActive = !bootSfiGrace &&
                              ((__atomic_load_n(&gLastDomWiEff[SM8550_CLPC_DOMAIN_GOLD], __ATOMIC_RELAXED) >= 250u) ||
                               (in->hid_boost_active != 0u));
    uint64_t sfiWin = 0ULL, sfiBg = 0ULL, sfiUtil = 0ULL;
    sm8550_clpc_compute_sfi_ex(
        uiOrWiActive ? 1u : 0u, effGpuRender, in->thermal_level, in->power_mode,
        in->display_on ? 0u : 1u, bootSfiGrace ? 0u : modeMask, &sfiWin, &sfiBg, &sfiUtil);
    applySfiState(sfiWin, sfiBg, sfiUtil, in->dt_ns);
}

extern "C" void sm8550_clpc_gpu_telemetry(uint32_t gpu_busy_pm, uint32_t active, uint32_t submits_changed) {
    __atomic_store_n(&gGpuBusyPm, gpu_busy_pm, __ATOMIC_RELAXED);
    __atomic_store_n(&gGpuActive, active, __ATOMIC_RELAXED);
    if (submits_changed) {
        __atomic_store_n(&gGpuLastSubmitNs, nowNs(), __ATOMIC_RELEASE);
    }
}

extern "C" void sm8550_clpc_power_mode_notify(uint32_t mode) {
    __atomic_store_n(&gDomPowerMode, mode, __ATOMIC_RELEASE);
    // Keep AppleCLPCUserClient LPM bit mirrored when toggled via IOPMrootDomain or sysctl.
    if (__atomic_load_n(&gSyncingPowerMode, __ATOMIC_ACQUIRE) == 0u && gUcLock) {
        IOLockLock(gUcLock);
        if (mode == SM8550_CLPC_PM_LOW_POWER) {
            gUcModes.mode_mask |= SM8550_CLPC_MODE_BIT_LPM;
        } else {
            gUcModes.mode_mask &= ~SM8550_CLPC_MODE_BIT_LPM;
        }
        __atomic_store_n(&gClpcModeMask, gUcModes.mode_mask, __ATOMIC_RELEASE);
        IOLockUnlock(gUcLock);
    }
    if (gWakeGov) gWakeGov();
}

extern "C" uint32_t sm8550_clpc_mode_mask(void) {
    return __atomic_load_n(&gClpcModeMask, __ATOMIC_ACQUIRE);
}

extern "C" size_t sm8550_clpc_snapshot_text(char *out, size_t capacity) {
    if (!out || capacity == 0u) return 0u;
    if (!sm8550_clpc_is_active()) {
        int n = snprintf(out, capacity, "clpc=disabled\n");
        return (n > 0 && static_cast<size_t>(n) < capacity) ? static_cast<size_t>(n) : 0u;
    }

    uint64_t totCsw = 0ULL, totTim = 0ULL, totFast = 0ULL;
    for (unsigned c = 0u; c < SM8550_CLPC_CPUS; ++c) {
        totCsw += __atomic_load_n(&gCpu[c].csw_count, __ATOMIC_RELAXED);
        totTim += __atomic_load_n(&gCpu[c].timer_count, __ATOMIC_RELAXED);
        totFast += __atomic_load_n(&gCpu[c].fast_stepup_count, __ATOMIC_RELAXED);
    }
    const uint32_t pmuMask = &nuwa_pmuv3_status ? __atomic_load_n(&nuwa_pmuv3_status[0], __ATOMIC_RELAXED) : 0u;
    const uint32_t pmuVer = &nuwa_pmuv3_status ? __atomic_load_n(&nuwa_pmuv3_status[1], __ATOMIC_RELAXED) : 0u;
    const uint32_t pmuRst = &nuwa_pmuv3_status ? __atomic_load_n(&nuwa_pmuv3_status[3], __ATOMIC_RELAXED) : 0u;
    const uint32_t modeMask = __atomic_load_n(&gClpcModeMask, __ATOMIC_ACQUIRE);
    uint32_t ucCalls = 0u, ucSets = 0u;
    uint64_t gameOpt = 0ULL, sustOpt = 0ULL, budgetMw = 0ULL;
    if (gUcLock) {
        IOLockLock(gUcLock);
        ucCalls = gUcModes.calls;
        ucSets = gUcModes.set_calls;
        gameOpt = gUcModes.game_options;
        sustOpt = gUcModes.sustainable_options;
        budgetMw = gUcModes.power_budget_mw;
        IOLockUnlock(gUcLock);
    }

    int n = snprintf(out, capacity,
        "clpc=active npsets=%u regime=%u edge_pushes=%u tg_init=%u tg_deinit=%u tg_pref=%u\n"
        "callbacks csw=%llu timer=%llu fast_up=%llu wi=%u wi_ctl=%u/%u wi_over=%u lat_cb=%u dl_cb=%u\n"
        "pmuv3 mask=0x%x ver=%u resets=%u ipc_q10=%u,%u,%u\n"
        "effort util=%u,%u,%u wi=%u,%u,%u lat=%u,%u,%u iopc=%u,%u,%u gpu_dl=%u\n"
        "want_khz=%u,%u,%u rot=0x%llx/0x%llx(%u) sfi=%llu/%llu/%llu(%u) iopc_reg=%u dev=%u sub=%u end=%u\n"
        "apple_clpc_uc st=%d open=%u/%u deny=%u unsup=%u calls=%u/%u pid=%d mask=0x%x game=%u(0x%llx) sust=%u(0x%llx) lpm=%u ibl=%u cam=%u hip=%u budget=%llumW\n",
        activeClusterCount(),
        gAppliedRegime == 0xFFFFFFFFu ? 0u : gAppliedRegime,
        __atomic_load_n(&gEdgePushes, __ATOMIC_RELAXED),
        __atomic_load_n(&gTgInitCount, __ATOMIC_RELAXED),
        __atomic_load_n(&gTgDeinitCount, __ATOMIC_RELAXED),
        __atomic_load_n(&gTgPrefUpdates, __ATOMIC_RELAXED),
        static_cast<unsigned long long>(totCsw),
        static_cast<unsigned long long>(totTim),
        static_cast<unsigned long long>(totFast),
        __atomic_load_n(&gWiTotalNotifies, __ATOMIC_RELAXED),
        __atomic_load_n(&gWiStartCalls, __ATOMIC_RELAXED),
        __atomic_load_n(&gWiFinishCalls, __ATOMIC_RELAXED),
        __atomic_load_n(&gWiTotalOverruns, __ATOMIC_RELAXED),
        __atomic_load_n(&gLatCallbackCount, __ATOMIC_RELAXED),
        __atomic_load_n(&gDeadlinePassedCount, __ATOMIC_RELAXED),
        pmuMask, pmuVer, pmuRst,
        __atomic_load_n(&gLastDomIpcQ10[0], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomIpcQ10[1], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomIpcQ10[2], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomUtilEff[0], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomUtilEff[1], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomUtilEff[2], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomWiEff[0], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomWiEff[1], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomWiEff[2], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomLatEff[0], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomLatEff[1], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomLatEff[2], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomIopcEff[0], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomIopcEff[1], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomIopcEff[2], __ATOMIC_RELAXED),
        __atomic_load_n(&sheng_clpc_gpu_deadline_effort_pm, __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomWantKHz[0], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomWantKHz[1], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomWantKHz[2], __ATOMIC_RELAXED),
        static_cast<unsigned long long>(gAppliedRotPref),
        static_cast<unsigned long long>(gAppliedRotMig),
        __atomic_load_n(&gRotPushes, __ATOMIC_RELAXED),
        static_cast<unsigned long long>(gAppliedSfiWindowUs),
        static_cast<unsigned long long>(gAppliedSfiBgUs),
        static_cast<unsigned long long>(gAppliedSfiUtilUs),
        __atomic_load_n(&gSfiPushes, __ATOMIC_RELAXED),
        __atomic_load_n(&gIopcRegistered, __ATOMIC_RELAXED),
        __atomic_load_n(&gIopcDevices, __ATOMIC_RELAXED),
        __atomic_load_n(&gIopcSubmits, __ATOMIC_RELAXED),
        __atomic_load_n(&gIopcEnds, __ATOMIC_RELAXED),
        __atomic_load_n(&gUcState, __ATOMIC_ACQUIRE),
        __atomic_load_n(&gUcOpens, __ATOMIC_RELAXED),
        __atomic_load_n(&gUcCloses, __ATOMIC_RELAXED),
        __atomic_load_n(&gUcDenied, __ATOMIC_RELAXED),
        __atomic_load_n(&gUcUnsupported, __ATOMIC_RELAXED),
        ucCalls, ucSets,
        __atomic_load_n(&gUcLastPid, __ATOMIC_RELAXED),
        modeMask,
        (modeMask & SM8550_CLPC_MODE_BIT_GAME) ? 1u : 0u,
        static_cast<unsigned long long>(gameOpt),
        (modeMask & SM8550_CLPC_MODE_BIT_SUSTAINABLE) ? 1u : 0u,
        static_cast<unsigned long long>(sustOpt),
        (modeMask & SM8550_CLPC_MODE_BIT_LPM) ? 1u : 0u,
        (modeMask & SM8550_CLPC_MODE_BIT_IBL) ? 1u : 0u,
        (modeMask & SM8550_CLPC_MODE_BIT_CAMERA) ? 1u : 0u,
        (modeMask & SM8550_CLPC_MODE_BIT_HOT_IN_POCKET) ? 1u : 0u,
        static_cast<unsigned long long>(budgetMw));
    if (n <= 0) return 0u;
    return static_cast<size_t>(n) < capacity ? static_cast<size_t>(n) : (capacity - 1u);
}

extern "C" size_t sm8550_clpc_compact_line(char *out, size_t capacity) {
    if (!out || capacity == 0u) return 0u;
    if (!sm8550_clpc_is_active()) {
        int n = snprintf(out, capacity, "clpc=0");
        return (n > 0 && static_cast<size_t>(n) < capacity) ? static_cast<size_t>(n) : 0u;
    }
    int n = snprintf(out, capacity,
        "clpc=1 p=%u r=%u wi=%u ipc=%u/%u/%u sfi=%llu",
        activeClusterCount(),
        gAppliedRegime == 0xFFFFFFFFu ? 0u : gAppliedRegime,
        __atomic_load_n(&gWiTotalNotifies, __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomIpcQ10[0], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomIpcQ10[1], __ATOMIC_RELAXED),
        __atomic_load_n(&gLastDomIpcQ10[2], __ATOMIC_RELAXED),
        static_cast<unsigned long long>(gAppliedSfiBgUs / 1000ULL));
    if (n <= 0) return 0u;
    return static_cast<size_t>(n) < capacity ? static_cast<size_t>(n) : (capacity - 1u);
}
