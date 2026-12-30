// SPDX-License-Identifier: BSD-2-Clause-Patent
// Xiaomi 13 (fuxi) diagnostic and UBWC scanout sysctl exports (aligned with UniXNU-sheng).
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/kauth.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <IOKit/IOLib.h>
#include "FuxiIcc.h"

#define BDE_DC __attribute__((section("__DATA_CONST,__const")))

SYSCTL_DECL(_hw);
SYSCTL_DECL(_kern);

extern volatile int32_t native_dpu9_ubwc_mode __attribute__((weak_import));
extern bool native_dpu_ubwc_ready(void) __attribute__((weak_import));
extern bool fuxi_board_clock_monotonic_active(void) __attribute__((weak_import));
extern int fuxi_board_clock_monotonic_usecs(uint64_t sample[2]) __attribute__((weak_import));
extern int boot_reset_bootloader(char *text, unsigned cap) __attribute__((weak_import));
extern int boot_reset_mark_bootloader(char *text, unsigned cap) __attribute__((weak_import));
extern void qcom_dpu9_fuxi_debug_snapshot(uint32_t out[14]) __attribute__((weak_import));
extern uint64_t qcom_dpu9_cmd_vblank_kernel_irq_count(void) __attribute__((weak_import));
extern volatile uint64_t native_legacy_c2_stats[8] __attribute__((weak_import));
extern volatile uint32_t sheng_power_mode __attribute__((weak_import));
extern volatile int32_t sheng_power_policy_stats[4] __attribute__((weak_import));
extern void sheng_power_policy_set_mode(uint32_t mode, int from_userspace) __attribute__((weak_import));
extern size_t sm8550_clpc_snapshot_text(char *out, size_t capacity) __attribute__((weak_import));
extern size_t sheng_cpufreq_snapshot_text(char *out, size_t capacity) __attribute__((weak_import));
extern size_t fuxi_mm_rail_text(char *out, size_t capacity) __attribute__((weak_import));
/* TMP_CAMDBG */
extern int qcom_camera_dbg_cmd(const char *cmd, char *out, uint32_t cap) __attribute__((weak_import));

static int unixnu_require_root(const struct sysctl_req *req) {
    if (!req->newptr) return 0;
    return kauth_cred_getuid(kauth_cred_get()) == 0 ? 0 : EPERM;
}

static int unixnu_dpu_ubwc_scanout SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    const bool ready = &native_dpu_ubwc_ready && native_dpu_ubwc_ready();
    int value = (ready && &native_dpu9_ubwc_mode)
        ? (int)__atomic_load_n(&native_dpu9_ubwc_mode, __ATOMIC_ACQUIRE)
        : 0;
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    const int auth = unixnu_require_root(req);
    if (auth) return auth;
    if (value < 0 || value > 2) return EINVAL;
    if (value && !ready) return ENOTSUP;
    if (!&native_dpu9_ubwc_mode) return ENOTSUP;
    __atomic_store_n(&native_dpu9_ubwc_mode, (int32_t)value, __ATOMIC_RELEASE);
    return 0;
}

static const char d_dpu_ubwc_scanout[] BDE_DC =
    "Enable DPU UBWC 4.0 direct scanout (0=off, 1=apps, 2=all)";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_dpu_ubwc_scanout,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            unixnu_dpu_ubwc_scanout, "I", d_dpu_ubwc_scanout);

static int unixnu_console_log SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    if (!req->newptr) return 0;
    const int auth = unixnu_require_root(req);
    if (auth) return auth;
    char buf[768];
    size_t len = req->newlen;
    if (len == 0) return 0;
    if (len >= sizeof(buf)) len = sizeof(buf) - 1;
    const int error = SYSCTL_IN(req, buf, len);
    if (error) return error;
    buf[len] = '\0';
    while (len > 0 && (buf[len - 1] == '\n' || buf[len - 1] == '\r')) {
        buf[--len] = '\0';
    }
    if (len > 0) printf("%s\n", buf);
    return 0;
}

static const char d_console_log[] BDE_DC =
    "Append root diagnostic line to kernel msgbuf";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_console_log,
            CTLTYPE_STRING | CTLFLAG_WR | CTLFLAG_LOCKED, NULL, 0,
            unixnu_console_log, "A", d_console_log);

// Monotonic clock sysctls expected by XNU clock_initialize_calendar, PerfPowerServices, locationd, and timed.
// Matches stock AppleDialogSPMIPMURTC OIDs (0x4914140..0x4914238): CTLFLAG_KERN on all 4 OIDs,
// 4-byte IU kern.monotonicclock, 8B/16B kern.monotonicclock_usecs, and RW+ANYBODY kern.monotoniclock_offset_usecs.
// Uses PMK8550 hardware RTC when board-clock!=0 is active, otherwise 1-us mach_continuous_time().
static int fuxi_read_monotonic_clock(uint64_t sample[2]) {
    if (&fuxi_board_clock_monotonic_active && fuxi_board_clock_monotonic_active() &&
        &fuxi_board_clock_monotonic_usecs) {
        return fuxi_board_clock_monotonic_usecs(sample);
    }
    const uint64_t cont = mach_continuous_time();
    const uint64_t abs_ticks = mach_absolute_time();
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(cont, &ns);
    sample[0] = ns / 1000ULL;
    sample[1] = abs_ticks;
    return 0;
}

static int fuxi_sysctl_monotonicclock SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    uint32_t secs = 0;
    if (req->oldptr != USER_ADDR_NULL) {
        uint64_t sample[2] = {0, 0};
        const int error = fuxi_read_monotonic_clock(sample);
        if (error) return error;
        secs = (uint32_t)(sample[0] / 1000000ULL);
    }
    return SYSCTL_OUT(req, &secs, sizeof(secs));
}

static int fuxi_sysctl_monotonicclock_usecs SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    uint64_t sample[2] = {0, 0};
    const size_t size = req->oldlen > sizeof(sample[0]) ? sizeof(sample) : sizeof(sample[0]);
    if (req->oldptr != USER_ADDR_NULL) {
        const int error = fuxi_read_monotonic_clock(sample);
        if (error) return error;
    }
    return SYSCTL_OUT(req, sample, size);
}

static int fuxi_sysctl_monotonicclock_rate_usecs SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    const uint64_t rate = (&fuxi_board_clock_monotonic_active && fuxi_board_clock_monotonic_active())
        ? 1000000ULL
        : 1ULL;
    return SYSCTL_OUT(req, &rate, sizeof(rate));
}

static int64_t fuxi_monotoniclock_offset_us;
static uint32_t fuxi_monotoniclock_offset_set;

static int fuxi_sysctl_monotoniclock_offset_usecs SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    int64_t offset = 0;
    if (req->oldptr != USER_ADDR_NULL) {
        if (__atomic_load_n(&fuxi_monotoniclock_offset_set, __ATOMIC_ACQUIRE)) {
            offset = __atomic_load_n(&fuxi_monotoniclock_offset_us, __ATOMIC_ACQUIRE);
        } else {
            uint64_t sample[2] = {0, 0};
            const int error = fuxi_read_monotonic_clock(sample);
            if (error) return error;
            clock_sec_t secs = 0;
            clock_usec_t usecs = 0;
            clock_get_calendar_microtime(&secs, &usecs);
            const int64_t cal_us = (int64_t)secs * 1000000LL + (int64_t)usecs;
            offset = cal_us - (int64_t)sample[0];
        }
    }
    int error = SYSCTL_OUT(req, &offset, sizeof(offset));
    if (error || req->newptr == USER_ADDR_NULL) return error;
    if (req->newlen != sizeof(offset)) return EINVAL;
    int64_t next_offset = 0;
    error = SYSCTL_IN(req, &next_offset, sizeof(next_offset));
    if (error) return error;
    __atomic_store_n(&fuxi_monotoniclock_offset_us, next_offset, __ATOMIC_RELEASE);
    __atomic_store_n(&fuxi_monotoniclock_offset_set, 1u, __ATOMIC_RELEASE);
    return 0;
}

static const char d_monotonicclock[] BDE_DC =
    "Monotonic clock seconds";
static const char d_monotonicclock_usecs[] BDE_DC =
    "Monotonic clock microseconds with optional Mach absolute time sample";
static const char d_monotonicclock_rate_usecs[] BDE_DC =
    "Monotonic clock resolution in microseconds";
static const char d_monotoniclock_offset_usecs[] BDE_DC =
    "Calendar minus monotonic clock offset in microseconds";

SYSCTL_PROC(_kern, OID_AUTO, monotonicclock,
            CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_KERN | CTLFLAG_LOCKED, NULL, 0,
            fuxi_sysctl_monotonicclock, "IU", d_monotonicclock);
SYSCTL_PROC(_kern, OID_AUTO, monotonicclock_usecs,
            CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_KERN | CTLFLAG_LOCKED, NULL, 0,
            fuxi_sysctl_monotonicclock_usecs, "Q", d_monotonicclock_usecs);
SYSCTL_PROC(_kern, OID_AUTO, monotonicclock_rate_usecs,
            CTLTYPE_QUAD | CTLFLAG_RD | CTLFLAG_KERN | CTLFLAG_LOCKED, NULL, 0,
            fuxi_sysctl_monotonicclock_rate_usecs, "Q", d_monotonicclock_rate_usecs);
SYSCTL_PROC(_kern, OID_AUTO, monotoniclock_offset_usecs,
            CTLTYPE_QUAD | CTLFLAG_RW | CTLFLAG_ANYBODY | CTLFLAG_KERN | CTLFLAG_LOCKED,
            NULL, 0, fuxi_sysctl_monotoniclock_offset_usecs, "Q",
            d_monotoniclock_offset_usecs);

static int unixnu_icc SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    enum { kTextBytes = 8192 };
    if (!&fuxi_icc_text) return ENOTSUP;
    if (!req->oldptr) {
        req->oldidx = kTextBytes;
        return 0;
    }
    char *text = (char *)IOMallocData(kTextBytes);
    if (!text) return ENOMEM;
    const size_t bytes = fuxi_icc_text(text, kTextBytes);
    const int error = bytes ? SYSCTL_OUT(req, text, bytes) : ENXIO;
    IOFreeData(text, kTextBytes);
    return error;
}

static const char d_icc[] BDE_DC =
    "Bus bandwidth clients and the votes of the bus clock managers";
SYSCTL_PROC(_kern, OID_AUTO, unixnu_icc,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
            unixnu_icc, "A", d_icc);

static int unixnu_mm SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char text[320];
    if (!&fuxi_mm_rail_text) return ENOTSUP;
    if (!req->oldptr) {
        req->oldidx = sizeof(text);
        return 0;
    }
    const size_t bytes = fuxi_mm_rail_text(text, sizeof(text));
    return bytes ? SYSCTL_OUT(req, text, bytes) : ENXIO;
}

static const char d_mm[] BDE_DC =
    "Multimedia rails, display core clock and display auto refresh";
SYSCTL_PROC(_kern, OID_AUTO, unixnu_mm,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
            unixnu_mm, "A", d_mm);

// Root-only bootloader reset control backed by BootReset.c (SM8550 PMK8550 SDAM48=0x02 + PSCI SYSTEM_RESET).
// Write 1 to mark SDAM48 and immediately reset into fastboot; write 2 to mark SDAM48 only.
static int unixnu_reboot_bootloader SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    int value = 0;
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    const int auth = unixnu_require_root(req);
    if (auth) return auth;
    char msg[128];
    msg[0] = '\0';
    if (value == 2) {
        if (!&boot_reset_mark_bootloader) return ENOTSUP;
        const int rc = boot_reset_mark_bootloader(msg, sizeof(msg));
        printf("[fuxi-reset] sysctl mark: %s (rc=%d)\n", msg, rc);
        return rc ? EIO : 0;
    }
    if (value != 1) return EINVAL;
    if (!&boot_reset_bootloader) return ENOTSUP;
    const int rc = boot_reset_bootloader(msg, sizeof(msg));
    printf("[fuxi-reset] sysctl bootloader: %s (rc=%d)\n", msg, rc);
    return rc ? EIO : 0;
}

static const char d_reboot_bootloader[] BDE_DC =
    "Reboot into fastboot via PMK8550 SDAM48 (1=mark+reset, 2=mark only)";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_reboot_bootloader,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            unixnu_reboot_bootloader, "I", d_reboot_bootloader);

static int unixnu_promotion_diag SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    uint32_t snap[14] = {0};
    if (&qcom_dpu9_fuxi_debug_snapshot) qcom_dpu9_fuxi_debug_snapshot(snap);
    const uint64_t vb_irq = (&qcom_dpu9_cmd_vblank_kernel_irq_count)
        ? qcom_dpu9_cmd_vblank_kernel_irq_count() : 0ULL;
    unsigned promo = 0;
    PE_parse_boot_argn("promotion", &promo, sizeof(promo));
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_continuous_time(), &ns);
    char buf[256];
    const uint64_t c0 = &native_legacy_c2_stats ? native_legacy_c2_stats[0] : 0ULL;
    const uint64_t c1 = &native_legacy_c2_stats ? native_legacy_c2_stats[1] : 0ULL;
    const uint64_t c3 = &native_legacy_c2_stats ? native_legacy_c2_stats[3] : 0ULL;
    const uint64_t c5 = &native_legacy_c2_stats ? native_legacy_c2_stats[5] : 0ULL;
    const uint64_t c6 = &native_legacy_c2_stats ? native_legacy_c2_stats[6] : 0ULL;
    snprintf(buf, sizeof(buf),
             "promo=%u presents=%u latches=%u fast=%u ar=0x%x te_cnt=%u te_en=%u cs=%u vb_irq=%llu ct_us=%llu c2=%llu,%llu,%llu,%llu,%llu",
             promo, snap[9], snap[11], snap[10], snap[2], snap[3], snap[4], snap[5],
             (unsigned long long)vb_irq, (unsigned long long)(ns / 1000ULL),
             (unsigned long long)c0, (unsigned long long)c1, (unsigned long long)c3,
             (unsigned long long)c5, (unsigned long long)c6);
    return sysctl_handle_string(oidp, buf, sizeof(buf), req);
}

static const char d_promotion_diag[] BDE_DC =
    "Read-only ProMotion and DPU9 scanout live counters";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_promotion_diag,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
            unixnu_promotion_diag, "A", d_promotion_diag);

static int unixnu_power_mode SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    int value = &sheng_power_mode
        ? (int)__atomic_load_n(&sheng_power_mode, __ATOMIC_ACQUIRE)
        : 0;
    const int error = sysctl_handle_int(oidp, &value, 0, req);
    if (error || !req->newptr) return error;
    const int auth = unixnu_require_root(req);
    if (auth) return auth;
    if (value < 0 || value > 2) return EINVAL;
    if (&sheng_power_policy_set_mode) {
        sheng_power_policy_set_mode((uint32_t)value, 1);
        return 0;
    }
    if (!&sheng_power_mode) return ENOTSUP;
    __atomic_store_n(&sheng_power_mode, (uint32_t)value, __ATOMIC_RELEASE);
    return 0;
}

static const char d_power_mode[] BDE_DC =
    "Platform power mode (0=auto, 1=low_power, 2=high_power)";
SYSCTL_PROC(_kern, OID_AUTO, unixnu_power_mode,
            CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            unixnu_power_mode, "I", d_power_mode);

static int unixnu_clpc_diag SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    char buf[2048];
    size_t pos = 0;
    buf[0] = '\0';

    if (&sm8550_clpc_snapshot_text) {
        (void)sm8550_clpc_snapshot_text(buf + pos, sizeof(buf) - pos);
        buf[sizeof(buf) - 1] = '\0';
        pos += strnlen(buf + pos, sizeof(buf) - 1 - pos);
    }
    if (pos == 0) {
        const int n = snprintf(buf, sizeof(buf), "clpc=unavailable\n");
        if (n > 0) pos = (size_t)n < sizeof(buf) ? (size_t)n : sizeof(buf) - 1;
    } else if (pos < sizeof(buf) - 1 && buf[pos - 1] != '\n') {
        buf[pos++] = '\n';
        buf[pos] = '\0';
    }

    if (pos < sizeof(buf) - 1) {
        const uint32_t pm = &sheng_power_mode
            ? __atomic_load_n(&sheng_power_mode, __ATOMIC_ACQUIRE)
            : 0u;
        const int32_t s0 = &sheng_power_policy_stats
            ? __atomic_load_n(&sheng_power_policy_stats[0], __ATOMIC_ACQUIRE) : 0;
        const int32_t s1 = &sheng_power_policy_stats
            ? __atomic_load_n(&sheng_power_policy_stats[1], __ATOMIC_ACQUIRE) : 0;
        const int32_t s2 = &sheng_power_policy_stats
            ? __atomic_load_n(&sheng_power_policy_stats[2], __ATOMIC_ACQUIRE) : 0;
        const int32_t s3 = &sheng_power_policy_stats
            ? __atomic_load_n(&sheng_power_policy_stats[3], __ATOMIC_ACQUIRE) : 0;
        const int n = snprintf(buf + pos, sizeof(buf) - pos,
                               "pm_policy mode=%u stage=%d cb=%d usr=%d ac=%d\n",
                               pm, s0, s1, s2, s3);
        if (n > 0) {
            const size_t avail = sizeof(buf) - 1 - pos;
            pos += (size_t)n < avail ? (size_t)n : avail;
        }
    }

    if (&sheng_cpufreq_snapshot_text && pos < sizeof(buf) - 1) {
        (void)sheng_cpufreq_snapshot_text(buf + pos, sizeof(buf) - pos);
        buf[sizeof(buf) - 1] = '\0';
        pos += strnlen(buf + pos, sizeof(buf) - 1 - pos);
    }

    return SYSCTL_OUT(req, buf, pos + 1);
}

static const char d_clpc_diag[] BDE_DC =
    "Read-only SM8550 CLPC, power policy, and CPUFreq diagnostics";
SYSCTL_PROC(_hw, OID_AUTO, unixnu_clpc_diag,
            CTLTYPE_STRING | CTLFLAG_RD | CTLFLAG_LOCKED, NULL, 0,
            unixnu_clpc_diag, "A", d_clpc_diag);
/* TMP_CAMDBG: temporary live camera MMIO/bisect debug sysctl (removed after bring-up) */
static int unixnu_fuxi_cam_dbg SYSCTL_HANDLER_ARGS {
#pragma unused(oidp, arg1, arg2)
    const int auth = unixnu_require_root(req);
    if (auth) return auth;
    if (!&qcom_camera_dbg_cmd) return ENOTSUP;
    char in[512];
    in[0] = '\0';
    if (req->newptr && req->newlen > 0) {
        size_t n = req->newlen;
        if (n >= sizeof(in)) n = sizeof(in) - 1;
        const int err = SYSCTL_IN(req, in, n);
        if (err) return err;
        in[n] = '\0';
    }
    char out[1536];
    out[0] = '\0';
    (void)qcom_camera_dbg_cmd(in, out, (uint32_t)sizeof(out));
    const size_t olen = strlen(out) + 1;
    if (!req->oldptr) {
        req->oldidx = olen;
        return 0;
    }
    const size_t copy = olen < req->oldlen ? olen : req->oldlen;
    return SYSCTL_OUT(req, out, copy);
}

static const char d_fuxi_cam_dbg[] BDE_DC =
    "TMP_CAMDBG live camera MMIO/PERF/bisect debug command";
SYSCTL_PROC(_hw, OID_AUTO, fuxi_cam_dbg,
            CTLTYPE_STRING | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0,
            unixnu_fuxi_cam_dbg, "A", d_fuxi_cam_dbg);
