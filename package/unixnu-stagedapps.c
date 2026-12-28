// SPDX-License-Identifier: MIT
// Install the OS volume's staged system apps into the persistent Data volume with
// iOS's own SystemAppMigrator, then mark the persisted LaunchServices store reusable.
//
// The kernel (boot-arg staged-apps=1) copies /private/var/staged_system_apps from the
// sealed OS volume into Data once, before launchd starts. This daemon runs Apple's
// com.apple.migrationpluginwrapper -> SystemAppMigrator.migrator in its native mobile
// role so installcoordinationd/installd install and register the apps under
// /private/var/containers/Bundle/Application. Once they are installed, lsd rebuilds the
// LaunchServices store; after lsd is idle the store is force-saved and flushed, and the
// ready marker lets the kernel keep the store on later boots.
#include <Block.h>
#include <dirent.h>
#include <dlfcn.h>
#include <errno.h>
#include <fcntl.h>
#include <limits.h>
#include <mach/mach_time.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <sys/sysctl.h>
#include <sys/types.h>
#include <time.h>
#include <unistd.h>
#include <objc/message.h>
#include <objc/runtime.h>

#define STAGED_COPY_MARKER "/private/var/db/.sheng-staged-apps"
#define STAGED_DIR "/private/var/staged_system_apps"
#define INSTALLED_MARKER "/private/var/ngpu/system-apps-installed"
#define LS_READY_MARKER "/private/var/ngpu/ls-store-ready-v2"
#define DAEMON_LOG "/private/var/ngpu/stagedapps.log"
#define PLUGIN_PATH "/System/Library/DataClassMigrators/SystemAppMigrator.migrator"
#define PLUGIN_ID "com.apple.MobileInstallation.SystemAppMigrator"
#define INSTALL_TIMEOUT 1200
#define LS_IDLE_TARGET 6

#define FX_PROC_PIDTASKINFO 4
struct fx_proc_taskinfo {
    uint64_t pti_virtual_size;
    uint64_t pti_resident_size;
    uint64_t pti_total_user;
    uint64_t pti_total_system;
    uint64_t pti_threads_user;
    uint64_t pti_threads_system;
    int32_t pti_policy;
    int32_t pti_faults;
    int32_t pti_pageins;
    int32_t pti_cow_faults;
    int32_t pti_messages_sent;
    int32_t pti_messages_received;
    int32_t pti_syscalls_mach;
    int32_t pti_syscalls_unix;
    int32_t pti_csw;
    int32_t pti_threadnum;
    int32_t pti_numrunning;
    int32_t pti_priority;
};
extern int proc_pidinfo(int pid, int flavor, uint64_t arg, void *buffer, int buffersize);

static volatile sig_atomic_t plugin_done;

static void
logmsg(const char *fmt, ...)
{
    FILE *f = fopen(DAEMON_LOG, "a");
    if (f == NULL) {
        return;
    }
    time_t now = time(NULL);
    struct tm tm;
    localtime_r(&now, &tm);
    fprintf(f, "%04d-%02d-%02dT%02d:%02d:%02d ", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday,
        tm.tm_hour, tm.tm_min, tm.tm_sec);
    va_list ap;
    va_start(ap, fmt);
    vfprintf(f, fmt, ap);
    va_end(ap);
    fputc('\n', f);
    fclose(f);
}

static int
fullsync_fd(int fd)
{
#ifdef F_FULLFSYNC
    if (fcntl(fd, F_FULLFSYNC, 0) == 0) {
        return 0;
    }
#endif
    return fsync(fd);
}

static void
fullsync_path(const char *path)
{
    int fd = open(path, O_RDONLY);
    if (fd < 0) {
        fd = open(path, O_WRONLY);
    }
    if (fd >= 0) {
        (void)fullsync_fd(fd);
        close(fd);
    }
}

static void
fullsync_tree(const char *path, int depth)
{
    struct stat st;
    if (lstat(path, &st) != 0) {
        return;
    }
    if (S_ISDIR(st.st_mode)) {
        if (depth > 2) {
            return;
        }
        DIR *d = opendir(path);
        if (d == NULL) {
            return;
        }
        struct dirent *de;
        while ((de = readdir(d)) != NULL) {
            if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0) {
                continue;
            }
            char child[PATH_MAX];
            int n = snprintf(child, sizeof(child), "%s/%s", path, de->d_name);
            if (n > 0 && (size_t)n < sizeof(child)) {
                fullsync_tree(child, depth + 1);
            }
        }
        closedir(d);
        fullsync_path(path);
    } else {
        fullsync_path(path);
    }
}

static int
write_marker(const char *marker)
{
    char tmp[PATH_MAX];
    int n = snprintf(tmp, sizeof(tmp), "%s.tmp", marker);
    if (n <= 0 || (size_t)n >= sizeof(tmp)) {
        return -1;
    }
    int fd = open(tmp, O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) {
        logmsg("open %s failed errno=%d", tmp, errno);
        return -1;
    }
    static const char body[] = "ready\n";
    ssize_t written = write(fd, body, sizeof(body) - 1);
    int ok = (written == (ssize_t)(sizeof(body) - 1)) && fullsync_fd(fd) == 0;
    close(fd);
    if (!ok) {
        unlink(tmp);
        logmsg("write %s failed errno=%d", tmp, errno);
        return -1;
    }
    if (rename(tmp, marker) != 0) {
        unlink(tmp);
        logmsg("rename %s failed errno=%d", marker, errno);
        return -1;
    }
    fullsync_path("/private/var/ngpu");
    logmsg("marker written: %s", marker);
    return 0;
}

static int
proc_lookup(const char *want, uint64_t *cpu_ms)
{
    int mib[4] = {CTL_KERN, KERN_PROC, KERN_PROC_ALL, 0};
    size_t sz = 0;
    if (cpu_ms != NULL) {
        *cpu_ms = UINT64_MAX;
    }
    if (sysctl(mib, 4, NULL, &sz, NULL, 0) != 0) {
        return 0;
    }
    sz += sz / 4 + 4096;
    struct kinfo_proc *procs = (struct kinfo_proc *)malloc(sz);
    if (procs == NULL) {
        return 0;
    }
    if (sysctl(mib, 4, procs, &sz, NULL, 0) != 0) {
        free(procs);
        return 0;
    }
    mach_timebase_info_data_t tb = {0, 0};
    mach_timebase_info(&tb);
    int found = 0;
    size_t count = sz / sizeof(struct kinfo_proc);
    for (size_t i = 0; i < count; ++i) {
        char comm[sizeof(procs[i].kp_proc.p_comm) + 1];
        memcpy(comm, procs[i].kp_proc.p_comm, sizeof(procs[i].kp_proc.p_comm));
        comm[sizeof(procs[i].kp_proc.p_comm)] = '\0';
        if (strcmp(comm, want) != 0) {
            continue;
        }
        found = 1;
        if (cpu_ms != NULL && procs[i].kp_proc.p_pid > 0) {
            struct fx_proc_taskinfo ti;
            memset(&ti, 0, sizeof(ti));
            if (proc_pidinfo(procs[i].kp_proc.p_pid, FX_PROC_PIDTASKINFO, 0, &ti, (int)sizeof(ti)) == (int)sizeof(ti)) {
                uint64_t total = ti.pti_total_user + ti.pti_total_system;
                *cpu_ms = tb.denom > 0
                    ? (uint64_t)(((__uint128_t)total * tb.numer) / tb.denom / 1000000ULL)
                    : total / 1000000ULL;
            }
        }
        break;
    }
    free(procs);
    return found;
}

static int
count_staged_apps(void)
{
    DIR *d = opendir(STAGED_DIR);
    if (d == NULL) {
        return errno == ENOENT ? 0 : -1;
    }
    int n = 0;
    struct dirent *de;
    while ((de = readdir(d)) != NULL) {
        if (strcmp(de->d_name, ".") != 0 && strcmp(de->d_name, "..") != 0) {
            n++;
        }
    }
    closedir(d);
    return n;
}

static int
probe_installed_apps(void)
{
    static const char *const ids[] = {
        "com.apple.mobilesafari",
        "com.apple.weather",
        "com.apple.AppStore",
        "com.apple.mobileslideshow",
    };
    static const char prefix[] = "/private/var/containers/Bundle/Application/";
    Class rec_class = objc_getClass("LSApplicationRecord");
    Class string_class = objc_getClass("NSString");
    if (rec_class == Nil || string_class == Nil) {
        return 0;
    }
    SEL string_sel = sel_registerName("stringWithUTF8String:");
    SEL alloc_sel = sel_registerName("alloc");
    SEL init_sel = sel_registerName("initWithBundleIdentifier:allowPlaceholder:error:");
    SEL responds_sel = sel_registerName("respondsToSelector:");
    SEL bundle_url_sel = sel_registerName("URL");
    SEL path_sel = sel_registerName("path");
    SEL utf8_sel = sel_registerName("UTF8String");
    int ready = 1;
    for (size_t i = 0; i < sizeof(ids) / sizeof(ids[0]); ++i) {
        id bid = ((id (*)(id, SEL, const char *))objc_msgSend)((id)string_class, string_sel, ids[i]);
        id record_alloc = ((id (*)(id, SEL))objc_msgSend)((id)rec_class, alloc_sel);
        id error = nil;
        id record = ((id (*)(id, SEL, id, BOOL, id *))objc_msgSend)(record_alloc, init_sel, bid, NO, &error);
        if (record == nil) {
            ready = 0;
            continue;
        }
        BOOL responds = ((BOOL (*)(id, SEL, SEL))objc_msgSend)(record, responds_sel, bundle_url_sel);
        if (!responds) {
            ready = 0;
            continue;
        }
        id url = ((id (*)(id, SEL))objc_msgSend)(record, bundle_url_sel);
        id path = url != nil ? ((id (*)(id, SEL))objc_msgSend)(url, path_sel) : nil;
        const char *p = path != nil ? ((const char *(*)(id, SEL))objc_msgSend)(path, utf8_sel) : NULL;
        if (p == NULL || strncmp(p, prefix, sizeof(prefix) - 1) != 0) {
            ready = 0;
        }
    }
    return ready;
}

static int
force_ls_save(void)
{
    Class workspace_class = (Class)objc_getClass("LSApplicationWorkspace");
    if (workspace_class == Nil) {
        logmsg("LSApplicationWorkspace class missing");
        return -1;
    }
    id workspace = ((id (*)(id, SEL))objc_msgSend)((id)workspace_class, sel_registerName("defaultWorkspace"));
    if (workspace == nil) {
        logmsg("LSApplicationWorkspace defaultWorkspace nil");
        return -2;
    }
    SEL save_sel = sel_registerName("forceDatabaseSaveForTestingWithError:");
    if (!class_respondsToSelector(workspace_class, save_sel)) {
        logmsg("forceDatabaseSaveForTestingWithError: unavailable");
        return -3;
    }
    id error = nil;
    BOOL ok = ((BOOL (*)(id, SEL, id *))objc_msgSend)(workspace, save_sel, &error);
    if (!ok) {
        const char *desc = "unknown";
        if (error != nil) {
            SEL desc_sel = sel_registerName("description");
            BOOL responds = ((BOOL (*)(id, SEL, SEL))objc_msgSend)(error,
                sel_registerName("respondsToSelector:"), desc_sel);
            if (responds) {
                id text = ((id (*)(id, SEL))objc_msgSend)(error, desc_sel);
                if (text != nil) {
                    const char *s = ((const char *(*)(id, SEL))objc_msgSend)(text, sel_registerName("UTF8String"));
                    if (s != NULL) {
                        desc = s;
                    }
                }
            }
        }
        logmsg("forceDatabaseSave failed: %s", desc);
        return -4;
    }
    logmsg("forceDatabaseSave succeeded");
    return 0;
}

static void
flush_ls_store(void)
{
    static const char *const parents[] = {
        "/private/var/mobile/Containers/Data/InternalDaemon",
        "/private/var/containers/Data/InternalDaemon",
        "/private/var/containers/Data/System",
    };
    static const char prefix[] = "com.apple.LaunchServices-";
    int files = 0;
    for (size_t k = 0; k < sizeof(parents) / sizeof(parents[0]); ++k) {
        DIR *d = opendir(parents[k]);
        if (d == NULL) {
            continue;
        }
        struct dirent *de;
        while ((de = readdir(d)) != NULL) {
            if (strcmp(de->d_name, ".") == 0 || strcmp(de->d_name, "..") == 0) {
                continue;
            }
            char cache[PATH_MAX];
            int n = snprintf(cache, sizeof(cache), "%s/%s/Library/Caches", parents[k], de->d_name);
            if (n <= 0 || (size_t)n >= sizeof(cache)) {
                continue;
            }
            DIR *cd = opendir(cache);
            if (cd == NULL) {
                continue;
            }
            struct dirent *ce;
            while ((ce = readdir(cd)) != NULL) {
                if (strncmp(ce->d_name, prefix, sizeof(prefix) - 1) != 0 &&
                    strstr(ce->d_name, ".csstore") == NULL) {
                    continue;
                }
                char full[PATH_MAX];
                int m = snprintf(full, sizeof(full), "%s/%s", cache, ce->d_name);
                if (m > 0 && (size_t)m < sizeof(full)) {
                    fullsync_tree(full, 0);
                    files++;
                }
            }
            closedir(cd);
            fullsync_path(cache);
        }
        closedir(d);
        fullsync_path(parents[k]);
    }
    sync();
    usleep(500000);
    sync();
    logmsg("flushed LaunchServices cache entries=%d", files);
}

static int
run_system_app_migrator_once(void)
{
    void *framework = dlopen("/System/Library/PrivateFrameworks/DataMigration.framework/DataMigration",
        RTLD_NOW | RTLD_GLOBAL);
    if (framework == NULL) {
        logmsg("dlopen DataMigration failed: %s", dlerror());
        return -1;
    }
    Class conn_class = objc_getClass("DMMigrationPluginWrapperConnection");
    Class param_class = objc_getClass("DMPluginParameters");
    Class dict_class = objc_getClass("NSDictionary");
    Class string_class = objc_getClass("NSString");
    if (conn_class == Nil || param_class == Nil || dict_class == Nil || string_class == Nil) {
        logmsg("DataMigration classes missing");
        return -2;
    }
    id conn = ((id (*)(id, SEL))objc_msgSend)((id)conn_class, sel_registerName("alloc"));
    conn = ((id (*)(id, SEL))objc_msgSend)(conn, sel_registerName("init"));
    if (conn == nil) {
        logmsg("DMMigrationPluginWrapperConnection init failed");
        return -3;
    }
    ((void (*)(id, SEL))objc_msgSend)(conn, sel_registerName("resume"));
    id empty = ((id (*)(id, SEL))objc_msgSend)((id)dict_class, sel_registerName("dictionary"));
    id params = ((id (*)(id, SEL))objc_msgSend)((id)param_class, sel_registerName("alloc"));
    params = ((id (*)(id, SEL, id, id))objc_msgSend)(params,
        sel_registerName("initWithDispositionSupersetOfContext:backupDeviceUUID:"), empty, nil);
    if (params == nil) {
        logmsg("DMPluginParameters init failed");
        ((void (*)(id, SEL))objc_msgSend)(conn, sel_registerName("invalidate"));
        return -4;
    }
    SEL string_sel = sel_registerName("stringWithUTF8String:");
    id plugin_path = ((id (*)(id, SEL, const char *))objc_msgSend)((id)string_class, string_sel, PLUGIN_PATH);
    id plugin_id = ((id (*)(id, SEL, const char *))objc_msgSend)((id)string_class, string_sel, PLUGIN_ID);
    plugin_done = 0;
    void (^stack_done)(void) = ^{ plugin_done = 1; };
    void (^done)(void) = (void (^)(void))Block_copy(stack_done);
    ((void (*)(id, SEL, id, id, id, void (^)(void)))objc_msgSend)(conn,
        sel_registerName("runPluginAtPath:withIdentifier:parameters:completion:"), plugin_path, plugin_id, params, done);
    for (int waited = 0; waited < INSTALL_TIMEOUT && !plugin_done; ++waited) {
        sleep(1);
        if (waited % 30 == 29) {
            logmsg("SystemAppMigrator running: %ds staged=%d probe=%d", waited + 1,
                count_staged_apps(), probe_installed_apps());
        }
    }
    ((void (*)(id, SEL))objc_msgSend)(conn, sel_registerName("invalidate"));
    if (!plugin_done) {
        logmsg("SystemAppMigrator timed out after %ds", INSTALL_TIMEOUT);
        return -5;
    }
    logmsg("SystemAppMigrator completion delivered");
    return 0;
}

static void
install_staged_apps(void)
{
    int staged = -1;
    for (int i = 0; i < 60; ++i) {
        if (access(INSTALLED_MARKER, R_OK) == 0) {
            return;
        }
        staged = count_staged_apps();
        if (staged > 0 || access(STAGED_COPY_MARKER, R_OK) == 0) {
            break;
        }
        sleep(1);
    }
    if (access(INSTALLED_MARKER, R_OK) == 0) {
        return;
    }
    staged = count_staged_apps();
    if (staged > 0) {
        logmsg("staged apps present: %d entries", staged);
        sleep(2);
        int installed = 0;
        for (int attempt = 1; attempt <= 3; ++attempt) {
            logmsg("starting SystemAppMigrator (attempt %d)", attempt);
            int rc = run_system_app_migrator_once();
            staged = count_staged_apps();
            installed = probe_installed_apps();
            logmsg("attempt %d rc=%d staged=%d installed_probe=%d", attempt, rc, staged, installed);
            if (installed && staged <= 0) {
                break;
            }
            sleep(10);
        }
        if (installed) {
            write_marker(INSTALLED_MARKER);
            logmsg("staged system apps installed");
        } else {
            logmsg("staged system app installation not verified");
            if (staged == 0 && access(STAGED_DIR, F_OK) != 0 && access(STAGED_COPY_MARKER, R_OK) == 0) {
                unlink(STAGED_COPY_MARKER);
                logmsg("removed kernel staged copy marker for retry on next boot");
            }
        }
    } else if (staged == 0) {
        if (probe_installed_apps()) {
            write_marker(INSTALLED_MARKER);
            logmsg("staged apps already installed");
        } else if (access(STAGED_COPY_MARKER, R_OK) == 0) {
            unlink(STAGED_COPY_MARKER);
            logmsg("staged dir empty but apps missing; removed copy marker for retry");
        }
    } else {
        logmsg("staged apps directory unavailable (errno=%d)", errno);
    }
}

int
main(void)
{
    logmsg("start");
    install_staged_apps();
    if (access(LS_READY_MARKER, R_OK) == 0) {
        logmsg("warm boot marker present");
        return 0;
    }
    if (!probe_installed_apps()) {
        logmsg("installed system apps not ready; leaving LaunchServices store for next boot");
        return 0;
    }
    logmsg("waiting for lsd to settle");
    uint64_t previous = UINT64_MAX;
    int stable = 0;
    int unknown = 0;
    for (int elapsed = 0; elapsed < 600; elapsed += 5) {
        sleep(5);
        uint64_t cpu = UINT64_MAX;
        int found = proc_lookup("lsd", &cpu);
        if (!found || cpu == UINT64_MAX) {
            previous = UINT64_MAX;
            stable = 0;
            if (++unknown >= 24) {
                logmsg("lsd cpu unavailable; aborting without marker");
                return 0;
            }
            continue;
        }
        unknown = 0;
        if (cpu >= 500 && previous != UINT64_MAX && cpu >= previous && cpu - previous <= 50) {
            stable++;
        } else {
            stable = 0;
        }
        previous = cpu;
        if ((elapsed % 15) == 0) {
            logmsg("lsd cpu_ms=%llu stable=%d probe=%d", (unsigned long long)cpu, stable, probe_installed_apps());
        }
        if (stable >= LS_IDLE_TARGET && probe_installed_apps()) {
            logmsg("lsd idle at cpu_ms=%llu; forcing LaunchServices save", (unsigned long long)cpu);
            if (force_ls_save() != 0) {
                return 1;
            }
            sleep(2);
            flush_ls_store();
            return write_marker(LS_READY_MARKER) == 0 ? 0 : 1;
        }
    }
    logmsg("timeout waiting for lsd idle; no marker");
    return 0;
}
