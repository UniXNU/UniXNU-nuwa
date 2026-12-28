// SPDX-License-Identifier: BSD-2-Clause-Patent
// SpringBoard-only UI & display compatibility layer for Xiaomi 13 Pro (nuwa, 1440x3200 @3x)
// on iOS 27.0.1 (24A446 / V57AP).
//
// Active modules:
//   1. Native fullscreen for third-party apps (bypass SBApplication classic mode letterboxing).
//   2. Uniform display corner radius matching ADT (136/3 pt = 45.33 pt, continuous squircle ~207.9 px footprint).
//
// Boot-arg escape hatch: nuwa-ui-compat=0 disables injection in XNU kern_exec.c / mac_base.c.

#import <Foundation/Foundation.h>
#import <CoreGraphics/CoreGraphics.h>
#import <dispatch/dispatch.h>
#import <objc/message.h>
#import <objc/runtime.h>
#import <os/log.h>
#import <fcntl.h>
#include <dlfcn.h>
#import <stdarg.h>
#import <stdio.h>
#import <string.h>
#import <unistd.h>

static const char kNuwaLogPath[] = "/tmp/nuwa-ui-compat.log";
static const CGFloat kNuwaFallbackCornerRadius = (136.0 / 3.0);

static void nuwaLog(const char *fmt, ...) __printflike(1, 2);
static void nuwaLog(const char *fmt, ...) {
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) {
        return;
    }
    size_t len = (size_t)n < sizeof(buf) ? (size_t)n : sizeof(buf) - 1;
    int fd = open(kNuwaLogPath, O_WRONLY | O_CREAT | O_APPEND, 0644);
    if (fd >= 0) {
        (void)write(fd, buf, len);
        (void)write(fd, "\n", 1);
        close(fd);
    }
}

static BOOL nuwaSwizzleInstance(const char *className, const char *selName, IMP newImp, IMP *origOut, BOOL *guard) {
    if (*guard) {
        return YES;
    }
    Class cls = objc_getClass(className);
    if (cls == Nil) {
        return NO;
    }
    SEL sel = sel_registerName(selName);
    Method m = class_getInstanceMethod(cls, sel);
    if (m == NULL) {
        return NO;
    }
    *origOut = method_setImplementation(m, newImp);
    *guard = YES;
    nuwaLog("hooked -[%s %s] (orig=%p)", className, selName, (void *)*origOut);
    return YES;
}

static CGFloat nuwaGetCGFloat(id obj, const char *selName, CGFloat fallback) {
    if (obj == nil) {
        return fallback;
    }
    SEL sel = sel_registerName(selName);
    if (![obj respondsToSelector:sel]) {
        return fallback;
    }
    return ((CGFloat (*)(id, SEL))objc_msgSend)(obj, sel);
}

// ---------------------------------------------------------------------------
// Module 1: Third-party Apps Native Fullscreen (No Black Bars)
// ---------------------------------------------------------------------------
static BOOL gHookSBAppBypass = NO;
static IMP gOrigSBAppBypass = NULL;

static BOOL gHookSBAppClassicMode = NO;
static IMP gOrigSBAppClassicMode = NULL;

static BOOL gHookSBAppScaledFullScreen = NO;
static IMP gOrigSBAppScaledFullScreen = NULL;

static BOOL hook_SBApp_bypassesClassicMode(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return YES;
}

static NSInteger hook_SBApp_classicMode(id self, SEL _cmd) {
    NSInteger orig = gOrigSBAppClassicMode ? ((NSInteger (*)(id, SEL))gOrigSBAppClassicMode)(self, _cmd) : 0;
    return orig > 0 ? 0 : orig;
}

static BOOL hook_SBApp_isClassicAppScaledFullScreen(id self, SEL _cmd) {
    (void)self;
    (void)_cmd;
    return YES;
}

// ---------------------------------------------------------------------------
// Module 3: Carrier OTA activation alert suppression (iCloud/activation parity)
// ---------------------------------------------------------------------------
static BOOL gHookSBTelephonyProvisioning = NO;
static IMP gOrigSBTelephonyProvisioning = NULL;
static int gProvSuppressLogCount = 0;

static void hook_SBTelephony_provisioningUpdate(id self, SEL _cmd, int status, long slot) {
    const char *env = getenv("NUWA_SB_PROV_GUARD");
    BOOL guard = YES;
    if (env != NULL && (strcmp(env, "0") == 0 || strcmp(env, "false") == 0 || strcmp(env, "FALSE") == 0)) {
        guard = NO;
    }
    if (guard && (status == 0 || status == 1 || status == 2)) {
        if (__sync_add_and_fetch(&gProvSuppressLogCount, 1) <= 4) {
            nuwaLog("telephony-prov: suppressed _provisioningUpdateWithStatus:(%d) slot=%ld", status, slot);
        }
        return;
    }
    if (gOrigSBTelephonyProvisioning) {
        ((void (*)(id, SEL, int, long))gOrigSBTelephonyProvisioning)(self, _cmd, status, slot);
    }
}

// ---------------------------------------------------------------------------
// Module 2: Uniform Corner Radius (136/3 pt = 45.33 pt from ADT across Portrait/Landscape)
// ---------------------------------------------------------------------------
static BOOL gHookUIScreenCornerIgnoringZoom = NO;
static IMP gOrigUIScreenCornerIgnoringZoom = NULL;

static BOOL gHookFluidSwitcherCorner = NO;
static IMP gOrigFluidSwitcherCorner = NULL;

static BOOL gHookPlatformMetricsCorner = NO;
static IMP gOrigPlatformMetricsCorner = NULL;

static BOOL gHookPlatformMetricsCornerIgnoringZoom = NO;
static IMP gOrigPlatformMetricsCornerIgnoringZoom = NULL;

static CGFloat nuwaTargetCornerRadius(void) {
    @try {
        Class screenCls = objc_getClass("UIScreen");
        if (screenCls != Nil) {
            SEL mainSel = sel_registerName("mainScreen");
            if (class_getClassMethod(screenCls, mainSel) != NULL) {
                id mainScreen = ((id (*)(Class, SEL))objc_msgSend)(screenCls, mainSel);
                CGFloat r = nuwaGetCGFloat(mainScreen, "_displayCornerRadius", 0.0);
                if (r > 0.0 && r < 50.0) {
                    return r;
                }
            }
        }
    } @catch (id exc) {
        (void)exc;
    }
    return kNuwaFallbackCornerRadius;
}

static CGFloat hook_UIScreen_displayCornerRadiusIgnoringZoom(id self, SEL _cmd) {
    CGFloat r = nuwaGetCGFloat(self, "_displayCornerRadius", 0.0);
    if (r > 0.0) {
        return r;
    }
    return gOrigUIScreenCornerIgnoringZoom ? ((CGFloat (*)(id, SEL))gOrigUIScreenCornerIgnoringZoom)(self, _cmd) : kNuwaFallbackCornerRadius;
}

static CGFloat hook_SBFluidSwitcher_displayCornerRadius(id self, SEL _cmd) {
    CGFloat orig = gOrigFluidSwitcherCorner ? ((CGFloat (*)(id, SEL))gOrigFluidSwitcherCorner)(self, _cmd) : 0.0;
    return orig > 0.0 ? nuwaTargetCornerRadius() : orig;
}

static CGFloat hook_SBSAPlatformMetrics_displayCornerRadius(id self, SEL _cmd) {
    CGFloat orig = gOrigPlatformMetricsCorner ? ((CGFloat (*)(id, SEL))gOrigPlatformMetricsCorner)(self, _cmd) : 0.0;
    return orig > 0.0 ? nuwaTargetCornerRadius() : orig;
}

static CGFloat hook_SBSAPlatformMetrics_displayCornerRadiusIgnoringZoom(id self, SEL _cmd) {
    CGFloat orig = gOrigPlatformMetricsCornerIgnoringZoom ? ((CGFloat (*)(id, SEL))gOrigPlatformMetricsCornerIgnoringZoom)(self, _cmd) : 0.0;
    return orig > 0.0 ? nuwaTargetCornerRadius() : orig;
}


// ---------------------------------------------------------------------------
// Module 4: Status bar battery percentage startup stability
// ---------------------------------------------------------------------------
static BOOL gHookBSPlatformGasGauge = NO;
static IMP gOrigBSPlatformGasGauge = NULL;
static int gGasGaugeCallLog = 0;

static BOOL nuwaBatteryServicePresent(void) {
    static int present = 0;
    static int initialized = 0;
    static CFMutableDictionaryRef (*matching)(const char *);
    static int (*getMatching)(unsigned int, CFDictionaryRef, unsigned int *);
    static unsigned int (*next)(unsigned int);
    static int (*release)(unsigned int);
    if (present) {
        return YES;
    }
    if (!initialized) {
        initialized = 1;
        void *handle = dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", RTLD_NOW);
        if (handle) {
            matching = (CFMutableDictionaryRef (*)(const char *))dlsym(handle, "IOServiceMatching");
            getMatching = (int (*)(unsigned int, CFDictionaryRef, unsigned int *))dlsym(handle, "IOServiceGetMatchingServices");
            next = (unsigned int (*)(unsigned int))dlsym(handle, "IOIteratorNext");
            release = (int (*)(unsigned int))dlsym(handle, "IOObjectRelease");
        }
    }
    if (!matching || !getMatching || !next || !release) {
        return NO;
    }
    CFMutableDictionaryRef dict = matching("AppleSmartBattery");
    if (!dict) {
        return NO;
    }
    unsigned int iterator = 0;
    int kr = getMatching(0, dict, &iterator);
    BOOL found = NO;
    if (kr == 0 && iterator != 0) {
        unsigned int service = next(iterator);
        if (service != 0) {
            found = YES;
            release(service);
        }
        release(iterator);
    }
    if (found) {
        present = 1;
        nuwaLog("battery: AppleSmartBattery service present");
    }
    return found;
}

static BOOL hook_BSPlatform_hasGasGauge(id self, SEL _cmd) {
    BOOL raw = NO;
    if (gOrigBSPlatformGasGauge) {
        raw = ((BOOL (*)(id, SEL))gOrigBSPlatformGasGauge)(self, _cmd);
    }
    BOOL service = nuwaBatteryServicePresent();
    if (__sync_add_and_fetch(&gGasGaugeCallLog, 1) <= 6) {
        nuwaLog("battery: hasGasGauge raw=%d service=%d", raw ? 1 : 0, service ? 1 : 0);
    }
    return (raw || service) ? YES : NO;
}

static BOOL gHookShowBatteryPercentage = NO;
static IMP gOrigShowBatteryPercentage = NULL;
static int gShowBatteryPctLog = 0;

static BOOL nuwaUserDefaultsShowBatteryPercentage(void) {
    BOOL pref = NO;
    @try {
        Class stdCls = objc_getClass("NSUserDefaults");
        id std = stdCls ? ((id (*)(Class, SEL))objc_msgSend)(stdCls, sel_registerName("standardUserDefaults")) : nil;
        if (std) {
            pref = ((BOOL (*)(id, SEL, id))objc_msgSend)(std, sel_registerName("boolForKey:"), @"SBShowBatteryPercentage");
        }
    } @catch (id exc) {
        (void)exc;
    }
    return pref;
}

static BOOL hook_SBStatusBarDefaults_showBatteryPercentage(id self, SEL _cmd) {
    BOOL raw = NO;
    if (gOrigShowBatteryPercentage) {
        raw = ((BOOL (*)(id, SEL))gOrigShowBatteryPercentage)(self, _cmd);
    }
    BOOL pref = nuwaUserDefaultsShowBatteryPercentage();
    if (__sync_add_and_fetch(&gShowBatteryPctLog, 1) <= 8) {
        nuwaLog("battery: showBatteryPercentage raw=%d pref=%d", raw ? 1 : 0, pref ? 1 : 0);
    }
    return (raw || pref) ? YES : NO;
}

static BOOL gHookUpdateBatteryItems = NO;
static IMP gOrigUpdateBatteryItems = NULL;
static int gUpdateBatteryItemsLog = 0;

static void nuwaBatteryRefreshPoll(id target, SEL sel, int remaining) {
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(500 * NSEC_PER_MSEC)), dispatch_get_main_queue(), ^{
        id obj = target;
        if (obj == nil) {
            return;
        }
        if (nuwaBatteryServicePresent()) {
            dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(700 * NSEC_PER_MSEC)), dispatch_get_main_queue(), ^{
                id ready = target;
                if (ready && gOrigUpdateBatteryItems) {
                    ((void (*)(id, SEL))gOrigUpdateBatteryItems)(ready, sel);
                    nuwaLog("battery: service ready; refreshed updateBatteryItems");
                }
            });
            return;
        }
        if (remaining > 1) {
            nuwaBatteryRefreshPoll(target, sel, remaining - 1);
        } else {
            nuwaLog("battery: AppleSmartBattery absent after poll");
        }
    });
}

static void hook_SBStatusBarStateAggregator_updateBatteryItems(id self, SEL _cmd) {
    if (gOrigUpdateBatteryItems) {
        ((void (*)(id, SEL))gOrigUpdateBatteryItems)(self, _cmd);
    }
    if (__sync_add_and_fetch(&gUpdateBatteryItemsLog, 1) <= 6) {
        @try {
            Ivar iv = class_getInstanceVariable(object_getClass(self), "_statusBarDefaults");
            id defaults = iv ? object_getIvar(self, iv) : nil;
            BOOL rawShow = NO;
            if (defaults && gOrigShowBatteryPercentage) {
                rawShow = ((BOOL (*)(id, SEL))gOrigShowBatteryPercentage)(defaults, sel_registerName("showBatteryPercentage"));
            }
            BOOL pref = nuwaUserDefaultsShowBatteryPercentage();
            nuwaLog("battery: updateBatteryItems #%d defaults=%p rawShow=%d pref=%d", gUpdateBatteryItemsLog,
                    defaults, rawShow ? 1 : 0, pref ? 1 : 0);
        } @catch (id exc) {
            (void)exc;
        }
    }
    static dispatch_once_t refreshOnce;
    dispatch_once(&refreshOnce, ^{
        __weak id weakSelf = self;
        SEL sel = _cmd;
        dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(300 * NSEC_PER_MSEC)), dispatch_get_main_queue(), ^{
            id target = weakSelf;
            if (target) {
                nuwaBatteryRefreshPoll(target, sel, 60);
            }
        });
    });
}

static void nuwaLogBatteryState(const char *tag) {
    @try {
        BOOL pref = nuwaUserDefaultsShowBatteryPercentage();
        BOOL rawGas = YES;
        Class bpCls = objc_getClass("BSPlatform");
        if (bpCls) {
            id inst = ((id (*)(Class, SEL))objc_msgSend)(bpCls, sel_registerName("sharedInstance"));
            if (inst && gOrigBSPlatformGasGauge) {
                rawGas = ((BOOL (*)(id, SEL))gOrigBSPlatformGasGauge)(inst, sel_registerName("hasGasGauge"));
            }
        }
        BOOL rawShow = NO;
        BOOL hasShowMethod = NO;
        Class dcls = objc_getClass("SBStatusBarDefaults");
        if (dcls && gOrigShowBatteryPercentage) {
            Method m = class_getInstanceMethod(dcls, sel_registerName("showBatteryPercentage"));
            hasShowMethod = (m != NULL);
            if (hasShowMethod) {
                id d = ((id (*)(Class, SEL))objc_msgSend)(dcls, sel_registerName("alloc"));
                d = ((id (*)(id, SEL))objc_msgSend)(d, sel_registerName("init"));
                rawShow = ((BOOL (*)(id, SEL))gOrigShowBatteryPercentage)(d, sel_registerName("showBatteryPercentage"));
            }
        }
        CFPropertyListRef cf = CFPreferencesCopyAppValue(CFSTR("SBShowBatteryPercentage"), CFSTR("com.apple.springboard"));
        char desc[128] = "(nil)";
        if (cf) {
            CFStringRef d = CFCopyDescription(cf);
            if (d) {
                if (!CFStringGetCString(d, desc, sizeof(desc), kCFStringEncodingUTF8)) {
                    snprintf(desc, sizeof(desc), "(conv-fail)");
                }
                CFRelease(d);
            }
            CFRelease(cf);
        }
        BOOL service = nuwaBatteryServicePresent();
        nuwaLog("battery[%s]: pref=%d rawGas=%d service=%d hasShowMethod=%d rawShow=%d cfpref=%s",
                tag, pref ? 1 : 0, rawGas ? 1 : 0, service ? 1 : 0, hasShowMethod ? 1 : 0, rawShow ? 1 : 0, desc);
    } @catch (id exc) {
        nuwaLog("battery[%s]: exception %p", tag, (__bridge void *)exc);
    }
}

static void nuwaInstallBatteryHooks(const char *phase) {
    @try {
        BOOL a = nuwaSwizzleInstance("BSPlatform", "hasGasGauge",
                                     (IMP)hook_BSPlatform_hasGasGauge, &gOrigBSPlatformGasGauge, &gHookBSPlatformGasGauge);
        BOOL b = nuwaSwizzleInstance("SBStatusBarDefaults", "showBatteryPercentage",
                                     (IMP)hook_SBStatusBarDefaults_showBatteryPercentage, &gOrigShowBatteryPercentage, &gHookShowBatteryPercentage);
        BOOL c = nuwaSwizzleInstance("SBStatusBarStateAggregator", "_updateBatteryItems",
                                     (IMP)hook_SBStatusBarStateAggregator_updateBatteryItems, &gOrigUpdateBatteryItems, &gHookUpdateBatteryItems);
        nuwaLog("battery hooks(%s): gas=%d show=%d items=%d", phase, a, b, c);
    } @catch (id exc) {
        nuwaLog("battery hooks(%s): exception %p", phase, (__bridge void *)exc);
    }
}

static void nuwaInstallAllHooks(const char *phase) {
    @try {
        nuwaInstallBatteryHooks(phase);
        BOOL a = nuwaSwizzleInstance("SBApplication", "_bypassesClassicMode",
                                     (IMP)hook_SBApp_bypassesClassicMode, &gOrigSBAppBypass, &gHookSBAppBypass);
        BOOL b = nuwaSwizzleInstance("SBApplication", "_classicMode",
                                     (IMP)hook_SBApp_classicMode, &gOrigSBAppClassicMode, &gHookSBAppClassicMode);
        BOOL c = nuwaSwizzleInstance("SBApplication", "isClassicAppScaledWithAspectRatioCloseEnoughToBeTreatedAsFullScreen",
                                     (IMP)hook_SBApp_isClassicAppScaledFullScreen, &gOrigSBAppScaledFullScreen, &gHookSBAppScaledFullScreen);

        BOOL d = nuwaSwizzleInstance("UIScreen", "_displayCornerRadiusIgnoringZoom",
                                     (IMP)hook_UIScreen_displayCornerRadiusIgnoringZoom, &gOrigUIScreenCornerIgnoringZoom, &gHookUIScreenCornerIgnoringZoom);
        BOOL e = nuwaSwizzleInstance("SBFluidSwitcherViewController", "displayCornerRadius",
                                     (IMP)hook_SBFluidSwitcher_displayCornerRadius, &gOrigFluidSwitcherCorner, &gHookFluidSwitcherCorner);
        BOOL f = nuwaSwizzleInstance("SBSAPlatformMetricsContext", "displayCornerRadius",
                                     (IMP)hook_SBSAPlatformMetrics_displayCornerRadius, &gOrigPlatformMetricsCorner, &gHookPlatformMetricsCorner);
        BOOL g = nuwaSwizzleInstance("SBSAPlatformMetricsContext", "displayCornerRadiusIgnoringZoom",
                                     (IMP)hook_SBSAPlatformMetrics_displayCornerRadiusIgnoringZoom, &gOrigPlatformMetricsCornerIgnoringZoom, &gHookPlatformMetricsCornerIgnoringZoom);
        BOOL h = nuwaSwizzleInstance("SBTelephonyManager", "_provisioningUpdateWithStatus:slot:",
                                     (IMP)hook_SBTelephony_provisioningUpdate, &gOrigSBTelephonyProvisioning, &gHookSBTelephonyProvisioning);

        os_log(OS_LOG_DEFAULT, "[nuwa-ui-compat] install(%{public}s): SBApp=%d/%d/%d corner=%d/%d/%d/%d prov=%d targetRadius=%.2f",
               phase, a, b, c, d, e, f, g, h, nuwaTargetCornerRadius());
        nuwaLog("install(%s): SBApp=%d/%d/%d corner=%d/%d/%d/%d prov=%d targetRadius=%.2f",
                phase, a, b, c, d, e, f, g, h, nuwaTargetCornerRadius());
    } @catch (id exc) {
        nuwaLog("exception in install(%s): %p", phase, (__bridge void *)exc);
    }
}

__attribute__((constructor))
static void nuwaUICompatInit(void) {
    const char *prog = getprogname();
    if (prog == NULL || strcmp(prog, "SpringBoard") != 0) {
        return;
    }
    nuwaLog("loaded into %s (pid=%d)", prog, (int)getpid());
    nuwaInstallBatteryHooks("ctor");
    nuwaLogBatteryState("ctor");
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, (int64_t)(3.0 * NSEC_PER_SEC)), dispatch_get_main_queue(), ^{
        nuwaLogBatteryState("3s");
    });
    dispatch_async(dispatch_get_main_queue(), ^{
        nuwaInstallAllHooks("main");
    });
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 2 * NSEC_PER_SEC), dispatch_get_main_queue(), ^{
        nuwaInstallAllHooks("delayed-2s");
    });
}
