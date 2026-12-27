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

static void nuwaInstallAllHooks(const char *phase) {
    @try {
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

        os_log(OS_LOG_DEFAULT, "[nuwa-ui-compat] install(%{public}s): SBApp=%d/%d/%d corner=%d/%d/%d/%d targetRadius=%.2f",
               phase, a, b, c, d, e, f, g, nuwaTargetCornerRadius());
        nuwaLog("install(%s): SBApp=%d/%d/%d corner=%d/%d/%d/%d targetRadius=%.2f",
                phase, a, b, c, d, e, f, g, nuwaTargetCornerRadius());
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
    dispatch_async(dispatch_get_main_queue(), ^{
        nuwaInstallAllHooks("main");
    });
    dispatch_after(dispatch_time(DISPATCH_TIME_NOW, 2 * NSEC_PER_SEC), dispatch_get_main_queue(), ^{
        nuwaInstallAllHooks("delayed-2s");
    });
}
