/*
 * stock_osd.c — DJI's UI while it shows the air unit's OSD over our picture (Goggles 3, fw 01.00.1600).
 *
 * The overlay is a view inside DJI's OSD, so the OSD has to be on the screen. It only knows O4 and would show
 * an empty link and an aircraft battery of 0.0V. While our OSD is on:
 *
 *   the OSD but the overlay     drawn with opacity 0 (their visibility is the UI's own state)
 *   and the goggles' own parts
 *   two notifications           dropped by their number: "Connecting to DJI O4 …", "Connection failed …";
 *                               all others pass: overheating, the goggles' battery …
 *   bitrate, downlink signal    stay, and get our link's values the way an O4 link's arrive
 *   sleep, screensaver          are put off, as with a connected aircraft
 *
 * After mods/analog/stock_ui.c of tinkerglass, which found all of this. The functions exported here are found before
 * those of libew_gls.so; each calls the stock one (or another mod's).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <dlfcn.h>
#include <stdint.h>
#include <string.h>

#include "osd.h"
#include "tg_fpvos_contract.h"

#define EXPORT __attribute__((visibility("default")))
#define REAL(ret, name, ...) \
    static ret (*real)(__VA_ARGS__); \
    if (!real) real = (ret (*)(__VA_ARGS__))dlsym(RTLD_NEXT, name)

static const tg_display_api *g_display;
static int g_ready;                     /* feed thread */
static int g_on, g_pending, g_settled = 1, g_layout, g_link; /* atomic */
static void *g_root;                    /* atomic: the UI's root group */

static struct {
    int (*count)(void *);
    void *(*at)(void *, int);
    int (*get_opacity)(void *);
    void (*set_opacity)(void *, int), (*set_visible)(void *, unsigned char), (*image_opacity)(void *, int);
    void (*capsule_event)(void *, void *), (*toast_event)(void *, void *);
    void *(*auto_object)(void *, void *);
    int (*get_layout)(void *);
    void *layout, *layout_class;
    void *osd, *oa_layer, *group, *image, *notes, *capsule, *toast;
    void *idle, *idle_class;
    void (*become_busy)(void *), (*leave_busy)(void *);
    int (*idle_state)(void *), (*has_reason)(void *);
} U;

/* DJI's elements for the link. Optional: without them the OSD works as before. */
static struct {
    int (*push_kbps)(int), (*push_signal)(int); /* they copy the value into the UI's message queue */
    void (*debug_visible)(void *, void *);      /* the UI's own decision about the bitrate */
    void *bitrate, *signal;
} L;

static int is_on(void) { return __atomic_load_n(&g_on, __ATOMIC_ACQUIRE); }

/* ---- what the UI calls ---- */

EXPORT int CoreRoot__DoesNeedUpdate(void *root) { /* every round of the UI's loop */
    REAL(int, "CoreRoot__DoesNeedUpdate", void *);
    __atomic_store_n(&g_root, root, __ATOMIC_RELAXED);
    return real ? real(root) : 0;
}

static int is_note(const void *n, int kind, int code) {
    return n && *(const int32_t *)((const char *)n + TG_OSD_UI_NOTE_KIND) == kind &&
           *(const int32_t *)((const char *)n + TG_OSD_UI_NOTE_CODE) == code;
}

EXPORT void DuNotificationViewCapsule_UpdateCaption(void *self, void *note) {
    REAL(void, "DuNotificationViewCapsule_UpdateCaption", void *, void *);
    if (is_on() && is_note(note, 6, 16)) { U.set_visible(self, 0); return; } /* "Connecting to DJI O4 Air Unit" */
    if (real) real(self, note);
}

EXPORT void DuNotificationViewToast_PopUpWithNotification(void *self, void *note) {
    REAL(void, "DuNotificationViewToast_PopUpWithNotification", void *, void *);
    if (is_on() && is_note(note, 8, 12)) note = NULL; /* "Connection failed. Try to link …" */
    if (real) real(self, note);
}

/* ---- UI thread ---- */

static const char *const KEEP[] = {
    "__vmt_DuDisplayPortView",
    "__vmt_DuOSDGlassBatteryIndicator", "__vmt_DuOSDRecordAndCapture", "__vmt_DuOSDScreenRecordIcon",
    "__vmt_DuSafetyFrameSafetyFrameView", "__vmt_ViewsImage", "__vmt_DuOSDAuxiliaryLineView",
};
#define NKEEP ((int)(sizeof KEEP / sizeof KEEP[0]))
static void *g_keep[NKEEP];

#define GONE_MAX 96
static struct { void *view; int saved, seen; } g_gone[GONE_MAX];
static int g_ngone;

static void *vmt_of(void *o) { return o ? *(void **)o : NULL; }

static int is_a(void *o, void *cls) {
    for (void *v = vmt_of(o); v; v = *(void **)((char *)v + TG_OSD_UI_VMT_ANCESTOR)) if (v == cls) return 1;
    return 0;
}

static void *child(void *group, void *vmt) {
    for (int i = 0, n = group ? U.count(group) : 0; i < n; i++) {
        void *v = U.at(group, i);
        if (vmt_of(v) == vmt) return v;
    }
    return NULL;
}

/* The OSD has two signal elements, for the uplink and the downlink; we know the downlink only. */
static void *signal_down(void *osd) {
    void *v = osd ? (char *)osd + TG_OSD_UI_SIGNAL_DOWN : NULL;
    return v && vmt_of(v) == L.signal ? v : NULL;
}

static int is_link(void *osd, void *v) {
    return __atomic_load_n(&g_link, __ATOMIC_RELAXED) && (vmt_of(v) == L.bitrate || v == signal_down(osd));
}

static void hide(void *v, int on) {
    for (int k = 0; k < NKEEP; k++) if (vmt_of(v) == g_keep[k]) return;
    const int image = is_a(v, U.image);
    if (!image && !is_a(v, U.group)) return; /* gestures, accessibility: nothing drawn */
    int i = 0;
    while (i < g_ngone && g_gone[i].view != v) i++;
    if (i == g_ngone) {
        if (!on || i == GONE_MAX) return;
        g_gone[g_ngone++].view = v;
        g_gone[i].saved = 0;
    }
    g_gone[i].seen = 1;
    void (*set)(void *, int) = image ? U.image_opacity : U.set_opacity;
    const int now = image ? *(int32_t *)((char *)v + TG_OSD_UI_IMAGE_OPACITY) : U.get_opacity(v);
    if (on && now) { g_gone[i].saved = now; set(v, 0); } /* also one the UI has set since */
    else if (!on && !now && g_gone[i].saved) set(v, g_gone[i].saved);
}

static void hide_all(void *root, void *osd, int on) {
    void *const groups[] = { osd, child(root, U.oa_layer) };
    for (int i = 0; i < g_ngone; i++) g_gone[i].seen = 0;
    for (int g = 0; g < 2; g++)
        for (int i = 0, n = groups[g] ? U.count(groups[g]) : 0; i < n; i++) {
            void *v = U.at(groups[g], i);
            hide(v, on && !is_link(osd, v));
        }
    if (!on) g_ngone = 0;
    for (int i = 0; i < g_ngone;) /* a view the UI took away may be freed: forget it */
        if (g_gone[i].seen) i++;
        else g_gone[i] = g_gone[--g_ngone];
}

/* Only the state, and no reason of our own: DJI's UI takes a reason it does not know for a liveview and starts its own. */
enum { IDLE_ACTIVE = 0, IDLE_SCREENSAVER = 1, IDLE_BUSY = 3, IDLE_AWAY = 4 };
static void stay_awake(int on) {
    static int held;
    if ((!on && !held) || !U.become_busy) return;
    void *idle = U.auto_object(U.idle, U.idle_class);
    if (!idle) return;
    const int state = U.idle_state(idle);
    if (on && (state == IDLE_ACTIVE || state == IDLE_SCREENSAVER || state == IDLE_AWAY)) U.become_busy(idle);
    if (!on && state == IDLE_BUSY && !(U.has_reason(idle) & 0xff)) U.leave_busy(idle);
    held = on;
}

static void apply(void *arg) {
    static int was;
    (void)arg;
    void *root = __atomic_load_n(&g_root, __ATOMIC_RELAXED);
    void *osd = root ? child(root, U.osd) : NULL;
    void *layout = U.auto_object(U.layout, U.layout_class);
    const int on = is_on();
    if (layout) __atomic_store_n(&g_layout, U.get_layout(layout), __ATOMIC_RELAXED);
    stay_awake(on);
    if (osd) {
        if (on || g_ngone) hide_all(root, osd, on);
        void *rate = __atomic_load_n(&g_link, __ATOMIC_RELAXED) ? child(osd, L.bitrate) : NULL;
        if (rate && on) U.set_visible(rate, 1);  /* normally a debug element */
        if (rate && !on && was) L.debug_visible(osd, osd);
        if (on != was) { /* those shown now came before: let them look again */
            void *notes = child(root, U.notes), *c = child(notes, U.capsule), *t = child(notes, U.toast);
            if (c) U.capsule_event(c, c);
            if (t) U.toast_event(t, t);
            was = on;
        }
        if (!on) __atomic_store_n(&g_settled, 1, __ATOMIC_RELAXED);
    }
    __atomic_store_n(&g_pending, 0, __ATOMIC_RELEASE);
}

/* ---- feed thread ---- */

int stock_osd_settled(void) { return __atomic_load_n(&g_settled, __ATOMIC_RELAXED); }
int stock_osd_layout(void) { return __atomic_load_n(&g_layout, __ATOMIC_RELAXED); }

void stock_osd_set(int on) {
    if (on != is_on()) {
        __atomic_store_n(&g_settled, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_on, on, __ATOMIC_RELEASE);
    }
    if ((!on && stock_osd_settled()) || __atomic_exchange_n(&g_pending, 1, __ATOMIC_ACQ_REL)) return;
    if (g_display->ui_post(apply, NULL) < 0) __atomic_store_n(&g_pending, 0, __ATOMIC_RELEASE);
}

void stock_osd_link(int kbps, int quality) {
    if (!L.push_kbps) return;
    (void)L.push_kbps(kbps);
    (void)L.push_signal(quality);
    __atomic_store_n(&g_link, 1, __ATOMIC_RELAXED);
}

int stock_osd_start(const tg_host *host) {
    if (g_ready) return 0;
    int ok = 1;
#define S(f, n) (ok &= (*(void **)&(f) = dlsym(RTLD_DEFAULT, n)) != NULL)
    S(U.count, "CoreGroup_CountViews"); S(U.at, "CoreGroup_GetViewAtIndex");
    S(U.get_opacity, "CoreGroup_OnGetOpacity"); S(U.set_opacity, "CoreGroup__OnSetOpacity");
    S(U.set_visible, "CoreGroup__OnSetVisible"); S(U.image_opacity, "ViewsImage_OnSetOpacity");
    S(U.capsule_event, "DuNotificationViewCapsule_onEvent"); S(U.toast_event, "DuNotificationViewToast_onEvent");
    S(U.auto_object, "EwGetAutoObject"); S(U.get_layout, "DeviceExternalFlycontrolDisplayPortLayout_OnGetFormat");
    S(U.layout, "DeviceExternalFlycontrolgDisplayPortLayout");
    S(U.layout_class, "__vmt_DeviceExternalFlycontrolDisplayPortLayout");
    S(U.osd, "__vmt_DuOSDView"); S(U.oa_layer, "__vmt_DuOSDOALayer");
    S(U.group, "__vmt_CoreGroup"); S(U.image, "__vmt_ViewsImage");
    S(U.notes, "__vmt_DuNotificationViewView"); S(U.capsule, "__vmt_DuNotificationViewCapsule");
    S(U.toast, "__vmt_DuNotificationViewToast");
    for (int i = 0; i < NKEEP; i++) S(g_keep[i], KEEP[i]);
    S(U.idle, "DuPowerManagementgIdleManager"); S(U.idle_class, "__vmt_DuPowerManagementIdleManager");
    S(U.idle_state, "MxPowerManagementIdleManager_OnGetState"); S(U.has_reason, "MxPowerManagementIdleManager_Busy");
    S(U.leave_busy, "MxPowerManagementIdleManager_onLeaveBusy");
    S(U.become_busy, "MxPowerManagementIdleManager_onBecomeBusy");
    if (ok) {
        S(L.push_signal, "DeviceVTSignalQualityDown_Push"); S(L.debug_visible, "DuOSDView_onConfirmDebugVisibleState");
        S(L.bitrate, "__vmt_DuOSDFPVBitRate"); S(L.signal, "__vmt_DuOSDSignalStrengthGroup");
        S(L.push_kbps, "DeviceVTDebugBitRate_Push");
        if (!ok) L.push_kbps = NULL;
        ok = 1;
    }
#undef S
    g_display = host->service_get(TG_SERVICE_DISPLAY, 2);
    g_ready = ok && g_display;
    return g_ready ? 0 : -1;
}
