/*
 * fpvos_aircraft_test.c — the FPVOS row over a pretended menu library: three aircraft of DJI's, optionally with a row of
 * another mod below ours. The vtable and the GOT slot have pages of their own. After OpenOFDM's aircraft_test.c.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#define FPVOS_AIRCRAFT_TEST 1
#include "../preload/aircraft.c"
#undef NDEBUG
#include <assert.h>
#include <dirent.h>
#include <stdlib.h>

#define STOCK 3
static int g_in_session;
int stock_osd_in_session(void) { return g_in_session; }
static char g_tiles[STOCK + 1][256], g_dir[] = "/tmp/fpvos_row_XXXXXX";
static int g_other, g_set, g_posted;
static void *const DISMISS = (void *)0x1234;

static int s_stock(void *ds) { (void)ds; return STOCK; }
static int s_size(void *ds) { (void)ds; return STOCK + g_other; }
static void *s_at(void *ds, int i) { (void)ds; return i >= 0 && i < STOCK + g_other ? g_tiles[i] : NULL; }
static void s_set(void *self, int i) { (void)self; g_set = i; }
static void *f_str(const char *s) { return strdup(s); }
static void *f_share(void *s) { return s; }
static void *f_obj(const void *c, long a) { (void)c; (void)a; return calloc(1, 64); }
static void *f_copy(void *t) { void *n = malloc(256); memcpy(n, t, 256); return n; }
static void f_post(slot_t s, void *sender) { (void)sender; g_posted += s.fn == DISMISS; }

static const char *request(void) { /* the launch request, taken away; "" none */
    static char b[64];
    DIR *d = opendir(g_dir);
    b[0] = 0;
    for (struct dirent *e; (e = readdir(d));) {
        char p[400];
        if (strncmp(e->d_name, "launch-", 7)) continue;
        snprintf(p, sizeof p, "%s/%s", g_dir, e->d_name);
        const int fd = open(p, O_RDONLY);
        const ssize_t n = read(fd, b, sizeof b - 1);
        b[n > 0 ? n : 0] = 0;
        close(fd);
        unlink(p);
    }
    closedir(d);
    return b;
}

int main(void) {
    const size_t ps = (size_t)sysconf(_SC_PAGESIZE);
    void **vmt = mmap(NULL, ps, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
    void **got = mmap(NULL, ps, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANON, -1, 0);
    assert(mkdtemp(g_dir));
    snprintf(g_launch, sizeof g_launch, "%s/launch-", g_dir);
    snprintf(g_lock, sizeof g_lock, "%s/lock", g_dir);
    snprintf(g_leave, sizeof g_leave, "%s/leave", g_dir);
    char self[1024] = { 0 };
    *(int32_t *)(self + UAV_INDEX) = 1; /* the UI's aircraft */
    for (int i = 0; i <= STOCK; i++) *(int32_t *)(g_tiles[i] + TILE_TYPE) = TILE_TYPE_UAV_SWITCH;

    ew_syms_t s = { .ds_vmt = vmt, .set_slot = got, .dismiss = DISMISS, .value_class = (void *)1, .new_str = f_str,
                    .share_str = f_share, .new_obj = f_obj, .copy_tile = f_copy, .post = f_post };
    vmt[SLOT_SIZE] = (void *)s_size; vmt[SLOT_AT] = (void *)s_at; got[0] = (void *)s_set;
    assert(!aircraft_install(&s) && vmt[SLOT_SIZE] == (void *)s_size); /* a symbol is missing: nothing changed */
    s.stock_size = s_stock;
    assert(aircraft_install(&s));
    int (*size)(void *) = (int (*)(void *))vmt[SLOT_SIZE];
    void *(*at)(void *, int) = (void *(*)(void *, int))vmt[SLOT_AT];
    void (*set)(void *, int) = (void (*)(void *, int))got[0];

    for (g_other = 0; g_other < 2; g_other++) { /* alone, then after another mod's row */
        const int row = STOCK + g_other;
        g_row = -1;
        g_in_session = 0;
        assert(size(NULL) == row + 1 && at(NULL, 0) == g_tiles[0]);
        assert(ticked(1) == 1);
        g_in_session = 1;
        assert(ticked(1) == row); /* before our tile was asked for */
        t_press = 1;
        assert(ticked(1) == -1 && ticked(1) == row); /* one question per press */
        g_in_session = 0;
        char *tile = at(NULL, row);
        assert(tile && !strcmp(*(char **)(tile + TILE_TITLE), "FPVOS"));

        /* no session: our row starts one, every other press goes on */
        g_posted = 0; g_set = -1;
        set(self, row);
        assert(!strcmp(request(), "fpvos --last\n") && g_posted == 1 && g_set == -1);
        for (int i = 0; i < row; i++) { set(self, i); assert(g_set == i); }
        assert(access(g_leave, F_OK) != 0 && !*request());

        const int fd = open(g_lock, O_RDWR | O_CREAT, 0644);
        assert(fd >= 0 && flock(fd, LOCK_EX | LOCK_NB) == 0);
        g_posted = 0; g_set = -1;
        set(self, row); /* the list */
        assert(!strcmp(request(), "fpvos\n") && g_posted == 1 && access(g_leave, F_OK) != 0);
        set(self, 1); /* the UI's own aircraft: ends the session, and closes the menu */
        assert(unlink(g_leave) == 0 && g_posted == 2 && g_set == -1);
        set(self, 2); /* another one: DJI's setter closes it */
        assert(unlink(g_leave) == 0 && g_posted == 2 && g_set == 2);
        if (g_other) { /* another mod's row must not take the radio yet */
            g_set = -1;
            set(self, STOCK);
            assert(unlink(g_leave) == 0 && g_posted == 3 && g_set == -1);
        }
        close(fd);
    }
    char cmd[80];
    snprintf(cmd, sizeof cmd, "rm -rf '%s'", g_dir);
    assert(system(cmd) == 0);
    printf("fpvos_aircraft_test: OK\n");
    return 0;
}
