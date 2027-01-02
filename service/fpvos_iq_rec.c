/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * fpvos_iq_rec.c — Non-blocking background SD-card writer for IQ Blackbox mode (.iqb + .json).
 *
 * The USB reader thread feeds per-burst fpvos_iq_rxlog records and 64 KiB S2_FIQ_IQ_SNAP chunks
 * into a lock-protected circular RAM ring (default 32 MiB) and never waits on the SD card.
 * A dedicated writer thread flushes large sequential chunks to FPVOS_IQ/IQ_NNNN.iqb and writes
 * a companion IQ_NNNN.json sidecar with full session metadata and trigger statistics.
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif

#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#ifndef _WIN32
#include <dirent.h>
#include <sys/statvfs.h>
#else
#include <direct.h>
#include <dirent.h>
#endif

#if __has_include("tg_fpvos_contract.h")
#include "tg_fpvos_contract.h"
#endif
#ifndef TG_FPVOS_IQ_REC_DIR
#define TG_FPVOS_IQ_REC_DIR "/mnt/media_rw/sdcard0/FPVOS_IQ"
#endif

#include "fpvos_iq_rec.h"

#define IQ_REC_DEFAULT_RAM_MB 32u
#define IQ_REC_FLUSH_BYTES    (512u * 1024u)
#define IQ_REC_MIN_FREE_BYTES (200ull << 20)

struct fpvos_iq_rec {
    char     dir[320];
    char     mount[128];
    uint32_t ram_bytes;

    pthread_t       thread;
    pthread_mutex_t mu;
    pthread_cond_t  cv;
    int             quit;

    /* Circular RAM queue (writer drains tail -> head) */
    uint8_t *ring;
    uint32_t head;
    uint32_t tail;
    uint32_t used;
    uint32_t queued_max;

    /* Active recording state (guarded by mu) */
    int      active;
    int      stop_req;
    int      file_num;
    char     path[384];
    char     json_path[384];
    char     failure[96];

    fpvos_iq_file_hdr fhdr;

    /* Snapshot reassembly buffer (USB thread only while active) */
    int               asm_valid;
    uint32_t          asm_snap_id;
    uint64_t          asm_mono_us;
    fpvos_iq_snap_hdr asm_hdr;
    uint8_t          *asm_buf; /* FPVOS_IQ_SNAP_PARTS_MAX * FPVOS_IQ_SLOT_BYTES */
    uint32_t          asm_total;

    /* Stats */
    uint64_t rxlog_written;
    uint64_t snaps_written;
    uint64_t snaps_partial;
    uint64_t bytes_written;
    uint64_t dropped_bytes;
    uint32_t trig_counts[8];

    /* Writer thread file descriptor */
    int fd;
};

static int make_dir_p(const char *path) {
    char tmp[384];
    size_t n = strlen(path);
    if (!n || n >= sizeof(tmp)) return -1;
    memcpy(tmp, path, n + 1u);
    for (size_t i = 1u; i < n; i++) {
        if (tmp[i] == '/' || tmp[i] == '\\') {
            char c = tmp[i];
            tmp[i] = '\0';
#ifdef _WIN32
            (void)_mkdir(tmp);
#else
            (void)mkdir(tmp, 0775);
#endif
            tmp[i] = c;
        }
    }
#ifdef _WIN32
    if (_mkdir(tmp) != 0 && errno != EEXIST) return -1;
#else
    if (mkdir(tmp, 0775) != 0 && errno != EEXIST) return -1;
#endif
    return 0;
}

static int next_iq_number(const char *dir) {
    int best = 0;
    DIR *d = opendir(dir);
    if (!d) return 1;
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        int num = 0;
        if (sscanf(e->d_name, "IQ_%d.iqb", &num) == 1 && num > best) best = num;
    }
    closedir(d);
    return best + 1;
}

static int check_card_room(const char *dir, const char *mount, char *why, size_t why_sz) {
#ifndef _WIN32
    if (mount && mount[0]) {
        struct stat st_m, st_p;
        char parent[160];
        snprintf(parent, sizeof(parent), "%s/..", mount);
        if (stat(mount, &st_m) != 0 || stat(parent, &st_p) != 0 || st_m.st_dev == st_p.st_dev) {
            snprintf(why, why_sz, "No SD card");
            return -1;
        }
    }
    struct statvfs sv;
    const char *probe = (mount && mount[0]) ? mount : dir;
    if (statvfs(probe, &sv) == 0) {
        uint64_t avail = (uint64_t)sv.f_bavail * (uint64_t)sv.f_frsize;
        if (avail < IQ_REC_MIN_FREE_BYTES) {
            snprintf(why, why_sz, "SD card full");
            return -1;
        }
    }
#else
    (void)dir; (void)mount; (void)why; (void)why_sz;
#endif
    return 0;
}

static void write_sidecar_json(const fpvos_iq_rec *r, int final) {
    if (!r->json_path[0]) return;
    FILE *f = fopen(r->json_path, "wb");
    if (!f) return;
    fprintf(f,
            "{\n"
            "  \"format\": \"IQB1\",\n"
            "  \"version\": %u,\n"
            "  \"final\": %s,\n"
            "  \"file\": \"IQ_%04d.iqb\",\n"
            "  \"board\": \"%s\",\n"
            "  \"start_utc_s\": %llu,\n"
            "  \"air_addr\": \"0x%08x\",\n"
            "  \"ground_addr\": \"0x%08x\",\n"
            "  \"flags\": %u,\n"
            "  \"trigger_mask\": %u,\n"
            "  \"rxlog_records\": %llu,\n"
            "  \"iq_snapshots\": %llu,\n"
            "  \"iq_snapshots_partial\": %llu,\n"
            "  \"bytes_written\": %llu,\n"
            "  \"dropped_bytes\": %llu,\n"
            "  \"queued_max_bytes\": %u,\n"
            "  \"triggers\": {\n"
            "    \"fail\": %u,\n"
            "    \"width\": %u,\n"
            "    \"ant_probe\": %u,\n"
            "    \"high_pass\": %u,\n"
            "    \"sym0_drop\": %u,\n"
            "    \"periodic\": %u,\n"
            "    \"manual\": %u\n"
            "  }\n"
            "}\n",
            r->fhdr.version,
            final ? "true" : "false",
            r->file_num,
            r->fhdr.board,
            (unsigned long long)r->fhdr.start_utc_s,
            r->fhdr.air_addr,
            r->fhdr.ground_addr,
            r->fhdr.flags,
            r->fhdr.trigger_mask,
            (unsigned long long)r->rxlog_written,
            (unsigned long long)r->snaps_written,
            (unsigned long long)r->snaps_partial,
            (unsigned long long)r->bytes_written,
            (unsigned long long)r->dropped_bytes,
            r->queued_max,
            r->trig_counts[0], r->trig_counts[1], r->trig_counts[2],
            r->trig_counts[3], r->trig_counts[4], r->trig_counts[5], r->trig_counts[6]);
    fclose(f);
}

/* Caller holds r->mu. Push `len` bytes into circular ring; returns 0 on success, -1 if full. */
static int ring_push_locked(fpvos_iq_rec *r, const void *data, uint32_t len) {
    if (len > r->ram_bytes - r->used) {
        r->dropped_bytes += len;
        return -1;
    }
    const uint8_t *p = (const uint8_t *)data;
    uint32_t first = r->ram_bytes - r->head;
    if (first > len) first = len;
    memcpy(r->ring + r->head, p, first);
    if (len > first) memcpy(r->ring, p + first, len - first);
    r->head = (r->head + len) % r->ram_bytes;
    r->used += len;
    if (r->used > r->queued_max) r->queued_max = r->used;
    return 0;
}

static int write_all(int fd, const uint8_t *p, size_t len) {
    while (len > 0u) {
#ifdef _WIN32
        int w = _write(fd, p, (unsigned)len);
#else
        ssize_t w = write(fd, p, len);
#endif
        if (w < 0) {
            if (errno == EINTR) continue;
            return -1;
        }
        if (w == 0) return -1;
        p += (size_t)w;
        len -= (size_t)w;
    }
    return 0;
}

static void *writer_main(void *arg) {
    fpvos_iq_rec *r = (fpvos_iq_rec *)arg;
    uint8_t *io = (uint8_t *)malloc(IQ_REC_FLUSH_BYTES);
    if (!io) return NULL;

    pthread_mutex_lock(&r->mu);
    for (;;) {
        while (!r->quit && r->used == 0u && !(r->fd >= 0 && r->stop_req)) {
            pthread_cond_wait(&r->cv, &r->mu);
        }
        if (r->used > 0u && r->fd >= 0) {
            uint32_t n = r->used;
            if (n > IQ_REC_FLUSH_BYTES) n = IQ_REC_FLUSH_BYTES;
            uint32_t first = r->ram_bytes - r->tail;
            if (first > n) first = n;
            memcpy(io, r->ring + r->tail, first);
            if (n > first) memcpy(io + first, r->ring, n - first);
            r->tail = (r->tail + n) % r->ram_bytes;
            r->used -= n;
            int fd = r->fd;
            pthread_mutex_unlock(&r->mu);

            int err = write_all(fd, io, n);

            pthread_mutex_lock(&r->mu);
            if (err == 0) {
                r->bytes_written += n;
            } else {
                snprintf(r->failure, sizeof(r->failure), "IQ write error");
                close(r->fd);
                r->fd = -1;
                r->active = 0;
                r->stop_req = 0;
                r->used = r->head = r->tail = 0u;
                write_sidecar_json(r, 1);
            }
            continue;
        }
        if (r->fd >= 0 && (r->stop_req || r->quit)) {
            int fd = r->fd;
            r->fd = -1;
            r->active = 0;
            r->stop_req = 0;
            pthread_mutex_unlock(&r->mu);
#ifndef _WIN32
            (void)fsync(fd);
#endif
            close(fd);
            pthread_mutex_lock(&r->mu);
            write_sidecar_json(r, 1);
            pthread_cond_broadcast(&r->cv);
        }
        if (r->quit && r->used == 0u && r->fd < 0) break;
    }
    pthread_mutex_unlock(&r->mu);
    free(io);
    return NULL;
}

static void flush_asm_locked(fpvos_iq_rec *r) {
    if (!r->asm_valid) return;
    r->asm_valid = 0;
    const uint32_t payload_len = r->asm_hdr.ants * r->asm_hdr.samples_per_ant * 2u;
    const uint32_t rec_len = (uint32_t)sizeof(fpvos_iq_snap_hdr) + payload_len;
    const uint32_t total = (uint32_t)sizeof(fpvos_iq_rec_hdr) + rec_len;
    if (total > r->ram_bytes - r->used) {
        r->dropped_bytes += total;
        return;
    }
    fpvos_iq_rec_hdr rh = { FPVOS_IQ_REC_SNAP, rec_len, r->asm_mono_us };
    (void)ring_push_locked(r, &rh, (uint32_t)sizeof(rh));
    (void)ring_push_locked(r, &r->asm_hdr, (uint32_t)sizeof(r->asm_hdr));
    (void)ring_push_locked(r, r->asm_buf, payload_len);
    r->snaps_written++;
    const uint8_t expect_mask = (uint8_t)((1u << r->asm_total) - 1u);
    if (r->asm_hdr.parts_got != expect_mask) r->snaps_partial++;
    for (uint32_t b = 0u; b < 7u; b++) {
        if (r->asm_hdr.trigger_mask & (1u << b)) r->trig_counts[b]++;
    }
    pthread_cond_signal(&r->cv);
}

fpvos_iq_rec *fpvos_iq_rec_new(const char *dir, const char *mount, uint32_t ram_mb) {
    fpvos_iq_rec *r = (fpvos_iq_rec *)calloc(1u, sizeof(*r));
    if (!r) return NULL;
    snprintf(r->dir, sizeof(r->dir), "%s", (dir && dir[0]) ? dir : TG_FPVOS_IQ_REC_DIR);
    if (mount && mount[0]) snprintf(r->mount, sizeof(r->mount), "%s", mount);
    r->ram_bytes = (ram_mb ? ram_mb : IQ_REC_DEFAULT_RAM_MB) * (1024u * 1024u);
    r->ring = (uint8_t *)malloc(r->ram_bytes);
    r->asm_buf = (uint8_t *)calloc(1u, FPVOS_IQ_SNAP_PARTS_MAX * FPVOS_IQ_SLOT_BYTES);
    r->fd = -1;
    if (!r->ring || !r->asm_buf) {
        free(r->ring);
        free(r->asm_buf);
        free(r);
        return NULL;
    }
    pthread_mutex_init(&r->mu, NULL);
    pthread_cond_init(&r->cv, NULL);
    if (pthread_create(&r->thread, NULL, writer_main, r) != 0) {
        pthread_cond_destroy(&r->cv);
        pthread_mutex_destroy(&r->mu);
        free(r->ring);
        free(r->asm_buf);
        free(r);
        return NULL;
    }
    return r;
}

int fpvos_iq_rec_start(fpvos_iq_rec *r, uint32_t air_addr, uint32_t ground_addr,
                       uint32_t flags, uint32_t trigger_mask, const char *board) {
    if (!r) return -1;
    pthread_mutex_lock(&r->mu);
    if (r->active || r->fd >= 0) {
        pthread_mutex_unlock(&r->mu);
        return 0;
    }
    r->failure[0] = '\0';
    if (check_card_room(r->dir, r->mount, r->failure, sizeof(r->failure)) != 0) {
        pthread_mutex_unlock(&r->mu);
        return -1;
    }
    if (make_dir_p(r->dir) != 0) {
        snprintf(r->failure, sizeof(r->failure), "Cannot create IQ folder");
        pthread_mutex_unlock(&r->mu);
        return -1;
    }
    r->file_num = next_iq_number(r->dir);
    snprintf(r->path, sizeof(r->path), "%s/IQ_%04d.iqb", r->dir, r->file_num);
    snprintf(r->json_path, sizeof(r->json_path), "%s/IQ_%04d.json", r->dir, r->file_num);
#ifdef _WIN32
    int fd = _open(r->path, _O_WRONLY | _O_CREAT | _O_TRUNC | _O_BINARY, 0664);
#else
    int fd = open(r->path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0664);
#endif
    if (fd < 0) {
        snprintf(r->failure, sizeof(r->failure), "Cannot open IQ file");
        pthread_mutex_unlock(&r->mu);
        return -1;
    }
    memset(&r->fhdr, 0, sizeof(r->fhdr));
    r->fhdr.magic = FPVOS_IQ_FILE_MAGIC;
    r->fhdr.version = FPVOS_IQ_FILE_VERSION;
    r->fhdr.start_utc_s = (uint64_t)time(NULL);
    r->fhdr.air_addr = air_addr;
    r->fhdr.ground_addr = ground_addr;
    r->fhdr.flags = flags;
    r->fhdr.trigger_mask = trigger_mask ? trigger_mask : FPVOS_IQ_TRIG_DEFAULT;
    snprintf(r->fhdr.board, sizeof(r->fhdr.board), "%s", (board && board[0]) ? board : "zv902");

    r->fd = fd;
    r->head = r->tail = r->used = r->queued_max = 0u;
    r->rxlog_written = r->snaps_written = r->snaps_partial = r->bytes_written = r->dropped_bytes = 0u;
    memset(r->trig_counts, 0, sizeof(r->trig_counts));
    r->asm_valid = 0;
    r->stop_req = 0;
    r->active = 1;
    (void)ring_push_locked(r, &r->fhdr, (uint32_t)sizeof(r->fhdr));
    write_sidecar_json(r, 0);
    pthread_cond_signal(&r->cv);
    pthread_mutex_unlock(&r->mu);
    return 0;
}

void fpvos_iq_rec_put_rxlog(fpvos_iq_rec *r, const fpvos_iq_rxlog *log, uint64_t mono_us) {
    if (!r || !log) return;
    pthread_mutex_lock(&r->mu);
    if (!r->active || r->stop_req) {
        pthread_mutex_unlock(&r->mu);
        return;
    }
    const uint32_t total = (uint32_t)(sizeof(fpvos_iq_rec_hdr) + sizeof(fpvos_iq_rxlog));
    if (total <= r->ram_bytes - r->used) {
        fpvos_iq_rec_hdr rh = { FPVOS_IQ_REC_RXLOG, (uint32_t)sizeof(fpvos_iq_rxlog), mono_us };
        (void)ring_push_locked(r, &rh, (uint32_t)sizeof(rh));
        (void)ring_push_locked(r, log, (uint32_t)sizeof(*log));
        r->rxlog_written++;
        if (r->used >= 65536u) pthread_cond_signal(&r->cv);
    } else {
        r->dropped_bytes += total;
    }
    pthread_mutex_unlock(&r->mu);
}

void fpvos_iq_rec_put_snap(fpvos_iq_rec *r, const fpvos_iq_snap_hdr *hdr, const uint8_t *payload,
                           size_t payload_len, uint64_t mono_us) {
    if (!r || !hdr || !payload) return;
    pthread_mutex_lock(&r->mu);
    if (!r->active || r->stop_req) {
        pthread_mutex_unlock(&r->mu);
        return;
    }
    const uint32_t rec_len = (uint32_t)sizeof(*hdr) + (uint32_t)payload_len;
    const uint32_t total = (uint32_t)sizeof(fpvos_iq_rec_hdr) + rec_len;
    if (total <= r->ram_bytes - r->used) {
        fpvos_iq_rec_hdr rh = { FPVOS_IQ_REC_SNAP, rec_len, mono_us };
        (void)ring_push_locked(r, &rh, (uint32_t)sizeof(rh));
        (void)ring_push_locked(r, hdr, (uint32_t)sizeof(*hdr));
        (void)ring_push_locked(r, payload, (uint32_t)payload_len);
        r->snaps_written++;
        for (uint32_t b = 0u; b < 7u; b++) {
            if (hdr->trigger_mask & (1u << b)) r->trig_counts[b]++;
        }
        pthread_cond_signal(&r->cv);
    } else {
        r->dropped_bytes += total;
    }
    pthread_mutex_unlock(&r->mu);
}

void fpvos_iq_rec_put_usb_slot(fpvos_iq_rec *r, const uint8_t *slot, uint64_t mono_us) {
    if (!r || !slot) return;
    uint32_t w[16];
    memcpy(w, slot, sizeof(w));
    const uint32_t part  = (w[6] >> 8) & 0xffu;
    const uint32_t total = (w[6] >> 16) & 0xffu;
    const uint32_t ant   = (w[6] >> 4) & 0x0fu;
    const uint32_t mhz   = FPVOS_IQ_CODE_TO_MHZ(w[6] & 0x0fu);
    const uint32_t snap_id = w[9] & 0xffffu;
    if (total == 0u || total > FPVOS_IQ_SNAP_PARTS_MAX || part >= total || ant >= 4u) return;

    pthread_mutex_lock(&r->mu);
    if (!r->active || r->stop_req) {
        pthread_mutex_unlock(&r->mu);
        return;
    }
    if (r->asm_valid && r->asm_snap_id != snap_id) {
        flush_asm_locked(r);
    }
    if (!r->asm_valid) {
        r->asm_valid = 1;
        r->asm_snap_id = snap_id;
        r->asm_mono_us = mono_us;
        r->asm_total = total;
        memset(&r->asm_hdr, 0, sizeof(r->asm_hdr));
        memset(r->asm_buf, 0, total * FPVOS_IQ_SLOT_BYTES);
        r->asm_hdr.snap_id         = snap_id;
        r->asm_hdr.trigger_mask    = w[9] >> 16;
        r->asm_hdr.bb_end          = w[3];
        r->asm_hdr.mhz             = (uint8_t)mhz;
        r->asm_hdr.sample_rate_hz  = mhz == 40u ? 44800000u : mhz >= 10u ? 22400000u : 11200000u;
        r->asm_hdr.ants            = (uint8_t)(total / FPVOS_IQ_SLOTS_PER_ANT);
        r->asm_hdr.samples_per_ant = FPVOS_IQ_SNAP_SAMPLES;
        r->asm_hdr.burst_at_q4     = w[4];
        r->asm_hdr.ring_wr_end     = w[5];
        r->asm_hdr.air_addr        = r->fhdr.air_addr;
        r->asm_hdr.cfo_step        = (int32_t)w[8];
        r->asm_hdr.bend_word       = w[15];
        r->asm_hdr.fmt             = FPVOS_IQ_FMT_IQ88;
        r->asm_hdr.lna_bypass_mask = (uint8_t)(w[12] & 0x0fu);
        r->asm_hdr.cp_mrc_flags    = (uint8_t)((w[12] >> 4) & 0x0fu);
        r->asm_hdr.mcs             = (int8_t)((w[12] >> 16) & 0xffu);
        r->asm_hdr.channel         = (uint8_t)((w[12] >> 24) & 0xffu);
        for (uint32_t a = 0u; a < 4u; a++) {
            r->asm_hdr.gain_step[a] = (uint8_t)((w[11] >> (8u * a)) & 0xffu);
            r->asm_hdr.ant_phys[a]  = (uint8_t)((w[13] >> (8u * a)) & 0xffu);
            r->asm_hdr.lane_off[a]  = (int8_t)((w[14] >> (8u * a)) & 0xffu);
        }
    }
    const uint8_t sh = (uint8_t)(w[10] & 0xffu);
    const uint16_t pk = (uint16_t)(w[10] >> 16);
    if (sh > r->asm_hdr.shift[ant]) r->asm_hdr.shift[ant] = sh;
    if (pk > r->asm_hdr.peak[ant]) r->asm_hdr.peak[ant] = pk;
    memcpy(r->asm_buf + part * FPVOS_IQ_SLOT_BYTES, slot + 64u, FPVOS_IQ_SLOT_BYTES);
    r->asm_hdr.parts_got |= (uint8_t)(1u << part);

    const uint8_t expect_mask = (uint8_t)((1u << total) - 1u);
    if (r->asm_hdr.parts_got == expect_mask) {
        flush_asm_locked(r);
    }
    pthread_mutex_unlock(&r->mu);
}

void fpvos_iq_rec_stop(fpvos_iq_rec *r) {
    if (!r) return;
    pthread_mutex_lock(&r->mu);
    if (r->active) {
        flush_asm_locked(r);
        r->stop_req = 1;
        pthread_cond_signal(&r->cv);
        while (r->fd >= 0) pthread_cond_wait(&r->cv, &r->mu);
    }
    pthread_mutex_unlock(&r->mu);
}

int fpvos_iq_rec_active(const fpvos_iq_rec *r) {
    if (!r) return 0;
    return __atomic_load_n(&r->active, __ATOMIC_RELAXED);
}

void fpvos_iq_rec_get_stats(fpvos_iq_rec *r, fpvos_iq_rec_stats *out) {
    if (!r || !out) return;
    pthread_mutex_lock(&r->mu);
    memset(out, 0, sizeof(*out));
    out->rxlog_written = r->rxlog_written;
    out->snaps_written = r->snaps_written;
    out->snaps_partial = r->snaps_partial;
    out->bytes_written = r->bytes_written;
    out->dropped_bytes = r->dropped_bytes;
    out->queued_max    = r->queued_max;
    out->ram_bytes     = r->ram_bytes;
    out->active        = r->active;
    out->file_num      = r->file_num;
    snprintf(out->path, sizeof(out->path), "%s", r->path);
    snprintf(out->failure, sizeof(out->failure), "%s", r->failure);
    pthread_mutex_unlock(&r->mu);
}

const char *fpvos_iq_rec_take_failure(fpvos_iq_rec *r) {
    static char msg[96];
    if (!r) return NULL;
    pthread_mutex_lock(&r->mu);
    if (!r->failure[0]) {
        pthread_mutex_unlock(&r->mu);
        return NULL;
    }
    snprintf(msg, sizeof(msg), "%s", r->failure);
    r->failure[0] = '\0';
    pthread_mutex_unlock(&r->mu);
    return msg;
}

void fpvos_iq_rec_free(fpvos_iq_rec *r) {
    if (!r) return;
    fpvos_iq_rec_stop(r);
    pthread_mutex_lock(&r->mu);
    r->quit = 1;
    pthread_cond_signal(&r->cv);
    pthread_mutex_unlock(&r->mu);
    pthread_join(r->thread, NULL);
    pthread_cond_destroy(&r->cv);
    pthread_mutex_destroy(&r->mu);
    free(r->ring);
    free(r->asm_buf);
    free(r);
}
