/* SPDX-License-Identifier: AGPL-3.0-or-later */
/*
 * fpvos_iq_rec_test.c — Host unit tests for IQ Blackbox packing, circular-ring unwrap,
 *                       8-slot USB snapshot reassembly, and .iqb + .json SD-card writing.
 */
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "fpvos_iq_rec.h"
#include "s2_loader.h"

static void test_pack_unpack_wrap(void) {
    enum { RING = 71680, COUNT = FPVOS_IQ_SLOT_SAMPLES };
    uint32_t *ring = (uint32_t *)malloc(RING * sizeof(uint32_t));
    uint8_t  *packed = (uint8_t *)malloc(COUNT * 2u);
    uint32_t *unpacked = (uint32_t *)malloc(COUNT * sizeof(uint32_t));
    assert(ring && packed && unpacked);

    /* Fill circular ring with known 12-bit-scale sinusoid (amplitude ~1200) */
    for (uint32_t k = 0u; k < RING; k++) {
        double ph = 2.0 * 3.141592653589793 * (double)k / 137.0;
        int16_t iv = (int16_t)llround(1200.0 * cos(ph));
        int16_t qv = (int16_t)llround(1200.0 * sin(ph));
        ring[k] = ((uint32_t)(uint16_t)iv) | ((uint32_t)(uint16_t)qv << 16);
    }

    /* Start near end of ring so packing wraps across RING -> 0 */
    const uint32_t start = RING - 5000u;
    uint32_t sh = 0u, pk = 0u;
    fpvos_iq_pack_iq88_ring(ring, RING, start, COUNT, packed, &sh, &pk);
    assert(pk >= 1190u && pk <= 1200u);
    assert(sh == 4u); /* 1200 >> 4 = 75 <= 127 */

    fpvos_iq_unpack_iq88(packed, COUNT, sh, unpacked);
    double sig_p = 0.0, err_p = 0.0;
    for (uint32_t k = 0u; k < COUNT; k++) {
        uint32_t orig = ring[(start + k) % RING];
        int16_t oi = (int16_t)(orig & 0xffffu), oq = (int16_t)(orig >> 16);
        int16_t ui = (int16_t)(unpacked[k] & 0xffffu), uq = (int16_t)(unpacked[k] >> 16);
        double di = (double)(oi - ui), dq = (double)(oq - uq);
        sig_p += (double)oi * oi + (double)oq * oq;
        err_p += di * di + dq * dq;
    }
    double sqnr_db = 10.0 * log10(sig_p / err_p);
    printf("  pack/unpack circular wrap: peak=%u shift=%u SQNR=%.2f dB\n", pk, sh, sqnr_db);
    assert(sqnr_db > 42.0);

    free(ring);
    free(packed);
    free(unpacked);
}

static void test_recorder_roundtrip(void) {
    const char *dir = "./tmp_iq_rec_test";
    fpvos_iq_rec *r = fpvos_iq_rec_new(dir, NULL, 4u);
    assert(r != NULL);
    assert(fpvos_iq_rec_start(r, 0x12345678u, 0xabcdef01u, 0x7u, FPVOS_IQ_TRIG_DEFAULT, "zv902") == 0);
    assert(fpvos_iq_rec_active(r) == 1);

    /* Write 10 rxlog records */
    for (uint32_t i = 0u; i < 10u; i++) {
        fpvos_iq_rxlog l;
        memset(&l, 0, sizeof(l));
        l.seq = 100u + i;
        l.mhz = 40u;
        l.mcs = 8;
        l.pairs = 16u;
        l.failed_pairs = (i == 5u) ? 3u : 0u;
        l.passes = (i == 5u) ? 90u : 12u;
        l.sym0_fit_pct = (i == 5u) ? 72u : 98u;
        l.snr_db = 24;
        fpvos_iq_rec_put_rxlog(r, &l, 1000000ull + i * 4234ull);
    }

    /* Feed 8 USB 64 KiB snapshot slots (4 ants x 2 slots) */
    uint8_t *slot = (uint8_t *)calloc(1u, S2_FIQ_SLOT_BYTES);
    assert(slot != NULL);
    for (uint32_t p = 0u; p < 8u; p++) {
        uint32_t *w = (uint32_t *)(void *)slot;
        const uint32_t ant = p / 2u;
        w[0] = w[2] = 200u + p;
        w[1] = S2_FIQ_MAGIC;
        w[3] = 500000u;
        w[4] = 4096u * 16u;
        w[5] = 70000u;
        w[6] = S2_FIQ_IQ_SNAP | (p << 8) | (8u << 16) | (ant << 4) | FPVOS_IQ_MHZ_TO_CODE(40u);
        w[7] = FPVOS_IQ_SLOT_BYTES;
        w[8] = (uint32_t)(-12345);
        w[9] = 1u | (FPVOS_IQ_TRIG_FAIL << 16);
        w[10] = 3u | (900u << 16);
        w[11] = 0x04030201u;
        w[12] = 0x0f080035u;
        w[13] = 0x03020100u;
        w[14] = 0u;
        w[15] = 0x11223344u;
        memset(slot + 64u, (int)(0x20 + p), FPVOS_IQ_SLOT_BYTES);
        fpvos_iq_rec_put_usb_slot(r, slot, 1025000ull);
    }
    free(slot);

    fpvos_iq_rec_stop(r);
    fpvos_iq_rec_stats st;
    fpvos_iq_rec_get_stats(r, &st);
    printf("  recorder roundtrip: path=%s rxlog=%llu snaps=%llu bytes=%llu dropped=%llu\n",
           st.path, (unsigned long long)st.rxlog_written, (unsigned long long)st.snaps_written,
           (unsigned long long)st.bytes_written, (unsigned long long)st.dropped_bytes);
    assert(st.rxlog_written == 10u);
    assert(st.snaps_written == 1u);
    assert(st.snaps_partial == 0u);
    assert(st.dropped_bytes == 0u);

    /* Verify file on disk */
    FILE *f = fopen(st.path, "rb");
    assert(f != NULL);
    fpvos_iq_file_hdr fhdr;
    assert(fread(&fhdr, sizeof(fhdr), 1u, f) == 1u);
    assert(fhdr.magic == FPVOS_IQ_FILE_MAGIC);
    assert(fhdr.air_addr == 0x12345678u);
    uint32_t got_rxlog = 0u, got_snap = 0u;
    fpvos_iq_rec_hdr rh;
    while (fread(&rh, sizeof(rh), 1u, f) == 1u) {
        if (rh.type == FPVOS_IQ_REC_RXLOG) {
            fpvos_iq_rxlog l;
            assert(rh.len == sizeof(l));
            assert(fread(&l, sizeof(l), 1u, f) == 1u);
            got_rxlog++;
        } else if (rh.type == FPVOS_IQ_REC_SNAP) {
            fpvos_iq_snap_hdr sh;
            assert(fread(&sh, sizeof(sh), 1u, f) == 1u);
            assert(sh.snap_id == 1u && sh.ants == 4u && sh.mhz == 40u && sh.parts_got == 0xffu);
            assert(sh.trigger_mask == FPVOS_IQ_TRIG_FAIL);
            assert(fseek(f, (long)(rh.len - sizeof(sh)), SEEK_CUR) == 0);
            got_snap++;
        } else {
            assert(0 && "unexpected record type");
        }
    }
    fclose(f);
    assert(got_rxlog == 10u && got_snap == 1u);

    /* Cleanup test file */
    remove(st.path);
    char jpath[400];
    snprintf(jpath, sizeof(jpath), "%s/IQ_%04d.json", dir, st.file_num);
    remove(jpath);
    fpvos_iq_rec_free(r);
}

int main(void) {
    printf("fpvos_iq_rec_test:\n");
    test_pack_unpack_wrap();
    test_recorder_roundtrip();
    printf("PASS\n");
    return 0;
}
