/* Host test: RXDFE descriptor decode, HW DCOC/IQMC guard, and factory Band 4 amt.bin / rf_nvram parsers (include/fpvos_rxdfe.h). */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "fpvos_rxdfe.h"

int main(void) {
    uint32_t d[FPVOS_RXDFE_DESC_WORDS] = { 0 };
    fpvos_rxdfe_info r;

    /* 1. Descriptor decode: bypassed DCOC & IQMC + w[7] out_mode & shifts */
    d[6] = 0x3ff78001u; d[7] = 0xc146900cu; d[10] = 0x01ff0000u; d[12] = 0x0000b504u; d[13] = 0x80000800u;
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 1u && r.iq_bypass == 3u && r.iq_mode == 4u && r.g0 == 2048u && r.g1 == 0);
    assert(r.out_mode == 6u && r.sh0 == 9u && r.sh1 == 6u && r.sh2 == 4u && r.sh3 == 1u);
    assert(r.c00 == 0u && r.c01 == 0x1ffu && r.c10 == 0u && r.c11 == 0u && r.coeff == 0u && r.dc_i == 0 && r.dc_q == 0);

    /* Correction on, DC removal on, negative values, stock w[7] out_mode = 7 */
    d[6] = 0x3f878001u; d[7] = 0xe146900cu; d[9] = 0x0ffe0003u; d[11] = 0x02000001u; d[12] = 0x0800b504u;
    d[13] = 0x80000000u | (((uint32_t)-52 & 0xfffu) << 16) | 2111u;
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 0u && r.g0 == 2111u && r.g1 == -52 && r.out_mode == 7u);
    assert(r.c10 == 1u && r.c11 == 0x200u && r.coeff == 0x800u && r.dc_i == 3 && r.dc_q == -2);
    d[6] = 0x3f978001u;
    fpvos_rxdfe_decode(d, &r);
    assert(r.iq_bypass == 1u);

    /* 2. Ring offset wraparound */
    assert(fpvos_rxdfe_last_off(0u, 1u) == 0u);
    assert(fpvos_rxdfe_last_off(0u, 0u) == 31u * 0xa0u);
    assert(fpvos_rxdfe_last_off(1u, 5u) == 0x1400u + 4u * 0xa0u);
    assert(fpvos_rxdfe_last_off(3u, 0u) + 0xa0u == 4u * 0x1400u);

    /* 3. Boot IQ calibration table entry & validation */
    static uint8_t raw[FPVOS_RXDFE_CAL_WORDS * 4u];
    static uint32_t t[FPVOS_RXDFE_CAL_WORDS];
    const uint32_t e = 2u * 0x120u + 3u * 0x24u;
    assert(e + 0xb4u <= sizeof raw);
    raw[e + 0x90u] = 4u; raw[e + 0xa4u] = 0xccu; raw[e + 0xa5u] = 0xffu;
    raw[e + 0xa8u] = 0x3fu; raw[e + 0xa9u] = 0x08u; raw[e + 0xb0u] = 1u;
    memcpy(t, raw, sizeof t);
    fpvos_rxdfe_cal k;
    fpvos_rxdfe_cal_entry(t, 2u, 3u, &k);
    assert(k.valid == 1u && k.mode == 4u && k.g1 == -52 && k.g0 == 2111u);
    assert(fpvos_rxdfe_cal_valid(&k) == 1);
    fpvos_rxdfe_cal_entry(t, 1u, 0u, &k);
    assert(k.valid == 0u && k.g0 == 0u && fpvos_rxdfe_cal_valid(&k) == 0);

    /* Reject zero / wildly out-of-range g0 even if valid=1 */
    fpvos_rxdfe_cal bad_cal = { .valid = 1u, .mode = 2u, .g1 = 0, .g0 = 0u };
    assert(fpvos_rxdfe_cal_valid(&bad_cal) == 0);
    bad_cal.g0 = 500u;
    assert(fpvos_rxdfe_cal_valid(&bad_cal) == 0);
    bad_cal.g0 = 4000u;
    assert(fpvos_rxdfe_cal_valid(&bad_cal) == 0);
    assert(fpvos_rxdfe_cal_valid(NULL) == 0);

    /* 4. HW DCOC + IQMC guard (fpvos_rxdfe_apply_hw_cal) */
    fpvos_rxdfe_cal good_cal = { .valid = 1u, .mode = 2u, .g1 = -62, .g0 = 2034u };

    /* 4a. Stock L1C already enabled valid IQMC + 4-tap delay FIR -> preserve d[10..13] untouched, keep DCOC on */
    memset(d, 0, sizeof d);
    d[6] = 0x2a879f01u; d[10] = 0x03fe01fbu; d[11] = 0x000903feu; d[12] = 0x0000b502u; d[13] = 0x8fc207f2u;
    fpvos_rxdfe_apply_hw_cal(d, &good_cal);
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 0u);
    assert(d[10] == 0x03fe01fbu && d[11] == 0x000903feu && d[12] == 0x0000b502u && d[13] == 0x8fc207f2u);

    /* 4b. Stock bypassed DCOC & IQMC -> DCOC enabled, IQMC populated from valid boot cal */
    d[6] = 0x2af79f01u; d[10] = 0u; d[11] = 0x12345678u; d[12] = 0x0000b504u; d[13] = 0x80000800u;
    fpvos_rxdfe_apply_hw_cal(d, &good_cal);
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 0u);
    assert(r.g0 == 2034u && r.g1 == -62 && r.iq_mode == 2u);
    assert(d[10] == FPVOS_RXDFE_W10_IDENTITY && d[11] == 0u);
    assert((d[12] & ~7u) == 0x0000b500u && (d[13] & FPVOS_RXDFE_W13_IQ_EN) != 0u);

    /* 4c. Stock bypassed IQMC and boot cal is invalid (g0 == 0) -> DCOC enabled, IQMC stays bypassed */
    d[6] = 0x2af79f01u; d[13] = 0u;
    fpvos_rxdfe_apply_hw_cal(d, &bad_cal);
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 3u);

    /* 4d. Corrupted descriptor (iq_bypass == 0 but g0 == 0) with no valid cal -> forced to IQMC bypass! */
    d[6] = 0x2a879f01u; d[13] = 0x80000000u;
    fpvos_rxdfe_apply_hw_cal(d, &bad_cal);
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 3u);

    /* 5. rf_nvram.bin Band 4 RX offsets */
    int8_t nv_off[4];
    fpvos_rfnvram_b4_rx_off(0x0e0eff08u, nv_off);
    assert(nv_off[0] == 8 && nv_off[1] == -1 && nv_off[2] == 14 && nv_off[3] == 14);

    printf("fpvos_rxdfe_test: all tests passed\n");
    return 0;
}
