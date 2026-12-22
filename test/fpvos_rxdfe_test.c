/* Host test: decoding of the stock L1C's RXDFE descriptor and boot IQ calibration (include/fpvos_rxdfe.h). */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "fpvos_rxdfe.h"

int main(void) {
    uint32_t d[FPVOS_RXDFE_DESC_WORDS] = { 0 };
    fpvos_rxdfe_info r;

    /* no correction, DC removal off: FUN_730199fa's values with the bypass flag set */
    d[6] = 0x3ff78001u; d[10] = 0x01ff0000u; d[12] = 0x0000b504u; d[13] = 0x80000800u;
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 1u && r.iq_bypass == 3u && r.iq_mode == 4u && r.g0 == 2048u && r.g1 == 0);
    assert(r.c00 == 0u && r.c01 == 0x1ffu && r.c10 == 0u && r.c11 == 0u && r.coeff == 0u && r.dc_i == 0 && r.dc_q == 0);

    /* correction on, DC removal on, negative values */
    d[6] = 0x3f878001u; d[9] = 0x0ffe0003u; d[11] = 0x02000001u; d[12] = 0x0800b504u;
    d[13] = 0x80000000u | (((uint32_t)-52 & 0xfffu) << 16) | 2111u;
    fpvos_rxdfe_decode(d, &r);
    assert(r.dc_bypass == 0u && r.iq_bypass == 0u && r.g0 == 2111u && r.g1 == -52);
    assert(r.c10 == 1u && r.c11 == 0x200u && r.coeff == 0x800u && r.dc_i == 3 && r.dc_q == -2);
    d[6] = 0x3f978001u;
    fpvos_rxdfe_decode(d, &r);
    assert(r.iq_bypass == 1u);

    /* the last descriptor is the one before the next, round the ring of 32 */
    assert(fpvos_rxdfe_last_off(0u, 1u) == 0u);
    assert(fpvos_rxdfe_last_off(0u, 0u) == 31u * 0xa0u);
    assert(fpvos_rxdfe_last_off(1u, 5u) == 0x1400u + 4u * 0xa0u);
    assert(fpvos_rxdfe_last_off(3u, 0u) + 0xa0u == 4u * 0x1400u);

    /* calibration: band * 0x120 + ant * 0x24, from +0x90 on; the last entry must lie inside the read */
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
    fpvos_rxdfe_cal_entry(t, 1u, 0u, &k);
    assert(k.valid == 0u && k.g0 == 0u);

    printf("fpvos_rxdfe_test: all tests passed\n");
    return 0;
}
