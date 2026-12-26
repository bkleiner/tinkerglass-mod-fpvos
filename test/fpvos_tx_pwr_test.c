/*
 * fpvos_tx_pwr_test.c — Host unit tests for stock-faithful Goggles 3 TX power solver,
 * calibration blob validation, live SCP thermal throttle/cutoff, Band-3/4/5 TX resonator
 * & RC-calibrated TX LPF, 100 ms duty-cycle guard, TXDFE IQMC/DC patching, and region
 * mapping (include/fpvos_tx_pwr.h, service/fpvos_tx_cal.c).
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <signal.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "ar8030_tx.h"
#include "fpvos_tx_cal.h"
#include "fpvos_tx_pwr.h"
#include "s2_loader.h"
#include "tg_fpvos_contract.h"

/* Host stubs for symbols referenced by cmd_tx_safe() in service/fpvos_tx_cal.c */
volatile sig_atomic_t g_stop = 0;
uint8_t *fpvos_load_ap_image(size_t *out_len) { (void)out_len; return NULL; }
uint8_t *fpvos_load_l1c_image(size_t *out_len) { (void)out_len; return NULL; }
int fpvos_radio_load(const s2_load_plan *plan, const volatile int *stop) { (void)plan; (void)stop; return -1; }
int fpvos_radio_stock(void) { return 0; }

_Static_assert((uint32_t)TG_S2DSP_PWR_TABLE_SHM_BASE == FPVOS_TX_PWR_TABLE_ADDR, "pwr_table_shm_base");
_Static_assert((uint32_t)TG_S2DSP_RF_NVRAM_BASE == FPVOS_TX_RF_NVRAM_ADDR, "rf_nvram_base");
_Static_assert((uint32_t)TG_S2DSP_AMT_SHM_BASE == FPVOS_TX_AMT_TABLE_ADDR, "amt_shm_base");
_Static_assert((uint32_t)TG_S2DSP_RF_NVRAM_B4_TX_OFF == FPVOS_TX_RFNV_GAIN_TBL + 4u * 0x13cu, "rf_nvram_b4_tx_off");

static int g_fail;
#define CHECK(c)                                                                  \
    do {                                                                          \
        if (!(c)) {                                                               \
            fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #c); \
            g_fail++;                                                             \
        }                                                                         \
    } while (0)

static void wr32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v & 0xffu);
    p[1] = (uint8_t)((v >> 8) & 0xffu);
    p[2] = (uint8_t)((v >> 16) & 0xffu);
    p[3] = (uint8_t)((v >> 24) & 0xffu);
}

/* Build synthetic stock-format pwr.bin (8 KiB), rf_nvram.bin (10 KiB), and amt.bin (24 KiB). */
static void make_synthetic_blobs(uint8_t pwr[8192], uint8_t rf[10240], uint8_t amt[24576]) {
    memset(pwr, 0, 8192u);
    memset(rf, 0, 10240u);
    memset(amt, 0, 24576u);

    /* pwr.bin:
     *   Band 3 (5470..5724 MHz, 255 ch/mode @ 0x0b0e): +18.0 dBm (36 half-dBm)
     *   Band 4 (5725..5874 MHz, 150 ch/mode @ 0x1504): +12.5 dBm (25 half-dBm),
     *          with 5725 MHz (ch 0) and 5845 MHz (ch 120) marked 0x9c (-100 = forbidden)
     *   Band 5 (5875..5924 MHz,  50 ch/mode @ 0x1ae0): +16.0 dBm (32 half-dBm) */
    for (uint32_t m = 0u; m < 10u; m++) {
        for (uint32_t c = 0u; c < 255u; c++) pwr[FPVOS_TX_PWR_B3_OFF + m * 255u + c] = 36u;
        for (uint32_t c = 0u; c < 150u; c++) pwr[FPVOS_TX_PWR_B4_OFF + m * 150u + c] = 25u;
        pwr[FPVOS_TX_PWR_B4_OFF + m * 150u + 0u]   = 0x9cu; /* 5725 MHz forbidden */
        pwr[FPVOS_TX_PWR_B4_OFF + m * 150u + 120u] = 0x9cu; /* 5845 MHz forbidden */
        for (uint32_t c = 0u; c < 50u; c++)  pwr[FPVOS_TX_PWR_B5_OFF + m * 50u + c]  = 32u;
    }

    /* rf_nvram.bin: antenna offsets (0.25 dB signed) + 79-entry monotonic TX gain LUTs
     * + 23-point temperature compensation curves for Bands 3, 4, 5. */
    for (uint32_t b = 3u; b <= 5u; b++) {
        rf[FPVOS_TX_RFNV_ANT_OFF + b * 8u + 0u] = (uint8_t)(int8_t)(-4); /* ANT0: -1.00 dB */
        rf[FPVOS_TX_RFNV_ANT_OFF + b * 8u + 1u] = (uint8_t)(int8_t)(0);  /* ANT1:  0.00 dB */
        rf[FPVOS_TX_RFNV_ANT_OFF + b * 8u + 2u] = (uint8_t)(int8_t)(+4); /* ANT2: +1.00 dB */
        rf[FPVOS_TX_RFNV_ANT_OFF + b * 8u + 3u] = (uint8_t)(int8_t)(-2); /* ANT3: -0.50 dB */

        /* Stock 79-entry LUT: e[0] low byte in [0x80..0xf8], shift 0; e[78] low byte in [1..0x30], shift <= 2. */
        uint8_t *gtbl = rf + FPVOS_TX_RFNV_GAIN_TBL + b * 0x13cu;
        for (uint32_t i = 0u; i < 79u; i++) {
            uint32_t rfic  = 0xc0u - (i * (0xc0u - 0x04u)) / 78u;
            uint32_t shift = (i < 60u) ? 0u : ((i < 70u) ? 1u : 2u);
            wr32(gtbl + i * 4u, (shift << 28) | rfic);
        }

        /* 23-point temperature curve: -50 C .. +60 C in 5 C steps */
        rf[FPVOS_TX_RFNV_TEMP_EN + b] = 1u;
        for (uint32_t i = 0u; i < 23u; i++) {
            int8_t dt_c = (int8_t)(-50 + (int)i * 5);
            int8_t dhdb = (int8_t)(((int)i - 10) / 2); /* 0 at dT=0, +4 at dT=+40 C */
            rf[FPVOS_TX_RFNV_TEMP_CURVE + b * 46u + i * 2u + 0u] = (uint8_t)dt_c;
            rf[FPVOS_TX_RFNV_TEMP_CURVE + b * 46u + i * 2u + 1u] = (uint8_t)dhdb;
        }
    }

    /* amt.bin: bit 7 factory-cal flag, MHz step = 20, cal_temp = 25 C (en = 1), linear frequency trims */
    amt[FPVOS_TX_AMT_FLAGS_OFF] = 0x80u;
    for (uint32_t b = 3u; b <= 5u; b++) {
        for (uint32_t a = 0u; a < 4u; a++) {
            amt[FPVOS_TX_AMT_STEP_BASE + b * 8u + a] = 20u;
            amt[FPVOS_TX_AMT_TEMP_BASE + b * 16u + a * 2u + 0u] = 25u;
            amt[FPVOS_TX_AMT_TEMP_BASE + b * 16u + a * 2u + 1u] = 1u;
        }
    }
    for (uint32_t a = 0u; a < 4u; a++) {
        for (uint32_t i = 0u; i < 75u; i++) {
            amt[FPVOS_TX_AMT_B4_CAL_BASE + a * 75u + i] = (uint8_t)(int8_t)((int)(i / 10u) - 3);
        }
    }
}

static void test_blob_validation_and_temps(void) {
    static uint8_t pwr[8192], rf[10240], amt[24576];
    make_synthetic_blobs(pwr, rf, amt);

    uint32_t crc = 0u;
    CHECK(fpvos_tx_pwr_validate_blobs(pwr, rf, amt, &crc) == 0x07u);
    CHECK(crc != 0u);

    /* Missing factory-cal bit 0x80 -> amt fails validation */
    amt[FPVOS_TX_AMT_FLAGS_OFF] = 0x00u;
    CHECK(fpvos_tx_pwr_validate_blobs(pwr, rf, amt, NULL) == 0x03u);
    amt[FPVOS_TX_AMT_FLAGS_OFF] = 0x80u;

    /* Blank pwr.bin -> pwr fails validation */
    static uint8_t zero_pwr[8192];
    memset(zero_pwr, 0, sizeof zero_pwr);
    CHECK(fpvos_tx_pwr_validate_blobs(zero_pwr, rf, amt, NULL) == 0x06u);

    /* Blank rf_nvram -> rf fails validation */
    static uint8_t bad_rf[10240];
    memset(bad_rf, 0, sizeof bad_rf);
    CHECK(fpvos_tx_pwr_validate_blobs(pwr, bad_rf, amt, NULL) == 0x05u);

    /* SCP thermal evaluation */
    struct fpvos_tx_temps t;
    fpvos_tx_temps_eval(35, 38, 420, &t); /* 35 C, 38 C, 42.0 C */
    CHECK(t.valid == 1u && t.throttle == 0u && t.cutoff == 0u);

    /* Uninitialized / zero sensors -> invalid -> hard cutoff */
    fpvos_tx_temps_eval(0, 0, 0, &t);
    CHECK(t.valid == 0u && t.cutoff == 1u);

    /* PA0 >= 80 C -> throttle (-6 dB) */
    fpvos_tx_temps_eval(80, 40, 550, &t);
    CHECK(t.valid == 1u && t.throttle == 1u && t.cutoff == 0u);

    /* Die >= 90.0 C -> throttle */
    fpvos_tx_temps_eval(60, 60, 900, &t);
    CHECK(t.valid == 1u && t.throttle == 1u && t.cutoff == 0u);

    /* PA1 >= 85 C -> hard cutoff */
    fpvos_tx_temps_eval(60, 85, 650, &t);
    CHECK(t.valid == 1u && t.cutoff == 1u);

    /* Die >= 95.0 C -> hard cutoff */
    fpvos_tx_temps_eval(60, 60, 950, &t);
    CHECK(t.valid == 1u && t.cutoff == 1u);
}

static void test_resonator_and_lpf(void) {
    uint8_t r45 = 0u, r41 = 0u, b9 = 0u;
    /* Band 4: 5839 MHz -> nf = 2653 -> idx = 42 -> tbl1=0, tbl2=0, tbl0=6 */
    fpvos_tx_resonator_lookup(5839000u, &r45, &r41, &b9);
    CHECK(r45 <= 20u && r41 <= 2u && b9 <= 28u);
    CHECK(r45 == 0u && r41 == 0u && b9 == 6u);

    /* Band 3: 5500 MHz -> nf = 2314 -> higher cap code & band bit 1 */
    uint8_t r45_lo = 0u, r41_lo = 0u, b9_lo = 0u;
    fpvos_tx_resonator_lookup(5500000u, &r45_lo, &r41_lo, &b9_lo);
    CHECK(r45_lo > r45 && b9_lo > b9 && r41_lo == 1u);

    /* Band 5: 5912 MHz (checks stock idx 45 typo clamp) */
    uint8_t r45_hi = 0u, r41_hi = 0u, b9_hi = 0u;
    fpvos_tx_resonator_lookup(5912000u, &r45_hi, &r41_hi, &b9_hi);
    CHECK(b9_hi <= b9 && r41_hi == 0u);

    /* RC-calibrated TX analog LPF capacitor */
    for (uint32_t rc = 0u; rc <= 31u; rc++) {
        uint8_t c10 = fpvos_tx_lpf_cap(rc, FPVOS_TX_LPF_MULT_10M);
        uint8_t c20 = fpvos_tx_lpf_cap(rc, FPVOS_TX_LPF_MULT_20M);
        uint8_t c40 = fpvos_tx_lpf_cap(rc, FPVOS_TX_LPF_MULT_40M);
        CHECK(c40 >= 3u && c40 <= c20 && c20 <= c10);
    }
}

static void test_solver_chain(void) {
    static uint8_t pwr[8192], rf[10240], amt[24576];
    make_synthetic_blobs(pwr, rf, amt);

    struct fpvos_tx_temps t_ok, t_hot, t_cut;
    fpvos_tx_temps_eval(35, 35, 450, &t_ok);
    fpvos_tx_temps_eval(81, 40, 600, &t_hot);
    fpvos_tx_temps_eval(86, 40, 600, &t_cut);

    struct fpvos_tx_pwr_query q;
    struct fpvos_tx_pwr_solution sol;
    memset(&q, 0, sizeof q);
    q.freq_khz    = 5839000u;
    q.ant_idx     = 2u;
    q.pwr_mode    = 2u;
    q.req_pwr_hdb = 20; /* +10.0 dBm */

    /* Normal Band-4 solve */
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
    CHECK(sol.reject_mask == 0u);
    CHECK(sol.band == 4u && sol.tx_lane == 2u && sol.spdt_b2 == 0x01u && sol.fem_tx_b1 == 0x14u);
    CHECK(sol.pwr_bin_cap_hdb == 25);
    CHECK(sol.eff_target_hdb == 20);
    CHECK(sol.rfnv_ant_off_q2 == 4);
    CHECK(sol.gain_idx <= FPVOS_TX_GAIN_IDX_MAX);
    CHECK(sol.txdfe_dig_gain == 0x80u || sol.txdfe_dig_gain == 0x40u || sol.txdfe_dig_gain == 0x20u);

    /* Regulatory ceiling clamps requested power (+24 dBm -> clamped to pwr.bin +12.5 dBm) */
    q.req_pwr_hdb = 48;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 62, &t_ok, &sol);
    CHECK(sol.reject_mask == 0u && sol.eff_target_hdb == 25);

    /* User cap clamps below pwr.bin (+8.0 dBm = 16 hdb) */
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 16, &t_ok, &sol);
    CHECK(sol.reject_mask == 0u && sol.eff_target_hdb == 16);

    /* MIMO -3 dB (6 half-dBm) backoff */
    q.req_pwr_hdb = 25;
    q.mimo_2tx    = 1u;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
    CHECK(sol.reject_mask == 0u && sol.eff_target_hdb == 19); /* 25 - 6 */
    q.mimo_2tx = 0u;

    /* Thermal throttle -6 dB (12 half-dBm) at PA >= 80 C */
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_hot, &sol);
    CHECK(sol.reject_mask == 0u && sol.eff_target_hdb == 13); /* 25 - 12 */

    /* Thermal cutoff at PA >= 85 C -> hard reject */
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_cut, &sol);
    CHECK((sol.reject_mask & FPVOS_TX_REJ_THERMAL_TRIP) != 0u);

    /* Forbidden channel (0x9c = 5725 MHz and 5845 MHz) -> hard reject */
    q.freq_khz = 5725000u;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
    CHECK((sol.reject_mask & FPVOS_TX_REJ_FORBIDDEN_CH) != 0u);
    q.freq_khz = 5845000u;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
    CHECK((sol.reject_mask & FPVOS_TX_REJ_FORBIDDEN_CH) != 0u);

    /* RX-only antenna ANT4 -> hard reject */
    q.freq_khz = 5839000u;
    q.ant_idx  = 4u;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
    CHECK((sol.reject_mask & FPVOS_TX_REJ_BAD_ANT) != 0u);

    /* Out-of-band frequency -> hard reject */
    q.ant_idx  = 2u;
    q.freq_khz = 5400000u;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
    CHECK((sol.reject_mask & FPVOS_TX_REJ_BAD_FREQ) != 0u);

    /* Band 3 & Band 5 dispatch */
    q.freq_khz = 5600000u;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 62, &t_ok, &sol);
    CHECK(sol.reject_mask == 0u && sol.band == 3u && sol.pwr_bin_cap_hdb == 36);
    q.freq_khz = 5900000u;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 62, &t_ok, &sol);
    CHECK(sol.reject_mask == 0u && sol.band == 5u && sol.pwr_bin_cap_hdb == 32);

    /* Invalid blob mask -> hard reject */
    q.freq_khz = 5839000u;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x03u, 25, &t_ok, &sol);
    CHECK((sol.reject_mask & FPVOS_TX_REJ_BLOBS_INVALID) != 0u);

    /* Monotonicity: requesting lower power produces higher gain_idx (lower RF power) */
    q.req_pwr_hdb = 24;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
    uint8_t idx_hi = sol.gain_idx;
    q.req_pwr_hdb = 0;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
    uint8_t idx_lo = sol.gain_idx;
    CHECK(idx_lo > idx_hi);

    /* Extreme low power clamps to index 78 and shifts dig_gain down to 0x20 */
    q.req_pwr_hdb = -40;
    fpvos_tx_pwr_solve(&q, pwr, rf, amt, 0x07u, 25, &t_ok, &sol);
    CHECK(sol.gain_idx == FPVOS_TX_GAIN_IDX_MAX && sol.txdfe_dig_gain == 0x20u);
}

static void test_duty_cycle_region_and_txdfe_cal(void) {
    /* Region country-code mapping */
    CHECK(fpvos_tx_region_from_cc("US") == FPVOS_TX_REGION_FCC);
    CHECK(fpvos_tx_region_from_cc("ca") == FPVOS_TX_REGION_FCC);
    CHECK(fpvos_tx_region_from_cc("DE") == FPVOS_TX_REGION_CE);
    CHECK(fpvos_tx_region_from_cc("GB") == FPVOS_TX_REGION_CE);
    CHECK(fpvos_tx_region_from_cc("XX") == FPVOS_TX_REGION_CE); /* unknown -> conservative CE */
    CHECK(fpvos_tx_region_from_cc(NULL) == FPVOS_TX_REGION_CE);

    /* 100 ms sliding-window duty-cycle guard (<= 50% = 6,144,000 ticks) */
    struct fpvos_tx_duty d;
    fpvos_tx_duty_reset(&d);
    /* Typical 5/10/20 MHz uplink: 232,887 ticks (~1.895 ms) every 5.63 ms (~33.6% duty) -> always allowed */
    for (uint32_t ms = 0u; ms < 300u; ms++) {
        fpvos_tx_duty_tick(&d);
        if ((ms % 6u) == 0u) {
            CHECK(fpvos_tx_duty_allow(&d, 232887u, TG_S2DSP_TX_DUTY_MAX_TICKS) == 1);
            fpvos_tx_duty_record(&d, 232887u);
        }
    }
    /* 40 MHz TDD uplink: 232,887 ticks (~1.895 ms) every 4.234 ms (~44.7% duty) -> always allowed */
    fpvos_tx_duty_reset(&d);
    for (uint32_t ms = 0u, next_q10 = 0u; ms < 300u; ms++) {
        fpvos_tx_duty_tick(&d);
        if ((ms << 10) >= next_q10) {
            CHECK(fpvos_tx_duty_allow(&d, 232887u, TG_S2DSP_TX_DUTY_MAX_TICKS) == 1);
            fpvos_tx_duty_record(&d, 232887u);
            next_q10 += 4336u; /* 4.234 ms * 1024 */
        }
    }
    /* Burst flood (100% duty attempt: 122,880 ticks every 1 ms) must reject once > 50 ms */
    fpvos_tx_duty_reset(&d);
    uint32_t allowed = 0u, rejected = 0u;
    for (uint32_t ms = 0u; ms < 100u; ms++) {
        fpvos_tx_duty_tick(&d);
        if (fpvos_tx_duty_allow(&d, 122880u, TG_S2DSP_TX_DUTY_MAX_TICKS)) {
            fpvos_tx_duty_record(&d, 122880u);
            allowed++;
        } else {
            rejected++;
        }
    }
    CHECK(allowed == 50u && rejected == 50u);
    /* After 100 idle ticks, sliding window clears and TX is allowed again */
    for (uint32_t ms = 0u; ms < 100u; ms++) fpvos_tx_duty_tick(&d);
    CHECK(fpvos_tx_duty_allow(&d, 204800u, TG_S2DSP_TX_DUTY_MAX_TICKS) == 1);

    /* TXDFE descriptor stock defaults & IQMC/DC patching invariants */
    uint32_t desc[AR8030_S2_TXDFE_DESC_WORDS];
    CHECK(ar8030_s2_build_txdfe_desc(0x73100000u, 10240u, 0x50u, desc) == 0);
    CHECK(desc[19] == 0x1fba0000u);
    CHECK(desc[25] == 0x0007fc00u);
    CHECK(desc[26] == 0x30000800u);

    struct fpvos_tx_cal cal = {
        .flags = FPVOS_TX_CAL_IQMC_EN | FPVOS_TX_CAL_DC_EN,
        .c_phase = -12,
        .g_q = 0x0810u,
        .dc_i = 25,
        .dc_q = -30,
    };
    fpvos_tx_desc_apply_cal(desc, 0x40u, &cal);
    CHECK((desc[16] & 0x1ffu) == 0x40u);
    CHECK((desc[16] & (1u << 12)) == 0u);           /* 1-tap IQMC un-bypassed */
    CHECK((desc[16] & (1u << 9)) == 0u);            /* TX DC un-bypassed */
    CHECK((desc[19] & 0xffff0000u) == 0x1fba0000u); /* upper 16 bits preserved */
    CHECK((desc[19] & 0x0fffu) == ((uint32_t)(-12) & 0x0fffu));
    CHECK(desc[25] == 0x0007fc00u);                 /* 0x1ff << 10 preserved */
    CHECK(desc[26] == ((4u << 28) | 0x0810u));      /* 1-tap IQMC mode 4 + g_q */
    CHECK(desc[27] == (((uint32_t)25 & 0xfffu) | (((uint32_t)(-30) & 0xfffu) << 16)));

    /* Reject mask formatting helper */
    char buf[128];
    fpvos_tx_fmt_reject(0u, buf, sizeof buf);
    CHECK(strcmp(buf, "OK") == 0);
    fpvos_tx_fmt_reject(FPVOS_TX_REJ_FORBIDDEN_CH | FPVOS_TX_REJ_THERMAL_TRIP, buf, sizeof buf);
    CHECK(strstr(buf, "FORBIDDEN_CH") != NULL && strstr(buf, "THERMAL_TRIP") != NULL);
}

int main(void) {
    test_blob_validation_and_temps();
    test_resonator_and_lpf();
    test_solver_chain();
    test_duty_cycle_region_and_txdfe_cal();
    if (g_fail) {
        fprintf(stderr, "fpvos_tx_pwr_test: %d failure(s)\n", g_fail);
        return 1;
    }
    printf("fpvos_tx_pwr_test: OK\n");
    return 0;
}
