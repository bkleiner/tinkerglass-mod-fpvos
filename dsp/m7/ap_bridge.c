/*
 * ap_bridge.c — Minimal volatile Cortex-M7 AP bridge for fpvOS on Sparrow2
 * (DJI Goggles 3 zv902, fw 01.00.1600).
 *
 * Loaded volatilely into free AP ITCM at 0x00051000 (replacing S2_START_SLOT
 * 0x898, calling stock omc_init first). Maps SHARERAM 0x73000000..0x733fffff
 * RW Non-Cacheable via unused MPU Region 12 and serves a small read-only
 * SHARERAM/mailbox command protocol over unused USB bulk interface 10
 * ("usb0bulk10"). Never touches TX or core-reset registers.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#include <stddef.h>
#include <stdint.h>

typedef int      (*omc_init_fn)(void);
typedef int      (*kal_task_create_fn)(void **handle, const void *attr);
typedef void     (*vtask_delay_fn)(uint32_t ticks);
typedef uint32_t (*xtask_tick_fn)(void);
typedef void    *(*dev_find_name_fn)(const char *name);
typedef void    *(*dev_open_id_fn)(uint32_t dev_id, uint16_t flags);
typedef int      (*dev_read_fn)(void *dev, uint32_t off, void *buf, uint32_t len);
typedef int      (*dev_write_fn)(void *dev, uint32_t off, const void *buf, uint32_t len);

/* Goggles 3 zv902 fw 01.00.1600 AP M7 entry points (Thumb bit 0 set). */
#define STOCK_OMC_INIT  ((omc_init_fn)0x0000a625u)
#define KAL_TASK_CREATE ((kal_task_create_fn)0x0001e3d1u)
#define VTASK_DELAY     ((vtask_delay_fn)0x00031809u)
#define XTASK_GET_TICK  ((xtask_tick_fn)0x000350edu)
#define DEV_FIND_NAME   ((dev_find_name_fn)0x0000e311u)
#define DEV_OPEN_ID     ((dev_open_id_fn)0x0000e36du)
#define DEV_READ        ((dev_read_fn)0x0000e399u)
#define DEV_WRITE       ((dev_write_fn)0x0000e425u)

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define MPU_RNR         0xe000ed98u
#define MPU_RBAR        0xe000ed9cu
#define MPU_RASR        0xe000eda0u

#define SHM_MIN         0x73200000u
#define SHM_MAX         0x73400000u
#define MAILBOX_MIN     0x733f8000u
#define MAILBOX_MAX     0x733f8100u

#define FPVS_MAGIC      0x53565046u /* 'FPVS' */
#define CMD_PING        1u
#define CMD_READ_SHM    2u
#define CMD_WRITE_MBOX  3u
#define MAX_SHM_READ    4096u

struct __attribute__((packed)) fpvs_req {
    uint32_t magic;
    uint32_t cmd;
    uint32_t a0;
    uint32_t a1;
};

struct __attribute__((packed)) fpvs_rsp {
    uint32_t magic;
    uint32_t cmd;
    uint32_t status;
    uint32_t len;
};

struct kal_task_attr {
    const char *name;
    void       *stack_buf;
    uint32_t    stack_size;
    uint32_t    priority;
    uint32_t    flags;
    void      (*entry)(void *);
    void       *arg;
    uint32_t    rsv[3];
};

static void   *g_task;
static uint8_t g_rx[256];
static uint8_t g_tx[MAX_SHM_READ];

static void map_shareram_mpu_r12(void) {
    REG32(MPU_RNR)  = 12u;
    REG32(MPU_RBAR) = 0x73000000u | 0x10u | 12u;
    /* XN=1, AP=3 (full RW), TEX=0 C=0 B=0 (Non-Cacheable), SIZE=21 (4 MiB), EN=1 */
    REG32(MPU_RASR) = 0x1308002bu;
    __asm__ volatile("dsb sy\n\tisb sy\n\t" ::: "memory");
}

static int usb_send_all(void *dev, const uint8_t *src, uint32_t len) {
    uint32_t sent = 0u, retries = 0u;
    while (sent < len) {
        uint32_t chunk = len - sent;
        if (chunk > 4096u) chunk = 4096u;
        int n = DEV_WRITE(dev, 0u, src + sent, chunk);
        if (n > 0) {
            sent += (uint32_t)n;
            retries = 0u;
        } else {
            if (++retries > 500u) return -1;
            VTASK_DELAY(1u);
        }
    }
    return 0;
}

static void send_rsp(void *dev, uint32_t cmd, uint32_t status,
                     const void *payload, uint32_t len) {
    struct fpvs_rsp hdr = { FPVS_MAGIC, cmd, status, len };
    if (usb_send_all(dev, (const uint8_t *)&hdr, (uint32_t)sizeof(hdr)) < 0) return;
    if (len > 0u && payload) (void)usb_send_all(dev, (const uint8_t *)payload, len);
}

static void fpvos_ap_task(void *arg) {
    (void)arg;
    VTASK_DELAY(300u);

    void *dev = NULL;
    for (int i = 0; i < 50 && !dev; i++) {
        dev = DEV_FIND_NAME("usb0bulk10");
        if (!dev) VTASK_DELAY(200u);
    }
    if (!dev) {
        for (;;) VTASK_DELAY(1000u);
    }

    uint32_t dev_id = *(uint32_t *)((uint8_t *)dev + 12u);
    void *opened = DEV_OPEN_ID(dev_id, 3u);
    if (!opened) {
        for (;;) VTASK_DELAY(1000u);
    }

    for (;;) {
        int n = DEV_READ(opened, 0u, g_rx, (uint32_t)sizeof(g_rx));
        if (n < 0) {
            VTASK_DELAY(20u);
            continue;
        }
        if (n < (int)sizeof(struct fpvs_req)) continue;

        const struct fpvs_req *req = (const struct fpvs_req *)g_rx;
        if (req->magic != FPVS_MAGIC) continue;

        switch (req->cmd) {
        case CMD_PING: {
            uint32_t info[6];
            info[0] = XTASK_GET_TICK();
            info[1] = 0x00010000u; /* bridge v1.0 */
            info[2] = REG32(MAILBOX_MIN + 0x00u);
            info[3] = REG32(MAILBOX_MIN + 0x04u);
            info[4] = REG32(MAILBOX_MIN + 0x08u);
            info[5] = REG32(MAILBOX_MIN + 0x0cu);
            send_rsp(opened, CMD_PING, 0u, info, (uint32_t)sizeof(info));
            break;
        }
        case CMD_READ_SHM: {
            uint32_t addr = req->a0 & ~3u;
            uint32_t len  = req->a1 & ~3u;
            if (len == 0u || len > MAX_SHM_READ || addr < SHM_MIN || addr > SHM_MAX - len) {
                send_rsp(opened, CMD_READ_SHM, 0xe0000001u, NULL, 0u);
                break;
            }
            const volatile uint32_t *src = (const volatile uint32_t *)(uintptr_t)addr;
            uint32_t *dst = (uint32_t *)g_tx;
            for (uint32_t i = 0u; i < len / 4u; i++) dst[i] = src[i];
            send_rsp(opened, CMD_READ_SHM, 0u, g_tx, len);
            break;
        }
        case CMD_WRITE_MBOX: {
            uint32_t addr = req->a0 & ~3u;
            if (addr < MAILBOX_MIN || addr >= MAILBOX_MAX) {
                send_rsp(opened, CMD_WRITE_MBOX, 0xe0000002u, NULL, 0u);
                break;
            }
            REG32(addr) = req->a1;
            send_rsp(opened, CMD_WRITE_MBOX, 0u, NULL, 0u);
            break;
        }
        default:
            send_rsp(opened, req->cmd, 0xdead0001u, NULL, 0u);
            break;
        }
    }
}

__attribute__((section(".text.entry")))
int fpvos_ap_entry(void) {
    map_shareram_mpu_r12();

    extern uint32_t __bss_start, __bss_end;
    for (uint32_t *p = &__bss_start; p < &__bss_end; p++) *p = 0u;

    int ret = STOCK_OMC_INIT();

    struct kal_task_attr attr = {
        .name       = "fpvos_ap",
        .stack_buf  = NULL,
        .stack_size = 0x1000u,
        .priority   = 0x1au,
        .flags      = 0u,
        .entry      = fpvos_ap_task,
        .arg        = NULL,
        .rsv        = { 0u, 0u, 0u },
    };
    (void)KAL_TASK_CREATE(&g_task, &attr);
    return ret;
}
