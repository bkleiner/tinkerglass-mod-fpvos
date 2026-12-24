/*
 * fpvos_ground.h — our address on air, made from the goggles' chip serial.
 *
 * An air unit serves the address it was paired with, so ours has to stay the same when our files are gone, and differ
 * between two goggles. Real receivers make theirs from their radio chip's serial too. We send a hash: the serial itself
 * is not to be read from the air.
 *
 * Changing anything here gives all goggles another address, and every air unit has to be paired again.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef FPVOS_GROUND_H
#define FPVOS_GROUND_H

#include <stdint.h>
#include <string.h>

#define FPVOS_GROUND_SERIAL_MIN 8u

/* The address for a serial. 0, or -1 for one that cannot be real: too short, or the same character throughout. */
static inline int fpvos_ground_from_serial(const char *serial, size_t n, uint8_t ground[4]) {
    static const char k_what[] = "fpvos-ground-1:";
    size_t same = 0u;
    while (same < n && serial[same] == serial[n - 1u]) same++;
    if (n < FPVOS_GROUND_SERIAL_MIN || same == n) return -1;
    uint32_t h = 0x811c9dc5u; /* FNV-1a, then murmur3's finish: serials in a row differ in few characters */
    for (size_t i = 0; i < sizeof k_what - 1u; i++) h = (h ^ (uint8_t)k_what[i]) * 0x01000193u;
    for (size_t i = 0; i < n; i++) h = (h ^ (uint8_t)serial[i]) * 0x01000193u;
    h = (h ^ h >> 16) * 0x85ebca6bu;
    h = (h ^ h >> 13) * 0xc2b2ae35u;
    h ^= h >> 16;
    if (h == 0u || h == 0xffffffffu) h ^= 0x5a5a5a5au; /* both mean "not paired" to an air unit */
    for (int i = 0; i < 4; i++) ground[i] = (uint8_t)(h >> (24 - 8 * i));
    return 0;
}

/* The same from a kernel command line, by the name of the parameter. */
static inline int fpvos_ground_from_cmdline(const char *line, const char *name, uint8_t ground[4]) {
    const size_t len = strlen(name);
    for (const char *p = line; (p = strstr(p, name)) != NULL; p += len) {
        if ((p != line && p[-1] != ' ') || p[len] != '=') continue;
        return fpvos_ground_from_serial(p + len + 1u, strcspn(p + len + 1u, " \n"), ground);
    }
    return -1;
}

#endif /* FPVOS_GROUND_H */
