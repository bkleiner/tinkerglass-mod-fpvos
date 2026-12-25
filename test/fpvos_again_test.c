/* SPDX-License-Identifier: AGPL-3.0-or-later */
#include <assert.h>
#include <stdio.h>

#include "fpvos_again.h"

int main(void) {
    fpvos_again a = { 0 };
    assert(!fpvos_again_due(&a, 3000, 1u));
    /* known early: not before the reply is on its way, once, and not for the next burst's */
    fpvos_again_bad(&a, 77u);
    assert(a.at == 77u && !fpvos_again_due(&a, 500, 1u) && !fpvos_again_due(&a, 2700, 0u));
    assert(fpvos_again_due(&a, 2800, 1u) && !fpvos_again_due(&a, 2810, 1u) && a.times == 1u);
    /* known too late: the header is out */
    fpvos_again_bad(&a, 78u);
    assert(!fpvos_again_due(&a, FPVOS_AGAIN_TO + 1, 1u) && !a.bad && a.times == 1u);
    /* not for ever */
    fpvos_again_good(&a);
    for (unsigned n = 0u; n < 20u; n++) {
        fpvos_again_bad(&a, n);
        assert(fpvos_again_due(&a, 3000, 1u) == (n < FPVOS_AGAIN_MOST));
    }
    fpvos_again_good(&a);
    fpvos_again_bad(&a, 0u);
    assert(fpvos_again_due(&a, FPVOS_AGAIN_FROM, 1u));
    puts("fpvos_again: ok");
    return 0;
}
