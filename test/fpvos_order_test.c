/*
 * fpvos_order_test.c — packets that come damaged, late, twice or not at all.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#undef NDEBUG
#include <assert.h>
#include <stdio.h>

#include "fpvos_order.h"

static fpvos_order O;
static char got[256];
static int n;

static void out(void) {
    const fpvos_order_packet *p;
    while ((p = fpvos_order_next(&O))) {
        assert(p->len == 1u && p->data[0] == (p->whole ? p->seq : 0xeeu));
        n += snprintf(got + n, sizeof got - (size_t)n, "%u%s ", p->seq, p->whole ? "" : "!");
    }
}
static void good(int s) { const uint8_t d = (uint8_t)s; fpvos_order_block(&O); fpvos_order_put(&O, d, 1, &d, 1u); out(); }
static void hurt(int s) { const uint8_t d = 0xeeu; fpvos_order_block(&O); fpvos_order_put(&O, (uint8_t)s, 0, &d, 1u); out(); }
static void lost(void) { fpvos_order_block(&O); fpvos_order_lost(&O); out(); }
static void idle(void) { fpvos_order_block(&O); out(); }
static void is(const char *want) {
    if (strcmp(got, want)) printf("got \"%s\", not \"%s\"\n", got, want);
    assert(!strcmp(got, want));
    n = 0;
    got[0] = 0;
}
static void start(void) { fpvos_order_init(&O); n = 0; got[0] = 0; good(9); is("9 "); }

int main(void) {
    /* nothing is wrong: nothing waits, skipped numbers or not, over the end of the count too */
    start();
    for (int s = 10; s < 300; s += s % 7 ? 1 : 3) { char w[16]; good(s & 255); snprintf(w, sizeof w, "%d ", s & 255); is(w); }
    assert(O.missing && !O.late && !O.again && !O.mended);
    good(299 & 255); is(""); /* our answer was missed: the same again */
    assert(O.again + O.late == 1u);

    /* damaged, the good copy comes with the next burst: in its place, and the damaged one is never seen */
    start(); hurt(10); is(""); good(11); is(""); good(10); is("10 11 "); good(11); is(""); good(12); is("12 ");
    assert(O.mended == 1u && O.again == 1u && !O.missing);
    /* with the one after that */
    start(); hurt(10); good(11); hurt(10); good(12); is(""); good(10); is("10 11 12 ");
    assert(O.mended == 1u);
    /* never: the damaged one goes out after 14 ms, its good slices are of use */
    start(); hurt(10); good(11); good(12); good(13); good(14); is(""); good(15); is("10! 11 12 13 14 15 "); good(10); is("");
    assert(!O.mended && O.again == 1u);
    /* also when nothing else comes */
    start(); hurt(10); for (int i = 0; i < 4; i++) idle(); is(""); idle(); is("10! ");
    /* the notes: it came damaged, then the copy of the good one, then its own, 6 blocks later and too late */
    start(); O.half = 1u; hurt(10); O.half = 0u; good(11); good(12); good(13); good(14); good(11); good(10);
    assert(O.notes == 3u && O.note[0].what == FPVOS_ORDER_HURT && O.note[0].half == 1u && O.note[0].seq == 10u);
    assert(O.note[1].what == FPVOS_ORDER_COPY && !O.note[1].was_hurt && O.note[1].seq == 11u && O.note[1].after == 4u);
    assert(O.note[2].what == FPVOS_ORDER_COPY && O.note[2].was_hurt && O.note[2].after == 6u);
    /* two in a row */
    start(); hurt(10); hurt(11); good(10); is("10 "); good(11); is("11 "); good(12); is("12 ");
    assert(O.mended == 2u);

    /* lost, its number unknown: a number that is missing now may be it */
    start(); lost(); good(11); is(""); good(10); is("10 11 "); good(11); is(""); good(12); is("12 ");
    assert(O.mended == 1u && !O.late && !O.lost);
    /* both of a burst */
    start(); lost(); lost(); good(10); good(11); is("10 11 "); good(12); is("12 ");
    start(); lost(); lost(); good(12); is(""); good(10); is("10 "); good(11); is("11 12 ");
    /* it was an idle one: what follows does not wait */
    start(); lost(); good(10); good(11); is("10 11 ");
    /* it does not come: on after 14 ms, later ones do not wait any more */
    start(); lost(); good(11); good(12); good(13); good(14); is(""); good(15); is("11 12 13 14 15 "); good(17); is("17 ");
    assert(O.missing == 2u);
    good(10); is("");
    assert(O.late == 1u);

    /* the air unit starts anew */
    start(); good(200); is("200 "); good(201); is("201 "); hurt(202); good(5); is(""); good(100); is("100 ");

    /* anything, in any order: numbers only go up, whole ones come out once, and nothing stays for longer than it may */
    unsigned r = 1u;
    fpvos_order_init(&O);
    int next = 0, last = -1, held = 0;
    for (int i = 0; i < 200000; i++) {
        r = r * 1103515245u + 12345u;
        const unsigned k = r >> 16 & 15u;
        const int s = k < 5u && next > 3 ? next - 1 - (int)(r >> 21 & 3u) : (next += 1 + (k == 9u));
        const uint8_t d = (uint8_t)s;
        fpvos_order_block(&O);
        if (k == 7u) fpvos_order_lost(&O);
        else fpvos_order_put(&O, d, k != 8u, &d, 1u);
        const fpvos_order_packet *p;
        while ((p = fpvos_order_next(&O))) { const int up = (int8_t)(uint8_t)(p->seq - (uint8_t)last); assert(last < 0 || up > 0); last = p->seq; held = 0; }
        held = O.n ? held + 1 : 0;
        assert(O.n < FPVOS_ORDER_HELD && held <= (int)FPVOS_ORDER_WAIT);
    }
    assert(O.mended > 1000u);
    printf("fpvos_order_test: ok\n");
    return 0;
}
