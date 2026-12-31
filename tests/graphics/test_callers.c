/* Each function that asks is looked up a few times, not once for each place in it (graphics/metal/callers.h). */
#include <stdio.h>
#include <stdlib.h>
#include "callers.h"

#define CHECK(x) do { if (!(x)) { fprintf(stderr, "%s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
static unsigned lookups;

/* functions of 0x1000 bytes, of which every third gets a yes; those from 0x100000 on have no name */
static int ask(struct callers *c, uintptr_t address) {
    int answer = callers_find(c, address);
    const int right = address / 0x1000 % 3 == 0;
    if (answer < 0) {
        ++lookups;
        answer = right;
        callers_add(c, address >= 0x100000 ? 0 : address & ~(uintptr_t)0xfff, address, answer);
    }
    CHECK(answer == right);
    return answer;
}

int main(void) {
    static struct callers c;
    for (unsigned round = 0; round < 100; ++round)
        for (uintptr_t place = 4; place < 0x1000; place += 32) ask(&c, 0x3000 + place);
    CHECK(lookups == 128);   /* the first round only */
    lookups = 0;
    ask(&c, 0x3000);         /* the start of a known function */
    ask(&c, 0x4004);         /* its neighbor has an answer of its own */
    ask(&c, 0x2ffc);
    CHECK(lookups == 2);
    lookups = 0;
    ask(&c, 0x4004);
    ask(&c, 0x3ffc);
    ask(&c, 0x100010);
    ask(&c, 0x100010);
    CHECK(lookups == 2);     /* 0x3ffc is past the last place known, and an address without a name counts alone */
    for (unsigned i = 0; i < 100000; ++i) ask(&c, 0x3000 + (uintptr_t)(rand() % 0x40000 & ~3));
    puts("PASS a function that asks from many places is looked up once for each, and never gets another one's answer");
    return 0;
}
