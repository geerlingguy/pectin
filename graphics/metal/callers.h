#pragma once
/* Which functions ask the device for something, and the answer each one gets. Finding a function by an address in it
 * takes tens of microseconds, and Metal's list of pixel formats asks from many places in one function.
 * So the answer belongs to the function: to all addresses from its start to the last place in it that has asked. */
#include <stdint.h>

#define CALLERS_KEPT 8u
struct caller { uintptr_t first, last; int answer; };
struct callers { unsigned int lock, next; struct caller known[CALLERS_KEPT]; };

/* 1 or 0, or -1 for an address that no known range has. The caller holds the lock. */
static int callers_find(const struct callers *c, uintptr_t address) {
    for (unsigned i = 0; i < CALLERS_KEPT; ++i)
        if (c->known[i].first && address >= c->known[i].first && address <= c->known[i].last) return c->known[i].answer;
    return -1;
}
/* start: the function's first address, 0 if it has no name. The oldest of more than CALLERS_KEPT functions goes. */
static void callers_add(struct callers *c, uintptr_t start, uintptr_t address, int answer) {
    if (!start || start > address) start = address;
    for (unsigned i = 0; i < CALLERS_KEPT; ++i) {
        if (c->known[i].first != start) continue;
        if (address > c->known[i].last) c->known[i].last = address;
        return;
    }
    c->known[c->next++ % CALLERS_KEPT] = (struct caller){start, address, answer};
}
