#include "pace.h"
enum { GROUP = 16,                // a multiple of the usual pattern of layers, so that their shares come out right
    ENOUGH = 2 * GROUP, COSTS = 8, JUMP = 1000000,
    LATE = 400000,                  // the player keeps enough pictures ready to bridge less than this
    RISE = 80 };                    // percent of the time decoding may take with one more level

void pace_seen(struct pace *p, int64_t at, unsigned level) {
    if (p->count) {
        const int64_t last = p->seen[(p->next + PACE_WINDOW - 1) % PACE_WINDOW].at;
        if (at > last + JUMP || at < last - JUMP) p->count = 0;
    }
    if (!p->count) { p->newest = at; p->behind = 0; }
    if (at > p->newest) {
        p->behind -= at - p->newest;
        if (p->behind < 0) p->behind = 0;
        p->newest = at;
    }
    p->seen[p->next].at = at;
    p->seen[p->next].level = (uint8_t)(level < PACE_ALL ? level : PACE_ALL);
    p->next = (p->next + 1) % PACE_WINDOW;
    if (p->count < PACE_WINDOW) p->count++;
}
void pace_took(struct pace *p, uint32_t us) {
    if (us > JUMP) us = JUMP;
    p->cost = p->costs ? p->cost - p->cost / 8 + us / 8 : us;
    if (p->costs < COSTS) p->costs++;
    p->behind = p->behind + us < 2 * LATE ? p->behind + us : 2 * LATE;
}
// The highest level that can be decoded in time.
static unsigned affordable(const struct pace *p) {
    if (p->count < ENOUGH || p->costs < COSTS) return PACE_ALL - p->dropped;
    uint32_t pictures[PACE_LEVELS] = {0};
    int64_t first = INT64_MAX, last = INT64_MIN;
    const uint32_t count = p->count / GROUP * GROUP;
    for (unsigned i = 0; i < count; i++) {
        const unsigned n = (p->next + PACE_WINDOW - 1 - i) % PACE_WINDOW;
        if (p->seen[n].at < first) first = p->seen[n].at;
        if (p->seen[n].at > last) last = p->seen[n].at;
        pictures[p->seen[n].level]++;
    }
    const uint64_t time = (uint64_t)(last - first) * count / (count - 1);
    if (!time) return PACE_ALL - p->dropped;
    uint32_t total = count;
    for (unsigned level = PACE_ALL; level; total -= pictures[level--])
        if ((uint64_t)total * p->cost * 100 <= time * (level > PACE_ALL - p->dropped ? RISE : 100)) return level;
    return 0;
}
bool pace_wants(struct pace *p, unsigned level, bool key, bool joins, bool in_time) {
    if (level > PACE_ALL) level = PACE_ALL;
    const unsigned now = PACE_ALL - p->dropped, best = in_time ? affordable(p) : PACE_ALL;
    if (best < now ? p->behind >= LATE : key) p->dropped = (uint8_t)(PACE_ALL - best);
    else if (joins && level == now + 1 && level <= best) p->dropped--;
    return level <= PACE_ALL - p->dropped;
}
