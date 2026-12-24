// Which pictures to decode when there are more than the decoder can manage:
// whole temporal layers go, from the top, so that the rest stays evenly spaced.
#ifndef MH_PACE_H
#define MH_PACE_H
#include <stdbool.h>
#include <stdint.h>
enum { PACE_LEVELS = 8, PACE_ALL = PACE_LEVELS - 1, PACE_WINDOW = 64 };
struct pace {
    struct { int64_t at; uint8_t level; } seen[PACE_WINDOW];    // the last pictures, wanted or not
    unsigned count, next;
    uint32_t cost, costs;           // smoothed microseconds per decoded picture, and how many went into it
    int64_t newest, behind;         // the latest time seen, and how far decoding has fallen behind, microseconds
    uint8_t dropped;                // levels from the top that are skipped
};
void pace_seen(struct pace *p, int64_t at, unsigned level);     // at: when it is shown, microseconds
void pace_took(struct pace *p, uint32_t us);
// key: nothing after it refers to a picture before it. joins: no picture of its
// level that comes later refers to one before it.
bool pace_wants(struct pace *p, unsigned level, bool key, bool joins, bool in_time);
#endif
