#include "../../media/hevc/src/pace.h"
#include <stdio.h>
static int bad;
#define CHECK(x) do { if (!(x)) { printf("FAIL line %d: %s\n", __LINE__, #x); bad = 1; } } while (0)
static struct pace p;
static int64_t at;
static unsigned skipped_since[PACE_LEVELS];     // a picture of that level was skipped, and none started it anew
// Plays pictures of a stream with the given layers, evenly spaced. Returns how many per second were wanted.
static double play(int seconds, int rate, unsigned layers, uint32_t cost, bool in_time, bool joins) {
    int wanted = 0;
    const int n = seconds * rate, group = 1 << (layers - 1);
    for (int i = 0; i < n; i++, at += 1000000 / rate) {
        unsigned level = 0;
        for (int k = i % group, half = group; k; k %= half) { half /= 2; level++; }
        const bool key = !(i % (rate * 2));
        pace_seen(&p, at, level);
        const bool want = pace_wants(&p, level, key, joins, in_time);
        if (key) { CHECK(want); for (unsigned l = 0; l < PACE_LEVELS; l++) skipped_since[l] = 0; }
        if (joins) skipped_since[level] = 0;
        for (unsigned l = 0; want && l <= level; l++) CHECK(!skipped_since[l]);    // what it may refer to is there
        if (!want) skipped_since[level] = 1;
        if (want) { wanted++; pace_took(&p, cost); }
    }
    return (double)wanted / seconds;
}
#define NEAR(x, y) do { const double v = (x); if (v < (y) * 0.93 || v > (y) * 1.07) { printf("FAIL line %d: %.1f, not %.1f\n", __LINE__, v, (double)(y)); bad = 1; } } while (0)
int main(void) {
    play(2, 120, 4, 26000, true, true);
    NEAR(play(10, 120, 4, 26000, true, true), 30);      // 38 a second are possible: two of four layers
    CHECK(p.dropped == PACE_ALL - 1);
    play(3, 120, 4, 5000, true, true);                  // the decoder got faster
    NEAR(play(10, 120, 4, 5000, true, true), 120);
    play(3, 120, 4, 26000, true, false);                // back up only at key pictures
    NEAR(play(10, 120, 4, 26000, true, false), 30);
    play(4, 120, 4, 5000, true, false);
    NEAR(play(10, 120, 4, 5000, true, false), 120);
    play(3, 120, 4, 26000, true, true);
    play(3, 120, 4, 26000, false, true);                // not for playback: everything
    NEAR(play(4, 120, 4, 26000, false, true), 120);
    p = (struct pace){0};
    play(2, 60, 1, 30000, true, true);                  // one layer that everything needs
    NEAR(play(4, 60, 1, 30000, true, true), 60);
    p = (struct pace){0};
    play(2, 60, 2, 12000, true, true);
    NEAR(play(4, 60, 2, 12000, true, true), 60);        // fast enough: nothing is skipped
    play(1, 60, 2, 13500, true, true);                  // between the two limits it stays as it is
    CHECK(p.dropped == PACE_ALL - PACE_ALL);
    at += 60000000; pace_seen(&p, at, 0); CHECK(p.count == 1);              // a jump starts the measurement again
    at -= 90000000; pace_seen(&p, at, 0); CHECK(p.count == 1);
    p = (struct pace){0};
    for (int i = 0; i < 200; i++) { pace_seen(&p, 0, 9); pace_took(&p, UINT32_MAX); CHECK(pace_wants(&p, 9, false, false, true)); }  // no usable times
    if (!bad) puts("PASS only whole layers are skipped, and only when there is no time for them");
    return bad;
}
