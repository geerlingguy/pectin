/* The thread that waits for new display colors, against a kernel with the connection lock of macOS: calls share it,
 * mapping memory takes it alone. WindowServer froze at the Apple logo when that thread slept on the connection that
 * draws. */
#include <IOKit/IOKitLib.h>
#include <assert.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <unistd.h>

enum { draws = 1, waits = 2 };
static pthread_rwlock_t connection[3] = {PTHREAD_RWLOCK_INITIALIZER, PTHREAD_RWLOCK_INITIALIZER, PTHREAD_RWLOCK_INITIALIZER};
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t event = PTHREAD_COND_INITIALIZER;
static uint64_t wanted, shown, changes;   /* matrices, and how often they changed */
static bool closed, refuses, asleep, film;
static unsigned interrupts;

static unsigned failures, handed;   /* what the kernel makes of a buffer that comes back */
static bool taken;
static kern_return_t call(mach_port_t port, uint32_t method, const uint64_t *in, uint32_t inputs, uint64_t *out,
                          uint32_t *outputs) {
    if (in[0] == 1 || in[0] == 2) {
        assert(port == draws && method == 21 && inputs == 5 && in[1] == 7 && in[2] == 1 && in[4] == 0);
        ++handed;
        if (in[0] == 2 ? in[3] != 1 : taken) ++failures;
        return in[0] == 1 && taken ? kIOReturnUnsupported : KERN_SUCCESS;
    }
    assert(method == 21 && inputs == 4 && in[0] == 8 && *outputs == 3);
    pthread_rwlock_rdlock(&connection[port]);
    pthread_mutex_lock(&lock);
    kern_return_t result = KERN_SUCCESS;
    if (refuses && port == draws) result = kIOReturnUnsupported;
    while (!result && !closed && !film && (wanted == shown || changes == in[2])) {
        if (interrupts) {
            --interrupts;
            result = kIOReturnAborted;
            break;
        }
        asleep = true;
        pthread_cond_broadcast(&event);
        pthread_cond_wait(&event, &lock);
    }
    asleep = false;
    if (!result && closed) result = kIOReturnNotOpen;
    out[0] = film ? 2 : 0;
    out[1] = film ? 9 : 7;
    out[2] = changes;
    film = false;
    pthread_mutex_unlock(&lock);
    pthread_rwlock_unlock(&connection[port]);
    return result;
}

/* What WindowServer does for every new buffer. The real one waits without an end. */
static bool maps(mach_port_t port) {
    for (int i = 0; i < 100; ++i) {
        if (!pthread_rwlock_trywrlock(&connection[port])) {
            pthread_rwlock_unlock(&connection[port]);
            return true;
        }
        usleep(2000);
    }
    return false;
}

#define IOConnectCallScalarMethod call
#include "renderer/tint.h"

static atomic_uint drawn;
static enum rv_again answer = RV_AGAIN_DONE;
static enum rv_again draw(void *context, unsigned display, uint32_t surface) {
    assert(context == &drawn && display == 0 && surface == 7);
    assert(maps(draws));   /* a conversion may need a buffer */
    pthread_mutex_lock(&lock);
    const enum rv_again result = answer;
    answer = RV_AGAIN_DONE;
    if (result == RV_AGAIN_DONE) shown = wanted;
    pthread_cond_broadcast(&event);
    pthread_mutex_unlock(&lock);
    ++drawn;
    return result;
}

static atomic_uint films;
static void refused(uint32_t surface) {
    assert(surface == 9);
    ++films;
}

static void *thread(void *port) {
    return (void *)(intptr_t)pectin_follow_tints((mach_port_t)(uintptr_t)port, draw, &drawn, refused);
}
static void until_asleep(void) {
    pthread_mutex_lock(&lock);
    while (!asleep) pthread_cond_wait(&event, &lock);
    pthread_mutex_unlock(&lock);
}
static void set(uint64_t matrix, enum rv_again first) {
    pthread_mutex_lock(&lock);
    wanted = matrix;
    ++changes;
    answer = first;
    asleep = false;
    pthread_cond_broadcast(&event);
    pthread_mutex_unlock(&lock);
}
static kern_return_t end(pthread_t t) {
    void *result;
    pthread_mutex_lock(&lock);
    closed = true;
    pthread_cond_broadcast(&event);
    pthread_mutex_unlock(&lock);
    pthread_join(t, &result);
    closed = false;
    return (kern_return_t)(intptr_t)result;
}

/* A redraw that finds macOS drawing leaves the buffer and its history alone. */
static void gives_way(void) {
    uint32_t holds = 7;
    for (unsigned i = 0; i < 200; ++i) assert(pectin_end_tint(draws, MFWS_OPEN, 7, 1, 0, 0, &holds) == RV_AGAIN_LATER);
    assert(handed == 200 && !failures && holds == 7);
    assert(pectin_end_tint(draws, 1, 7, 1, 1, 0, &holds) == RV_AGAIN_DONE && !failures && !holds);
    holds = 7;
    assert(pectin_end_tint(draws, 0, 7, 1, 0, 0, &holds) == RV_AGAIN_FAILED && failures == 1 && !holds);
    holds = 7;
    taken = true;   /* the job runs, but the kernel gave the buffer to macOS */
    assert(pectin_end_tint(draws, 1, 7, 1, 9, 0, &holds) == RV_AGAIN_LATER && failures == 2 && !holds);
    puts("PASS a redraw that gives way costs macOS nothing");
}

int main(void) {
    gives_way();
    pthread_t t;
    /* On the connection that draws: this is the freeze. */
    pthread_create(&t, NULL, thread, (void *)draws);
    until_asleep();
    assert(!maps(draws));
    assert(end(t) == kIOReturnNotOpen && maps(draws));

    /* The kernel refuses that now. The thread ends, and WindowServer goes on without it. */
    refuses = true;
    void *result;
    pthread_create(&t, NULL, thread, (void *)draws);
    pthread_join(t, &result);
    assert((kern_return_t)(intptr_t)result == kIOReturnUnsupported && maps(draws));

    /* On a connection of its own. */
    interrupts = 3;
    pthread_create(&t, NULL, thread, (void *)waits);
    until_asleep();
    assert(maps(draws) && !drawn);
    for (uint64_t step = 1; step <= 50; ++step) {
        set(step, step % 5 ? RV_AGAIN_DONE : RV_AGAIN_LATER);
        assert(maps(draws));
    }
    until_asleep();
    assert(shown == 50 && maps(draws));
    /* A film that the display refused: nothing is drawn, and the wait goes on. */
    const unsigned drawings = drawn;
    pthread_mutex_lock(&lock);
    film = true;
    asleep = false;
    pthread_cond_broadcast(&event);
    pthread_mutex_unlock(&lock);
    until_asleep();
    assert(films == 1 && drawn == drawings && maps(draws));
    /* A matrix that it cannot draw is not tried again, the next one is. */
    unsigned before = drawn;
    set(51, RV_AGAIN_FAILED);
    until_asleep();
    assert(drawn == before + 1 && shown == 50);
    set(0, RV_AGAIN_DONE);
    until_asleep();
    assert(drawn == before + 2 && shown == 0);
    /* Not even normal colors, which always look the same to the kernel, are given up for good. */
    set(52, RV_AGAIN_DONE);
    until_asleep();
    set(0, RV_AGAIN_FAILED);
    until_asleep();
    assert(shown == 52);
    pthread_mutex_lock(&lock);
    wanted = shown = 53;   /* macOS draws this one itself */
    ++changes;
    pthread_mutex_unlock(&lock);
    set(0, RV_AGAIN_DONE);
    until_asleep();
    assert(shown == 0);
    assert(end(t) == kIOReturnNotOpen);
    puts("PASS waiting for display colors never holds up the connection that draws");
}
