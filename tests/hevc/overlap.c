// The plug-in's engine against a decoder, a camera processor and a software
// decoder of which only the rules are real. Two pictures of a film are converted
// at once here, and nobody may notice: not in the order, not after an error.
//   overlap [case]
#include "../../media/hevc/lib/hevcfe.h"
#include "../../media/hevc/src/engine.h"
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#define CHECK(x) do { if (!(x)) { printf("FAILED line %d: %s\n", __LINE__, #x); fflush(stdout); _exit(1); } } while (0)
enum { IDR = 19, CRA = 21, TRAIL = 1, RASL = 9, PICTURES = 4096, FILMS = 2, NEVER = 1 << 30 };

// ---- parser: a slice holds only the number of its picture and refers to the one before ----
static struct hfe_sps base = {.valid = 1, .width = 128, .height = 128, .depth_luma = 8, .max_dpb = 4, .crop = {0, 0, 0, 0}};
const struct hfe_sps *hfe_active_sps(const struct hfe_decoder *d) { return &d->sps[0]; }
enum hfe_status hfe_init(struct hfe_decoder *d, const struct hfe_config *c) {
    memset(d, 0, sizeof *d);
    d->config = *c;
    d->need_irap = 1;
    return HFE_OK;
}
bool hfe_starts_picture(const uint8_t *nal, size_t n) { (void)nal; (void)n; return true; }
void hfe_resync(struct hfe_decoder *d) {
    d->need_irap = 1;
    for (int i = 0; i < HFE_MAX_SLOTS; i++) d->dpb[i].reference = 0;
}
static void tidy(struct hfe_decoder *d) { for (int i = 0; i < HFE_MAX_SLOTS; i++) if (!d->dpb[i].reference && !d->dpb[i].held) d->dpb[i].used = 0; }
enum hfe_status hfe_nal(struct hfe_decoder *d, const uint8_t *nal, size_t n, uint64_t at, struct hfe_fifo *fifo) {
    const unsigned type = nal[0] >> 1 & 63;
    (void)at;
    if (type == 33) { d->sps[0] = base; d->sps[0].crop[1] = nal[n - 1]; }     // the last byte crops
    if (type == 34) { d->pps[0].valid = 1; d->pps[0].sps_id = 0; }
    if (type > 31) return HFE_OK;
    const bool key = type >= 16;
    if (d->need_irap && !key) return HFE_E_NEED_IRAP;
    if (type == RASL && d->skip_rasl) return HFE_SKIPPED;
    int before = -1, slot = -1;
    for (int i = 0; i < HFE_MAX_SLOTS; i++) if (d->dpb[i].reference == 1) before = i;
    tidy(d);
    for (int i = (int)d->config.slots; i--;) if (!d->dpb[i].used) slot = i;
    if (slot < 0) return HFE_E_NO_SLOT;
    if (key) d->skip_rasl = d->need_irap;
    d->need_irap = 0;
    for (int i = 0; i < HFE_MAX_SLOTS; i++) d->dpb[i].reference = 0;
    if (!key && before >= 0) d->dpb[before].reference = 2;
    d->dpb[slot] = (struct hfe_frame){.used = 1, .reference = 1, .held = 1};
    d->picture = (struct hfe_picture){.slot = (uint8_t)slot, .shown = 1, .commands = 1, .ref_count = !key, .ref_slot = {(uint8_t)(before < 0 ? 0 : before)}};
    fifo->entry[0] = 0;
    fifo->count = 1;
    return HFE_OK;
}
enum hfe_status hfe_finish(struct hfe_decoder *d, struct hfe_fifo *fifo, struct hfe_picture *p) {
    (void)fifo;
    *p = d->picture;
    d->output[(d->output_head + d->output_count++) % HFE_MAX_SLOTS].slot = p->slot;
    return HFE_OK;
}
bool hfe_next_output(struct hfe_decoder *d, struct hfe_output *o) {
    if (!d->output_count) return false;
    *o = d->output[d->output_head++ % HFE_MAX_SLOTS];
    d->output_count--;
    return true;
}
enum hfe_status hfe_release(struct hfe_decoder *d, uint32_t slot) { d->dpb[slot].held = 0; tidy(d); return HFE_OK; }

// ---- pictures of the client ----
struct picture { int number; bool software; unsigned width; atomic_bool writing; bool ready; struct film *film; };
static struct picture picture[PICTURES * 4];
static atomic_int pictures, alive;

// ---- the two units, shared by all films ----
struct service {
    bool used;
    struct mhk_buffer frame[MH_MAX_FRAMES], stream[MH_MAX_BITSTREAMS];
    int content[MH_MAX_FRAMES];             // number of the picture, -1: failed
    atomic_int reading[MH_MAX_FRAMES];
    enum mh_state state[PICTURES];
    struct { struct mh_job job; int number; } queue[MH_MAX_BITSTREAMS];
    unsigned head, count, serial;
    atomic_int calls;
    bool closing, busy;
    pthread_t decoder;
};
static struct service services[64];
static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER, camera = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t change = PTHREAD_COND_INITIALIZER;
static atomic_int inside, together, conversions, handles;
static atomic_bool dead;
static atomic_int bad_picture = NEVER, bad_conversion = NEVER, late_picture = NEVER, dead_picture = NEVER, dead_conversion = NEVER;
static useconds_t decode_us = 200, prepare_us = 300, convert_us = 600;

static void *decoder(void *argument) {
    struct service *s = argument;
    pthread_mutex_lock(&lock);
    for (;;) {
        while (!s->count && !s->closing) pthread_cond_wait(&change, &lock);
        if (!s->count) break;
        const struct mh_job j = s->queue[s->head % MH_MAX_BITSTREAMS].job;
        const int number = s->queue[s->head % MH_MAX_BITSTREAMS].number;
        const unsigned serial = s->serial - s->count + 1;
        s->head++;
        s->count--;
        CHECK(!s->reading[j.frame]);        // nobody may still be converting it
        bool good = number != bad_picture;
        for (unsigned i = 0; i < j.ref_count; i++) good &= s->content[j.ref_frame[i]] >= 0;
        s->content[j.frame] = -1;
        pthread_mutex_unlock(&lock);
        usleep(number == late_picture ? 700000 : decode_us);
        pthread_mutex_lock(&lock);
        CHECK(!s->reading[j.frame]);
        if (number == dead_picture) dead = true;
        if (good) s->content[j.frame] = number;
        s->state[serial] = dead ? MH_DEAD : good ? MH_DONE : MH_ERROR;
        pthread_cond_broadcast(&change);
    }
    pthread_mutex_unlock(&lock);
    return 0;
}
bool mhk_connect(struct mhk *k) {
    pthread_mutex_lock(&lock);
    for (k->conn = 1; services[k->conn].used; k->conn++) CHECK(k->conn < 63);
    memset(&services[k->conn], 0, sizeof *services);
    services[k->conn].used = true;
    pthread_mutex_unlock(&lock);
    return true;
}
void mhk_disconnect(struct mhk *k) { pthread_mutex_lock(&lock); services[k->conn].used = false; pthread_mutex_unlock(&lock); }
bool mhk_query(const struct mhk *k, struct mh_caps *c) {
    (void)k;
    *c = (struct mh_caps){MH_VERSION, !dead, 4096, 4096, 1 << 24, 10, 4, 0};
    return !dead;
}
bool mhk_create(const struct mhk *k, size_t n, bool map, struct mhk_buffer *b) {
    (void)k;
    *b = (struct mhk_buffer){(uint32_t)++handles, map ? malloc(n) : 0, n, n};
    return true;
}
void mhk_destroy(const struct mhk *k, struct mhk_buffer *b) { (void)k; free(b->map); *b = (struct mhk_buffer){0}; }
bool mhk_sync(const struct mhk *k, const struct mhk_buffer *b) {
    // Remembers where the bytes of the next job are.
    pthread_mutex_lock(&lock);
    services[k->conn].stream[0] = *b;
    pthread_mutex_unlock(&lock);
    return true;
}
bool mhk_open(const struct mhk *k, const struct mh_open *o, uint32_t *session) {
    (void)o;
    struct service *s = &services[k->conn];
    *session = 1;
    memset(s->state, 0, sizeof s->state);
    s->head = s->count = s->serial = 0;
    s->closing = false;
    return !dead && !pthread_create(&s->decoder, 0, decoder, s);
}
void mhk_close(const struct mhk *k, uint32_t session) {
    struct service *s = &services[k->conn];
    (void)session;
    CHECK(!s->calls);
    pthread_mutex_lock(&lock);
    s->closing = true;
    pthread_cond_broadcast(&change);
    pthread_mutex_unlock(&lock);
    pthread_join(s->decoder, 0);
}
enum mhk_result mhk_submit(const struct mhk *k, const struct mh_job *j, uint64_t *serial) {
    struct service *s = &services[k->conn];
    pthread_mutex_lock(&lock);
    enum mhk_result r = dead ? MHK_FAILED : s->count == MH_MAX_BITSTREAMS ? MHK_BUSY : MHK_OK;
    if (!r) {
        CHECK(!s->reading[j->frame]);
        const uint8_t *data = s->stream[0].map;
        const unsigned at = (s->head + s->count++) % MH_MAX_BITSTREAMS;
        s->queue[at].job = *j;
        s->queue[at].number = data[2] << 8 | data[3];
        *serial = ++s->serial;
        CHECK(*serial < PICTURES);
    }
    pthread_cond_broadcast(&change);
    pthread_mutex_unlock(&lock);
    return r;
}
enum mh_state mhk_wait(const struct mhk *k, uint32_t session, uint64_t serial, uint32_t us, uint32_t *took) {
    struct service *s = &services[k->conn];
    (void)session; (void)took;
    const uint64_t end = clock_gettime_nsec_np(CLOCK_UPTIME_RAW) + us * 1000ull;
    pthread_mutex_lock(&lock);
    while (!s->state[serial] && clock_gettime_nsec_np(CLOCK_UPTIME_RAW) < end) {
        struct timespec t = {0, 1000000};
        pthread_cond_timedwait_relative_np(&change, &lock, &t);
    }
    const enum mh_state r = s->state[serial];
    pthread_mutex_unlock(&lock);
    return r;
}
enum mhk_result mhk_convert(const struct mhk *k, const struct mh_convert *c) {
    struct service *s = &services[k->conn];
    struct picture *p = &picture[c->surface];
    CHECK(++s->calls <= MH_MAX_CONVERSIONS && !p->ready && !p->writing);
    s->reading[c->frame]++;
    pthread_mutex_lock(&lock);
    const int number = s->content[c->frame];
    pthread_mutex_unlock(&lock);
    CHECK(number >= 0);                     // decoded, and nothing newer in it
    p->writing = true;
    if (inside) together++;
    usleep(prepare_us);
    pthread_mutex_lock(&camera);
    CHECK(!inside++);
    usleep(number == bad_conversion + 1 ? 5000 : convert_us);       // the one behind a failure takes longest
    inside--;
    pthread_mutex_unlock(&camera);
    if (number == dead_conversion) dead = true;
    const bool good = number != bad_conversion && !dead;
    p->writing = false;
    if (good) { p->number = number; p->ready = true; conversions++; }
    s->reading[c->frame]--;
    s->calls--;
    return good ? MHK_OK : MHK_FAILED;
}

// ---- the client ----
struct film {
    struct mhe *engine;
    atomic_int next, given, shown, missing, soft_shown, making, held;
    atomic_bool gone, soft, in_software;
    int number[PICTURES];                   // of the token
    bool hidden[PICTURES];
    int count;
    unsigned width;                         // of the last picture made
    atomic_int nest;                        // calls the engine from emit
    atomic_bool close;
    atomic_uint slow;
};
static struct picture *new_picture(struct film *f, unsigned width) {
    struct picture *p = &picture[pictures++];
    CHECK(p < picture + PICTURES * 4);
    p->film = f;
    p->width = width;
    alive++;
    return p;
}
static void *make(void *context, const struct mhe_info *i, struct mhe_surface *s) {
    struct film *f = context;
    CHECK(!f->gone && !f->making++ && !f->in_software);
    CHECK(f->width == i->width || !f->held);    // one pool, and the old pictures go out first
    f->width = i->width;
    f->held++;
    struct picture *p = new_picture(f, i->width);
    usleep(20);
    *s = (struct mhe_surface){(uint32_t)(p - picture), {0, 0}, {0, 0}};
    f->making--;
    return p;
}
static void drop(void *made) { struct picture *p = made; CHECK(!p->writing); if (!p->software) p->film->held--; alive--; }
static void feed(struct film *f, int type, int number, unsigned flags);
static void emit(void *context, void *token, enum mhe_status status, void *taken, bool asynchronous) {
    struct film *f = context;
    const int n = (int)(uintptr_t)token - 1;
    (void)asynchronous;
    CHECK(!f->gone && n == f->next++);      // each sample once, in order
    if (taken) {
        struct picture *p = taken;
        CHECK(p->ready && !p->writing && p->number == f->number[n] && !f->hidden[n]);
        f->shown++;
        f->soft_shown += p->software;
        if (!p->software) f->held--;
        alive--;
    } else { CHECK(status || f->hidden[n]); f->missing += !f->hidden[n]; }
    if (f->slow) usleep(f->slow);
    if (f->nest) { f->nest--; feed(f, TRAIL, f->count, 0); }
    if (atomic_exchange(&f->close, false)) { mhe_destroy(f->engine); f->gone = true; }
}
struct soft { struct film *film; bool hidden[PICTURES]; };
static atomic_int softs, opened;
// The software decoder and make use the same pool.
static void in_software(struct film *f, useconds_t us) {
    f->in_software = true;
    CHECK(!f->making);
    usleep(us);
    CHECK(!f->making);
    f->in_software = false;
}
static void *software_open(void *context, const struct kept *first) {
    struct film *f = context;
    in_software(f, 300);
    CHECK(first->kind == KEPT_START || first->kind == KEPT_CRA);
    struct soft *s = calloc(1, sizeof *s);
    s->film = f;
    softs++;
    opened++;
    return s;
}
static int number_of(const struct kept *k) { return k->data[6] << 8 | k->data[7]; }
static void software_give(void *software, struct kept *k, bool hidden, bool reset) { (void)reset; ((struct soft *)software)->hidden[number_of(k)] = hidden; }
static void *software_take(void *context, void *software, struct kept *k, enum mhe_status *status) {
    struct film *f = context;
    in_software(f, 400);
    *status = MHE_OK;
    if (((struct soft *)software)->hidden[number_of(k)]) return 0;
    struct picture *p = new_picture(f, 0);
    p->number = number_of(k);
    p->software = p->ready = true;
    return p;
}
static void software_close(void *software) { in_software(((struct soft *)software)->film, 300); softs--; free(software); }
static void note(const char *what, int value) { (void)what; (void)value; }

static void feed(struct film *f, int type, int number, unsigned flags) {
    const uint8_t sample[] = {0, 0, 0, 5, (uint8_t)(type << 1), 1, (uint8_t)(number >> 8), (uint8_t)number, 0};
    const int n = f->count++;
    f->number[n] = number;
    f->hidden[n] = flags & MHE_HIDDEN;
    CHECK(!mhe_decode(f->engine, sample, sizeof sample, (void *)(uintptr_t)(n + 1), MHE_NO_TIME, flags | MHE_ASYNCHRONOUS) || f->gone);
}
static size_t hvcc(uint8_t *h, uint8_t crop) {
    memset(h, 0, 128);
    h[0] = 1; h[21] = 3; h[22] = 3;
    size_t at = 23;
    for (int type = 32; type < 35; type++) {
        const uint8_t set[] = {(uint8_t)type, 0, 1, 0, 20, (uint8_t)(type << 1), 1, type == 34 ? 0x80 : 0};
        memcpy(h + at, set, sizeof set);
        h[at + 24] = type == 33 ? crop : 0;
        at += 25;
    }
    return at;
}
static struct film *start(void) {
    struct film *f = calloc(1, sizeof *f);
    uint8_t h[128];
    const size_t n = hvcc(h, 0);
    const struct mhe_client c = {f, make, drop, emit, software_open, software_give, software_take, software_close, note};
    CHECK(!mhe_create(h, n, &c, &f->engine));
    return f;
}
static void stop(struct film *f) {
    mhe_destroy(f->engine);
    f->gone = true;
    CHECK(!f->making && !f->held);
    free(f);
}
static void all_gone(void) {
    CHECK(!alive && !softs && !inside);
    for (int i = 0; i < 64; i++) CHECK(!services[i].used && !services[i].calls);
}
static int chance(int n) { return (int)arc4random_uniform((uint32_t)n); }
static void play(struct film *f, int from, int n) { for (int i = 0; i < n; i++) feed(f, i % 60 ? TRAIL : IDR, from + i, 0); }

// ---- cases ----
static void plain(void) {
    struct film *f = start();
    play(f, 0, 600);
    mhe_finish(f->engine);
    CHECK(f->shown == 600 && !f->missing && !f->soft_shown);
    printf("%d of 600 pictures got ready while the camera processor had another one\n", together);
    CHECK(together > 300);                  // this is the point of it
    stop(f);
}
static void seek(void) {
    struct film *f = start();
    for (int i = 0; i < 60; i++) {
        const int n = 3 + chance(20), pre = chance(n);
        for (int k = 0; k < n; k++) feed(f, k ? TRAIL : i % 2 ? CRA : IDR, i * 40 + k, (k ? 0 : MHE_RESET) | (k < pre ? MHE_HIDDEN : 0));
        if (!chance(3)) mhe_finish(f->engine);
    }
    mhe_finish(f->engine);
    CHECK(f->next == f->count && !f->missing && !f->soft_shown);
    stop(f);
}
static void pause_(void) {
    struct film *f = start();
    for (int i = 0; i < 12; i++) {
        play(f, i * 60, 1 + chance(50));
        if (i % 3 == 0) usleep(20000);      // the film stands still, everything drains
        f->slow = i % 3 == 1 ? 3000 : 0;    // the client takes its time
    }
    play(f, 1000, 150);
    mhe_finish(f->engine);
    f->slow = 2000;
    play(f, 1200, 8);
    f->nest = 20;                           // and asks for more from emit
    mhe_finish(f->engine);
    CHECK(!f->missing && f->shown == f->count);
    stop(f);
}
static bool in_use(int i) {
    pthread_mutex_lock(&lock);
    const bool r = services[i].used;
    pthread_mutex_unlock(&lock);
    return r;
}
static void close_(void) {
    for (int i = 0; i < 150; i++) {
        struct film *f = start();
        if (i % 3 == 2) f->slow = 1000;
        play(f, 0, 12 + chance(20));
        if (f->slow) {                      // there are always some left to emit
            f->close = true;
            while (!f->gone) usleep(100);
            while (in_use(1)) usleep(100);  // the engine's threads leave after that
            CHECK(!f->making && !f->held);
            free(f);
        } else { usleep((useconds_t)chance(3000)); stop(f); }
    }
}
static void *one_of_two(void *unused) {
    (void)unused;
    for (int i = 0; i < 6; i++) {
        struct film *f = start();
        play(f, 0, 100);
        if (i % 2) mhe_finish(f->engine);
        if (i % 2) CHECK(f->shown == 100);
        stop(f);
    }
    return 0;
}
static void two(void) {
    pthread_t t[FILMS];
    for (int i = 0; i < FILMS; i++) pthread_create(&t[i], 0, one_of_two, 0);
    for (int i = 0; i < FILMS; i++) pthread_join(t[i], 0);
}
// Every picture is still shown, and the hardware comes back at a later key picture.
enum back { AT_IDR, AT_CRA, AT_CRA_ALONE };              // alone: no leading pictures behind it
static void failing(atomic_int *what, enum back back) {
    for (int at = 1; at < 40; at += 1 + 6 * (what == &late_picture)) {
        struct film *f = start();
        const int before = conversions, opens = opened;
        *what = at;
        for (int i = 0; i < 40; i++) feed(f, i ? TRAIL : IDR, i, 0);
        mhe_finish(f->engine);
        CHECK(f->shown == 40 && f->soft_shown && mhe_in_software(f->engine));
        *what = NEVER;
        usleep(late_picture == NEVER && what == &late_picture ? 800000 : 5000);
        const int middle = f->soft_shown;
        for (int i = 0; i < 40; i++) feed(f, !i ? back ? CRA : IDR : back == AT_CRA && i == 1 ? RASL : TRAIL, 100 + i, 0);
        mhe_finish(f->engine);
        CHECK(f->shown == 80 && !f->missing && !mhe_in_software(f->engine) && f->soft_shown <= middle + 2 && conversions > before + 30);
        CHECK(opened == opens + 1);         // it stays until the leading pictures are out
        stop(f);
        all_gone();
        if (what == &late_picture) break;
    }
}
static void errors(void) { for (int b = AT_IDR; b <= AT_CRA_ALONE; b++) failing(&bad_picture, b); }
static void refused(void) { for (int b = AT_IDR; b <= AT_CRA_ALONE; b++) failing(&bad_conversion, b); }
static void late(void) { failing(&late_picture, AT_IDR); }
static void lost(void) {
    for (int i = 0; i < 30; i++) {
        struct film *f = start();
        *(i % 2 ? &dead_picture : &dead_conversion) = 1 + chance(30);
        play(f, 0, 100);
        mhe_finish(f->engine);
        CHECK(f->shown == 100 && f->soft_shown && mhe_in_software(f->engine));
        stop(f);
        dead_picture = dead_conversion = NEVER;
        dead = false;
    }
}
// Another visible size with the same frames: another pool of pictures.
static void size(void) {
    struct film *f = start();
    uint8_t h[128];
    for (int i = 0; i < 40; i++) {
        const size_t n = hvcc(h, i % 2 ? 16 : 0);
        CHECK(!mhe_parameters(f->engine, h, n));
        for (int k = 0; k < 9; k++) feed(f, k ? TRAIL : IDR, i * 10 + k, 0);
    }
    mhe_finish(f->engine);
    CHECK(!f->missing && f->shown == f->count);
    stop(f);
}
int main(int count, char **arguments) {
    static const struct { const char *name; void (*run)(void); } all[] = {{"plain", plain}, {"seek", seek}, {"pause", pause_}, {"close", close_},
        {"two", two}, {"errors", errors}, {"refused", refused}, {"late", late}, {"lost", lost}, {"size", size}};
    alarm(60);              // somebody waits forever
    for (size_t i = 0; i < sizeof all / sizeof *all; i++) if (count < 2 || !strcmp(arguments[1], all[i].name)) {
        all[i].run();
        all_gone();
        printf("PASS %s\n", all[i].name);
        memset(picture, 0, sizeof picture);
        pictures = 0;
    }
    return 0;
}
