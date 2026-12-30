#include "engine.h"
#include "pace.h"
#include "../lib/hevcfe.h"
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

enum { JOBS = 64, SPARE = 8, EXTRA_FRAMES = 3, SLICE_US = 50000,
    LATE_US = 500000,           // no picture for so long: go on in software, whatever the hardware does
    AHEAD = 6,                  // samples the software decoder gets before they are due
    FALLS = 4, GOOD = 600,      // so many failures, each less than GOOD pictures after the last: stay in software
    QUEUE_LIMIT = 32 << 20 };   // bytes of samples waiting
enum stage { QUEUED, DECODING, CONVERTING, THERE };      // DECODING: a converter waits for it
struct job {
    void *token;
    enum mhe_status status;
    bool hardware, hidden, asynchronous;
    uint64_t serial, since;         // since: when it was submitted
    uint32_t uses;                  // frames it writes or reads
    uint8_t frame, bitstream;
    enum stage stage;               // of a hardware job
    enum mh_state state;            // once it is THERE
    struct mhe_info info;
    uint32_t left, top;             // where the visible part begins
    void *taken;
    struct kept *kept;              // the sample itself
    unsigned epoch;
    bool hole;                      // the sample itself is damaged: the software decoder goes on without it
    bool soft, overlap;             // for the software decoder. overlap: for both, its picture is shown
};
struct mhe {
    pthread_mutex_t lock;           // the rest (also guards feeding)
    pthread_cond_t change;
    pthread_t worker;
    bool closing, dead, feeding;    // feeding serializes the parser and mhe_decode/mhe_parameters
    unsigned references;            // owner, worker, converters, calls in progress
    pthread_mutex_t making;         // around client.make
    unsigned converting;            // jobs that the converters have
    bool mixed;                     // the software decoder is open: no converter works ahead
    unsigned out;                   // jobs from a converter that were not emitted yet
    struct mhe_info size;           // of their pictures
    bool waiting;                   // the worker can do nothing before the oldest job
    struct mhe_client client;
    struct mhk kernel;
    struct mh_caps caps;
    // Kernel session, replaced only while no job is pending.
    bool open;
    uint32_t session, frames, width, height, depth;
    struct hfe_sizes sizes;
    struct mhk_buffer frame[MH_MAX_FRAMES], bitstream[MH_MAX_BITSTREAMS];
    // Jobs in submission order: from head on first the finished, then the others.
    struct job job[JOBS];
    unsigned head, finished, count;
    unsigned pending;               // all of them and those being emitted
    unsigned uses[MH_MAX_FRAMES];   // pending jobs per frame, until its picture was taken
    bool busy[MH_MAX_BITSTREAMS];
    size_t bytes;                   // samples in the queue
    bool soft;                      // new samples go to the software decoder
    bool forever;                   // and the hardware gets no other chance
    bool orphans;                   // jobs given up on, the hardware may still use their buffers
    unsigned epoch;                 // hardware jobs from before the last failure count no more
    unsigned falls, good;
    uint64_t last;                  // newest serial
    struct pace pace;
    uint64_t ready;                 // when the worker turned to the oldest job
    // Worker side.
    struct kept_list kept;
    void *software;
    struct kept_sets *software_sets;
    uint64_t software_at;           // number of the last sample it got
    bool software_wait;             // it failed: not before the next key picture
    bool software_none;             // there is none
    // Feed side.
    uint32_t shown;                 // outputs to give back to the parser
    unsigned length;                // bytes of the NAL length
    struct kept_sets *sets;         // in force
    uint64_t number;
    bool overlap;                   // back at a CRA whose leading pictures are still for the software
    struct hfe_decoder fe;
    struct { struct mh_job job; uint64_t fifo[MH_MAX_FIFO]; } command;
};
#ifndef MHE_FIFO_LIMIT         // smaller only to test what happens above it
#define MHE_FIFO_LIMIT MH_MAX_FIFO
#endif
_Static_assert(offsetof(struct mhe, command.fifo) - offsetof(struct mhe, command.job) >= sizeof(struct mh_job), "layout");

static void release(struct mhe *e);
static uint64_t now_us(void) { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW) / 1000; }

// ---- hvcC ----
struct hvcc { const uint8_t *data; size_t size, at; unsigned arrays, left, type; };
static bool hvcc_open(struct hvcc *h, const uint8_t *data, size_t size, unsigned *length) {
    if (!data || size < 23 || data[0] != 1) return false;
    *length = (data[21] & 3) + 1;
    *h = (struct hvcc){.data = data, .size = size, .at = 23, .arrays = data[22]};
    return *length != 3;
}
// 1: a NAL, 0: the end, -1: damaged
static int hvcc_next(struct hvcc *h, const uint8_t **nal, size_t *size) {
    while (!h->left) {
        if (!h->arrays) return 0;
        if (h->size - h->at < 3) return -1;
        h->arrays--;
        h->type = h->data[h->at] & 63;
        h->left = h->data[h->at + 1] << 8 | h->data[h->at + 2];
        h->at += 3;
    }
    if (h->size - h->at < 2) return -1;
    size_t n = h->data[h->at] << 8 | h->data[h->at + 1];
    h->at += 2;
    if (h->size - h->at < n) return -1;
    *nal = h->data + h->at;
    *size = n;
    h->at += n;
    h->left--;
    return 1;
}
static enum mhe_status feed_hvcc(struct hfe_decoder *fe, const uint8_t *data, size_t size, unsigned *length) {
    struct hvcc h;
    if (!hvcc_open(&h, data, size, length)) return MHE_UNSUPPORTED;
    const uint8_t *nal;
    size_t n;
    int r;
    while ((r = hvcc_next(&h, &nal, &n)) > 0)
        if (h.type >= 32 && h.type <= 34 && (n < 2 || (nal[0] >> 1 & 63) != h.type || hfe_nal(fe, nal, n, 0, 0) > HFE_SKIPPED))
            return MHE_UNSUPPORTED;
    return r ? MHE_UNSUPPORTED : MHE_OK;
}
// The set a picture will use is known only from its slice. Before that take the
// first one that some PPS refers to.
static const struct hfe_sps *first_sps(const struct hfe_decoder *fe) {
    for (unsigned i = 0; i < 64; i++)
        if (fe->pps[i].valid && fe->sps[fe->pps[i].sps_id].valid) return &fe->sps[fe->pps[i].sps_id];
    return 0;
}
// The same sets for the other decoder.
static bool keep_hvcc(struct kept_sets **sets, const uint8_t *data, size_t size) {
    struct hvcc h;
    unsigned length;
    const uint8_t *nal;
    size_t n;
    int r;
    if (!hvcc_open(&h, data, size, &length)) return false;
    while ((r = hvcc_next(&h, &nal, &n)) > 0) if (n >= 2 && !(nal[0] & 1) && !(nal[1] >> 3) && !kept_sets_add(sets, nal, n)) return false;
    return !r;
}
static void describe(const struct hfe_sps *s, struct mhe_info *i) {
    *i = (struct mhe_info){s->width - s->crop[0] - s->crop[1], s->height - s->crop[2] - s->crop[3],
                           s->depth_luma, s->vui.full_range};
}
// Slots are raised to the real number when the size is known. Size and memory
// decide what is accepted, not the level: Apple's Aerial files declare 6.1.
static const struct hfe_config setup = {.slots = 1, .max_level_idc = 186};

enum mhe_status mhe_probe(const uint8_t *data, size_t size, struct mhe_info *info) {
    struct hfe_decoder *fe = malloc(sizeof *fe);
    if (!fe) return MHE_UNSUPPORTED;
    unsigned length;
    hfe_init(fe, &setup);
    enum mhe_status r = feed_hvcc(fe, data, size, &length);
    const struct hfe_sps *s = r ? 0 : first_sps(fe);
    if (s) describe(s, info);
    free(fe);
    return s ? MHE_OK : MHE_UNSUPPORTED;
}
bool mhe_available(void) {
    struct mhk k;
    struct mh_caps c;
    if (!mhk_connect(&k)) return false;
    bool r = mhk_query(&k, &c);
    mhk_disconnect(&k);
    return r;
}

// ---- kernel session ----
static void close_session(struct mhe *e) {
    if (e->open) mhk_close(&e->kernel, e->session);
    e->open = false;
    e->width = 0;
    for (unsigned i = 0; i < MH_MAX_FRAMES; i++) mhk_destroy(&e->kernel, &e->frame[i]);
    for (unsigned i = 0; i < MH_MAX_BITSTREAMS; i++) mhk_destroy(&e->kernel, &e->bitstream[i]);
    e->frames = 0;
}
static enum mhe_status open_session(struct mhe *e, const struct hfe_sps *s) {
    const struct mh_caps *c = &e->caps;
    if (s->width > c->max_width || s->height > c->max_height || s->width * s->height > c->max_luma ||
        s->depth_luma > c->max_depth || hfe_sizes(s->width, s->height, s->depth_luma, &e->sizes)) return MHE_UNSUPPORTED;
    uint32_t frames = s->max_dpb + EXTRA_FRAMES;
    if (frames < e->fe.config.slots) frames = e->fe.config.slots;   // a slot in use may be a high one
    if (frames > MH_MAX_FRAMES) frames = MH_MAX_FRAMES;
    struct mh_open o = {.version = MH_VERSION, .width = s->width, .height = s->height, .depth = s->depth_luma,
                        .frames = frames, .bitstreams = MH_MAX_BITSTREAMS};
    bool good = true;
    for (unsigned i = 0; good && i < frames; i++) {
        good = mhk_create(&e->kernel, e->sizes.output, false, &e->frame[i]);
        o.frame_bo[i] = e->frame[i].handle;
    }
    for (unsigned i = 0; good && i < MH_MAX_BITSTREAMS; i++) {
        good = mhk_create(&e->kernel, e->sizes.bitstream, true, &e->bitstream[i]);
        o.bitstream_bo[i] = e->bitstream[i].handle;
    }
    e->open = good && mhk_open(&e->kernel, &o, &e->session);
    if (!e->open) { close_session(e); return MHE_UNSUPPORTED; }
    e->frames = e->fe.config.slots = frames;
    e->width = s->width;
    e->height = s->height;
    e->depth = s->depth_luma;
    return MHE_OK;
}

// ---- software decoder: worker thread only ----
static bool is_key(const struct kept *k) { return k->kind == KEPT_CRA || k->kind == KEPT_START; }
static void fall(struct mhe *e, enum mhe_status reason) {        // e->lock held
    e->soft = true;
    e->good = 0;
    if (++e->falls >= FALLS || e->dead) e->forever = true;
    e->client.note(e->forever ? "software decoder from now on, reason" : "software decoder for now, reason", (int)reason);
}
static bool for_software(const struct mhe *e, const struct job *j) {
    return j->soft || j->overlap || (j->hardware && j->epoch != e->epoch);
}
static void close_software(struct mhe *e) {
    if (e->software) e->client.software_close(e->software);
    e->software = 0;
    kept_sets_release(e->software_sets);
    e->software_sets = 0;
}
static bool closing(struct mhe *e) {
    pthread_mutex_lock(&e->lock);
    bool r = e->closing;
    pthread_mutex_unlock(&e->lock);
    return r;
}
static bool mhe_dead(struct mhe *e) {
    pthread_mutex_lock(&e->lock);
    bool r = e->dead;
    pthread_mutex_unlock(&e->lock);
    return r;
}
static void give(struct mhe *e, struct kept *k, bool hidden, bool reset) {
    e->client.software_give(e->software, k, hidden, reset);
    e->software_at = k->number;
}
static bool follows(const struct mhe *e, const struct kept *k) {
    return e->software && k->number == e->software_at + 1 && !(is_key(k) && k->sets != e->software_sets);
}
// Everything since the last key picture, without showing it, then k.
static bool replay(struct mhe *e, struct kept *k, bool hidden) {
    close_software(e);
    struct kept *first = e->kept.first;
    if (!first || k->reset || k->kind == KEPT_START || (is_key(k) && e->kept.last->sets != k->sets)) first = k;
    e->software_none = false;
    if (!is_key(first)) { e->software_wait = true; return false; }
    e->software = e->client.software_open(e->client.context, first);
    e->software_none = !e->software;
    if (!e->software) { e->software_wait = true; e->client.note("no software decoder", 0); return false; }
    e->software_sets = first->sets;
    if (first->sets) atomic_fetch_add(&first->sets->refs, 1);
    int n = 0;
    if (first != k) for (struct kept *h = first; h && !closing(e); h = h->next) {
        // Nobody refers to these, and they were shown already.
        if (h->disposable && h->temporal + 1 >= h->sets->layers) continue;
        give(e, h, true, h == first);
        n++;
    }
    e->client.note("pictures decoded again", n);
    if (first != k && closing(e)) return false;         // perhaps not all of them
    give(e, k, hidden, first == k);
    return true;
}
static void software_one(struct mhe *e, struct job *j) {         // e->lock not held
    struct kept *k = j->kept;
    if (!k || !k->sets) { j->status = MHE_DAMAGED; return; }
    if (k->kind == KEPT_NONE) {
        if (e->software && k->number == e->software_at + 1) e->software_at++;
        j->status = k->broken ? MHE_DAMAGED : MHE_SKIPPED;
        j->hole = k->broken && !e->software_wait;
        return;
    }
    // Apple's software decoder makes up pictures for missing references and
    // says nothing. That is wanted only for one damaged sample in the middle:
    // better a blemish than no picture until the next key picture. After a
    // jump it gets no sample before a key picture.
    if (is_key(k)) e->software_wait = false;
    else if (k->reset) e->software_wait = true;
    if (e->software_wait) {
        j->status = !e->software_none ? MHE_NO_REFERENCE : mhe_dead(e) ? MHE_DEAD : MHE_DAMAGED;
        return;
    }
    if (!(e->software && k->number <= e->software_at)) {
        if (follows(e, k)) give(e, k, j->hidden, k->reset);
        else if (!replay(e, k, j->hidden)) {
            j->status = !e->software_none ? MHE_NO_REFERENCE : mhe_dead(e) ? MHE_DEAD : MHE_DAMAGED;
            return;
        }
    }
    // Feed ahead, it decodes several at once.
    struct { struct kept *k; bool hidden; } ahead[AHEAD];
    unsigned n = 0;
    uint64_t at = e->software_at;
    pthread_mutex_lock(&e->lock);
    for (unsigned i = 1; i < e->count && i <= AHEAD && !e->closing; i++) {
        const struct job *q = &e->job[(e->head + e->finished + i) % JOBS];
        if (!for_software(e, q) || !q->kept || !q->kept->sets) break;
        if (q->kept->number <= at) continue;
        if (q->kept->number != at + 1 || (q->kept->reset && !is_key(q->kept)) || (is_key(q->kept) && q->kept->sets != e->software_sets)) break;
        at++;
        if (q->kept->kind == KEPT_NONE) break;
        ahead[n].hidden = q->hidden;
        ahead[n++].k = kept_retain(q->kept);
    }
    pthread_mutex_unlock(&e->lock);
    for (unsigned i = 0; i < n; i++) { give(e, ahead[i].k, ahead[i].hidden, ahead[i].k->reset); kept_release(ahead[i].k); }

    j->taken = e->client.software_take(e->client.context, e->software, k, &j->status);
    if (j->status == MHE_NO_REFERENCE && k->kind == KEPT_RASL) j->status = MHE_LEADING;
    if (!j->status && !j->taken && !j->hidden) j->status = k->kind == KEPT_RASL ? MHE_LEADING : MHE_SKIPPED;
    if (j->status == MHE_DAMAGED && !is_key(k)) { j->hole = true; return; }
    if (j->status == MHE_DEAD) j->status = MHE_DAMAGED;     // its status, not ours
    if (j->status == MHE_DAMAGED || j->status == MHE_NO_REFERENCE) {
        close_software(e);              // it may have samples ahead that build on this one
        e->software_wait = true;
    }
}

// ---- converters ----
// The camera processor puts the picture into one of the client's. False only if
// it could not, then the hardware is no use for this stream.
static bool convert(struct mhe *e, struct job *j) {     // e->lock not held
    struct mhe_surface s;
    pthread_mutex_lock(&e->making);
    void *made = e->client.make(e->client.context, &j->info, &s);
    pthread_mutex_unlock(&e->making);
    if (!made) return true;
    const struct mh_convert c = {.version = MH_VERSION, .session = e->session, .frame = j->frame, .surface = s.id,
        .x = j->left, .y = j->top, .width = j->info.width, .height = j->info.height,
        .offset = {s.offset[0], s.offset[1]}, .stride = {s.stride[0], s.stride[1]}};
    if (mhk_convert(&e->kernel, &c) == MHK_OK) { j->taken = made; return true; }
    e->client.drop(made);
    return false;
}
// The oldest job, or the one behind it once that is decoded and nothing speaks
// against working on both. e->lock held.
static struct job *to_convert(struct mhe *e) {
    for (unsigned i = 0; i < e->count && i < MH_MAX_CONVERSIONS; i++) {
        struct job *j = &e->job[(e->head + e->finished + i) % JOBS];
        if (!j->hardware || j->epoch != e->epoch) return 0;
        if (j->stage == QUEUED) {
            if (!i && e->waiting) return j;
            // Pictures of another size need another pool: first hand out the old ones.
            return (i && e->mixed) || (e->out && memcmp(&e->size, &j->info, sizeof j->info)) ? 0 : j;
        }
        if (j->stage == DECODING || (j->stage == THERE && j->state != MH_DONE)) return 0;
    }
    return 0;
}
// One of MH_MAX_CONVERSIONS threads: while the camera processor has the picture
// of one, the kernel gets that of the other ready. The worker puts them in order.
static void *convert_all(void *argument) {
    struct mhe *e = argument;
    pthread_setname_np("io.github.cosmo.pectin.hevc.convert");
    pthread_mutex_lock(&e->lock);
    for (;;) {
        struct job *j = to_convert(e);
        if (!j) {
            if (e->closing && !e->count) break;
            pthread_cond_wait(&e->change, &e->lock);
            continue;
        }
        j->stage = DECODING;
        e->converting++;
        e->out++;
        e->size = j->info;
        enum mh_state state = e->dead ? MH_DEAD : MH_PENDING;
        pthread_mutex_unlock(&e->lock);
        for (uint32_t waited = 0; state == MH_PENDING && waited < LATE_US; waited += SLICE_US)
            state = mhk_wait(&e->kernel, e->session, j->serial, SLICE_US, 0);
        pthread_mutex_lock(&e->lock);
        if (state == MH_DONE && !e->mixed) j->overlap = false;
        if (state == MH_DONE && !j->hidden && !j->overlap && !e->closing) {
            j->stage = CONVERTING;
            pthread_cond_broadcast(&e->change);
            pthread_mutex_unlock(&e->lock);
            struct mh_caps c;
            if (!convert(e, j)) state = mhk_query(&e->kernel, &c) ? MH_ERROR : MH_DEAD;
            pthread_mutex_lock(&e->lock);
            if (!j->taken) j->status = MHE_DAMAGED;
        }
        j->state = state;
        j->stage = THERE;
        e->converting--;
        pthread_cond_broadcast(&e->change);
    }
    release(e);
    return 0;
}

// ---- finished pictures: worker thread only, e->lock held on entry and exit ----
// Waits for the oldest unfinished job and takes its picture.
static void finish_one(struct mhe *e) {
    struct job *j = &e->job[(e->head + e->finished) % JOBS];
    if (j->hardware && j->epoch == e->epoch) {
        if (j->stage == QUEUED) {
            e->waiting = true;
            pthread_cond_broadcast(&e->change);
        }
        while (j->stage != THERE) pthread_cond_wait(&e->change, &e->lock);
        e->waiting = false;
        const enum mh_state state = j->state;
        if (state == MH_DONE) {
            e->busy[j->bitstream] = false;
            for (unsigned i = 0; i < MH_MAX_FRAMES; i++) if (j->uses >> i & 1) e->uses[i]--;
            if (++e->good >= GOOD && !e->forever) e->falls = 0;
            const uint64_t now = now_us(), from = e->ready > j->since ? e->ready : j->since;
            pace_took(&e->pace, (uint32_t)(now - from < UINT32_MAX ? now - from : UINT32_MAX));
            e->ready = now;
            if (!e->soft && !j->overlap && e->software) {       // back in hardware for good
                pthread_mutex_unlock(&e->lock);
                close_software(e);
                pthread_mutex_lock(&e->lock);
            }
        } else {
            // Jobs behind this one may need its picture. All of them count no more,
            // not even one that is converted already.
            while (e->converting) pthread_cond_wait(&e->change, &e->lock);
            if (state == MH_TIMEOUT || state == MH_DEAD) e->dead = true;
            j->status = e->dead ? MHE_DEAD : MHE_DAMAGED;
            e->epoch++;
            e->orphans = true;
            if (!e->closing) fall(e, state == MH_PENDING ? MHE_TAKEN_OVER : j->status);
        }
    }
    if (e->closing) { if (!j->taken) j->status = MHE_SKIPPED; }
    else if (for_software(e, j)) {
        pthread_mutex_unlock(&e->lock);
        if (j->taken) e->client.drop(j->taken);
        j->taken = 0;
        software_one(e, j);
        pthread_mutex_lock(&e->lock);
        if (e->closing && !j->taken) j->status = MHE_SKIPPED;
    }
    if (j->kept) {
        e->bytes -= j->kept->size;
        // One that is missing spoils all that follow.
        if (j->hole || j->status == MHE_OK || j->status == MHE_SKIPPED || j->status == MHE_LEADING) kept_add(&e->kept, j->kept);
        else { kept_lose(&e->kept); kept_release(j->kept); }
        j->kept = 0;
    }
    e->mixed = e->software != 0;
    e->finished++;
    e->count--;
    pthread_cond_broadcast(&e->change);
}
// The client may call anything of ours from emit, so this is where it can nest.
static void emit_one(struct mhe *e) {
    struct job j = e->job[e->head];
    e->head = (e->head + 1) % JOBS;
    e->finished--;
    pthread_mutex_unlock(&e->lock);
    e->client.emit(e->client.context, j.token, j.status, j.taken, j.asynchronous);
    pthread_mutex_lock(&e->lock);
    e->ready = now_us();            // the client may take its time
    e->pending--;
    if (j.stage == THERE) e->out--;
    pthread_cond_broadcast(&e->change);
}
static void *work(void *argument) {
    struct mhe *e = argument;
    pthread_setname_np("io.github.cosmo.pectin.hevc");
    pthread_mutex_lock(&e->lock);
    e->worker = pthread_self();
    for (;;) {
        if (e->finished) emit_one(e);
        else if (e->count) finish_one(e);
        else if (e->closing) break;
        else pthread_cond_wait(&e->change, &e->lock);
    }
    pthread_mutex_unlock(&e->lock);
    close_software(e);
    kept_clear(&e->kept);
    pthread_mutex_lock(&e->lock);
    release(e);
    return 0;
}
static bool on_worker(const struct mhe *e) { return pthread_equal(pthread_self(), e->worker); }
// Waits for any progress. On the worker, inside emit, that means doing it
// here, but without emitting: the caller may hold the parser.
static void progress(struct mhe *e) {
    if (!on_worker(e)) pthread_cond_wait(&e->change, &e->lock);
    else if (e->count) finish_one(e);
}
// Until everything was emitted. On the worker the picture being emitted right
// now cannot be waited for.
static void settle(struct mhe *e) {
    if (!on_worker(e)) while (e->pending) pthread_cond_wait(&e->change, &e->lock);
    else while (e->finished || e->count) if (e->finished) emit_one(e); else finish_one(e);
}
static void drain(struct mhe *e) {
    pthread_mutex_lock(&e->lock);
    settle(e);
    pthread_mutex_unlock(&e->lock);
}

// ---- life ----
static void release(struct mhe *e) {            // e->lock held, gone afterwards
    unsigned left = --e->references;
    pthread_cond_broadcast(&e->change);
    pthread_mutex_unlock(&e->lock);
    if (left) return;
    close_session(e);
    kept_sets_release(e->sets);
    mhk_disconnect(&e->kernel);
    pthread_cond_destroy(&e->change);
    pthread_mutex_destroy(&e->making);
    pthread_mutex_destroy(&e->lock);
    free(e);
}
// Asks the software decoder before anybody relies on it. Sets that come only
// inside the samples cannot be asked about.
static bool software_wants(struct mhe *e) {
    unsigned types = 0;
    for (unsigned i = 0; e->sets && i < e->sets->count; i++) types |= 1u << ((e->sets->key[i] >> 8) - 32);
    if (types != 7) return true;
    const struct kept first = {.length = e->length, .sets = e->sets};
    void *s = e->client.software_open(e->client.context, &first);
    if (s) e->client.software_close(s);
    return s != 0;
}
static enum mhe_status create(const uint8_t *data, size_t size, const struct mhe_client *client, bool software, struct mhe **out) {
    struct mhe *e = calloc(1, sizeof *e);
    if (!e) return MHE_UNSUPPORTED;
    e->client = *client;
    e->references = 1;
    pthread_mutex_init(&e->lock, 0);
    pthread_mutex_init(&e->making, 0);
    pthread_cond_init(&e->change, 0);
    hfe_init(&e->fe, &setup);
    enum mhe_status r = feed_hvcc(&e->fe, data, size, &e->length);
    const struct hfe_sps *s = r ? 0 : first_sps(&e->fe);
    if (s && !keep_hvcc(&e->sets, data, size)) s = 0;
    if (software) {
        // A list the parser did not like may still have good sets in front: none of them counts.
        if (r) for (unsigned i = 0; i < sizeof e->fe.sps / sizeof *e->fe.sps; i++) e->fe.sps[i].valid = 0;
        kept_sets_release(e->sets);
        e->sets = 0;
        e->soft = e->forever = true;
        r = keep_hvcc(&e->sets, data, size) && software_wants(e) ? MHE_OK : MHE_UNSUPPORTED;
    } else r = s && mhk_connect(&e->kernel) && mhk_query(&e->kernel, &e->caps) ? open_session(e, s) : MHE_UNSUPPORTED;
    if (!r) {
        pthread_attr_t a;
        pthread_attr_init(&a);
        pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
        pthread_attr_set_qos_class_np(&a, QOS_CLASS_USER_INITIATED, 0);
        pthread_t unused;       // the worker names itself, under the lock
        pthread_mutex_lock(&e->lock);
        for (int i = software ? MH_MAX_CONVERSIONS : 0; !r && i <= MH_MAX_CONVERSIONS; i++) {
            e->references++;
            if (pthread_create(&unused, &a, i < MH_MAX_CONVERSIONS ? convert_all : work, e)) { e->references--; r = MHE_UNSUPPORTED; }
        }
        pthread_mutex_unlock(&e->lock);
        pthread_attr_destroy(&a);
    }
    if (r) { pthread_mutex_lock(&e->lock); e->closing = true; release(e); return r; }
    *out = e;
    return MHE_OK;
}
enum mhe_status mhe_create(const uint8_t *data, size_t size, const struct mhe_client *client, struct mhe **out) { return create(data, size, client, false, out); }
enum mhe_status mhe_create_software(const uint8_t *data, size_t size, const struct mhe_client *client, struct mhe **out) { return create(data, size, client, true, out); }
void mhe_destroy(struct mhe *e) {
    pthread_mutex_lock(&e->lock);
    e->closing = true;
    pthread_cond_broadcast(&e->change);
    // The worker still finishes what the hardware has begun.
    settle(e);
    while (!on_worker(e) && e->references > 1) pthread_cond_wait(&e->change, &e->lock);
    release(e);
}
void mhe_finish(struct mhe *e) { drain(e); }
bool mhe_in_software(struct mhe *e) {
    pthread_mutex_lock(&e->lock);
    bool r = e->soft;
    pthread_mutex_unlock(&e->lock);
    return r;
}

// ---- input ----
static void collect_outputs(struct mhe *e) {
    struct hfe_output o;
    while (hfe_next_output(&e->fe, &o)) e->shown |= 1u << o.slot;
    pthread_mutex_lock(&e->lock);
    for (unsigned i = 0; i < MH_MAX_FRAMES; i++)
        if (e->shown >> i & 1 && !e->uses[i]) { e->shown &= ~(1u << i); hfe_release(&e->fe, i); }
    pthread_mutex_unlock(&e->lock);
}
static enum mhe_status translate(enum hfe_status s) {
    switch (s) {
    case HFE_OK: return MHE_OK;
    case HFE_SKIPPED: return MHE_LEADING;
    case HFE_E_NEED_IRAP: case HFE_E_MISSING_REFERENCE: case HFE_E_NO_MOTION: return MHE_NO_REFERENCE;
    case HFE_E_PROFILE: case HFE_E_LEVEL: case HFE_E_CHROMA: case HFE_E_BIT_DEPTH: case HFE_E_SIZE: case HFE_E_CTB_SIZE:
    case HFE_E_EXTENSION: case HFE_E_TILES_AND_WPP: case HFE_E_TILE_COUNT: case HFE_E_SEGMENT_COUNT:
        return MHE_UNSUPPORTED;
    default: return MHE_DAMAGED;
    }
}
// mhe_decode made room for it.
static void enqueue(struct mhe *e, const struct job *j) {
    e->job[(e->head + e->finished + e->count++) % JOBS] = *j;
    e->pending++;
    if (j->kept) e->bytes += j->kept->size;
    pthread_cond_broadcast(&e->change);
}
static enum mhe_status submit(struct mhe *e, const struct hfe_picture *p, unsigned bitstream, uint32_t bytes,
                              void *token, struct kept *k, unsigned flags) {
    struct mh_job *m = &e->command.job;
    *m = (struct mh_job){.version = MH_VERSION, .session = e->session, .bitstream = bitstream, .bitstream_bytes = bytes,
        .fifo_entries = p->commands, .poc = p->poc, .config2 = p->config2, .segments = p->segments, .ref_long = p->ref_long,
        .frame = p->slot, .write_motion = p->write_motion, .has_collocated = p->has_collocated,
        .collocated = p->collocated, .ref_count = p->ref_count, .log2_ctb = p->log2_ctb};
    const struct hfe_sps *s = hfe_active_sps(&e->fe);
    struct mhe_info i;
    describe(s, &i);
    struct job j = {.token = token, .hardware = true, .asynchronous = flags & MHE_ASYNCHRONOUS, .hidden = flags & MHE_HIDDEN || !p->shown,
        .status = p->shown ? MHE_OK : MHE_SKIPPED, .uses = 1u << p->slot, .frame = p->slot,
        .bitstream = bitstream, .info = i, .left = s->crop[0], .top = s->crop[2], .kept = k, .overlap = e->overlap && k && k->kind == KEPT_CRA};
    for (unsigned r = 0; r < p->ref_count; r++) {
        m->ref_frame[r] = p->ref_slot[r];
        m->ref_poc[r] = p->ref_poc[r];
        j.uses |= 1u << p->ref_slot[r];
    }
    // The struct ends at 124 bytes, the entries follow without padding.
    uint8_t *packed = (uint8_t *)m + sizeof *m;
    if (packed != (uint8_t *)e->command.fifo) memmove(packed, e->command.fifo, p->commands * sizeof(uint64_t));
    mhk_sync(&e->kernel, &e->bitstream[bitstream]);
    pthread_mutex_lock(&e->lock);
    // Never rewrite a frame that a pending job reads or that is still being copied.
    while (!e->closing && !e->soft && e->uses[p->slot]) progress(e);
    enum mhe_status r = e->closing ? MHE_SKIPPED : e->soft ? MHE_TAKEN_OVER : MHE_OK;
    for (unsigned tries = 0; !r;) {
        enum mhk_result k = mhk_submit(&e->kernel, m, &j.serial);
        if (k == MHK_OK) break;
        struct mh_caps c;
        if (k == MHK_BUSY && e->count) progress(e);
        else if (k == MHK_BUSY && tries++ < LATE_US / 5000) {      // other programs fill the queue
            pthread_mutex_unlock(&e->lock);
            usleep(5000);
            pthread_mutex_lock(&e->lock);
        } else r = mhk_query(&e->kernel, &c) ? MHE_DAMAGED : MHE_DEAD;
        if (!r && (e->closing || e->soft)) r = e->closing ? MHE_SKIPPED : MHE_TAKEN_OVER;
    }
    if (r == MHE_DEAD) e->dead = true;
    if (!r) {
        j.epoch = e->epoch;
        e->last = j.serial;
        j.since = now_us();
        enqueue(e, &j);
        for (unsigned i = 0; i < MH_MAX_FRAMES; i++) e->uses[i] += j.uses >> i & 1;
    } else if (!e->orphans) e->busy[bitstream] = false;
    pthread_mutex_unlock(&e->lock);
    return r;
}
static enum mhe_status slice(struct mhe *e, const uint8_t *nal, size_t n, unsigned bitstream, uint32_t *bytes,
                             struct hfe_fifo *fifo) {
    bool first = hfe_starts_picture(nal, n);
    enum hfe_status s;
    // Not every client says that it jumped. Then the leading pictures of a CRA
    // refer to something that was never decoded. Only those are lost: the
    // parser changes nothing but these three before it notices.
    unsigned type = nal[0] >> 1 & 63;
    const bool leading = first && (type == 8 || type == 9);
    struct hfe_frame frames[HFE_MAX_SLOTS];
    const uint8_t need_irap = e->fe.need_irap, sequence_start = e->fe.sequence_start;
    for (;;) {
        if (first) collect_outputs(e);
        if (leading) memcpy(frames, e->fe.dpb, sizeof frames);
        s = hfe_nal(&e->fe, nal, n, MH_BITSTREAM_BASE + *bytes, fifo);
        if (s != HFE_E_NO_SLOT) break;
        struct hfe_output o;
        uint32_t before = e->shown;
        while (hfe_next_output(&e->fe, &o)) e->shown |= 1u << o.slot;
        if (!e->shown && !before) return MHE_DAMAGED;    // the stream keeps more than it declared
        pthread_mutex_lock(&e->lock);
        bool free = false;
        for (unsigned i = 0; i < MH_MAX_FRAMES; i++) free |= e->shown >> i & 1 && !e->uses[i];
        if (!free) progress(e);
        enum mhe_status stop = e->closing ? MHE_SKIPPED : e->soft ? MHE_TAKEN_OVER : MHE_OK;
        pthread_mutex_unlock(&e->lock);
        if (stop) return stop;
    }
    if (leading && s == HFE_E_MISSING_REFERENCE && !need_irap) {
        memcpy(e->fe.dpb, frames, sizeof frames);
        e->fe.need_irap = need_irap;
        e->fe.sequence_start = sequence_start;
        return MHE_LEADING;
    }
    if (s) return translate(s);
    const struct hfe_sps *sps = hfe_active_sps(&e->fe);
    if (first && (sps->width != e->width || sps->height != e->height || sps->depth_luma != e->depth ||
                  (sps->max_dpb > e->frames && e->frames < MH_MAX_FRAMES))) {
        // A new sequence: nothing decoded so far is needed once it was taken.
        drain(e);
        close_session(e);
        enum mhe_status r = open_session(e, sps);
        if (r) return r;
    }
    if (n > e->bitstream[bitstream].size - *bytes) return MHE_DAMAGED;
    memcpy(e->bitstream[bitstream].map + *bytes, nal, n);
    *bytes += (uint32_t)n;
    return MHE_OK;
}
// Size and format of the picture in k, from the sets in force.
static void look_up(const struct hfe_decoder *fe, struct kept *k) {
    const uint8_t *nal;
    size_t n, at = 0;
    while (k->kind && kept_next(k, &at, &nal, &n) > 0) {
        unsigned type = nal[0] >> 1 & 63, b = type >= 16 && type <= 23 ? 2 : 1, zeros = 0;
        if (type > 31 || n < 6 || (nal[0] & 1) || nal[1] >> 3) continue;
        #define BIT(i) (nal[2 + (i) / 8] >> (7 - (i) % 8) & 1)
        while (zeros < 6 && !BIT(b)) { zeros++; b++; }
        unsigned id = 0;
        for (unsigned i = 0; i <= zeros; i++) id = id << 1 | BIT(b + i);
        #undef BIT
        if (--id > 63 || !fe->pps[id].valid || !fe->sps[fe->pps[id].sps_id].valid) return;
        const struct hfe_sps *s = &fe->sps[fe->pps[id].sps_id];
        struct mhe_info i;
        describe(s, &i);
        k->width = i.width;
        k->height = i.height;
        k->depth = i.depth;
        k->full_range = i.full_range;
        k->left = s->crop[0];
        k->top = s->crop[2];
        return;
    }
}
static void never_again(struct mhe *e) {
    pthread_mutex_lock(&e->lock);
    e->forever = true;
    pthread_mutex_unlock(&e->lock);
}
// e->lock held. Without temporal layers, the pictures nobody refers to can go.
static bool too_much(struct mhe *e, const struct kept *k, int64_t at, unsigned flags) {
    if (k->kind == KEPT_NONE || k->broken || !k->sets || e->soft) return false;
    const bool layered = k->sets->layers > 1;
    const unsigned level = layered ? k->temporal : k->disposable, before = e->pace.dropped;
    if (at != MHE_NO_TIME) pace_seen(&e->pace, at, level);
    const bool wanted = pace_wants(&e->pace, level, is_key(k), !layered || k->joins, flags & MHE_IN_TIME);
    if (e->pace.dropped != before) e->client.note("highest layer in time", PACE_ALL - e->pace.dropped);
    return !wanted;
}
static enum mhe_status sample(struct mhe *e, struct kept *k, void *token, unsigned flags, bool skip) {
    pthread_mutex_lock(&e->lock);
    if (flags & MHE_RESET) hfe_resync(&e->fe);
    int bitstream = -1;
    while (!e->closing && !e->soft && !skip && bitstream < 0) {
        for (int i = 0; i < MH_MAX_BITSTREAMS && bitstream < 0; i++) if (!e->busy[i]) bitstream = i;
        if (bitstream < 0) progress(e);
    }
    if (e->closing) { pthread_mutex_unlock(&e->lock); return MHE_SKIPPED; }
    const bool soft = e->soft, hard = !soft && !skip;
    if (hard) e->busy[bitstream] = true;
    pthread_mutex_unlock(&e->lock);

    struct hfe_fifo fifo = {e->command.fifo, MHE_FIFO_LIMIT, 0};
    struct hfe_picture picture;
    uint32_t bytes = 0;
    bool building = false, done = false;
    enum mhe_status r = soft ? MHE_TAKEN_OVER : MHE_OK, result = MHE_SKIPPED;
    const uint8_t *nal;
    size_t n, at = 0;
    while (kept_next(k, &at, &nal, &n) > 0) {
        unsigned type = nal[0] >> 1 & 63;
        if ((nal[0] & 1) || nal[1] >> 3) continue;                      // other layers
        if (type < 32) {
            if (r || skip) continue;                                    // only the sets matter now
            if (done) { r = MHE_DAMAGED; continue; }                    // one picture per sample
            enum mhe_status s = slice(e, nal, n, (unsigned)bitstream, &bytes, &fifo);
            if (s == MHE_OK) building = true;
            else if (s == MHE_LEADING) result = s;
            else r = s;
        } else if (type <= 37 && type != 35) {
            if (building && !r) {
                r = translate(hfe_finish(&e->fe, &fifo, &picture));
                building = false;
                done = !r;
            }
            enum hfe_status s = hfe_nal(&e->fe, nal, n, 0, 0);
            // A set we cannot use may replace one that we have: stop for good.
            if (type <= 34 && s > HFE_SKIPPED) {
                never_again(e);
                const unsigned id = kept_set_id(nal, n);        // the old one counts no more either
                if (type == 33 && id < sizeof e->fe.sps / sizeof *e->fe.sps) e->fe.sps[id].valid = 0;
                if (type == 34 && id < sizeof e->fe.pps / sizeof *e->fe.pps) e->fe.pps[id].valid = 0;
                if (!r) r = MHE_UNSUPPORTED;
            }
        }
    }
    if (k->broken && !r) r = MHE_DAMAGED;
    if (building && !r) { r = translate(hfe_finish(&e->fe, &fifo, &picture)); done = !r; }
    look_up(&e->fe, k);
    if (done && !r) {
        collect_outputs(e);
        return submit(e, &picture, (unsigned)bitstream, bytes, token, k, flags);
    }
    if (r) hfe_resync(&e->fe);
    if (hard) {
        pthread_mutex_lock(&e->lock);
        if (!e->orphans) e->busy[bitstream] = false;
        pthread_mutex_unlock(&e->lock);
    }
    return r ? r : result;
}
// At a key picture. True when nothing the hardware still does can be in the way.
static bool may_return(struct mhe *e) {
    if (!e->forever && e->orphans) {
        enum mh_state state = e->open ? mhk_wait(&e->kernel, e->session, e->last, 0, 0) : MH_DONE;
        if (state == MH_TIMEOUT || state == MH_DEAD) e->dead = e->forever = true;
        if (state == MH_DONE || state == MH_ERROR) {
            e->orphans = false;
            memset(e->uses, 0, sizeof e->uses);
            memset(e->busy, 0, sizeof e->busy);
        }
    }
    return !e->forever && !e->orphans;
}
enum mhe_status mhe_decode(struct mhe *e, const uint8_t *data, size_t size, void *token, int64_t shown, unsigned flags) {
    pthread_mutex_lock(&e->lock);
    if (e->closing) { pthread_mutex_unlock(&e->lock); return MHE_SKIPPED; }
    e->references++;
    while (e->finished + e->count > JOBS - SPARE || (e->bytes > QUEUE_LIMIT && e->finished + e->count)) {
        if (!on_worker(e)) pthread_cond_wait(&e->change, &e->lock);
        else if (e->finished) emit_one(e);
        else finish_one(e);
    }
    const bool inside = on_worker(e);       // asked under the lock: the worker may only just be starting
    // Another thread may hold the parser and wait for the worker, which is us.
    while (e->feeding) {
        if (inside && e->count) finish_one(e);
        else pthread_cond_wait(&e->change, &e->lock);
    }
    e->feeding = true;
    pthread_mutex_unlock(&e->lock);
    struct kept *k = kept_new(data, size, e->length);
    enum mhe_status r = MHE_DAMAGED;
    if (k) {
        const uint8_t *nal;
        size_t n, at = 0;
        while (kept_next(k, &at, &nal, &n) > 0)
            if ((nal[0] >> 1 & 63) >= 32 && (nal[0] >> 1 & 63) <= 34 && !(nal[0] & 1) && !(nal[1] >> 3)) kept_sets_add(&e->sets, nal, n);
        if (e->sets) atomic_fetch_add(&e->sets->refs, 1);
        k->sets = e->sets;
        k->number = ++e->number;
        k->reset = flags & MHE_RESET;
        if (k->kind != KEPT_RASL && k->kind != KEPT_RADL && k->kind != KEPT_NONE) e->overlap = false;
        pthread_mutex_lock(&e->lock);
        const bool back = e->soft && is_key(k) && may_return(e);
        if (back) e->soft = false;
        const bool skip = too_much(e, k, shown, flags);
        pthread_mutex_unlock(&e->lock);
        if (back) {
            hfe_resync(&e->fe);
            // The pictures leading a CRA refer to ones the hardware never saw.
            e->overlap = k->kind == KEPT_CRA && !k->reset;
        }
        r = sample(e, k, token, flags, skip);
        if (back && !r) e->client.note("hardware again", 0);
    }
    // Refused and skipped samples wait their turn behind the pictures before
    // them. Still under feed, or a second caller could get ahead.
    pthread_mutex_lock(&e->lock);
    if (r != MHE_OK && !e->closing) {
        struct job j = {.token = token, .status = r, .asynchronous = flags & MHE_ASYNCHRONOUS, .hidden = flags & MHE_HIDDEN, .kept = k};
        if (r == MHE_DEAD) e->dead = true;
        if (r == MHE_DEAD || r == MHE_UNSUPPORTED || r == MHE_DAMAGED) fall(e, r);
        j.soft = r == MHE_DEAD || r == MHE_UNSUPPORTED || r == MHE_DAMAGED || r == MHE_TAKEN_OVER || (r == MHE_LEADING && e->overlap);
        enqueue(e, &j);
        r = MHE_OK;
    } else if (r) kept_release(k);
    e->feeding = false;
    pthread_cond_broadcast(&e->change);
    if (!(flags & MHE_ASYNCHRONOUS)) settle(e);
    release(e);
    return r;
}
enum mhe_status mhe_parameters(struct mhe *e, const uint8_t *data, size_t size) {
    struct kept_sets *sets = 0;
    if (!keep_hvcc(&sets, data, size) || !sets) { kept_sets_release(sets); return MHE_UNSUPPORTED; }
    pthread_mutex_lock(&e->lock);
    while (e->feeding) pthread_cond_wait(&e->change, &e->lock);
    e->feeding = true;
    pthread_mutex_unlock(&e->lock);
    kept_sets_release(e->sets);
    e->sets = sets;
    // Sets only the software can use: the next sample goes there.
    const bool bad = feed_hvcc(&e->fe, data, size, &e->length) != 0;
    if (bad) {
        for (unsigned i = 0; i < sizeof e->fe.sps / sizeof *e->fe.sps; i++) e->fe.sps[i].valid = 0;
    }
    pthread_mutex_lock(&e->lock);
    if (bad) {
        e->forever = true;
        if (!e->soft) fall(e, MHE_UNSUPPORTED);
    }
    e->feeding = false;
    pthread_cond_broadcast(&e->change);
    pthread_mutex_unlock(&e->lock);
    return MHE_OK;
}
