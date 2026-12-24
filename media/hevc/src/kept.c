#include "kept.h"
#include <CoreFoundation/CoreFoundation.h>
#include <stdlib.h>
#include <string.h>

// ---- parameter sets ----
struct bits { const uint8_t *at, *end; unsigned left, zeros; uint8_t byte; };
static unsigned bit(struct bits *b) {
    if (!b->left) {
        if (b->at < b->end && b->zeros >= 2 && *b->at == 3) { b->at++; b->zeros = 0; }
        b->byte = b->at < b->end ? *b->at++ : 0;
        b->zeros = b->byte ? 0 : b->zeros + 1;
        b->left = 8;
    }
    return b->byte >> --b->left & 1;
}
static unsigned read_bits(struct bits *b, unsigned n) { unsigned v = 0; while (n--) v = v << 1 | bit(b); return v; }
static unsigned golomb(struct bits *b) {
    unsigned n = 0;
    while (n < 16 && !bit(b)) n++;
    return (1u << n) - 1 + read_bits(b, n);
}
static bool identify(const uint8_t *nal, size_t size, uint16_t *key, unsigned *layers) {
    if (size < 3) return false;
    unsigned type = nal[0] >> 1 & 63, id;
    struct bits b = {.at = nal + 2, .end = nal + size};
    if (type == 32) id = read_bits(&b, 4);
    else if (type == 34) id = golomb(&b);
    else if (type == 33) {
        read_bits(&b, 4);
        unsigned more = read_bits(&b, 3), has[8] = {0};
        bit(&b);
        for (unsigned i = 0; i < 96; i++) bit(&b);      // general profile and level
        for (unsigned i = 0; i < more; i++) has[i] = read_bits(&b, 2);
        if (more) for (unsigned i = more; i < 8; i++) read_bits(&b, 2);
        for (unsigned i = 0; i < more; i++) for (unsigned n = (has[i] & 2 ? 88 : 0) + (has[i] & 1 ? 8 : 0); n; n--) bit(&b);
        id = golomb(&b);
        if (*layers < more + 1) *layers = more + 1;
    } else return false;
    *key = (uint16_t)(type << 8 | (id & 255));
    return true;
}
unsigned kept_set_id(const uint8_t *nal, size_t size) {
    uint16_t key = 255;
    unsigned layers = 1;
    identify(nal, size, &key, &layers);
    return key & 255;
}
void kept_sets_release(struct kept_sets *s) { if (s && atomic_fetch_sub(&s->refs, 1) == 1) free(s); }
bool kept_sets_add(struct kept_sets **sets, const uint8_t *nal, size_t size) {
    struct kept_sets *o = *sets;
    uint16_t key;
    unsigned layers = o ? o->layers : 1, n = o ? o->count : 0, at = 0;
    if (!identify(nal, size, &key, &layers)) return true;       // nothing we know
    while (at < n && o->key[at] < key) at++;
    const bool replace = at < n && o->key[at] == key;
    if (replace && o->size[at] == size && !memcmp(o->nal[at], nal, size)) return true;
    if (!replace && n == KEPT_SETS) return false;
    size_t bytes = size;
    for (unsigned i = 0; i < n; i++) if (!replace || i != at) bytes += o->size[i];
    struct kept_sets *s = malloc(sizeof *s + bytes);
    if (!s) return false;
    atomic_init(&s->refs, 1);
    s->count = 0;
    s->layers = layers;
    uint8_t *to = s->data;
    for (unsigned i = 0; i <= n; i++) {
        const uint8_t *from[2] = {i == at ? nal : 0, i < n && !(replace && i == at) ? o->nal[i] : 0};
        const size_t length[2] = {size, i < n ? o->size[i] : 0};
        const uint16_t keys[2] = {key, i < n ? o->key[i] : 0};
        for (int k = 0; k < 2; k++) if (from[k]) {
            memcpy(to, from[k], length[k]);
            s->key[s->count] = keys[k];
            s->nal[s->count] = to;
            s->size[s->count++] = length[k];
            to += length[k];
        }
    }
    kept_sets_release(o);
    *sets = s;
    return true;
}

// ---- samples ----
int kept_next(const struct kept *k, size_t *at, const uint8_t **nal, size_t *size) {
    if (*at == k->size) return 0;
    size_t n = 0;
    if (k->size - *at < k->length) return -1;
    for (unsigned i = 0; i < k->length; i++) n = n << 8 | k->data[(*at)++];
    if (n < 2 || n > k->size - *at) return -1;
    *nal = k->data + *at;
    *size = n;
    *at += n;
    return 1;
}
struct kept *kept_new(const uint8_t *data, size_t size, unsigned length) {
    struct kept *k = malloc(sizeof *k + size);
    if (!k) return 0;
    memset(k, 0, sizeof *k);
    atomic_init(&k->refs, 1);
    k->size = size;
    k->length = length;
    memcpy(k->data, data, size);
    const uint8_t *nal;
    size_t n, at = 0;
    int r;
    bool strange = false;
    while ((r = kept_next(k, &at, &nal, &n)) > 0) {
        unsigned type = nal[0] >> 1 & 63;
        strange |= type < 32 || type > 40;      // neither parameter sets nor messages
        if (type > 31 || k->kind || (nal[0] & 1) || nal[1] >> 3) continue;
        k->kind = type == 21 ? KEPT_CRA : type >= 16 && type <= 23 ? KEPT_START : type == 8 || type == 9 ? KEPT_RASL : type == 6 || type == 7 ? KEPT_RADL : KEPT_TRAIL;
        k->disposable = type < 16 && !(type & 1);
        k->temporal = (nal[1] & 7) - 1;
        k->joins = type >= 2 && type <= 5;
    }
    k->broken = r < 0 || (strange && !k->kind);   // every real picture has a slice we know
    return k;
}
struct kept *kept_retain(struct kept *k) { atomic_fetch_add(&k->refs, 1); return k; }
void kept_release(struct kept *k) {
    if (!k || atomic_fetch_sub(&k->refs, 1) != 1) return;
    kept_sets_release(k->sets);
    if (k->image) CFRelease(k->image);
    free(k);
}

// ---- since the last key picture ----
static void drop_until(struct kept_list *l, const struct kept *stop) {
    while (l->first && l->first != stop) {
        struct kept *k = l->first;
        l->first = k->next;
        l->bytes -= k->size + sizeof *k;
        k->next = 0;
        kept_release(k);
    }
    if (!l->first) l->last = 0;
    l->cra = 0;
}
void kept_clear(struct kept_list *l) { drop_until(l, 0); l->lost = false; }
void kept_lose(struct kept_list *l) { drop_until(l, 0); l->lost = true; }
void kept_add(struct kept_list *l, struct kept *k) {
    const bool key = k->kind == KEPT_CRA || k->kind == KEPT_START;
    if (k->kind == KEPT_NONE) { kept_release(k); return; }
    if (k->reset || k->kind == KEPT_START) kept_clear(l);
    // Leading pictures of a CRA still need the ones before it.
    else if (l->cra && k->kind == KEPT_TRAIL) drop_until(l, l->cra);
    if (key) { if (l->cra) drop_until(l, l->cra); l->lost = false; }
    else if (!l->first || l->lost) { kept_release(k); return; }
    k->next = 0;
    if (l->last) l->last->next = k; else l->first = k;
    l->last = k;
    l->bytes += k->size + sizeof *k;
    if (k->kind == KEPT_CRA && l->first != k) l->cra = k;
    if (l->bytes > KEPT_LIMIT && l->cra) drop_until(l, l->cra);
    if (l->bytes > KEPT_LIMIT) kept_lose(l);
}
