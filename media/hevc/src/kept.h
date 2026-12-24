// Copies of compressed samples, so that another decoder can take over in the
// middle: what is needed since the last key picture, with a limit.
#ifndef MH_KEPT_H
#define MH_KEPT_H
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
enum { KEPT_SETS = 48 };
#ifndef KEPT_LIMIT              // bytes, smaller only to test what happens above it
#define KEPT_LIMIT (48u << 20)
#endif
// Parameter sets in force, never changed once made. Sorted VPS, SPS, PPS.
struct kept_sets {
    atomic_uint refs;
    unsigned count, layers;                     // layers: most temporal layers of any SPS
    uint16_t key[KEPT_SETS];                    // type << 8 | id
    const uint8_t *nal[KEPT_SETS];
    size_t size[KEPT_SETS];
    uint8_t data[];
};
enum kept_kind { KEPT_NONE, KEPT_TRAIL, KEPT_RADL, KEPT_RASL, KEPT_CRA, KEPT_START };    // START: IDR or BLA
struct kept {
    atomic_uint refs;
    struct kept *next;
    uint64_t number;                            // counts samples of the stream
    enum kept_kind kind;
    bool broken, reset, disposable;             // lengths wrong, first after a jump, nothing in its temporal layer needs it
    unsigned temporal;
    bool joins;                                 // TSA or STSA: its temporal layer can start here
    unsigned length;                            // bytes of the NAL length
    struct kept_sets *sets;
    uint32_t width, height, depth, full_range, left, top;   // visible part, depth 0: not known
    // Set by the software decoder.
    uint64_t given;                             // which session got it
    bool done;
    int32_t status;
    void *image;                                // not yet taken
    struct kept *later;
    size_t size;
    uint8_t data[];
};
struct kept *kept_new(const uint8_t *data, size_t size, unsigned length);       // also sets kind and the flags but reset
struct kept *kept_retain(struct kept *k);
void kept_release(struct kept *k);
void kept_sets_release(struct kept_sets *s);
// *sets with this set added or replaced. Untouched when nothing is new. False: out of memory or too many.
bool kept_sets_add(struct kept_sets **sets, const uint8_t *nal, size_t size);
unsigned kept_set_id(const uint8_t *nal, size_t size);
// The next NAL of a sample. 1: there is one, 0: the end, -1: lengths wrong.
int kept_next(const struct kept *k, size_t *at, const uint8_t **nal, size_t *size);

struct kept_list { struct kept *first, *last, *cra; size_t bytes; bool lost; };
void kept_add(struct kept_list *l, struct kept *k);     // takes over the reference
void kept_clear(struct kept_list *l);
void kept_lose(struct kept_list *l);             // a picture is missing: nothing until the next key picture
#endif
