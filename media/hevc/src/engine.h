// One HEVC stream: parameter sets and length-prefixed samples in, finished
// pictures out in decode order. Knows nothing about VideoToolbox.
#ifndef MH_ENGINE_H
#define MH_ENGINE_H
#include "kept.h"
#include "kern.h"
#include "sand.h"
enum mhe_status {
    MHE_OK,
    MHE_SKIPPED,        // no picture to show, no time for it, or the stream was closed
    MHE_LEADING,        // dropped by the standard: RASL after a random access point
    MHE_DAMAGED,        // this sample cannot be decoded
    MHE_NO_REFERENCE,   // dropped until the next random access picture
    MHE_UNSUPPORTED,    // this stream needs another decoder
    MHE_DEAD,           // the hardware is gone until reboot
    MHE_TAKEN_OVER      // only inside: the software decoder has this one
};
struct mhe_info { uint32_t width, height, depth, full_range; };   // visible size
struct mhe_client {
    void *context;
    // Both run on the worker thread, in decode order, without any lock held.
    // take copies the picture out, the frame is reused once it returns.
    void *(*take)(void *context, void *token, const struct sand_picture *picture, uint32_t full_range);
    void (*emit)(void *context, void *token, enum mhe_status status, void *taken, bool asynchronous);
    // The other decoder, for when the hardware cannot go on. Worker thread,
    // samples in decode order, starting at a key picture.
    void *(*software_open)(void *context, const struct kept *first);
    void (*software_give)(void *software, struct kept *k, bool hidden, bool reset);
    void *(*software_take)(void *context, void *software, struct kept *k, enum mhe_status *status);     // waits, like take
    void (*software_close)(void *software);
    void (*note)(const char *what, int value);      // may be called with a lock held
};
struct mhe;
// Only checks hvcC, no hardware.
enum mhe_status mhe_probe(const uint8_t *hvcc, size_t size, struct mhe_info *info);
enum mhe_status mhe_create(const uint8_t *hvcc, size_t size, const struct mhe_client *client, struct mhe **out);
// Without hardware from the first picture to the last. Also for streams the
// hardware cannot decode. Fails if the software decoder does not want them.
enum mhe_status mhe_create_software(const uint8_t *hvcc, size_t size, const struct mhe_client *client, struct mhe **out);
enum mhe_status mhe_parameters(struct mhe *e, const uint8_t *hvcc, size_t size);    // new sets between samples
// When the hardware fails, the software decoder continues with the same picture
// and stays until a later key picture can go to the hardware again.
// Takes over token on MHE_OK and calls emit for it exactly once. Any other
// result: token untouched. One caller at a time.
// shown: when the picture is due, in microseconds, or MHE_NO_TIME.
enum {
    MHE_HIDDEN = 1,         // decode without a picture
    MHE_ASYNCHRONOUS = 2,   // return at once
    MHE_RESET = 4,          // first sample after a jump
    MHE_IN_TIME = 8         // for playback at normal speed: skip what there is no time for
};
#define MHE_NO_TIME INT64_MIN
enum mhe_status mhe_decode(struct mhe *e, const uint8_t *sample, size_t size, void *token, int64_t shown, unsigned flags);
void mhe_finish(struct mhe *e);     // returns when everything submitted was emitted
// No emit after it returns, also when called from emit itself. Frees e.
void mhe_destroy(struct mhe *e);
bool mhe_in_software(struct mhe *e);    // right now
bool mhe_available(void);           // asks the kernel
#endif
