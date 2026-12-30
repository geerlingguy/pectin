// Thin layer between the decoder and the kernel service of hevc_uapi.h.
// kern_v3d.c is the only implementation. On the Mac the tests put a stand-in
// user client (standin/) below it, so this layer is what gets tested too.
#ifndef MHK_H
#define MHK_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "hevc_uapi.h"
struct mhk { uint32_t conn; };              // one user client per decoder
struct mhk_buffer { uint32_t handle; uint8_t *map; size_t size, mapped; };
enum mhk_result { MHK_OK, MHK_BUSY, MHK_FAILED };  // after FAILED ask mhk_query whether the decoder is gone
bool mhk_connect(struct mhk *k);            // false: no accelerator or not allowed
void mhk_disconnect(struct mhk *k);
bool mhk_query(const struct mhk *k, struct mh_caps *caps);  // true only if a decode can be accepted
bool mhk_create(const struct mhk *k, size_t bytes, bool map, struct mhk_buffer *b);     // map: for the CPU
void mhk_destroy(const struct mhk *k, struct mhk_buffer *b);
bool mhk_sync(const struct mhk *k, const struct mhk_buffer *b); // clean and invalidate the CPU cache
bool mhk_open(const struct mhk *k, const struct mh_open *open, uint32_t *session);
void mhk_close(const struct mhk *k, uint32_t session);
// The FIFO entries follow the job in memory.
enum mhk_result mhk_submit(const struct mhk *k, const struct mh_job *job, uint64_t *serial);
// Waits until the picture is in the surface.
enum mhk_result mhk_convert(const struct mhk *k, const struct mh_convert *convert);
enum mh_state mhk_wait(const struct mhk *k, uint32_t session, uint64_t serial, uint32_t timeout_us, uint32_t *took_us);
#endif
