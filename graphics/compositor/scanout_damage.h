/* scanout_damage.h - which parts of the Pi's display changed, for mirrors of it
 *
 * WindowServer's Metal plug-in converts each frame straight into one of the display's two
 * framebuffers and then flips to it (device.m, direct path). stage_damage.inc already knows which
 * 128x64 cells each conversion wrote. The plug-in publishes that here, in a small shared file, so a
 * process that mirrors the display (tools/graphics/amdgpu `desktop --scanout`) can copy only
 * those cells instead of the whole frame.
 *
 * Why the cells are enough: a conversion rewrites everything that changed in its surface since that
 * surface was last shown, so it covers every change since the previous frame on screen. A mirror
 * that has missed frames takes the union of all records since the frame it copied last. Records
 * are written before their flip, so a reader also takes the last records it used once more.
 * Anything the reader cannot account for (no file, a new writer, overwritten records, a full
 * conversion) means a full copy.
 *
 * Layout: one header and a ring of records, all little-endian, in a file of RV_DMG_FILE_BYTES.
 * The writer fills a record with seq = 0, then sets its seq, then the header's head (release
 * order). A reader reads head, then each record's seq before and after copying it (acquire). */
#ifndef PECTIN_SCANOUT_DAMAGE_H
#define PECTIN_SCANOUT_DAMAGE_H
#include <stdint.h>

#define RV_DMG_PATH "/private/tmp/pectin_scanout_damage"
#define RV_DMG_MAGIC 0x474d4450u /* "PDMG" */
#define RV_DMG_VERSION 1u
#define RV_DMG_CELL_W 128u
#define RV_DMG_CELL_H 64u
#define RV_DMG_ROWS 34u   /* 2160 / 64, rounded up; columns are bits of a 32-bit mask (4096 px) */
#define RV_DMG_RING 64u
#define RV_DMG_FILE_BYTES 16384u

typedef struct {
    uint64_t seq;          /* 1, 2, 3...; 0 while being written */
    uint32_t width, height;
    uint32_t full;         /* nonzero: the whole frame changed */
    uint32_t pad;
    uint32_t row[RV_DMG_ROWS]; /* bit c of row r: cell (c, r) was written */
} RvDamageRecord;

typedef struct {
    uint32_t magic, version;
    uint64_t generation;   /* changes whenever a writer starts over */
    uint64_t head;         /* seq of the newest complete record */
    uint64_t reserved[5];
    RvDamageRecord ring[RV_DMG_RING];
} RvDamageFile;

_Static_assert(sizeof(RvDamageFile) <= RV_DMG_FILE_BYTES, "damage file layout too large");
#endif
