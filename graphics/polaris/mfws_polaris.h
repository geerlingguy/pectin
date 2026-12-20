/*
 * mfws_polaris: the WindowServer compositor's draws (graphics/compositor/mfws.c)
 * as compute kernels for Polaris GPUs (the RX 580).
 *
 * mfws builds one fragment shader per pipeline key (mfws_shaders.inc) and V3D
 * rasterizes and blends. Here the same fragment shader becomes a compute
 * kernel: each 64-thread workgroup shades an 8x8 pixel tile of the draw's
 * bounding box, arranged as 2x2 quads so derivatives work. Every thread walks
 * the draw's triangles in order: if a triangle covers its pixel centre
 * (consistent tie rule on shared edges), the shader body runs with the
 * interpolated varyings and its result, blended against the pixel's current
 * value, becomes the new current value. The pixel is stored once at the end.
 * Blending happens in the shader, so the result matches a GPU that draws the
 * triangles one after another.
 *
 * Bindings (binding-table slots): 0 the draw record (struct mfwsp_header,
 * then 3 vertices per triangle), 1 the per-draw parameters (mfws's struct
 * draw_params), 2 and 3 texture memory, 4 the destination.
 */
#ifndef PECTIN_MFWS_POLARIS_H
#define PECTIN_MFWS_POLARIS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "../../tools/graphics/amdgpu/aco/paco_compile.h"
#include "../compositor/mfws.h"
#include "../compositor/mfws_key.h"

#ifdef __cplusplus
extern "C" {
#endif

enum { MFWSP_TILE = 8, MFWSP_LOCAL = 64 };
enum { MFWSP_SLOT_DRAW = 0, MFWSP_SLOT_PARAMS = 1, MFWSP_SLOT_TEX0 = 2, MFWSP_SLOT_TEX1 = 3, MFWSP_SLOT_DST = 4 };

/* Slot 0. Pixel coordinates: x right, y down, pixel (x, y) covers [x, x + 1) x [y, y + 1). The grid is
 * ceil(w / 8) x ceil(h / 8) workgroups over the box at (ox, oy); the box must hold every pixel a
 * triangle covers inside the clip rectangle, which must lie inside the destination. */
struct mfwsp_header {
   int32_t ox, oy;
   int32_t clip[4];     /* x0, y0, x1, y1 (exclusive) */
   int32_t ntri;
   int32_t dst_pitch;   /* bytes */
   int32_t write_mask;  /* Metal: R 8, G 4, B 2, A 1 (0 = all) */
   uint32_t va[3];      /* MFWSP_FMT_V3D only: V3D virtual addresses of texture 0, texture 1, destination */
   uint32_t size[3];    /* and their sizes in bytes (accesses past them read 0 / are dropped) */
   int32_t pad;
};
_Static_assert(sizeof(struct mfwsp_header) == 64, "mfwsp_header is 64 bytes");
/* followed by 3 * ntri vertices: x, y (pixels), u0, v0, u1, v1, r, g, b, a (mfws's VERTEX_STRIDE) */
enum { MFWSP_VERTEX_FLOATS = 10 };

/* A kernel key: mfws's pipeline key layout (mfws_key.h) with the blend in the shader. 'blend' is MFWS_BLEND_*,
 * 'dst_fmt' MFWS_FMT_BGRA8, RGBA8, XR10 or RGBA16F. */
static inline uint64_t
mfwsp_key(unsigned op, unsigned in0, unsigned in1, unsigned fmt0, bool lin0, unsigned fmt1, bool lin1,
          unsigned blend, unsigned texfn, int dst_fmt)
{
   static const unsigned map[] = { SB_REPLACE, SB_SOVER, SB_STATE, SB_PLUSD, SB_VCM, SB_CDG, SB_SDFU, SB_DRK, SB_ADC };
   const bool xr = dst_fmt == MFWS_FMT_XR10;
   const bool f16 = dst_fmt == MFWS_FMT_RGBA16F;
   const unsigned sb = blend >= sizeof(map) / sizeof(map[0]) ? (unsigned)SB_HW
                     : (blend == MFWS_BLEND_NONE && !xr) ? (unsigned)SB_HW : map[blend];
   return KEY(op, in0, in1, fmt0, lin0 ? 1 : 0, fmt1, lin1 ? 1 : 0, 0, xr ? 1 : 0, sb, texfn, 0, f16 ? 1 : 0, 0, 0);
}

/* OR'd into dst_fmt: textures and destination are V3D memory named in the header (va, size), read and written
 * in place over PCIe through the V3D's page table (Pi 5), instead of buffers in slots 2-4. */
#define MFWSP_FMT_V3D 0x100
/* Or per slot: only that texture / the destination is V3D memory; the others are buffers in their slots
 * (the RX 580 keeps its own VRAM copies of WindowServer's render targets). */
#define MFWSP_FMT_V3D_TEX0 0x200
#define MFWSP_FMT_V3D_TEX1 0x400
#define MFWSP_FMT_V3D_DST 0x800
#define MFWSP_FMT_FLAGS 0xf00

/* Not pipeline keys: copies between a V3D surface and its VRAM copy (the buffer in slot 4, same layout but
 * its own pitch), 16 bytes per thread. Header: ox = first byte of each row (16-aligned), oy = first row,
 * clip[0] = bytes per row (multiple of 16), clip[1] = rows, dst_pitch = VRAM pitch, write_mask = V3D pitch,
 * va[2] / size[2] = the V3D surface. Grid: ceil(clip[0] / 16 / 64) x clip[1]. */
#define MFWSP_KEY_COPY_IN (~1ull)  /* V3D -> VRAM */
#define MFWSP_KEY_COPY_OUT (~2ull) /* VRAM -> V3D */

/* Not a pipeline key: the desktop picture for the card's own display (VRAM scanout, polaris_rx.inc). One pixel per
 * thread from an RGBA16F surface's VRAM copy (slot 2) to a BGRA8 scanout buffer (slot 4), clamped to [0, 1] and
 * rounded as mfws's BGRA8 stores are, alpha opaque. Header: ox, oy = first pixel, clip[0], clip[1] = pixels per
 * row, rows; dst_pitch = scanout pitch (bytes), write_mask = source pitch (bytes). Grid: ceil(clip[0] / 64) x
 * clip[1]. */
#define MFWSP_KEY_SCANOUT (~3ull)

/* Not a pipeline key: a test kernel that reads V3D virtual memory over PCIe. Slot 0: uint64 bus address of
 * the V3D page table, uint64 bus address of Pi RAM's physical address 0 (OR'd with the physical address),
 * uint32 V3D virtual address (16-byte aligned), uint32 16-byte chunks to copy; slot 4 receives them. */
#define MFWSP_KEY_V3D_PROBE (~0ull)
/* Pi 5: where Pectin keeps the V3D's page table (drivers/gpu/v3d71_hw.cpp kV3dPtPhys) */
#define MFWSP_V3D_PT_PHYS 0x06400000ull

/* Compiles the kernel for (key, dst_fmt) for MFWSP_LOCAL x 1 x 1 threads. False with a reason in err when the
 * key uses something the kernels can't do yet. */
bool mfwsp_compile(uint64_t key, int dst_fmt, bool print_nir, bool disasm, struct paco_kernel *out, char *err,
                   size_t errlen);

#ifdef __cplusplus
}
#endif

#endif
