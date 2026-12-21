/* SPDX-License-Identifier: MIT */
/* Windfall's kernel interface: the user client of PectinPolarisAccelerator.
 *
 * One header for the kernel module (windfall/kernel), pectin-amdgpu, the
 * PectinPolaris Metal bundle and Mesa's winsys (ac_pectin_drm.c), on every
 * host. Scalars only. Selectors 0-8 keep the numbers the Pi 5 (0-5) and the
 * Ampere Altra (6-8) already used; the Pi's host memory and scanout view
 * moved from 6-8 to 9-11 in ABI 1.
 *
 *   0 INFO      out[0] ring ready, [1] VRAM aperture bytes, [2] VRAM MiB,
 *               [3] VRAM MC base, [4] client area offset, [5] its bytes,
 *               [6] last fence. With 9 outputs: [7] WF_ABI_VERSION,
 *               [8] WF_CAP_* bits. A kernel before ABI 1 returns 7.
 *   1 SUBMIT    in[0] IB MC address, [1] dwords -> out[0] fence sequence
 *   2 WAIT      in[0] sequence, [1] timeout us -> out[0] last sequence
 *   3 HANDOFF   root: in[0] ring offset, [1] ring dwords, [2] wptr,
 *               [3] fence offset, [4] last sequence, [5] VRAM MC base,
 *               [6] client area offset, [7] its bytes
 *   4 ALLOC     in[0] bytes, [1] WF_ALLOC_* flags -> out[0] offset
 *   5 FREE      in[0] offset ALLOC returned
 *   6 IDS       (WF_CAP_IDS) out[0] PCI device, [1] revision, [2] subsystem
 *               vendor, [3] subsystem, [4] ROM copy bytes, [5] register BAR
 *               bytes, [6] VRAM aperture bytes
 *   7 MIRROR    (WF_CAP_MIRROR) root: in[0] aperture offset of a linear
 *               XRGB8888 surface the card scans out, [1] width, [2] height,
 *               [3] bytes per row: the host's display copies its frames
 *               there. Width 0 stops it
 *   8 HOST      (WF_CAP_HOST_WINDOW) out[0] bus address of the host window,
 *               [1] its bytes
 *   9 HOSTALLOC (WF_CAP_HOSTALLOC) in[0] bytes (up to 32 MiB) -> out[0] bus
 *               address of contiguous host RAM, [1] index
 *  10 HOSTFREE  (WF_CAP_HOSTALLOC) in[0] index
 *  11 SCANOUT   (WF_CAP_SCANOUT) root: the host display's scanout, for a
 *               mirror that reads it over PCIe: out[0] bus address,
 *               [1] width | height << 32, [2] pitch, [3] flip count; with 7
 *               outputs also the cursor: [4] bus address (0 none),
 *               [5] x | y << 32, [6] w | h << 16 | pitch << 32
 *
 * clientMemoryForType: WF_MAP_* below. A new HANDOFF forgets all VRAM and
 * host-window allocations.
 */
#ifndef WINDFALL_ABI_H
#define WINDFALL_ABI_H

#define WF_SERVICE_CLASS "PectinPolarisAccelerator"
#define WF_CLIENT_CLASS "PectinPolarisUserClient"

#define WF_ABI_VERSION 1u

enum {
    WF_SEL_INFO = 0,
    WF_SEL_SUBMIT = 1,
    WF_SEL_WAIT = 2,
    WF_SEL_HANDOFF = 3,
    WF_SEL_ALLOC = 4,
    WF_SEL_FREE = 5,
    WF_SEL_IDS = 6,
    WF_SEL_MIRROR = 7,
    WF_SEL_HOST = 8,
    WF_SEL_HOSTALLOC = 9,
    WF_SEL_HOSTFREE = 10,
    WF_SEL_SCANOUT = 11,
    WF_SEL_COUNT = 12,
};

/* INFO out[8]: what this host's kernel offers. */
#define WF_CAP_HOST_WINDOW (1u << 0)   /* ALLOC flag 2, HOST, map type 3 */
#define WF_CAP_COHERENT (1u << 1)      /* the GPU's DMA snoops CPU caches: no cache maintenance */
#define WF_CAP_HOSTALLOC (1u << 2)     /* HOSTALLOC, HOSTFREE, map types 0x10 + index */
#define WF_CAP_IDS (1u << 3)           /* IDS, map type 1 (root) and 2 */
#define WF_CAP_MIRROR (1u << 4)        /* MIRROR */
#define WF_CAP_SCANOUT (1u << 5)       /* SCANOUT */
#define WF_CAP_CURSOR_FLIP (1u << 6)   /* the host display drives CRTC0's cursor and flips */
/* Board policy, for pectin-amdgpu: pin the memory clock at its top level.
 * The Altra needs it (the scanout blit starved the display FIFO at 300 MHz);
 * the RX 580 on the Pi 5 dropped off the bus with it. */
#define WF_CAP_MCLK_HIGH (1u << 16)

/* ALLOC in[1] */
#define WF_ALLOC_HIGH 1u /* VRAM above the CPU aperture, GPU-only */
#define WF_ALLOC_HOST 2u /* the host window; offsets start at WF_HOST_OFFSET */
#define WF_HOST_OFFSET (1ull << 48)

/* clientMemoryForType */
#define WF_MAP_VRAM 0u          /* the VRAM aperture, write-combined */
#define WF_MAP_REGS 1u          /* the register BAR, uncached, root only (WF_CAP_IDS) */
#define WF_MAP_ROM 2u           /* the kernel's copy of the option ROM (WF_CAP_IDS) */
#define WF_MAP_HOST_WINDOW 3u   /* the host window: cached if WF_CAP_COHERENT, else write-combined */
#define WF_MAP_HOSTALLOC 0x10u  /* + HOSTALLOC index: write-combined */
#define WF_MAP_CACHED 0x100u    /* with a host type: cacheable; on a non-coherent host the client cleans */

#endif
