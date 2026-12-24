/* mfws_glue.inc - V3D back end hook for the stand-in's WindowServer
 * compositor. #included into graphics/metal/device.m right before
 * @implementation PectinV3DRenderCommandEncoder, so it sees the stand-in's
 * types (RvRaster, RvVert, PectinV3DTexture), gDev and helpers.
 *
 * rv_gpu_try() takes a draw _rvDraw has fully decoded (vertices in window
 * pixels, fragment kind / QuartzCore stage, textures, blend, clip) and queues it
 * on the V3D through mfws (graphics/compositor/mfws.c). Anything it cannot
 * reproduce exactly goes back to the CPU rasteriser, after pending GPU work has
 * landed, so draw order is kept. The CPU implementation (rv_raster_tri,
 * rv_qc_input, rv_blend) is the spec; tests/graphics/test_mfws.c checks the
 * GPU against a float port of it on the Pi.
 *
 * Off switch: PECTIN_WS_GPU=0. Several failed or timed-out GPU jobs in a row
 * pause the GPU path (mfws.c go_dead).
 *
 * Statistics: every few seconds of drawing, /private/tmp/mfws.log gets the
 * GPU/CPU split (draws and pixels) and the CPU fallback reasons by pixels. */
#include "mfws.h"

/* Six colour opcodes as one word, 5 bits each; 0 if there are none or mfws cannot run one of them */
static uint32_t rv_cprog_pack(const uint8_t op[6]) {
    uint32_t p = 0; int big = 0;
    for (int k = 0; k < 6; ++k) { p |= (uint32_t)(op[k] & 31u) << (5 * k); big |= op[k] > 31u; }
    if (!big && mfws_cprog_ok(p)) return p;
    static int sLogs = 0;
    if (sLogs < 8) {
        ++sLogs;
        char m[160];
        snprintf(m, sizeof(m), "colour program %u %u %u %u %u %u has a step that is not done here: image drawn without it",
                 op[0], op[1], op[2], op[3], op[4], op[5]);
        pectin_public_log(m);
    }
    return 0;
}

void mfws_log(const char *fmt, ...);

/* MTLPixelFormat -> MFWS_FMT_*, -1 = not handled */
static int rv_gpu_fmt(NSUInteger pf, int isDst) {
    switch (pf) {
        case 80u: case 81u: return MFWS_FMT_BGRA8;
        case 70u: case 71u: return MFWS_FMT_RGBA8;
        case 554u: case 555u: return MFWS_FMT_XR10;
        case 550u: case 551u: return MFWS_FMT_XR10_1P;
        case 1u: case 10u: case 11u: return isDst ? -1 : MFWS_FMT_R8;
        case 30u: case 31u: return isDst ? -1 : MFWS_FMT_RG8;
        case 110u: return isDst ? -1 : MFWS_FMT_RGBA16U;
        case 115u: return MFWS_FMT_RGBA16F;
        case 63u: return MFWS_FMT_RG16U;   /* RG16Uint: zero clears for AIR targets */
        /* 8-bit 4:2:2 Y'CbCr (rv_ycc_describe): textures only, converted to RGB in mfws fetch_ycc */
        case 241u: case 562u: return isDst ? -1 : MFWS_FMT_YCC422;     /* Cb Y'0 Cr Y'1 */
        case 240u: case 501u: return isDst ? -1 : MFWS_FMT_YCC422_YF;  /* Y'0 Cb Y'1 Cr */
        /* 8-bit 2-plane Y'CbCr 4:2:0 / 4:2:2 / 4:4:4 (rv_ycc_describe): Y' plane + Cb Cr plane */
        case 505u: return isDst ? -1 : MFWS_FMT_X420;
        case 500u: case 502u: case 503u: return isDst ? -1 : MFWS_FMT_YCC_2P;
        default: return -1;
    }
}

/* Describe a stand-in texture for mfws; 0 if the GPU cannot use it as is.
 * For source textures (!isDst), buffer-backed BOs bind zero-copy via bo_offset
 * and CPU-only textures pass cpu != NULL for staging upload in mfws.c. */
static int rv_gpu_describe(struct mfws_surface *s, PectinV3DTexture *t, int isDst, uint32_t *why) {
    memset(s, 0, sizeof(*s));
    if (!t || !t->_contents) { if (why) *why = 1u; return 0; }
    if (!t->_width || !t->_height || !t->_pitch || !t->_bytesLen) { if (why) *why = 3u; return 0; }
    int fmt = rv_gpu_fmt(t->_pixelFormat, isDst);
    if (fmt < 0) { if (why) *why = 4u; return 0; }
    if (mfws_fmt_ycc_planes(fmt)) {
        /* both planes of the surface (detail 0xa000 when the chroma plane is missing) */
        if (!t->_rvYccOrder || !t->_alphaContents || !t->_rvCw || !t->_rvCh ||
            t->_alphaPitch < t->_rvCw * (fmt == MFWS_FMT_X420 ? 4u : 2u) || t->_alphaPitch * t->_rvCh > t->_alphaLen) {
            if (why) *why = 10u;
            return 0;
        }
    } else if (t->_alphaContents) {
        if (fmt != MFWS_FMT_XR10_1P || t->_alphaPitch < t->_width ||
            t->_alphaPitch * t->_height > t->_alphaLen) {
            if (why) *why = 2u;
            return 0;
        }
        fmt = MFWS_FMT_XR10_2P;
    }
    uint32_t bpp = (fmt == MFWS_FMT_R8 || fmt == MFWS_FMT_YCC_2P) ? 1u : (fmt == MFWS_FMT_RG8 || mfws_fmt_is_ycc(fmt)) ? 2u
                 : (fmt == MFWS_FMT_RGBA16F || fmt == MFWS_FMT_RGBA16U) ? 8u : 4u;
    if ((NSUInteger)bpp * t->_width > t->_pitch || t->_pitch * t->_height > t->_bytesLen) { if (why) *why = 5u; return 0; }
    if (mfws_fmt_is_ycc(fmt)) {
        if (!mfws_fmt_ycc_planes(fmt) && (!t->_rvYccOrder || (t->_width & 1u))) { if (why) *why = 9u; return 0; }  /* whole pixel pairs only (detail 0x9000) */
        mfws_ycc_matrix(s->ycc, t->_rvYccRaw, t->_rvYccKr, t->_rvYccKb, t->_rvYccFull);
    }
    if (mfws_fmt_ycc_planes(fmt)) { s->c_width = (uint32_t)t->_rvCw; s->c_height = (uint32_t)t->_rvCh; }
    /* plane 1 (XR10_2P alpha, YCC_2P chroma): rows */
    const NSUInteger p1rows = mfws_fmt_ycc_planes(fmt) ? t->_rvCh : t->_height;
    s->width = (uint32_t)t->_width;
    s->height = (uint32_t)t->_height;
    s->pitch = (uint32_t)t->_pitch;
    s->bpp = bpp;
    s->fmt = fmt;
    s->surface_id = rv_ws_surface_id(t);
    if (t->_parentBuf) {
        if (isDst) { if (why) *why = 6u; return 0; }
        PectinV3DBuffer *pb = t->_parentBuf;
        if (!mfws_fmt_has_plane1(fmt) && pb->_boHandle && pb->_gpuVa && (t->_parentBufOff & 3u) == 0u &&
            t->_parentBufOff + t->_pitch * t->_height <= pb->_length) {
            s->handle = pb->_boHandle;
            s->va = pb->_gpuVa;
            s->bo_offset = (uint32_t)t->_parentBufOff;
            s->len = (uint32_t)pb->_length;
            return 1;
        }
        s->len = (uint32_t)t->_bytesLen;
        s->cpu = t->_contents;
        if (mfws_fmt_has_plane1(fmt)) {
            s->alpha_cpu = t->_alphaContents;
            s->alpha_pitch = (uint32_t)t->_alphaPitch;
        }
        return 1;
    }
    uint32_t va = pectin_tex_ensure_gpu_va(t);
    if (va && t->_boHandle) {
        uintptr_t ioBase = t->_iosurface ? (uintptr_t)IOSurfaceGetBaseAddress(t->_iosurface) : 0u;
        size_t ioLen = t->_iosurface ? IOSurfaceGetAllocSize(t->_iosurface) : 0u;
        uintptr_t p0 = (uintptr_t)t->_contents;
        if (mfws_fmt_has_plane1(fmt)) {
            uintptr_t p1 = (uintptr_t)t->_alphaContents;
            if (ioBase && p0 >= ioBase && p1 >= p0 && ((p0 - ioBase) & 3u) == 0u &&
                (p1 - ioBase) + t->_alphaPitch * p1rows <= ioLen) {
                s->handle = t->_boHandle;
                s->va = va;
                s->bo_offset = (uint32_t)(p0 - ioBase);
                s->len = (uint32_t)ioLen;
                s->alpha_off = (uint32_t)(p1 - p0);
                s->alpha_pitch = (uint32_t)t->_alphaPitch;
                s->gpu_clean = (uint8_t)rv_tex_is_gpu_clean(t);
                s->gen = rv_tex_gen(t);
                s->no_post_sync = (isDst && gIsWindowServer) ? 1 : 0;
                return 1;
            }
            if (isDst) { if (why) *why = 2u; return 0; }
            s->len = (uint32_t)t->_bytesLen;
            s->cpu = t->_contents;
            s->alpha_cpu = t->_alphaContents;
            s->alpha_pitch = (uint32_t)t->_alphaPitch;
            return 1;
        }
        if (ioBase && p0 > ioBase) {
            if (((p0 - ioBase) & 3u) == 0u && (p0 - ioBase) + t->_pitch * t->_height <= ioLen) {
                s->handle = t->_boHandle;
                s->va = va;
                s->bo_offset = (uint32_t)(p0 - ioBase);
                s->len = (uint32_t)ioLen;
                s->gpu_clean = (uint8_t)rv_tex_is_gpu_clean(t);
                s->gen = rv_tex_gen(t);
                s->no_post_sync = (isDst && gIsWindowServer) ? 1 : 0;
                return 1;
            }
            if (isDst) { if (why) *why = 6u; return 0; }
            s->len = (uint32_t)t->_bytesLen;
            s->cpu = t->_contents;
            return 1;
        }
        /* A view keeps its parent's BO and base VA. Its logical size is
         * only one image, while mfws validates offsets against the BO. */
        PectinV3DTexture *root = rv_tex_root(t);
        const NSUInteger allocation = root->_allocationBytes ? root->_allocationBytes : root->_bytesLen;
        if (t->_rvViewBaseOff > allocation || t->_pitch * t->_height > allocation - t->_rvViewBaseOff)
            return 0;
        s->handle = t->_boHandle;
        s->va = va;
        s->bo_offset = (uint32_t)t->_rvViewBaseOff;
        s->len = (uint32_t)allocation;
        s->gpu_clean = (uint8_t)rv_tex_is_gpu_clean(t);
        s->gen = rv_tex_gen(t);
        s->no_post_sync = (isDst && gIsWindowServer) ? 1 : 0;
        return 1;
    }
    if (!isDst) {
        s->len = (uint32_t)t->_bytesLen;
        s->cpu = t->_contents;
        if (mfws_fmt_has_plane1(fmt)) {
            s->alpha_cpu = t->_alphaContents;
            s->alpha_pitch = (uint32_t)t->_alphaPitch;
        }
        return 1;
    }
    if (why) *why = 7u;
    return 0;
}

/* The GPU runs this draw after the AIR passes queued before it. Memory that the CPU reads (staging)
 * or syncs first must be finished. An IOSurface can be imported under a second handle. */
static int rv_gpu_surface(struct mfws_surface *s, PectinV3DTexture *t, int isDst, uint32_t *why) {
    const int ok = rv_gpu_describe(s, t, isDst, why);
    if (t && !(ok && s->handle && s->gpu_clean)) {
        mfrp_wait_surface(t->_boHandle, rv_ws_surface_id(t));
    }
    return ok;
}

/* Point a described texture at the mip levels that rv_tex_filter chose. */
static void rv_gpu_levels(struct mfws_surface *s, PectinV3DTexture *t, const RvTex *rt) {
    uint8_t *p = NULL, *q = NULL;
    NSUInteger pitch = 0, w = 0, h = 0;
    if (!pectin_tex_level(t, (NSUInteger)rt->level, &p, &pitch, &w, &h)) return;
    s->bo_offset += (uint32_t)(p - (uint8_t *)t->_contents);
    s->width = (uint32_t)w;
    s->height = (uint32_t)h;
    s->pitch = (uint32_t)pitch;
    if (!(rt->nextLevel > 0.0f) || !pectin_tex_level(t, (NSUInteger)rt->level + 1, &q, &pitch, &w, &h)) return;
    s->next_offset = (uint32_t)(q - p);
    s->next_width = (uint32_t)w;
    s->next_height = (uint32_t)h;
    s->next_pitch = (uint32_t)pitch;
    s->next_mix = rt->nextLevel;
}

/* QuartzCore stage input (RV_IN_*) -> MFWS_IN_*; -1 = CPU only */
static int rv_gpu_input(int in, int hasT) {
    int m;
    switch (in) {
        case RV_IN_SRC: m = MFWS_IN_TEX; break;
        case RV_IN_XRG: m = MFWS_IN_XRG; break;
        case RV_IN_SAR: m = MFWS_IN_SAR; break;
        case RV_IN_SXR: m = MFWS_IN_SXR; break;
        case RV_IN_ARA: m = MFWS_IN_ARA; break;
        case RV_IN_ARX: m = MFWS_IN_ARX; break;
        case RV_IN_ALP: m = MFWS_IN_AAAA; break;
        case RV_IN_RED: m = MFWS_IN_RRRR; break;
        case RV_IN_GRN: m = MFWS_IN_GGGG; break;
        case RV_IN_BLU: m = MFWS_IN_BBBB; break;
        case RV_IN_INV: m = MFWS_IN_INV; break;
        case RV_IN_AAA1: m = MFWS_IN_AAA1; break;
        case RV_IN_RRR1: m = MFWS_IN_RRR1; break;
        case RV_IN_RRRG: m = MFWS_IN_RRRG; break;
        case RV_IN_CIR: return MFWS_IN_CIR;
        case RV_IN_SQR: return MFWS_IN_SQR;
        case RV_IN_DST: return MFWS_IN_DST;
        case RV_IN_RRG: return MFWS_IN_RRG;
        case RV_IN_RSD: return MFWS_IN_RSD;
        case RV_IN_REF: return MFWS_IN_REF;
        case RV_IN_DFR: m = MFWS_IN_DFR; break;
        case RV_IN_DFA: m = MFWS_IN_DFA; break;
        case RV_IN_BLK: return MFWS_IN_BLK;
        case RV_IN_ZERO: return MFWS_IN_ZERO;
        case RV_IN_WHT: case RV_IN_NONE: return MFWS_IN_WHT;
        default: return -1;          /* unknown input */
    }
    return hasT ? m : MFWS_IN_WHT;   /* rv_qc_input: textured input without a texture is white */
}

/* ---- statistics ---- */
enum {
    RVG_OK = 0, RVG_OFF, RVG_CPUONLY_BLENDFN, RVG_CPUONLY_TEXFN, RVG_CPUONLY_DST, RVG_PLUSD, RVG_FS, RVG_QCOP,
    RVG_QCIN, RVG_WMASK0, RVG_PRIM, RVG_BLEND, RVG_DST_FMT, RVG_DST_OTHER, RVG_TEX_FMT, RVG_TEX_OTHER,
    RVG_DECLINED, RVG_NREASONS
};
static const char *const kRvgName[RVG_NREASONS] = {
    "gpu", "gpu-off", "cpu-only:blend-fn", "cpu-only:tex-fn", "cpu-only:dst-read", "plus-darker", "fs-kind",
    "qc-op", "qc-input", "wmask0", "prim", "blend-state", "dst-format", "dst-other", "tex-format", "tex-other",
    "mfws-declined"
};
static uint64_t gRvgDraws[RVG_NREASONS], gRvgPx[RVG_NREASONS];
static uint64_t gRvgDetailPx[RVG_NREASONS][8];   /* by detail value (format / kind), top 8 slots */
static uint32_t gRvgDetailKey[RVG_NREASONS][8];
static uint64_t gRvgLastLog = 0, gRvgTotalDraws = 0;

static void rv_gpu_note(int reason, uint32_t detail, uint64_t px) {
    gRvgDraws[reason]++;
    gRvgPx[reason] += px;
    for (int i = 0; i < 8; ++i) {
        if (gRvgDetailPx[reason][i] == 0u || gRvgDetailKey[reason][i] == detail) {
            gRvgDetailKey[reason][i] = detail;
            gRvgDetailPx[reason][i] += px ? px : 1u;
            break;
        }
    }
    ++gRvgTotalDraws;
    uint64_t now = mach_absolute_time();
    if (gRvgLastLog == 0u) gRvgLastLog = now;
    /* ~5 s at the Pi's 54 MHz timebase */
    if (now - gRvgLastLog < 270000000ull) return;
    gRvgLastLog = now;
    uint64_t allPx = 0, allDr = 0;
    for (int r = 0; r < RVG_NREASONS; ++r) { allPx += gRvgPx[r]; allDr += gRvgDraws[r]; }
    if (!allPx) allPx = 1;
    mfws_log("ws: %llu draws, GPU %llu draws %.1f%% of %llu px; %s", (unsigned long long)allDr,
             (unsigned long long)gRvgDraws[RVG_OK], 100.0 * (double)gRvgPx[RVG_OK] / (double)allPx,
             (unsigned long long)allPx, mfws_stats());
    for (int r = 1; r < RVG_NREASONS; ++r) {
        if (!gRvgDraws[r]) continue;
        char det[160]; int o = 0; det[0] = 0;
        for (int i = 0; i < 8 && gRvgDetailPx[r][i] && o < (int)sizeof(det) - 24; ++i)
            o += snprintf(det + o, sizeof(det) - (size_t)o, " %x:%llu", gRvgDetailKey[r][i],
                          (unsigned long long)gRvgDetailPx[r][i]);
        mfws_log("  cpu %-18s %6llu draws %5.1f%% px  [detail:px%s]", kRvgName[r], (unsigned long long)gRvgDraws[r],
                 100.0 * (double)gRvgPx[r] / (double)allPx, det);
    }
    memset(gRvgDraws, 0, sizeof(gRvgDraws));
    memset(gRvgPx, 0, sizeof(gRvgPx));
    memset(gRvgDetailPx, 0, sizeof(gRvgDetailPx));
}

/* Pixels a draw can touch: vertex bounding box within clip and target. */
static uint64_t rv_gpu_area(const RvRaster *R, const RvVert *verts, const uint8_t *vok, NSUInteger cnt) {
    float x0 = 1e30f, y0 = 1e30f, x1 = -1e30f, y1 = -1e30f;
    for (NSUInteger i = 0; i < cnt; ++i) {
        if (vok && !vok[i]) continue;
        if (verts[i].x < x0) x0 = verts[i].x;
        if (verts[i].x > x1) x1 = verts[i].x;
        if (verts[i].y < y0) y0 = verts[i].y;
        if (verts[i].y > y1) y1 = verts[i].y;
    }
    if (x0 < (float)R->clipX0) x0 = (float)R->clipX0;
    if (y0 < (float)R->clipY0) y0 = (float)R->clipY0;
    if (x1 > (float)R->clipX1) x1 = (float)R->clipX1;
    if (y1 > (float)R->clipY1) y1 = (float)R->clipY1;
    if (!(x1 > x0) || !(y1 > y0)) return 0;
    return (uint64_t)((x1 - x0) * (y1 - y0));
}

static BOOL rv_gpu_try(PectinV3DTexture *dstTex, const RvRaster *R, const RvVert *verts, const uint8_t *vok,
                       NSUInteger cnt, NSUInteger pt, PectinV3DTexture *tex0, PectinV3DTexture *tex1) {
    int reason = RVG_OK;
    uint32_t detail = 0;
    struct mfws_draw d;
    memset(&d, 0, sizeof(d));
    int texUse[2] = { 0, 0 };

    if (!mfws_enabled() || !gDev.conn) { reason = RVG_OFF; goto cpu; }
    if (R->blendFn != RV_BF_NONE && R->blendFn != RV_BF_VCM && R->blendFn != RV_BF_CDG && R->blendFn != RV_BF_DRK && R->blendFn != RV_BF_ADC &&
        !(R->sdfPath && R->floatOut && R->blendFn == RV_BF_SDFU)) {
        reason = RVG_CPUONLY_BLENDFN; detail = (uint32_t)R->blendFn; goto cpu;
    }
    if (pt != 3u && pt != 4u) { reason = RVG_PRIM; detail = (uint32_t)pt; goto cpu; }
    if ((R->wmask & 15u) == 0u) { reason = RVG_WMASK0; goto cpu; }

    /* fragment: stand-in kind -> stage model */
    switch (R->fs) {
        case RV_FS_COLOR:
            d.op = MFWS_OP_COLOR;
            break;
        case RV_FS_TEX:
        case RV_FS_TEX_ALPHA:
            d.op = MFWS_OP_IMG;
            d.in[0] = !R->hasT0 ? MFWS_IN_WHT : (R->t0.alphaOnly || R->fs == RV_FS_TEX_ALPHA) ? MFWS_IN_AAAA : MFWS_IN_TEX;
            break;
        case RV_FS_TEX_MASK:
            d.op = MFWS_OP_MUA;
            d.in[0] = R->hasT0 ? MFWS_IN_TEX : MFWS_IN_WHT;
            d.in[1] = R->hasT1 ? MFWS_IN_AAAA : MFWS_IN_WHT;
            break;
        case RV_FS_SHADOW_ALPHA:
            d.op = MFWS_OP_SHADOW;
            d.in[0] = R->hasT0 ? MFWS_IN_TEX : MFWS_IN_WHT;
            break;
        case RV_FS_GLASS:
            d.op = MFWS_OP_GLASS;
            d.glass[0] = R->glassHx; d.glass[1] = R->glassHy; d.glass[2] = R->glassR;
            d.glass_ok = R->glassOk;
            break;
        case RV_FS_GLASS_TEX:
            if (!R->hasT1) { reason = RVG_FS; detail = (uint32_t)R->fs; goto cpu; }
            d.op = MFWS_OP_GLASS_TEX;
            d.in[0] = (R->hasT0 && R->t0.w > 0 && R->t0.h > 0) ? MFWS_IN_TEX : MFWS_IN_WHT;
            d.in[1] = MFWS_IN_TEX;
            memcpy(d.glass_cm, R->glassCm, sizeof(d.glass_cm));
            d.glass_op = R->glassOp;
            d.glass_mlc = R->glassMlc;
            d.glass_cm_ok = R->glassCmOk;
            break;
        case RV_FS_VBLUR: {
            if (!R->sat || R->satW <= 0 || R->satH <= 0) {
                reason = RVG_FS; detail = (uint32_t)R->fs; goto cpu;
            }
            d.op = MFWS_OP_VBLUR;
            d.in[0] = MFWS_IN_TEX;
            d.in[1] = R->hasT1 ? MFWS_IN_TEX : MFWS_IN_WHT;
            memcpy(d.vb, R->vb, sizeof(d.vb));
            d.vb_edr = R->vbEdr;
            break;
        }
        case RV_FS_BLUR: {
            if (!R->hasT0 || R->blurTaps < 1 || R->blurTaps > 8) {
                reason = RVG_FS; detail = (uint32_t)R->fs; goto cpu;
            }
            d.op = MFWS_OP_BLUR;
            d.in[0] = MFWS_IN_TEX;
            d.blur_taps = R->blurTaps;
            d.blur_div_a = R->blurDivA;
            d.blur_sym = R->blurSym;
            d.blur_edr = R->blurEdr;
            memcpy(d.blur_off, R->blurOff, sizeof(d.blur_off));
            for (int k = 0; k < R->blurTaps; ++k)
                d.blur_w[k] = R->blurUniformW ? R->blurW[0] : R->blurW[k];
            break;
        }
        case RV_FS_QC: {
            if (R->sdfPath) {
                if (R->texFn == RV_TF_RIM) {
                    d.op = MFWS_OP_SDF_RIM;
                } else if (R->floatOut) {
                    d.op = MFWS_OP_SDF_OUT;
                } else if (R->texFn == RV_TF_DKF) {
                    d.op = MFWS_OP_SDF_DKF;
                } else {
                    reason = RVG_CPUONLY_TEXFN; detail = (uint32_t)R->texFn; goto cpu;
                }
                d.in[0] = rv_gpu_input(R->qcIn0, R->hasT0);
                if (d.in[0] < 0) { reason = RVG_QCIN; detail = (uint32_t)R->qcIn0; goto cpu; }
                memcpy(d.st, R->stArg, sizeof(d.st));
                memcpy(d.hk, R->hk, sizeof(d.hk));
                d.sdf_k = R->sdfK;
                break;
            }
            if (R->texFn == RV_TF_CMA) {
                d.op = MFWS_OP_IMG;
                d.texfn = MFWS_TF_CMA;
                d.in[0] = MFWS_IN_WHT;
                break;
            }
            if (R->texFn == RV_TF_SPL || R->texFn == RV_TF_S1A) {
                d.op = (R->texFn == RV_TF_SPL) ? MFWS_OP_SPL : MFWS_OP_S1A;
            } else {
                switch (R->qcOp) {
                    case RV_OP_IMG: d.op = MFWS_OP_IMG; break;
                    case RV_OP_MUA: d.op = MFWS_OP_MUA; break;
                    case RV_OP_M1A: d.op = MFWS_OP_M1A; break;
                    case RV_OP_PNC: d.op = MFWS_OP_PNC; break;
                    case RV_OP_BDS: d.op = MFWS_OP_BDS; break;
                    case RV_OP_BVC: d.op = MFWS_OP_BVC; break;
                    case RV_OP_VCM: d.op = MFWS_OP_VCM; break;
                    case RV_OP_LRP: d.op = MFWS_OP_LRP; break;
                    case RV_OP_ADD: d.op = MFWS_OP_ADD; break;
                    default: reason = RVG_QCOP; detail = (uint32_t)R->qcOp; goto cpu;
                }
                if (R->texFn != RV_TF_NONE) {
                    if (d.op != MFWS_OP_IMG) { reason = RVG_CPUONLY_TEXFN; detail = (uint32_t)R->texFn; goto cpu; }
                    switch (R->texFn) {
                        case RV_TF_LUMC:  d.texfn = MFWS_TF_LUMC;  break;
                        case RV_TF_CM4:
                            d.texfn = MFWS_TF_CM4;
                            memcpy(d.hk, R->hk, 20 * sizeof(float));
                            break;
                        case RV_TF_CM3:   d.texfn = MFWS_TF_CM3;   break;
                        case RV_TF_CM3NB: d.texfn = MFWS_TF_CM3NB; break;
                        case RV_TF_SDRN:  d.texfn = MFWS_TF_SDRN;  break;
                        case RV_TF_MIX:   d.texfn = MFWS_TF_MIX;   break;
                        case RV_TF_GAIN:  d.texfn = MFWS_TF_GAIN;  break;
                        default: reason = RVG_CPUONLY_TEXFN; detail = (uint32_t)R->texFn; goto cpu;
                    }
                    memcpy(d.tf, R->tfArg, sizeof(d.tf));
                    if (d.texfn == MFWS_TF_GAIN)
                        d.tf[0] = !R->tfArgOk ? 1.0f : (R->tfArg[0] < 0.0f ? 0.0f : R->tfArg[0]);
                }
            }
            d.in[0] = rv_gpu_input(R->qcIn0, R->hasT0);
            if (d.in[0] < 0) { reason = RVG_QCIN; detail = (uint32_t)R->qcIn0; goto cpu; }
            int need1 = (d.op == MFWS_OP_MUA || d.op == MFWS_OP_M1A || d.op == MFWS_OP_PNC ||
                         d.op == MFWS_OP_BDS || d.op == MFWS_OP_BVC || d.op == MFWS_OP_LRP ||
                         d.op == MFWS_OP_ADD || (d.op == MFWS_OP_IMG && d.texfn == MFWS_TF_MIX));
            if (need1) {
                /* rv_raster_tri: single-image mpc passes 0 (transparent), not white */
                if (d.texfn == MFWS_TF_MIX && R->qcIn1 == RV_IN_NONE)
                    d.in[1] = MFWS_IN_ZERO;
                else
                    d.in[1] = rv_gpu_input(R->qcIn1, R->hasT1);
                if (d.in[1] < 0) { reason = RVG_QCIN; detail = 0x100u | (uint32_t)R->qcIn1; goto cpu; }
            }
            memcpy(d.st, R->stArg, sizeof(d.st));
            if (d.op == MFWS_OP_BVC || d.op == MFWS_OP_VCM) {
                memcpy(d.vcm, R->vcm, sizeof(d.vcm));
                d.vcm_p[0] = R->vcmP0; d.vcm_p[1] = R->vcmP1;
                d.vcm_ok = R->vcmValid;
            }
            break;
        }
        default:
            reason = RVG_FS; detail = (uint32_t)R->fs; goto cpu;
    }
    {
        int need1 = (d.op == MFWS_OP_MUA || d.op == MFWS_OP_M1A || d.op == MFWS_OP_PNC ||
                     d.op == MFWS_OP_BDS || d.op == MFWS_OP_BVC || d.op == MFWS_OP_LRP ||
                     d.op == MFWS_OP_ADD || d.op == MFWS_OP_VBLUR || d.op == MFWS_OP_GLASS_TEX ||
                     (d.op == MFWS_OP_IMG && d.texfn == MFWS_TF_MIX));
        texUse[0] = (d.op != MFWS_OP_COLOR && d.op != MFWS_OP_GLASS && d.op != MFWS_OP_VBLUR &&
                     d.texfn != MFWS_TF_CMA) && mfws_in_textured(d.in[0]);
        texUse[1] = need1 && mfws_in_textured(d.in[1]);
    }

    /* what a colour program returns above 1 and below 0 goes on to an unbounded target as it is (QuartzCore "Xhfcu") */
    const int programRange = R->unbounded && ((texUse[0] && R->cprog[0]) || (texUse[1] && R->cprog[1]));
    /* in-shader QuartzCore blends that saturate only alpha keep RGB unclamped on unbounded-range targets */
    d.unbounded = programRange || (R->unbounded && (R->blendFn == RV_BF_VCM || R->blendFn == RV_BF_DRK || R->blendFn == RV_BF_ADC || R->texFn == RV_TF_CM4));
    /* blend (same precedence as rv_raster_tri: SDFU/floatOut -> RV_BF_VCM -> RV_BF_CDG -> RV_BF_DRK -> plusD -> fixed-function state) */
    if (d.op == MFWS_OP_SDF_OUT) {
        d.blend = (R->blendFn == RV_BF_SDFU) ? MFWS_BLEND_SDFU : MFWS_BLEND_NONE;
    } else if (R->blendFn == RV_BF_VCM) {
        d.blend = MFWS_BLEND_VCM;
        memcpy(d.bvcm, R->bvcm, sizeof(d.bvcm));
        d.bvcm_p[0] = R->bvcmP0; d.bvcm_p[1] = R->bvcmP1;
        d.bvcm_ok = R->bvcmValid;
    } else if (R->blendFn == RV_BF_CDG) {
        d.blend = MFWS_BLEND_CDG;
    } else if (R->blendFn == RV_BF_DRK) {
        d.blend = MFWS_BLEND_DRK;
    } else if (R->blendFn == RV_BF_ADC) {
        d.blend = MFWS_BLEND_ADC;
    } else if (R->plusD) {
        d.blend = MFWS_BLEND_PLUS_DARKER;
    } else if (!R->blendOn) {
        d.blend = MFWS_BLEND_NONE;
    } else if (rv_source_over(R)) {
        d.blend = MFWS_BLEND_SOVER;
    } else if (R->sRGB <= 10 && R->dRGB <= 10 && R->sA <= 10 && R->dA <= 10 && R->opRGB <= 4 && R->opA <= 4) {
        d.blend = MFWS_BLEND_STATE;
        d.blend_state[0] = R->sRGB; d.blend_state[1] = R->dRGB; d.blend_state[2] = R->opRGB;
        d.blend_state[3] = R->sA; d.blend_state[4] = R->dA; d.blend_state[5] = R->opA;
    } else {
        reason = RVG_BLEND;
        detail = (uint32_t)R->sRGB << 12 | (uint32_t)R->dRGB << 8 | (uint32_t)R->opRGB << 4 | R->opA;
        goto cpu;
    }
    d.write_mask = (uint8_t)(R->wmask & 15u);

    /* target */
    if (!dstTex) { reason = RVG_DST_OTHER; detail = 0x1000u; goto cpu; }
    if (R->dstAlpha && dstTex->_pixelFormat != 550u && dstTex->_pixelFormat != 551u) {
        reason = RVG_DST_OTHER; detail = 0x2000u | (uint32_t)dstTex->_pixelFormat; goto cpu;
    }
    if (rv_gpu_fmt(dstTex->_pixelFormat, 1) < 0) { reason = RVG_DST_FMT; detail = (uint32_t)dstTex->_pixelFormat; goto cpu; }
    {
        uint32_t why = 0;
        if (!rv_gpu_surface(&d.dst, dstTex, 1, &why)) {
            reason = RVG_DST_OTHER; detail = (why << 12) | (uint32_t)dstTex->_pixelFormat; goto cpu;
        }
    }

    /* textures */
    if (d.op == MFWS_OP_VBLUR) {
        uint32_t sw = (uint32_t)R->satW + 1u, sh = (uint32_t)R->satH + 1u;
        uint32_t pitch = sw * 16u;
        d.tex[0].width = sw;
        d.tex[0].height = sh;
        d.tex[0].pitch = pitch;
        d.tex[0].len = pitch * sh;
        d.tex[0].bpp = 16u;
        d.tex[0].fmt = MFWS_FMT_RGBA32F;
        d.tex[0].normalized = R->t0.normalized > 0;
        d.tex[0].linear = 0;
        d.tex[0].cpu = R->sat;
    }
    for (int s = 0; s < 2; ++s) {
        if (!texUse[s]) continue;
        PectinV3DTexture *t = s ? tex1 : tex0;
        const RvTex *rt = s ? &R->t1 : &R->t0;
        if (!t) { reason = RVG_TEX_OTHER; detail = 0x1000u; goto cpu; }
        /* a second plane is understood for the RGB10A8 2-plane formats (alpha) and for 2-plane
         * Y'CbCr (chroma, 1a2: rv_gpu_surface binds it); any other plane 1 is not (detail 0x2000) */
        if (rt->alpha && t->_pixelFormat != 550u && t->_pixelFormat != 551u &&
            !mfws_fmt_ycc_planes(rv_gpu_fmt(t->_pixelFormat, 0))) {
            reason = RVG_TEX_OTHER; detail = 0x2000u | (uint32_t)t->_pixelFormat; goto cpu;
        }
        if (t == dstTex || t->_contents == dstTex->_contents) {
            reason = RVG_TEX_OTHER; detail = 0x8000u | (uint32_t)t->_pixelFormat; goto cpu;
        }
        if (rv_gpu_fmt(t->_pixelFormat, 0) < 0) { reason = RVG_TEX_FMT; detail = (uint32_t)t->_pixelFormat; goto cpu; }
        uint32_t why = 0;
        if (!rv_gpu_surface(&d.tex[s], t, 0, &why)) {
            reason = RVG_TEX_OTHER; detail = (why << 12) | (uint32_t)t->_pixelFormat; goto cpu;
        }
        if ((d.op == MFWS_OP_BLUR || R->sdfPath) && s == 0 && d.tex[0].fmt == MFWS_FMT_RGBA16F)
            d.tex[0].fmt = MFWS_FMT_RGBA16F_RAW;
        if (d.op == MFWS_OP_GLASS_TEX && s == 1 && d.tex[1].fmt == MFWS_FMT_RGBA16F)
            d.tex[1].fmt = MFWS_FMT_RGBA16F_RAW;
        if ((d.blend == MFWS_BLEND_ADC || d.texfn == MFWS_TF_CM4) && d.unbounded && d.tex[s].fmt == MFWS_FMT_RGBA16F)
            d.tex[s].fmt = MFWS_FMT_RGBA16F_RAW;
        d.tex[s].normalized = rt->normalized > 0;
        d.tex[s].linear = rt->linear != 0;
        if ((rt->level || rt->nextLevel > 0.0f) && d.tex[s].handle) rv_gpu_levels(&d.tex[s], t, rt);
        if (R->cprog[s]) {
            /* a program's input is not limited to [0, 1] */
            if (d.tex[s].fmt == MFWS_FMT_RGBA16F) d.tex[s].fmt = MFWS_FMT_RGBA16F_RAW;
            d.tex[s].cprog = R->cprog[s];
            d.tex[s].cparams = R->cparams[s];
            d.tex[s].cclamp = (uint8_t)R->cclamp;
        }
    }

    d.clip_x0 = R->clipX0; d.clip_y0 = R->clipY0; d.clip_x1 = R->clipX1; d.clip_y1 = R->clipY1;
    d.verts = (const struct mfws_vertex *)verts;
    d.vok = vok;
    d.count = (uint32_t)cnt;
    d.strip = (pt == 4u);
    /* stagedamage: recorded before and after the draw is queued, so a conversion on another thread
     * cannot fall between the two */
    const uint32_t dmgSid = gIsWindowServer && rv_tex_root(dstTex)->_iosurface ? IOSurfaceGetID(rv_tex_root(dstTex)->_iosurface) : 0u;
    if (dmgSid)
        rv_sd_draw(dmgSid, d.dst.width, d.dst.height, &verts[0].x, sizeof(*verts) / sizeof(float), vok, cnt, d.strip,
                   R->clipX0, R->clipY0, R->clipX1, R->clipY1);
    if (mfws_draw((uint32_t)gDev.conn, &d)) {
        if (dmgSid)
            rv_sd_draw(dmgSid, d.dst.width, d.dst.height, &verts[0].x, sizeof(*verts) / sizeof(float), vok, cnt, d.strip,
                       R->clipX0, R->clipY0, R->clipX1, R->clipY1);
        ++gRvStatDraws;
        rv_cs_mark(dstTex->_contents, 0);
        rv_tex_mark_gpu_drew(dstTex, gIsWindowServer ? 1 : 0);
        if (dstTex->_rvHeap) mfws_wrote(d.dst.handle, dstTex->_contentGen);
        rv_gpu_note(RVG_OK, 0, rv_gpu_area(R, verts, vok, cnt));
        return YES;
    }
    reason = RVG_DECLINED;
cpu:
    rv_gpu_note(reason, detail, rv_gpu_area(R, verts, vok, cnt));
    mfws_flush();   /* the CPU is about to write: pending GPU work lands first */
    return NO;
}

_Static_assert(sizeof(RvVert) == sizeof(struct mfws_vertex), "RvVert layout changed");

__attribute__((unused))
static BOOL rv_gpu_clear(PectinV3DTexture *dstTex, float r, float g, float b, float a) {
    if (!mfws_enabled() || !gDev.conn || !dstTex || dstTex->_ioLockOpts == 1u) return NO;
    struct mfws_surface dst;
    if (!rv_gpu_surface(&dst, dstTex, 1, NULL)) return NO;
    float rgba[4] = { r, g, b, a };
    if (mfws_clear((uint32_t)gDev.conn, &dst, rgba)) {
        rv_tex_mark_gpu_wrote(dstTex, gIsWindowServer ? 1 : 0);
        if (dstTex->_rvHeap) mfws_wrote(dst.handle, dstTex->_contentGen);
        return YES;
    }
    return NO;
}

/* A shader pass on a whole private texture starts with the compositor's unsubmitted clear, which then
 * needs no job of its own. */
static BOOL rv_gpu_take_clear(PectinV3DTexture *t) {
    struct mfws_surface dst;
    return mfws_enabled() && !t->_viewOf && !t->_parentBuf && !t->_iosurface &&
           rv_gpu_surface(&dst, t, 1, NULL) && mfws_take_clear(&dst);
}

static int rv_gpu_copy_quad_ex(PectinV3DTexture *src, PectinV3DTexture *dst,
                               int dx, int dy, int w, int h,
                               float u0, float v0, float u1, float v1,
                               const float copy_rc[4], int copy_edge, int blend) {
    if (!mfws_enabled() || !gDev.conn || !src || !dst || src == dst ||
        src->_contents == dst->_contents || dst->_ioLockOpts == 1u) return 0;
    if (w <= 0 || h <= 0) return 1;
    struct mfws_draw d;
    memset(&d, 0, sizeof(d));
    if (!rv_gpu_surface(&d.dst, dst, 1, NULL)) return 0;
    if (!rv_gpu_surface(&d.tex[0], src, 0, NULL)) return 0;
    if (d.tex[0].fmt == MFWS_FMT_RGBA16F) d.tex[0].fmt = MFWS_FMT_RGBA16F_RAW;
    d.tex[0].normalized = 0;
    d.tex[0].linear = 0;
    d.op = MFWS_OP_COPY_CLAMP;
    d.in[0] = MFWS_IN_TEX;
    d.blend = blend;
    d.write_mask = 15;
    memcpy(d.copy_rc, copy_rc, sizeof(d.copy_rc));
    d.copy_edge = copy_edge;
    d.clip_x0 = dx; d.clip_y0 = dy; d.clip_x1 = dx + w; d.clip_y1 = dy + h;
    float x0 = (float)dx, y0 = (float)dy, x1 = (float)(dx + w), y1 = (float)(dy + h);
    const struct mfws_vertex verts[6] = {
        { x0, y0, u0, v0, 0, 0, 1, 1, 1, 1 },
        { x1, y0, u1, v0, 0, 0, 1, 1, 1, 1 },
        { x0, y1, u0, v1, 0, 0, 1, 1, 1, 1 },
        { x1, y0, u1, v0, 0, 0, 1, 1, 1, 1 },
        { x1, y1, u1, v1, 0, 0, 1, 1, 1, 1 },
        { x0, y1, u0, v1, 0, 0, 1, 1, 1, 1 },
    };
    d.verts = verts;
    d.count = 6;
    if (mfws_draw((uint32_t)gDev.conn, &d)) {
        rv_tex_mark_gpu_wrote(dst, gIsWindowServer ? 1 : 0);
        return 1;
    }
    return 0;
}

/* stagedamage: copy 'n' rectangles {x0, y0, x1, y1} of 'src' to the same place in 'dst' (equal sizes) with
 * the full-surface copy's shader, one texel per pixel. The rest of 'dst' is kept. */
static int rv_gpu_copy_rects(PectinV3DTexture *src, PectinV3DTexture *dst, int rects[][4], int n) {
    if (!mfws_enabled() || !gDev.conn || !src || !dst || src->_contents == dst->_contents ||
        src->_width != dst->_width || src->_height != dst->_height || n > RV_SD_MAX_RECTS) return 0;
    if (n <= 0) return 1;
    struct mfws_draw d;
    memset(&d, 0, sizeof(d));
    if (!rv_gpu_surface(&d.dst, dst, 1, NULL)) return 0;
    if (!rv_gpu_surface(&d.tex[0], src, 0, NULL)) return 0;
    if (d.tex[0].fmt == MFWS_FMT_RGBA16F) d.tex[0].fmt = MFWS_FMT_RGBA16F_RAW;
    d.op = MFWS_OP_COPY_CLAMP;
    d.in[0] = MFWS_IN_TEX;
    d.blend = MFWS_BLEND_NONE;
    d.write_mask = 15;
    d.copy_edge = 1;
    d.copy_rc[2] = (float)(src->_width - 1u);
    d.copy_rc[3] = (float)(src->_height - 1u);
    d.clip_x1 = (int)dst->_width;
    d.clip_y1 = (int)dst->_height;
    struct mfws_vertex v[6 * RV_SD_MAX_RECTS];
    for (int i = 0; i < n; ++i) {
        static const uint8_t cx[6] = { 0, 2, 0, 2, 2, 0 }, cy[6] = { 1, 1, 3, 1, 3, 3 };
        for (int k = 0; k < 6; ++k) {
            const float x = (float)rects[i][cx[k]], y = (float)rects[i][cy[k]];
            v[6 * i + k] = (struct mfws_vertex){ x, y, x, y, 0, 0, 1, 1, 1, 1 };
        }
    }
    d.verts = v;
    d.count = (uint32_t)(6 * n);
    if (!mfws_draw((uint32_t)gDev.conn, &d)) return 0;
    rv_tex_mark_gpu_wrote(dst, gIsWindowServer ? 1 : 0);
    return 1;
}

/* onepass: 'dst' is the BGRA copy of the display surface 'src' */
static void rv_gpu_onepass_pair(PectinV3DTexture *src, PectinV3DTexture *dst) {
    struct mfws_surface s, t;
    if (rv_gpu_surface(&s, src, 1, NULL) && rv_gpu_surface(&t, dst, 1, NULL)) mfws_onepass_pair(&s, &t);
}
/* Convert in the open job. rects, n as from rv_sd_take (n < 0: everything). 0: not done. */
static int rv_gpu_onepass(PectinV3DTexture *src, PectinV3DTexture *dst, int rects[][4], int n) {
    struct mfws_surface s;
    if (!rv_gpu_surface(&s, src, 1, NULL)) return 0;
    int all[1][4] = { { 0, 0, (int)src->_width, (int)src->_height } };
    if (!mfws_onepass(&s, dst->_boHandle, n < 0 ? all : rects, n < 0 ? 1 : n)) return 0;
    rv_tex_mark_gpu_wrote(dst, gIsWindowServer ? 1 : 0);
    return 1;
}

/* Copy the tiles around the changed rectangles as a job of its own, without a shader. 0: not done. */
static int rv_gpu_copy_tiles(PectinV3DTexture *src, PectinV3DTexture *dst, int rects[][4], int n) {
    struct mfws_surface s, t;
    if (!mfws_enabled() || !rv_gpu_surface(&s, src, 1, NULL) || !rv_gpu_surface(&t, dst, 1, NULL) ||
        !mfws_copy_tiles(&s, &t, rects, n)) return 0;
    rv_tex_mark_gpu_wrote(dst, gIsWindowServer ? 1 : 0);
    return 1;
}

static int rv_gpu_copy_quad(PectinV3DTexture *src, PectinV3DTexture *dst,
                            int dx, int dy, int w, int h,
                            float u0, float v0, float u1, float v1,
                            const float copy_rc[4], int copy_edge) {
    return rv_gpu_copy_quad_ex(src, dst, dx, dy, w, h, u0, v0, u1, v1, copy_rc, copy_edge, MFWS_BLEND_NONE);
}

__attribute__((unused))
static BOOL rv_gpu_blit_tex(PectinV3DTexture *src, NSUInteger sx, NSUInteger sy, NSUInteger w, NSUInteger h,
                            PectinV3DTexture *dst, NSUInteger dx, NSUInteger dy) {
    if (!mfws_enabled() || !gDev.conn || !src || !dst || src == dst ||
        src->_contents == dst->_contents || dst->_ioLockOpts == 1u) return NO;
    NSUInteger spf = src->_pixelFormat, dpf = dst->_pixelFormat;
    int same = ((spf == 80u || spf == 81u) && (dpf == 80u || dpf == 81u)) ||
               ((spf == 70u || spf == 71u) && (dpf == 70u || dpf == 71u)) ||
               (spf == 115u && dpf == 115u);
    if (!same) return NO;
    if (sx >= src->_width || sy >= src->_height || dx >= dst->_width || dy >= dst->_height) return YES;
    if (w > src->_width - sx) w = src->_width - sx;
    if (w > dst->_width - dx) w = dst->_width - dx;
    if (h > src->_height - sy) h = src->_height - sy;
    if (h > dst->_height - dy) h = dst->_height - dy;
    if (!w || !h) return YES;
    float rc[4] = { 0.0f, 0.0f, (float)(src->_width - 1u), (float)(src->_height - 1u) };
    return rv_gpu_copy_quad(src, dst, (int)dx, (int)dy, (int)w, (int)h,
                            (float)sx, (float)sy, (float)(sx + w), (float)(sy + h), rc, 1) ? YES : NO;
}

__attribute__((unused))
static int rv_gpu_cs_copy_base_mip(PectinV3DTexture *src, PectinV3DTexture *dst,
                                   const uint8_t *u, NSUInteger ul) {
    if (!mfws_enabled() || !gDev.conn || !src || !dst || !src->_contents || !dst->_contents ||
        !u || ul < 28 || src->_contents == dst->_contents) return 0;
    NSUInteger spf = src->_pixelFormat, dpf = dst->_pixelFormat;
    if (!((spf == 80u || spf == 81u || spf == 115u) && (dpf == 80u || dpf == 81u || dpf == 115u))) return 0;
    int16_t org[2], rc16[4]; uint16_t dsz[2]; uint8_t mode;
    memcpy(org, u, 4); memcpy(rc16, u + 8, 8); memcpy(dsz, u + 16, 4); memcpy(&mode, u + 27, 1);
    int x0 = rc16[0], y0 = rc16[1], x1 = rc16[2], y1 = rc16[3];
    if (x1 < x0 || y1 < y0) { x0 = 0; y0 = 0; x1 = (int)src->_width - 1; y1 = (int)src->_height - 1; }
    int W = (int)dst->_width, H = (int)dst->_height;
    if (dsz[0] > 0 && (int)dsz[0] < W) W = (int)dsz[0];
    if (dsz[1] > 0 && (int)dsz[1] < H) H = (int)dsz[1];
    float rc[4] = { (float)x0, (float)y0, (float)x1, (float)y1 };
    int edge = (mode == 0u) ? 0 : (mode == 2u) ? 2 : 1;
    return rv_gpu_copy_quad(src, dst, 0, 0, W, H,
                            (float)org[0], (float)org[1], (float)(org[0] + W), (float)(org[1] + H),
                            rc, edge);
}

__attribute__((unused))
static int rv_gpu_cs_capture_ex(PectinV3DTexture *src, PectinV3DTexture *dst,
                                const uint8_t *u, NSUInteger ul, int blendOver) {
    if (!mfws_enabled() || !gDev.conn || !src || !dst || !src->_contents || !dst->_contents ||
        !u || ul < 64 || src->_contents == dst->_contents) return 0;
    NSUInteger spf = src->_pixelFormat, dpf = dst->_pixelFormat;
    if (!((spf == 80u || spf == 81u || spf == 115u) && (dpf == 80u || dpf == 81u || dpf == 115u))) return 0;
    int32_t dstOff[2], lim[4];
    float qp[4], rc[4];
    memcpy(dstOff, u, 8);
    memcpy(qp, u + 16, 16);
    memcpy(rc, u + 32, 16);
    memcpy(lim, u + 48, 16);
    for (int k = 0; k < 4; ++k) if (!rv_isfinite(qp[k]) || !rv_isfinite(rc[k])) return 0;
    int W = (int)dst->_width, H = (int)dst->_height;
    int x0 = lim[0] >= 0 ? lim[0] : 0, y0 = lim[1] >= 0 ? lim[1] : 0;
    int x1 = (lim[2] > x0 && lim[2] <= W) ? lim[2] : W;
    int y1 = (lim[3] > y0 && lim[3] <= H) ? lim[3] : H;
    int unitStep = (__builtin_fabsf(qp[2] - 1.0f) < 1e-3f && __builtin_fabsf(qp[3] - 1.0f) < 1e-3f &&
                    dstOff[0] == 0 && dstOff[1] == 0);
    float u0, v0, u1, v1;
    int edge;
    if (unitStep) {
        u0 = (float)x0 + qp[0]; u1 = (float)x1 + qp[0];
        v0 = (float)y0 + qp[1]; v1 = (float)y1 + qp[1];
        edge = 3;
    } else {
        u0 = qp[0] + qp[2] * ((float)(x0 + dstOff[0]) - 0.5f);
        u1 = qp[0] + qp[2] * ((float)(x1 + dstOff[0]) - 0.5f);
        v0 = qp[1] + qp[3] * ((float)(y0 + dstOff[1]) - 0.5f);
        v1 = qp[1] + qp[3] * ((float)(y1 + dstOff[1]) - 0.5f);
        edge = 4;
    }
    return rv_gpu_copy_quad_ex(src, dst, x0, y0, x1 - x0, y1 - y0, u0, v0, u1, v1, rc, edge,
                               blendOver ? MFWS_BLEND_SOVER : MFWS_BLEND_NONE);
}

__attribute__((unused))
static int rv_gpu_cs_capture(PectinV3DTexture *src, PectinV3DTexture *dst,
                             const uint8_t *u, NSUInteger ul) {
    return rv_gpu_cs_capture_ex(src, dst, u, ul, 0);
}

#include "hdr_backdrop_match.h"

static int rv_gpu_hdr_backdrop_quarter(PectinV3DTexture *src, PectinV3DTexture *dst,
                                     const uint8_t *u, NSUInteger ul, const uint8_t *u9, NSUInteger ul9,
                                     MTLSize grid, MTLSize group) {
    if (!mfws_enabled() || !gDev.conn || !src || !dst || !src->_contents || !dst->_contents ||
        src->_contents == dst->_contents || dst->_ioLockOpts == 1u ||
        src->_pixelFormat != 115u || dst->_pixelFormat != 115u)
        return 0;
    struct rv_hdr_backdrop capture;
    if (!rv_hdr_backdrop_match(&capture, u, ul, u9, ul9, grid, group, dst->_width, dst->_height)) return 0;
    /* A partial dispatch can't make earlier unsupported writes outside the
     * dispatch footprint valid. */
    if (rv_cs_dirty(dst->_contents) &&
        (!capture.zero_destination || capture.lo[0] || capture.lo[1] ||
         capture.hi[0] != (int)dst->_width || capture.hi[1] != (int)dst->_height))
        return 0;

    struct mfws_draw draw;
    memset(&draw, 0, sizeof(draw));
    if (!rv_gpu_surface(&draw.dst, dst, 1, NULL) || !rv_gpu_surface(&draw.tex[0], src, 0, NULL)) return 0;
    draw.tex[0].fmt = MFWS_FMT_RGBA16F_RAW;
    draw.op = MFWS_OP_HDR_BACKDROP_QUARTER;
    draw.in[0] = MFWS_IN_TEX;
    draw.blend = MFWS_BLEND_NONE;
    draw.write_mask = 15;
    draw.copy_edge = capture.zero_destination;
    draw.copy_rc[0] = (float)capture.quad_lo[0]; draw.copy_rc[1] = (float)capture.quad_lo[1];
    draw.copy_rc[2] = (float)capture.quad_hi[0]; draw.copy_rc[3] = (float)capture.quad_hi[1];
    draw.clip_x0 = capture.lo[0]; draw.clip_y0 = capture.lo[1];
    draw.clip_x1 = capture.hi[0]; draw.clip_y1 = capture.hi[1];
    const float x0 = (float)capture.lo[0], y0 = (float)capture.lo[1];
    const float x1 = (float)capture.hi[0], y1 = (float)capture.hi[1];
    const float u0 = capture.source_origin[0] + capture.source_step[0] * (x0 - .5f);
    const float v0 = capture.source_origin[1] + capture.source_step[1] * (y0 - .5f);
    const float u1 = capture.source_origin[0] + capture.source_step[0] * (x1 - .5f);
    const float v1 = capture.source_origin[1] + capture.source_step[1] * (y1 - .5f);
    const struct mfws_vertex vertices[6] = {
        { x0, y0, u0, v0, x0 - .5f, y0 - .5f, 1, 1, 1, 1 },
        { x1, y0, u1, v0, x1 - .5f, y0 - .5f, 1, 1, 1, 1 },
        { x0, y1, u0, v1, x0 - .5f, y1 - .5f, 1, 1, 1, 1 },
        { x1, y0, u1, v0, x1 - .5f, y0 - .5f, 1, 1, 1, 1 },
        { x1, y1, u1, v1, x1 - .5f, y1 - .5f, 1, 1, 1, 1 },
        { x0, y1, u0, v1, x0 - .5f, y1 - .5f, 1, 1, 1, 1 },
    };
    draw.verts = vertices;
    draw.count = 6;
    if (mfws_draw((uint32_t)gDev.conn, &draw)) {
        rv_tex_mark_gpu_wrote(dst, gIsWindowServer ? 1 : 0);
        return 1;
    }
    return 0;
}

__attribute__((unused))
static int rv_gpu_cs_capture_ds(PectinV3DTexture *src, PectinV3DTexture *dst,
                                const uint8_t *u, NSUInteger ul, const uint8_t *u9, NSUInteger ul9) {
    if (!mfws_enabled() || !gDev.conn || !src || !dst || !src->_contents || !dst->_contents ||
        !u || ul < 64 || src == dst || src->_contents == dst->_contents || dst->_ioLockOpts == 1u) return 0;
    NSUInteger spf = src->_pixelFormat, dpf = dst->_pixelFormat;
    if (!((spf == 80u || spf == 81u || spf == 115u) && (dpf == 80u || dpf == 81u || dpf == 115u))) return 0;
    int32_t dstOff[2], lim[4];
    float qp[4];
    memcpy(dstOff, u, 8);
    memcpy(qp, u + 16, 16);
    memcpy(lim, u + 48, 16);
    for (int k = 0; k < 4; ++k) if (!rv_isfinite(qp[k])) return 0;
    float dOff[8] = {0}, dW[4] = {0};
    int32_t dMode = 0;
    int hasDs = 0;
    if (u9 && ul9 >= 52) {
        memcpy(dOff, u9, 32);
        memcpy(dW, u9 + 32, 16);
        memcpy(&dMode, u9 + 48, 4);
        hasDs = 1;
        for (int k = 0; k < 8; ++k) if (!rv_isfinite(dOff[k])) hasDs = 0;
        for (int k = 0; k < 4; ++k) if (!rv_isfinite(dW[k])) hasDs = 0;
    }
    int W = (int)dst->_width, H = (int)dst->_height;
    int x0 = lim[0] >= 0 ? lim[0] : 0, y0 = lim[1] >= 0 ? lim[1] : 0;
    int x1 = (lim[2] > x0 && lim[2] <= W) ? lim[2] : W;
    int y1 = (lim[3] > y0 && lim[3] <= H) ? lim[3] : H;
    if (x0 >= x1 || y0 >= y1) return 1;
    struct mfws_draw d;
    memset(&d, 0, sizeof(d));
    if (!rv_gpu_surface(&d.dst, dst, 1, NULL)) return 0;
    if (!rv_gpu_surface(&d.tex[0], src, 0, NULL)) return 0;
    if (d.tex[0].fmt == MFWS_FMT_RGBA16F) d.tex[0].fmt = MFWS_FMT_RGBA16F_RAW;
    d.tex[0].normalized = 0;
    d.tex[0].linear = 0;
    d.op = MFWS_OP_CS_CAP_DS;
    d.in[0] = MFWS_IN_TEX;
    d.blend = MFWS_BLEND_NONE;
    d.write_mask = 15;
    d.copy_edge = !hasDs ? 0 : (dMode == 1 ? 1 : 2);
    float sw = (float)src->_width, sh = (float)src->_height;
    for (int k = 0; k < 4; ++k) {
        d.blur_off[2 * k] = dOff[2 * k] * sw;
        d.blur_off[2 * k + 1] = dOff[2 * k + 1] * sh;
        d.blur_w[k] = dW[k];
    }
    float u0 = (qp[0] + ((float)(x0 + dstOff[0]) - 0.5f) * qp[2]) * sw;
    float u1 = (qp[0] + ((float)(x1 + dstOff[0]) - 0.5f) * qp[2]) * sw;
    float v0 = (qp[1] + ((float)(y0 + dstOff[1]) - 0.5f) * qp[3]) * sh;
    float v1 = (qp[1] + ((float)(y1 + dstOff[1]) - 0.5f) * qp[3]) * sh;
    float fx0 = (float)x0, fy0 = (float)y0, fx1 = (float)x1, fy1 = (float)y1;
    const struct mfws_vertex verts[6] = {
        { fx0, fy0, u0, v0, 0, 0, 1, 1, 1, 1 },
        { fx1, fy0, u1, v0, 0, 0, 1, 1, 1, 1 },
        { fx0, fy1, u0, v1, 0, 0, 1, 1, 1, 1 },
        { fx1, fy0, u1, v0, 0, 0, 1, 1, 1, 1 },
        { fx1, fy1, u1, v1, 0, 0, 1, 1, 1, 1 },
        { fx0, fy1, u0, v1, 0, 0, 1, 1, 1, 1 },
    };
    d.clip_x0 = x0; d.clip_y0 = y0; d.clip_x1 = x1; d.clip_y1 = y1;
    d.verts = verts;
    d.count = 6;
    if (mfws_draw((uint32_t)gDev.conn, &d)) {
        rv_tex_mark_gpu_wrote(dst, gIsWindowServer ? 1 : 0);
        return 1;
    }
    return 0;
}

__attribute__((unused))
static int rv_gpu_cs_run_blur(const char *fn, PectinV3DTexture *src, PectinV3DTexture *dst,
                              const uint8_t *u, NSUInteger ul) {
    if (!mfws_enabled() || !gDev.conn || !fn || !src || !dst || !src->_contents || !dst->_contents ||
        !u || ul < 184 || src == dst || src->_contents == dst->_contents || dst->_ioLockOpts == 1u) return 0;
    int isBlur = 0, isCopy = 0, isFinal = 0, n = 0;
    const char *num = NULL;
    if (!strcmp(fn, "blur_copy_compute")) { isCopy = 1; n = 1; }
    else if (pectin_has_prefix(fn, "narrow_blur_")) { isBlur = 1; num = fn + 12; }
    else if (pectin_has_prefix(fn, "downsample_")) { num = fn + 11; }
    else return 0;
    if (!isCopy) {
        while (*num >= '0' && *num <= '9') n = n * 10 + (*num++ - '0');
        if (!strcmp(num, "_compute_final")) isFinal = 1;
        else if (strcmp(num, "_compute") != 0) return 0;
    }
    if (n <= 0 || n > 64) return 0;
    int mode = -1;
    if (isCopy) {
        mode = 0;
    } else if (isBlur) {
        int pairs = (n + 1) / 4;
        if (pairs < 1) return 0;
        if (pairs > 8) pairs = 8;
        mode = pairs;
    } else {
        if (n < 2 || n > 64) return 0;
        mode = 100 + n;
    }
    NSUInteger spf = src->_pixelFormat, dpf = dst->_pixelFormat;
    if (!((spf == 80u || spf == 81u || spf == 115u) && (dpf == 80u || dpf == 81u || dpf == 115u))) return 0;
    float off[16], w[8], f6[2], f7[2], f8[4], f9[2];
    int32_t rc[4]; uint16_t hs[2]; int8_t outside; uint32_t bfn = 0;
    memcpy(off, u, 64); memcpy(w, u + 64, 32); memcpy(rc, u + 96, 16); memcpy(hs, u + 116, 4);
    memcpy(f6, u + 120, 8); memcpy(f7, u + 128, 8); memcpy(f8, u + 144, 16); memcpy(f9, u + 160, 8);
    memcpy(&outside, u + 176, 1); memcpy(&bfn, u + 180, 4);
    float divA = rv_half_to_float(hs[0]);
    float rgbScale = rv_half_to_float(hs[1]);
    if (!rv_isfinite(rgbScale) || rgbScale == 0.0f) rgbScale = 1.0f;
    int W = (int)dst->_width, H = (int)dst->_height;
    if (W <= 0 || H <= 0) return 1;
    struct mfws_draw d;
    memset(&d, 0, sizeof(d));
    if (!rv_gpu_surface(&d.dst, dst, 1, NULL)) return 0;
    if (!rv_gpu_surface(&d.tex[0], src, 0, NULL)) return 0;
    if (d.tex[0].fmt == MFWS_FMT_RGBA16F) d.tex[0].fmt = MFWS_FMT_RGBA16F_RAW;
    d.tex[0].normalized = 0;
    d.tex[0].linear = 0;
    d.op = MFWS_OP_CS_BLUR;
    d.in[0] = MFWS_IN_TEX;
    d.blend = (isFinal && bfn == 3u) ? MFWS_BLEND_SOVER : MFWS_BLEND_NONE;
    d.write_mask = 15;
    d.blur_taps = mode;
    d.blur_div_a = (isBlur && rv_isfinite(divA) && divA != 0.0f) ? 1 : 0;
    d.blur_edr = rgbScale;
    memcpy(d.blur_off, off, sizeof(d.blur_off));
    memcpy(d.blur_w, w, sizeof(d.blur_w));
    d.copy_rc[0] = (float)rc[0]; d.copy_rc[1] = (float)rc[1];
    d.copy_rc[2] = (float)rc[2]; d.copy_rc[3] = (float)rc[3];
    d.copy_edge = (outside != 0) ? 1 : 0;
    float fW = (float)W, fH = (float)H;
    float u0 = ((0.0f * f6[0] + f7[0]) * f8[0] + f8[2]) * f9[0];
    float u1 = ((fW   * f6[0] + f7[0]) * f8[0] + f8[2]) * f9[0];
    float v0 = ((0.0f * f6[1] + f7[1]) * f8[1] + f8[3]) * f9[1];
    float v1 = ((fH   * f6[1] + f7[1]) * f8[1] + f8[3]) * f9[1];
    const struct mfws_vertex verts[6] = {
        { 0.0f, 0.0f, u0, v0, 0.0f, 0.0f, 1, 1, 1, 1 },
        { fW,   0.0f, u1, v0, fW,   0.0f, 1, 1, 1, 1 },
        { 0.0f, fH,   u0, v1, 0.0f, fH,   1, 1, 1, 1 },
        { fW,   0.0f, u1, v0, fW,   0.0f, 1, 1, 1, 1 },
        { fW,   fH,   u1, v1, fW,   fH,   1, 1, 1, 1 },
        { 0.0f, fH,   u0, v1, 0.0f, fH,   1, 1, 1, 1 },
    };
    d.clip_x0 = 0; d.clip_y0 = 0; d.clip_x1 = W; d.clip_y1 = H;
    d.verts = verts;
    d.count = 6;
    if (mfws_draw((uint32_t)gDev.conn, &d)) {
        rv_tex_mark_gpu_wrote(dst, gIsWindowServer ? 1 : 0);
        return 1;
    }
    return 0;
}
